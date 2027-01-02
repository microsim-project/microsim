//! What the controller does on the bus, and the device's side of it: RP2040
//! datasheet section 4.1.2.8.

use std::future::pending;
use std::pin::Pin;

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::Drive;
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, PacketError, TokenPid};
use microsim_proto::usb::{Event, LineState, Role, Transceiver};

use super::buffers::{Answer, Endpoint};
use super::rp2350::{BITSTUFF_FIX, EP_RX_SEQ, EP_RX_TRANSACTION, WAKE_FIX};
use super::{
    ACK_REC, BIT_STUFF_ERROR, BUS_RESET, CONNECTED, CRC_ERROR, Controller, DATA_SEQ_ERROR, RESUME,
    RX_TIMEOUT, SETUP_REC, TRANS_COMPLETE, Usb, Wires, host, sys_check,
};

pub(super) type Bus = Transceiver<Cx<Controller>>;
pub(super) type Part<'a> = Pin<Box<dyn Future<Output = ()> + Send + 'a>>;

/// How long the device signals a remote wakeup. USB 2.0 has it "at least 1 ms
/// but for no more than 15 ms" (section 7.1.7.7), and the RP2040 datasheet does
/// not say.
const WAKE: Time = Time::from_ms(10);

/// How long a B0 or B1 chip has the bus idle after a reset before it is
/// connected: "The USB device controller requires 800 μs of idle (J-state)
/// after a bus reset before moving to the CONNECTED state", and until then
/// "will not receive any packets from the host" (erratum RP2040-E5).
const IDLE: Time = Time::from_us(800);

/// How long SE0 lasts for a reset: TDETRST, from 2.5 µs (USB 2.0 table 7-14).
const RESET_DETECT: Time = Time::from_ns(2500);

/// How long a host leaves a device alone after a reset: TRSTRCY, 10 ms (USB 2.0
/// table 7-14).
const RECOVERY: Time = Time::from_ms(10);

/// Take part in what happens on the bus, for as long as the device is attached
/// to it or the controller is its host.
pub(crate) async fn run(cx: Cx<Controller>) {
    let wires = cx.regs(|controller| controller.usb.block.wires);
    let mut role = None;
    loop {
        role = role_other(cx, role).await;
        let acts: Part = match role {
            None => continue,
            Some(Role::Device) => {
                cx.drive(wires.pull_up, Drive::PullUp);
                Box::pin(listen(cx, wires))
            }
            Some(Role::Host) => Box::pin(host::run(cx, wires)),
        };
        let ends = async { _ = role_other(cx, role).await };
        let either: [Part; 2] = [Box::pin(ends), acts];
        first(either).await;
        cx.drive(wires.pull_up, Drive::HighZ);
        wires.connection.release(&cx);
        act(cx, |usb| {
            usb.detached();
            usb.buffers.idle();
        });
    }
}

/// Wait for another role on the bus than `role`, and return it.
async fn role_other(cx: Cx<Controller>, role: Option<Role>) -> Option<Role> {
    loop {
        let is = cx.regs(|controller| controller.usb.block.role());
        if is != role {
            return is;
        }
        cx.written().await;
    }
}

async fn listen(cx: Cx<Controller>, wires: Wires) {
    // The pull-up acts from here on.
    cx.clocks(1).await;
    if cx.regs(|controller| controller.usb.block.hung) {
        return pending().await;
    }
    let mut bus = Transceiver::connect(cx, wires.connection, Role::Device);
    loop {
        let Some(event) = next_event(cx, &mut bus).await else {
            act(cx, Usb::awake);
            bus.resume_send(WAKE).await;
            act(cx, |usb| usb.wakes = false);
            continue;
        };
        match event {
            Event::Reset => loop {
                act(cx, |usb| {
                    usb.awake();
                    usb.status_set(BUS_RESET);
                });
                while bus.line_state() == LineState::Se0 {
                    first([cx.changed(wires.pins.dp), cx.changed(wires.pins.dm)]).await;
                }
                let waits = cx.regs(|controller| controller.usb.block.variant.is_b1);
                if !waits || idles(cx, wires, &bus).await {
                    act(cx, |usb| usb.status_set(CONNECTED));
                    break;
                }
            },
            Event::Suspend => act(cx, Usb::suspend),
            // The transceiver also says so of signalling that it has reported
            // as neither resume nor reset, which wakes the RP2350's device too:
            // "Any bus activity (defined as K or SE0) should cause a wake"
            // (RP2350 datasheet section 12.7.2.2.3).
            Event::Resume if bus.line_state() == LineState::K || fixes(cx, WAKE_FIX) => {
                act(cx, |usb| {
                    usb.awake();
                    usb.status_set(RESUME);
                });
            }
            Event::Packet(Ok(Packet::Sof { frame })) => {
                let now = Context::now(&cx);
                act(cx, |usb| usb.start_of_frame(frame, now));
            }
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => {
                if cx.regs(|controller| controller.usb.block.address) == address {
                    let endpoint = Endpoint { number: endpoint, is_out: pid != TokenPid::In };
                    if let Err(fault) = transact(cx, &mut bus, pid, endpoint).await {
                        cx.fault(fault);
                    }
                    act(cx, |usb| usb.buffers.idle());
                }
            }
            Event::Packet(Err(error)) => failed(cx, error),
            // Those belong to a transaction with another device.
            Event::Resume | Event::Packet(_) => {}
        }
    }
}

/// Whether the chip has the fix `fix` of LINESTATE_TUNING, and it is enabled.
fn fixes(cx: Cx<Controller>, fix: u32) -> bool {
    cx.regs(|controller| controller.usb.block.own.fixes(fix))
}

/// Wait after a reset of the bus until it was idle for [`IDLE`], by erratum
/// RP2040-E5. Returns false if the host resets it again before that.
async fn idles(cx: Cx<Controller>, wires: Wires, bus: &Bus) -> bool {
    let (from, mut told) = (Context::now(&cx), false);
    loop {
        let state = bus.line_state();
        let changes = first([cx.changed(wires.pins.dp), cx.changed(wires.pins.dm)]);
        let changed = match state {
            LineState::J => Context::within(&cx, IDLE, changes).await.is_some(),
            LineState::Se0 => Context::within(&cx, RESET_DETECT, changes).await.is_some(),
            LineState::K | LineState::Se1 => {
                changes.await;
                true
            }
        };
        if !changed {
            return state == LineState::J;
        }
        if !told && Context::now(&cx) > from + RECOVERY {
            told = true;
            cx.access(|_, bus| {
                let by = "RP2040-E5, a USB bus without 800 µs of idle after its reset, for which \
                          the USB device waits,";
                bus.report(Finding::erratum(bus.time(), by));
            });
        }
    }
}

/// Wait for the next event on the bus, or, with `None`, for firmware to wake
/// the host.
async fn next_event(cx: Cx<Controller>, bus: &mut Bus) -> Option<Event> {
    let mut event = None;
    {
        let hears = async { event = Some(bus.next_event().await) };
        let wakes = async {
            loop {
                let written = cx.written();
                if cx.regs(|controller| controller.usb.block.wakes) {
                    return;
                }
                written.await;
            }
        };
        let either: [Part; 2] = [Box::pin(hears), Box::pin(wakes)];
        first(either).await;
    }
    event
}

/// Take part in the transaction that a token to `endpoint` starts.
async fn transact(
    cx: Cx<Controller>,
    bus: &mut Bus,
    pid: TokenPid,
    endpoint: Endpoint,
) -> Result<(), PeripheralFault> {
    if pid == TokenPid::Setup {
        if endpoint.number != 0 {
            let what = "a SETUP to an endpoint of the USB device other than 0";
            return Err(PeripheralFault::Undefined { what });
        }
        let sticks = cx.regs(|controller| {
            let buffers = &controller.usb.block.buffers;
            buffers.stuck || buffers.aborts_stick && buffers.abort & endpoint.bit() != 0
        });
        if sticks {
            let what = "a SETUP to a USB device that erratum RP2040-E2 has sending NAKs";
            return Err(PeripheralFault::Unmodelled { what });
        }
        setup(cx, bus).await;
        return Ok(());
    }
    let answer = cx.access(|controller, bus| {
        let usb = &mut controller.usb.block;
        usb.buffers.busy = Some(endpoint);
        let stuck = usb.buffers.stuck;
        let answer = usb.buffers.answer(endpoint, usb.sie_ctrl, &controller.dpsram);
        if usb.buffers.stuck && !stuck {
            let by = "RP2040-E2, a token to an aborted endpoint, after which every endpoint of \
                      the USB device sends NAKs,";
            bus.report(Finding::erratum(bus.time(), by));
        }
        answer
    })?;
    if answer == Answer::Nothing {
        return Ok(());
    }
    if endpoint.is_out {
        out(cx, bus, answer, endpoint.number).await
    } else {
        r#in(cx, bus, answer, endpoint.number).await
    }
}

/// Take the request of a SETUP, whatever the buffers are: "The device
/// controller MUST always accept a setup packet from the host" (section
/// 4.1.2.8.1).
async fn setup(cx: Cx<Controller>, bus: &mut Bus) {
    let Some((pid, data)) = data(cx, bus, 0).await else { return };
    // "A SETUP packet is received followed by a DATA1 packet" (table 425).
    if pid != DataPid::Data0 {
        return act(cx, |usb| {
            usb.status_set(DATA_SEQ_ERROR);
            usb.error_rx(0, EP_RX_SEQ);
        });
    }
    if data.len() != 8 {
        let what = "a SETUP to the USB device whose data is not eight bytes";
        return cx.fault(PeripheralFault::Undefined { what });
    }
    cx.regs(|controller| controller.dpsram[..8].copy_from_slice(&data));
    handshake(bus, HandshakePid::Ack).await;
    act(cx, |usb| {
        usb.buffers.stall_arm = 0;
        usb.status_set(SETUP_REC);
    });
}

/// Answer an OUT as section 4.1.2.8.3 has it.
async fn out(
    cx: Cx<Controller>,
    bus: &mut Bus,
    answer: Answer,
    endpoint: u8,
) -> Result<(), PeripheralFault> {
    let Some((pid, data)) = data(cx, bus, endpoint).await else { return Ok(()) };
    let buffer = match answer {
        Answer::Data(buffer) => buffer,
        answer => {
            refuse(cx, bus, answer).await;
            return Ok(());
        }
    };
    if pid != buffer.pid() && !buffer.is_isochronous() {
        handshake(bus, HandshakePid::Ack).await;
        act(cx, |usb| {
            usb.status_set(DATA_SEQ_ERROR);
            usb.error_rx(endpoint, EP_RX_SEQ);
        });
        return Ok(());
    }
    if data.len() > buffer.length() {
        let what = "an OUT to the USB device with more data than its buffer's length";
        return Err(PeripheralFault::Undefined { what });
    }
    if !buffer.is_isochronous() {
        handshake(bus, HandshakePid::Ack).await;
    }
    complete(cx, answer, Some(&data), 0);
    Ok(())
}

/// Answer an IN as section 4.1.2.8.2 has it.
async fn r#in(
    cx: Cx<Controller>,
    bus: &mut Bus,
    answer: Answer,
    endpoint: u8,
) -> Result<(), PeripheralFault> {
    let Answer::Data(buffer) = answer else {
        refuse(cx, bus, answer).await;
        return Ok(());
    };
    let data = cx.regs(|controller| buffer.data(&controller.dpsram));
    bus.send_next(&Packet::Data { pid: buffer.pid(), data }).await;
    if buffer.is_isochronous() {
        complete(cx, answer, None, 0);
        return Ok(());
    }
    match bus.response_receive().await {
        Some(Ok(Packet::Handshake(HandshakePid::Ack))) => complete(cx, answer, None, ACK_REC),
        // The buffer stays available, and goes again with the next IN.
        None => act(cx, |usb| {
            usb.status_set(RX_TIMEOUT);
            usb.error_tx(endpoint);
        }),
        // The RP2350 takes that for an error like any other.
        Some(Err(error)) if fixes(cx, BITSTUFF_FIX) => {
            failed(cx, error);
            act(cx, |usb| usb.error_tx(endpoint));
        }
        Some(Ok(Packet::Sof { frame })) if fixes(cx, BITSTUFF_FIX) => {
            let now = Context::now(&cx);
            act(cx, |usb| {
                usb.start_of_frame(frame, now);
                usb.status_set(RX_TIMEOUT);
                usb.error_tx(endpoint);
            });
        }
        // "This type of data corruption is not properly handled by the device
        // state machine, and the device controller must be reset."
        Some(Err(_) | Ok(Packet::Sof { .. })) => {
            cx.access(|controller, bus| {
                controller.usb.block.hung = true;
                let by = "RP2040-E15, a corrupted ACK that hangs the USB controller,";
                bus.report(Finding::erratum(bus.time(), by));
            });
            pending::<()>().await;
        }
        Some(Ok(_)) => {
            let what = "an answer other than an ACK to the data of an IN of the USB device";
            return Err(PeripheralFault::Undefined { what });
        }
    }
    Ok(())
}

/// The transaction with the buffer of `answer` is over, and sets `status` in
/// SIE_STATUS.
fn complete(cx: Cx<Controller>, answer: Answer, received: Option<&[u8]>, status: u32) {
    let Answer::Data(buffer) = answer else { return };
    change(cx, |controller| {
        let usb = &mut controller.usb.block;
        let is_short = received.is_some_and(|data| data.len() < buffer.length());
        let stops = is_short && usb.stops_on_short(&buffer);
        let last = usb.buffers.complete(buffer, received, stops, &mut controller.dpsram);
        usb.status_set(status | if last { TRANS_COMPLETE } else { 0 });
        if is_short {
            usb.short_packet();
        }
    });
}

/// Answer NAK or STALL.
async fn refuse(cx: Cx<Controller>, bus: &mut Bus, answer: Answer) {
    let pid = if answer == Answer::Stall { HandshakePid::Stall } else { HandshakePid::Nak };
    handshake(bus, pid).await;
    // EP_STATUS_STALL_NAK can have changed.
    act(cx, |_| {});
}

/// Wait for the data packet of a SETUP or an OUT. One with an error gets no
/// answer (USB 2.0 section 8.4.6.3).
async fn data(cx: Cx<Controller>, bus: &mut Bus, endpoint: u8) -> Option<(DataPid, Vec<u8>)> {
    match bus.response_receive().await? {
        Ok(Packet::Data { pid, data }) => Some((pid, data)),
        Ok(_) => None,
        Err(error) => {
            failed(cx, error);
            act(cx, |usb| usb.error_rx(endpoint, EP_RX_TRANSACTION));
            None
        }
    }
}

/// Note a packet with an error, which gets no answer.
pub(super) fn failed(cx: Cx<Controller>, error: PacketError) {
    let status = match error {
        PacketError::BitStuff => BIT_STUFF_ERROR,
        PacketError::Crc => CRC_ERROR,
        _ => 0,
    };
    act(cx, |usb| usb.status_set(status));
}

async fn handshake(bus: &mut Bus, pid: HandshakePid) {
    bus.send_next(&Packet::Handshake(pid)).await;
}

/// Change the registers as the bus has it.
pub(super) fn act(cx: Cx<Controller>, act: impl FnOnce(&mut Usb)) {
    change(cx, |controller| act(&mut controller.usb.block));
}

/// Change the registers and the DPSRAM as the bus has it, and note what
/// interrupts follow.
pub(super) fn change(cx: Cx<Controller>, change: impl FnOnce(&mut Controller)) {
    cx.access(|controller, bus| {
        let before = controller.usb.block.losable();
        change(controller);
        let usb = &mut controller.usb.block;
        usb.note(bus.cycle);
        if usb.losable() & !before != 0 {
            sys_check(usb.variant, bus);
        }
    });
}
