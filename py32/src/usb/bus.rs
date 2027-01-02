//! The device's side of the bus, on the 48 MHz clock from the PLL.

use std::pin::{Pin, pin};

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, PacketError, TokenPid};
use microsim_proto::usb::{Event, LineState, Role, Transceiver};

use super::{ANSWERS, InAnswer, OutAnswer, Regs, Wires};

type Bus = Transceiver<Cx<Regs>>;

/// The PIDs of data with their check fields (USB 2.0 section 8.3.1, table 8-1).
const DATA0: u8 = 0xC3;
const DATA1: u8 = 0x4B;

/// Take part in what happens on the bus, once the device has attached to it.
///
/// The function starts with the clock, which firmware's first access starts.
/// After that it goes on without the clock too, for a suspended device to be
/// resumed, and to tell of signalling that another then misses.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    let wires = cx.regs(|regs| regs.wires);
    // The pull-up acts from here on.
    cx.clocks(1).await;
    // Without the clock it stands still.
    let mut listening = pin!(listen(cx, wires));
    loop {
        let mut events: Vec<Pin<Box<dyn Future<Output = ()> + Send>>> =
            vec![Box::pin(cx.wave_changed(wires.pll))];
        if let Err(what) = cx.access(Regs::clock_follow) {
            events.push(Box::pin(cx.changed(wires.pins.dp)));
            let now = Context::now(&cx);
            let [dp, _] = Context::nets(&cx, |nets| wires.connection.levels(nets, now));
            if dp != Level::High && !cx.regs(|regs| regs.suspended) {
                cx.fault(PeripheralFault::Undefined { what });
            }
        }
        events.push(Box::pin(listening.as_mut()));
        first(events).await;
    }
}

async fn listen(cx: Cx<Regs>, wires: Wires) {
    let mut bus = Transceiver::connect(cx, wires.connection, Role::Device);
    loop {
        let Some(event) = next_event(cx, &mut bus).await else {
            bus.resume_send_until(waits(cx, |regs| !regs.resume)).await;
            continue;
        };
        match event {
            Event::Reset => {
                act(cx, Regs::bus_reset);
                leaves(cx, &bus, wires, LineState::Se0).await;
                act(cx, |regs| regs.in_reset = false);
            }
            Event::Suspend => act(cx, Regs::bus_idle),
            // The transceiver also says so of signalling that it has reported
            // as neither resume nor reset.
            Event::Resume if bus.line_state() == LineState::K => {
                if !cx.access(|regs, bus| regs.gate.is_on(bus)) {
                    let what = "a host that resumes a USB device whose clock RCC_APBENR1 \
                                disables while the PLL runs";
                    cx.fault(PeripheralFault::Unmodelled { what });
                }
                act(cx, Regs::bus_resumes);
            }
            Event::Packet(Ok(Packet::Sof { frame })) => {
                act(cx, |regs| regs.start_of_frame(frame));
                cx.drive(wires.sof, Drive::High);
                cx.clocks(1).await;
                cx.drive(wires.sof, Drive::Low);
            }
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => {
                let own = cx.regs(|regs| regs.address);
                // The device has no endpoint above 5 to answer.
                if own == address && endpoint < 6 {
                    transact(cx, &mut bus, pid, endpoint.into()).await;
                }
            }
            // The transceiver has reported a packet with an error, which gets
            // no answer (USB 2.0 section 8.3.1). The others belong to a
            // transaction with another device.
            Event::Resume | Event::Packet(_) => {}
        }
    }
}

/// Wait for the next event on the bus, or, with `None`, for firmware to wake
/// the host.
async fn next_event(cx: Cx<Regs>, bus: &mut Bus) -> Option<Event> {
    let mut event = None;
    {
        let hears = async { event = Some(bus.next_event().await) };
        let wakes = waits(cx, |regs| regs.resume);
        let either: [Pin<Box<dyn Future<Output = ()> + Send>>; 2] =
            [Box::pin(hears), Box::pin(wakes)];
        first(either).await;
    }
    event
}

/// Wait for a write that leaves the registers as `are` says.
async fn waits(cx: Cx<Regs>, are: impl Fn(&Regs) -> bool) {
    loop {
        let written = cx.written();
        if cx.regs(|regs| are(regs)) {
            return;
        }
        written.await;
    }
}

/// Take part in the transaction that a token to endpoint `n` starts.
async fn transact(cx: Cx<Regs>, bus: &mut Bus, pid: TokenPid, n: usize) {
    if cx.access(|regs, bus| regs.pll_edge(bus, ANSWERS)).is_err() {
        let what = "an answer of the USB device with the PLL not within 0.25% of 48 MHz";
        cx.fault(PeripheralFault::Undefined { what });
        return;
    }
    let result = match pid {
        TokenPid::Setup if n == 0 => {
            setup(cx, bus).await;
            Ok(())
        }
        TokenPid::Setup => Err(PeripheralFault::Undefined {
            what: "a SETUP to an endpoint of the USB device other than 0",
        }),
        TokenPid::Out => out(cx, bus, n).await,
        TokenPid::In => r#in(cx, bus, n).await,
        // Full speed has no PING.
        TokenPid::Ping => Ok(()),
    };
    if let Err(fault) = result {
        cx.fault(fault);
    }
}

/// Take the request of a SETUP. One that is not 8 bytes of DATA0 is none (USB
/// 2.0 sections 8.5.3 and 9.3): it is a finding, and gets no answer.
async fn setup(cx: Cx<Regs>, bus: &mut Bus) {
    let Some(Ok(Packet::Data { pid, data })) = bus.response_receive().await else { return };
    let Some(request) = data.try_into().ok().filter(|_| pid == DataPid::Data0) else {
        return report(cx, "USB, a SETUP whose data is not eight bytes of DATA0");
    };
    handshake(bus, HandshakePid::Ack).await;
    act(cx, |regs| regs.control.setup(request));
}

/// Answer the data of an OUT. Data with an error gets no answer (USB 2.0
/// section 8.4.6.3).
async fn out(cx: Cx<Regs>, bus: &mut Bus, n: usize) -> Result<(), PeripheralFault> {
    if cx.regs(|regs| regs.pipe(n).is_some_and(|pipe| pipe.is_isochronous())) {
        return isochronous_out(cx, bus, n).await;
    }
    let Some(Ok(Packet::Data { pid, data })) = bus.response_receive().await else { return Ok(()) };
    let answer = cx.regs(|regs| match regs.pipe(n) {
        Some(pipe) => pipe.answer_out(pid, data.len()),
        None => regs.control.answer_out(pid, data.len()),
    })?;
    let pid = match answer {
        OutAnswer::Take | OutAnswer::Repeated | OutAnswer::Status => HandshakePid::Ack,
        OutAnswer::Nak => HandshakePid::Nak,
        OutAnswer::Stall => HandshakePid::Stall,
    };
    handshake(bus, pid).await;
    act(cx, |regs| match regs.pipe(n) {
        Some(pipe) => pipe.answered_out(answer, data),
        None => regs.control.answered_out(answer, data),
    });
    Ok(())
}

/// Take the data of an OUT to an isochronous endpoint, whether DATA0 or DATA1,
/// without a handshake (USB 2.0 section 8.5.5), and also if its CRC finds an
/// error.
async fn isochronous_out(cx: Cx<Regs>, bus: &mut Bus, n: usize) -> Result<(), PeripheralFault> {
    let bytes = match bus.response_bytes_receive().await {
        None => return Ok(()),
        Some(Ok(bytes)) => bytes,
        Some(Err(_)) => {
            let what = "DataError of USB_OUTEPxCSR for a packet with other than a CRC error";
            return Err(PeripheralFault::Unmodelled { what });
        }
    };
    let (data, error) = match Packet::from_bytes(&bytes) {
        Ok(Packet::Data { data, .. }) => (data, false),
        Ok(_) => return Ok(()),
        Err(PacketError::Unmodelled(what)) => return Err(PeripheralFault::Unmodelled { what }),
        Err(error) => {
            report(cx, error.describe());
            let is_data = bytes.first().is_some_and(|&pid| pid == DATA0 || pid == DATA1);
            if error != PacketError::Crc || !is_data {
                return Ok(());
            }
            (bytes[1..bytes.len() - 2].to_vec(), true)
        }
    };
    let mut result = Ok(());
    act(cx, |regs| {
        let pipe = regs.pipe(n).expect("an isochronous endpoint is one of the pipes");
        result = pipe.isochronous_out(data, error);
    });
    result
}

/// Answer an IN, and wait for the host to acknowledge data. Without that the
/// data goes again with the next IN (USB 2.0 section 8.6.4).
async fn r#in(cx: Cx<Regs>, bus: &mut Bus, n: usize) -> Result<(), PeripheralFault> {
    let answer = cx.regs(|regs| match regs.pipe(n) {
        Some(pipe) => pipe.answer_in(),
        None => regs.control.answer_in(),
    })?;
    match answer {
        InAnswer::Data(pid, data) => {
            bus.send_next(&Packet::Data { pid, data }).await;
            let response = bus.response_receive().await;
            if let Some(Ok(packet)) = &response
                && *packet != Packet::Handshake(HandshakePid::Ack)
            {
                report(cx, "USB, a response from the host other than ACK");
            }
            let taken = matches!(response, Some(Ok(Packet::Handshake(HandshakePid::Ack))));
            act(cx, |regs| match regs.pipe(n) {
                Some(pipe) if taken || pipe.is_forced() => pipe.acknowledged(),
                None if taken => regs.control.acknowledged(),
                _ => {}
            });
        }
        InAnswer::Once(data) => {
            bus.send_next(&Packet::Data { pid: DataPid::Data0, data }).await;
            act(cx, |regs| {
                if let Some(pipe) = regs.pipe(n) {
                    pipe.acknowledged();
                }
            });
        }
        InAnswer::Nak => handshake(bus, HandshakePid::Nak).await,
        InAnswer::Stall => {
            handshake(bus, HandshakePid::Stall).await;
            act(cx, |regs| match regs.pipe(n) {
                Some(pipe) => pipe.stalled_in(),
                None => regs.control.stalled(),
            });
        }
    }
    Ok(())
}

async fn handshake(bus: &mut Bus, pid: HandshakePid) {
    bus.send_next(&Packet::Handshake(pid)).await;
}

/// Change the registers as the bus has it, and note what interrupts follow.
fn act(cx: Cx<Regs>, change: impl FnOnce(&mut Regs)) {
    cx.access(|regs, bus| {
        regs.noting(bus.cycle, change);
        regs.hold(bus);
        regs.dma_request(bus);
    });
}

fn report(cx: Cx<Regs>, by: &'static str) {
    let dp = cx.regs(|regs| regs.wires.pins.dp);
    let now: Time = Context::now(&cx);
    Context::report(&cx, Finding::protocol(dp, now, by));
}

/// Wait for the bus to be in another state than `state`.
async fn leaves(cx: Cx<Regs>, bus: &Bus, wires: Wires, state: LineState) {
    while bus.line_state() == state {
        first([cx.changed(wires.pins.dp), cx.changed(wires.pins.dm)]).await;
    }
}
