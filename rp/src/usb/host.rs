//! The host's side of the bus: RP2040 datasheet section 4.1.2.9.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level, Nets};
use microsim_core::sim::{Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use microsim_proto::usb::{Event, LineState, Role, Speed, Transceiver};

use super::buffers::{Buffer, End};
use super::bus::{Bus, Part, act, change, failed};
use super::{
    ACK_REC, Controller, DATA_SEQ_ERROR, NAK_REC, RX_TIMEOUT, STALL_REC, TRANS_COMPLETE, Transfer,
    Usb, Wires,
};

/// How long a line is high before the host takes that for a device: TDCNN,
/// "at least 2.5 µs" (USB 2.0 section 7.1.7.3 and table 7-13).
const CONNECT: Time = Time::from_ns(2500);

/// How long both lines are low before the host takes the device for gone:
/// TDDIS, of 2 to 2.5 µs (the same).
const DISCONNECT: Time = Time::from_us(2);

/// How long the host resets the bus for: TDRST, of 10 to 20 ms (USB 2.0 table
/// 7-13). The RP2040 datasheet does not say.
const RESET: Time = Time::from_ms(10);

/// The time from one start of frame to the next: they are "transmitted every 1
/// ms" (section 4.1.2.8.4).
const FRAME: Time = Time::from_ms(1);

/// The bit times that a transaction may take at most, which the host does not
/// start with less than that before the next frame: a token, 64 bytes of data
/// or 8 at low speed (USB 2.0 section 5.5.3), and a handshake, with a stuffed
/// bit after every six, and gaps of up to 18 bit times.
///
/// "The Host controller prevents a transaction of 64bytes from clashing with
/// the SOF packets" (section 4.1.2.9).
fn transaction_bits(speed: Speed) -> u64 {
    let data = if speed == Speed::Full { 64 } else { 8 };
    let packet = |bits: u64| (16 + bits) * 7 / 6 + 4;
    packet(16) + packet(8 * data + 16) + packet(0) + 2 * 18
}

/// Be the host, for as long as the controller is in host mode.
pub(super) async fn run(cx: Cx<Controller>, wires: Wires) {
    for driver in wires.pull_downs {
        cx.drive(driver, Drive::PullDown);
    }
    // The pull-downs act from here on.
    cx.clocks(1).await;
    loop {
        let speed = connected(cx, wires).await;
        act(cx, |usb| usb.speed_set(Some(speed)));
        let either: [Part; 2] =
            [Box::pin(disconnected(cx, wires)), Box::pin(serve(cx, wires, speed))];
        first(either).await;
        wires.connection.release(&cx);
        act(cx, |usb| usb.speed_set(None));
    }
}

/// The levels of D+ and D− as `[high, high]`.
fn levels(cx: Cx<Controller>, wires: Wires) -> [bool; 2] {
    let now = Context::now(&cx);
    let read = |nets: &Nets| wires.connection.levels(nets, now);
    Context::nets(&cx, read).map(|level| level == Level::High)
}

async fn lines_changed(cx: Cx<Controller>, wires: Wires) {
    first([cx.changed(wires.pins.dp), cx.changed(wires.pins.dm)]).await;
}

/// Wait for a device, which pulls D+ up at full speed and D− at low speed.
async fn connected(cx: Cx<Controller>, wires: Wires) -> Speed {
    loop {
        let speed = match levels(cx, wires) {
            [true, false] => Speed::Full,
            [false, true] => Speed::Low,
            _ => {
                lines_changed(cx, wires).await;
                continue;
            }
        };
        if Context::within(&cx, CONNECT, lines_changed(cx, wires)).await.is_none() {
            return speed;
        }
    }
}

/// Wait for the device to go, but for while the host drives the bus itself.
async fn disconnected(cx: Cx<Controller>, wires: Wires) {
    loop {
        let resets = cx.regs(|controller| controller.usb.block.resets_bus);
        if resets || levels(cx, wires) != [false, false] {
            lines_changed(cx, wires).await;
        } else if Context::within(&cx, DISCONNECT, lines_changed(cx, wires)).await.is_none() {
            return;
        }
    }
}

/// What the host does next.
enum Next {
    Frame,
    Reset,
    /// A transaction of the transfer that firmware has started: of a SETUP, or
    /// with a buffer.
    Transaction(Option<Buffer>),
    Event(Event),
}

/// Talk to the device at `speed`. Returns if a reset finds it gone.
async fn serve(cx: Cx<Controller>, wires: Wires, speed: Speed) {
    let mut bus = Transceiver::connect(cx, wires.connection.with_speed(speed), Role::Host);
    // The model's choice: the datasheet has no word on it. TinyUSB sends the
    // first request to a device without a reset by RESET_BUS, and a device
    // takes none before a reset (USB 2.0 section 9.1.1.3).
    act(cx, |usb| usb.resets_bus = true);
    let mut frame = Context::now(&cx) + FRAME;
    loop {
        match next(cx, &mut bus, speed, frame).await {
            Next::Frame => {
                frame += FRAME;
                frame_start(cx, &mut bus, wires, speed).await;
            }
            Next::Reset => {
                bus.reset_send(RESET).await;
                act(cx, |usb| {
                    usb.resets_bus = false;
                    usb.suspended = false;
                });
                // The device's pull-up acts at once, if it is still there.
                Context::delay(&cx, DISCONNECT).await;
                if levels(cx, wires) == [false, false] {
                    return;
                }
                frame = Context::now(&cx) + FRAME;
            }
            Next::Transaction(buffer) => {
                if let Err(fault) = transaction(cx, &mut bus, buffer).await {
                    cx.fault(fault);
                }
                let starts = cx.regs(|controller| controller.usb.block.starts_frames(speed));
                if starts && Context::now(&cx) > frame {
                    let what = "a USB transaction of the host over the start of a frame";
                    cx.fault(PeripheralFault::Undefined { what });
                }
            }
            Next::Event(Event::Suspend) => act(cx, Usb::host_suspend),
            Next::Event(Event::Resume) if bus.line_state() == LineState::K => {
                act(cx, Usb::host_resume);
            }
            // Nothing that a device sends on its own is for the host.
            Next::Event(_) => {}
        }
    }
}

/// Wait for what the host does next, with the next frame due at `frame`.
async fn next(cx: Cx<Controller>, bus: &mut Bus, speed: Speed, frame: Time) -> Next {
    let (mut event, mut buffer) = (None, None);
    let which = {
        let resets = async {
            loop {
                let written = cx.written();
                if cx.regs(|controller| controller.usb.block.resets_bus) {
                    return;
                }
                written.await;
            }
        };
        let hears = async { event = Some(bus.next_event().await) };
        let starts = async { buffer = transaction_due(cx, speed, frame).await };
        let any: [Part; 4] = [
            Box::pin(resets),
            Box::pin(Context::until(&cx, frame)),
            Box::pin(starts),
            Box::pin(hears),
        ];
        first(any).await.0
    };
    match (which, event) {
        (0, _) => Next::Reset,
        (2, _) => Next::Transaction(buffer),
        (_, Some(event)) => Next::Event(event),
        _ => Next::Frame,
    }
}

/// Wait until a transaction can start, and return its buffer if it has one.
async fn transaction_due(cx: Cx<Controller>, speed: Speed, frame: Time) -> Option<Buffer> {
    loop {
        let written = cx.written();
        let now = Context::now(&cx);
        let due = cx.regs(|controller| {
            let usb = &controller.usb.block;
            let Some(transfer) = usb.transfer else { return Ok(None) };
            let buffer = match transfer {
                Transfer { syncs: true, .. } => return Ok(None),
                Transfer { setup: false, is_out: Some(is_out), .. } => {
                    match usb.buffers.host_next(is_out, &controller.dpsram)? {
                        None => return Ok(None),
                        buffer => buffer,
                    }
                }
                _ => None,
            };
            // "For longer Isochronous packet the software is responsible for
            // preventing a collision".
            let is_long = buffer.is_some_and(|buffer| buffer.length() > 64);
            let start = now.max(transfer.after);
            let fits = start + speed.bits(transaction_bits(speed)) <= frame;
            let clashes = usb.starts_frames(speed) && !is_long && !fits;
            Ok((!clashes).then_some((start, buffer)))
        });
        match due {
            Err(fault) => cx.fault(fault),
            Ok(Some((start, buffer))) if start <= now => return buffer,
            Ok(Some((start, _))) => {
                let either: [Part; 2] = [Box::pin(written), Box::pin(Context::until(&cx, start))];
                first(either).await;
            }
            Ok(None) => written.await,
        }
        // What the host drives in answer to a write acts from here on.
        cx.clocks(1).await;
    }
}

/// Send a SETUP, or do the IN or OUT of `buffer`: the phases of sections
/// 4.1.2.9.1 to 4.1.2.9.3.
async fn transaction(
    cx: Cx<Controller>,
    bus: &mut Bus,
    buffer: Option<Buffer>,
) -> Result<(), PeripheralFault> {
    let (address, endpoint, is_out, setup) = cx.regs(|controller| {
        let usb = &mut controller.usb.block;
        let transfer = usb.transfer.as_mut().expect("the transfer is due");
        transfer.runs = true;
        let is_out = transfer.is_out == Some(true) || transfer.setup;
        let setup: [u8; 8] = controller.dpsram[..8].try_into().expect("eight bytes");
        (usb.address, usb.endpoint, is_out, setup)
    });
    let (pid, packet) = match buffer {
        None => (TokenPid::Setup, Some((DataPid::Data0, setup.to_vec()))),
        Some(buffer) if is_out => {
            let data = cx.regs(|controller| buffer.data(&controller.dpsram));
            (TokenPid::Out, Some((buffer.pid(), data)))
        }
        Some(_) => (TokenPid::In, None),
    };
    bus.send_next(&Packet::Token { pid, address, endpoint }).await;
    if let Some((pid, data)) = packet {
        bus.send_next(&Packet::Data { pid, data }).await;
        if buffer.is_some_and(|buffer| buffer.is_isochronous()) {
            ends(cx, buffer, End::Sent, 0);
            return Ok(());
        }
    }
    match bus.response_receive().await {
        Some(Ok(Packet::Handshake(HandshakePid::Ack))) if is_out => {
            ends(cx, buffer, End::Sent, ACK_REC);
        }
        Some(Ok(Packet::Data { pid, data })) if !is_out => {
            let Some(buffer) = buffer else { unreachable!("an IN has a buffer") };
            if data.len() > buffer.length() {
                let what = "an IN of the USB host with more data than its buffer's length";
                return Err(PeripheralFault::Undefined { what });
            }
            if !buffer.is_isochronous() {
                bus.send_next(&Packet::Handshake(HandshakePid::Ack)).await;
                // "Raise DATA SEQ ERROR if the data packet has wrong DATA PID."
                if pid != buffer.pid() {
                    again(cx, DATA_SEQ_ERROR, Time::ZERO);
                    return Ok(());
                }
            }
            ends(cx, Some(buffer), End::Received(&data), 0);
        }
        Some(Ok(Packet::Handshake(HandshakePid::Nak))) => {
            let delay = cx.regs(|controller| controller.usb.block.nak_delay());
            again(cx, NAK_REC, Context::now(&cx) + delay);
        }
        Some(Ok(Packet::Handshake(HandshakePid::Stall))) => {
            ends(cx, buffer, End::Stalled, STALL_REC);
        }
        None => fails(cx, buffer, RX_TIMEOUT),
        Some(Err(error)) => {
            failed(cx, error);
            fails(cx, buffer, 0);
        }
        Some(Ok(_)) => {
            let what = "an answer to the USB host that the transaction does not allow";
            return Err(PeripheralFault::Undefined { what });
        }
    }
    Ok(())
}

/// The transaction has ended, with `status` for SIE_STATUS.
fn ends(cx: Cx<Controller>, buffer: Option<Buffer>, end: End, status: u32) {
    change(cx, |controller| {
        let usb = &mut controller.usb.block;
        usb.status_set(status);
        // STOP_TRANS or a write of the registers may have ended it.
        let Some(transfer) = usb.transfer.as_mut() else { return };
        transfer.runs = false;
        let is_last = match buffer {
            Some(buffer) => usb.buffers.host_complete(buffer, end, &mut controller.dpsram),
            // "A setup packet is sent when no data in or data out transaction
            // follows" (table 425).
            None => {
                transfer.setup = false;
                transfer.is_out.is_none() || end == End::Stalled
            }
        };
        if is_last && end != End::Stalled {
            usb.status_set(TRANS_COMPLETE);
        }
        if is_last || usb.transfer.is_some_and(|transfer| transfer.stops) {
            usb.transfer = None;
        }
    });
}

/// The transaction has failed, which ends the transfer.
fn fails(cx: Cx<Controller>, buffer: Option<Buffer>, status: u32) {
    change(cx, |controller| {
        let usb = &mut controller.usb.block;
        usb.status_set(status);
        if let Some(buffer) = buffer.filter(Buffer::completes_on_failure) {
            usb.buffers.host_complete(buffer, End::Failed, &mut controller.dpsram);
        }
        usb.transfer = None;
    });
}

/// The transaction goes on the bus again, from `after` on.
fn again(cx: Cx<Controller>, status: u32, after: Time) {
    act(cx, |usb| {
        usb.status_set(status);
        usb.transfer = usb.transfer.filter(|transfer| !transfer.stops);
        if let Some(transfer) = &mut usb.transfer {
            (transfer.runs, transfer.after) = (false, after);
        }
    });
}

/// Start a frame, if firmware has enabled that for the bus's speed: "In Full
/// Speed mode this is done by sending a SOF (start of frame) packet. In Low
/// Speed mode, an EOP (end of packet) is sent".
async fn frame_start(cx: Cx<Controller>, bus: &mut Bus, wires: Wires, speed: Speed) {
    let (starts, suspended) = cx.regs(|controller| {
        let usb = &controller.usb.block;
        (usb.starts_frames(speed), usb.suspended)
    });
    if !starts {
        return;
    }
    if suspended {
        // A transceiver takes a bus for suspended until it hears it resume.
        *bus = Transceiver::connect(cx, wires.connection.with_speed(speed), Role::Host);
        act(cx, |usb| usb.suspended = false);
    }
    match speed {
        Speed::Full => {
            let frame = cx.regs(|controller| controller.usb.block.frame_next);
            bus.send_next(&Packet::Sof { frame }).await;
            act(cx, |usb| usb.frame_sent(frame));
        }
        Speed::Low => bus.keep_alive_send().await,
    }
    // "The SOF Sync bit is used to delay the transaction until after the next
    // SOF."
    act(cx, |usb| {
        if let Some(transfer) = &mut usb.transfer {
            transfer.syncs = false;
        }
    });
}
