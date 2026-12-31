//! The device's side of the bus: USB 2.0 chapter 8.

use std::pin::Pin;

use microsim_core::PeripheralFault;
use microsim_core::sim::net::Drive;
use microsim_core::sim::{Time, first};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use microsim_proto::usb::{Event, LineState, Role, Transceiver};

use super::{
    Address, Answer, Cx, DRIVE_K, ENDPOINTS, IDLE_BEFORE_WAKE, ISO, RESUME, SUSPEND, USBRESET,
    Wake, Wires, act,
};
use crate::Shared;

type Bus = Transceiver<Cx>;
type Part<'a> = Pin<Box<dyn Future<Output = ()> + Send + 'a>>;

/// How long the bus is idle before the transceiver says that it is suspended
/// (USB 2.0 section 7.1.7.6).
const SUSPENDED_AFTER: Time = Time::from_ms(3);

/// Take part in what happens on the bus, for as long as the device is attached
/// to it.
pub(super) async fn run(cx: Cx) {
    let wires = cx.regs(|block| block.model.wires);
    loop {
        attached(cx, true).await;
        cx.drive(wires.pull_up, Drive::PullUp);
        let either: [Part; 2] = [Box::pin(attached(cx, false)), Box::pin(listen(cx, wires))];
        first(either).await;
        cx.drive(wires.pull_up, Drive::HighZ);
        wires.connection.release(&cx);
        act(cx, |usbd, _| {
            usbd.detach();
            Ok(())
        });
    }
}

/// Wait for the device to be attached, or not.
async fn attached(cx: Cx, wanted: bool) {
    loop {
        let written = cx.written();
        if cx.access(|block, bus| block.model.is_attached(bus)) == wanted {
            return;
        }
        written.await;
    }
}

async fn listen(cx: Cx, wires: Wires) {
    // The pull-up acts from here on.
    cx.clocks(1).await;
    let mut bus = Transceiver::connect(cx, wires.connection, Role::Device);
    loop {
        let Some(event) = next_event(cx, &mut bus).await else {
            wake(cx, &mut bus).await;
            continue;
        };
        // Whatever it is, it ends a suspend, and a wake-up that has not begun.
        cx.regs(|block| (block.model.suspended, block.model.wake) = (None, None));
        match event {
            Event::Reset => {
                act(cx, |usbd, io| {
                    usbd.is_reset = true;
                    usbd.bus_reset();
                    io.event(USBRESET);
                    Ok(())
                });
                while bus.line_state() == LineState::Se0 {
                    first([cx.changed(wires.pins.dp), cx.changed(wires.pins.dm)]).await;
                }
            }
            Event::Suspend => act(cx, |usbd, io| {
                // The bus has been idle for tUSB,SUSPEND, 3 ms.
                usbd.suspended = Some(io.bus.time() + (IDLE_BEFORE_WAKE - SUSPENDED_AFTER));
                usbd.event(SUSPEND, io);
                Ok(())
            }),
            // The transceiver also says so of signalling that it has reported
            // as neither resume nor reset.
            Event::Resume if bus.line_state() == LineState::K => act(cx, |usbd, io| {
                usbd.event(RESUME, io);
                Ok(())
            }),
            Event::Packet(Ok(Packet::Sof { .. })) => act(cx, |usbd, io| {
                usbd.frame_start(io);
                Ok(())
            }),
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => {
                // "the device shall not respond to any traffic from the time
                // the pull-up is enabled until it has seen a USB reset
                // condition" (section 6.35.6).
                let is_own =
                    cx.regs(|block| block.model.is_reset && block.model.address == address);
                if is_own && has_clock(cx) {
                    transact(cx, &mut bus, pid, endpoint).await;
                }
            }
            // A packet with an error gets no answer, and the others belong to a
            // transaction with another device.
            Event::Resume | Event::Packet(_) => {}
        }
    }
}

/// Wait for the next event on the bus, or, with `None`, for the time to wake
/// the host.
async fn next_event(cx: Cx, bus: &mut Bus) -> Option<Event> {
    let mut event = None;
    {
        let hears = async { event = Some(bus.next_event().await) };
        let either: [Part; 2] = [Box::pin(hears), Box::pin(wake_due(cx))];
        first(either).await;
    }
    event
}

/// Wait for firmware to wake the host, and with Resume for the bus to have been
/// idle for long enough.
async fn wake_due(cx: Cx) {
    loop {
        let written = cx.written();
        let (wake, suspended) = cx.regs(|block| (block.model.wake, block.model.suspended));
        match (wake, suspended) {
            (Some(Wake::Resume), Some(from)) if Context::now(&cx) < from => {
                let either: [Part; 2] =
                    [Box::pin(written), Box::pin(cx.delay(from - Context::now(&cx)))];
                first(either).await;
            }
            (Some(_), _) => return,
            _ => written.await,
        }
    }
}

/// Drive K to wake the host.
async fn wake(cx: Cx, bus: &mut Bus) {
    let is_timed = cx.regs(|block| block.model.wake) == Some(Wake::Resume);
    let stopped = async {
        loop {
            let written = cx.written();
            if cx.regs(|block| block.model.wake.is_none()) {
                return;
            }
            written.await;
        }
    };
    let mut ends: Vec<Part> = vec![Box::pin(stopped)];
    if is_timed {
        ends.push(Box::pin(cx.delay(DRIVE_K)));
    }
    bus.resume_send_until(async {
        first(ends).await;
    })
    .await;
    cx.regs(|block| (block.model.suspended, block.model.wake) = (None, None));
}

/// Whether the HFXO runs, which the USBD needs to answer.
fn has_clock(cx: Cx) -> bool {
    let has_clock = cx.access(|_, bus| bus.shared::<Shared>().hfxo);
    if !has_clock {
        let what = "a transaction with the USBD while the HFXO does not run";
        cx.fault(PeripheralFault::Undefined { what });
    }
    has_clock
}

/// Take part in the transaction that a token to `endpoint` starts.
async fn transact(cx: Cx, bus: &mut Bus, pid: TokenPid, endpoint: u8) {
    let number = usize::from(endpoint);
    match pid {
        TokenPid::Setup if number == 0 => setup(cx, bus).await,
        TokenPid::Out if number == ISO => iso_out(cx, bus).await,
        TokenPid::In if number == ISO => iso_in(cx, bus).await,
        TokenPid::Out if number < ENDPOINTS => out(cx, bus, number).await,
        TokenPid::In if number < ENDPOINTS => r#in(cx, bus, number).await,
        // The device does not have the endpoint, or not for a SETUP.
        _ => {}
    }
}

/// Take the request of a SETUP, which a device always does (USB 2.0 section
/// 8.4.6.4).
async fn setup(cx: Cx, bus: &mut Bus) {
    let Some((DataPid::Data0, data)) = data(bus).await else { return };
    let Ok(request) = <[u8; 8]>::try_from(data) else {
        let what = "a SETUP to the USBD whose data is not eight bytes";
        return cx.fault(PeripheralFault::Undefined { what });
    };
    handshake(bus, HandshakePid::Ack).await;
    act(cx, |usbd, io| {
        usbd.setup(request, io);
        Ok(())
    });
}

/// Answer an OUT.
async fn out(cx: Cx, bus: &mut Bus, number: usize) {
    let Some((pid, data)) = data(bus).await else { return };
    let address = Address { number, is_in: false };
    let Answer::Data(expected, _) = answer(cx, bus, address).await else { return };
    handshake(bus, HandshakePid::Ack).await;
    // A packet with the other PID is one that the device has already, whose
    // ACK the host missed (USB 2.0 section 8.6.3).
    if pid == expected {
        act(cx, |usbd, io| usbd.received(number, data, io));
    }
}

/// Answer an IN.
async fn r#in(cx: Cx, bus: &mut Bus, number: usize) {
    let address = Address { number, is_in: true };
    let Answer::Data(pid, data) = answer(cx, bus, address).await else { return };
    bus.send_next(&Packet::Data { pid, data }).await;
    // Without an ACK the data goes again with the next IN.
    if let Some(Ok(Packet::Handshake(HandshakePid::Ack))) = bus.response_receive().await {
        act(cx, |usbd, io| {
            usbd.sent(number, io);
            Ok(())
        });
    }
}

/// Take the data of an isochronous OUT, which has no handshake (USB 2.0 section
/// 8.5.5).
async fn iso_out(cx: Cx, bus: &mut Bus) {
    if !cx.regs(|block| block.model.out[ISO].is_enabled) {
        return;
    }
    match bus.response_receive().await {
        Some(Ok(Packet::Data { data, .. })) => act(cx, |usbd, _| usbd.iso_received(data)),
        Some(Err(_)) => {
            let what = "an isochronous packet with an error to the USBD";
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        _ => {}
    }
}

/// Answer an isochronous IN, whose data goes once.
async fn iso_in(cx: Cx, bus: &mut Bus) {
    let address = Address { number: ISO, is_in: true };
    let answer = cx.regs(|block| block.model.answer(address));
    let Answer::Data(_, data) = answer else { return };
    cx.regs(|block| block.model.r#in[ISO].data = None);
    bus.send_next(&Packet::Data { pid: DataPid::Data0, data }).await;
}

/// How the device answers, after sending the answer if it is NAK or STALL.
async fn answer(cx: Cx, bus: &mut Bus, address: Address) -> Answer {
    let answer = cx.regs(|block| block.model.answer(address));
    match answer {
        Answer::Nak => handshake(bus, HandshakePid::Nak).await,
        Answer::Stall => handshake(bus, HandshakePid::Stall).await,
        // "A disabled data endpoint will not respond to any traffic from the
        // host" (section 6.35.10).
        Answer::Nothing | Answer::Data(..) => {}
    }
    answer
}

/// Wait for the data packet of a SETUP or an OUT. One with an error gets no
/// answer (USB 2.0 section 8.4.6.3).
async fn data(bus: &mut Bus) -> Option<(DataPid, Vec<u8>)> {
    match bus.response_receive().await? {
        Ok(Packet::Data { pid, data }) => Some((pid, data)),
        _ => None,
    }
}

async fn handshake(bus: &mut Bus, pid: HandshakePid) {
    bus.send_next(&Packet::Handshake(pid)).await;
}
