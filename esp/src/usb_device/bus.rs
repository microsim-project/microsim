//! The device's side of the bus: USB 2.0 chapter 8.

use std::pin::Pin;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, task};
use microsim_core::sim::first;
use microsim_core::sim::net::Level;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, PacketError, TokenPid};
use microsim_proto::usb::{Event, Role, Transceiver};

use super::{
    Answer, CRC5_ERR, CRC16_ERR, IN, IN_TOKEN_REC_IN_EP1, OUT, PID_ERR, SOF, STUFF_ERR, UsbDevice,
    Wires,
};
use crate::block::{Block, Refused};

type Cx = task::Cx<Block<UsbDevice>>;
type Bus = Transceiver<Cx>;
type Part<'a> = Pin<Box<dyn Future<Output = ()> + Send + 'a>>;

/// Take part in what happens on the bus, as long as there is one.
pub(crate) async fn run(cx: Cx) {
    if !cx.regs(|block| block.model.is_started) {
        cx.running().await;
        cx.access(|block, bus| {
            block.model.is_started = true;
            block.model.pull_ups_drive(bus);
        });
    }
    let wires = cx.regs(|block| block.model.wires);
    loop {
        connected(cx, wires, true).await;
        let either: [Part; 2] =
            [Box::pin(connected(cx, wires, false)), Box::pin(listen(cx, wires))];
        first(either).await;
        wires.connection.release(&cx);
    }
}

/// Wait for the device to have the pins and for there to be a bus at them, or
/// not. Without one D- floats, as on a board that has its supply from
/// elsewhere, and the device hears nothing.
async fn connected(cx: Cx, wires: Wires, wanted: bool) {
    let nets = [wires.pins.dp, wires.pins.dm];
    loop {
        let waits = [cx.written(), cx.changed(nets[0]), cx.changed(nets[1])];
        let has_bus = nets.iter().all(|&net| cx.level(net) != Level::Floating);
        if (has_bus && cx.regs(|block| block.model.has_pads())) == wanted {
            return;
        }
        first(waits).await;
    }
}

async fn listen(cx: Cx, wires: Wires) {
    let mut bus = Transceiver::connect(cx, wires.connection, Role::Device);
    loop {
        match bus.next_event().await {
            Event::Reset => cx.regs(|block| block.model.bus_reset()),
            Event::Packet(Ok(Packet::Sof { frame })) => cx.regs(|block| {
                block.model.frame = frame;
                block.model.int_raw |= SOF;
            }),
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => {
                let is_own = cx.regs(|block| block.model.address == Some(address));
                if is_own && act(cx, |_, bus| UsbDevice::clocks_check(bus)).is_some() {
                    transact(cx, &mut bus, pid, endpoint.into()).await;
                }
            }
            // The packets that come here are tokens, but for data to another
            // device.
            Event::Packet(Err(error)) => error_note(cx, error, CRC5_ERR),
            // A packet of a transaction with another device.
            Event::Packet(Ok(_)) | Event::Suspend | Event::Resume => {}
        }
    }
}

/// Have the model do `what`, and stop the run with a fault if it refuses.
fn act<T>(
    cx: Cx,
    what: impl FnOnce(&mut UsbDevice, &mut BusCx) -> Result<T, Refused>,
) -> Option<T> {
    match cx.access(|block, bus| what(&mut block.model, bus)) {
        Ok(result) => return Some(result),
        Err(Refused::Unmodelled(what)) => cx.fault(PeripheralFault::Unmodelled { what }),
        Err(Refused::Undefined(what)) => cx.fault(PeripheralFault::Undefined { what }),
        Err(Refused::NoModel) => unreachable!("only an access to a register has no model"),
    }
    None
}

/// Set the interrupt of an error, if it has one. That of a CRC is `crc`.
fn error_note(cx: Cx, error: PacketError, crc: u32) {
    let interrupt = match error {
        PacketError::Pid => PID_ERR,
        PacketError::Crc => crc,
        PacketError::BitStuff => STUFF_ERR,
        _ => 0,
    };
    cx.regs(|block| block.model.int_raw |= interrupt);
}

/// Take part in the transaction that a token to endpoint `number` starts.
async fn transact(cx: Cx, bus: &mut Bus, pid: TokenPid, number: usize) {
    match pid {
        TokenPid::Setup if number == 0 => setup(cx, bus).await,
        // Full speed has no PING.
        TokenPid::Setup | TokenPid::Ping => {}
        TokenPid::Out => out(cx, bus, number).await,
        TokenPid::In => r#in(cx, bus, number).await,
    }
}

/// Take the request of a SETUP, which a device always does (USB 2.0 section
/// 8.4.6.4).
async fn setup(cx: Cx, bus: &mut Bus) {
    let Some((DataPid::Data0, data)) = data(cx, bus).await else { return };
    let Ok(request) = <[u8; 8]>::try_from(data) else {
        let what = "a SETUP to the USB Serial/JTAG whose data is not eight bytes";
        return cx.fault(PeripheralFault::Undefined { what });
    };
    handshake(bus, HandshakePid::Ack).await;
    act(cx, |device, _| device.setup(request));
}

/// Answer an OUT.
async fn out(cx: Cx, bus: &mut Bus, number: usize) {
    let Some((pid, data)) = data(cx, bus).await else { return };
    // A packet with the other PID is one that the device has already, whose
    // ACK the host missed (USB 2.0 section 8.6.3).
    if cx.regs(|block| block.model.has_taken(number, pid)) {
        return handshake(bus, HandshakePid::Ack).await;
    }
    let Answer::Data(..) = answer(cx, bus, OUT, number).await else { return };
    handshake(bus, HandshakePid::Ack).await;
    act(cx, |device, _| device.received(number, data));
}

/// Answer an IN.
async fn r#in(cx: Cx, bus: &mut Bus, number: usize) {
    if number == 1 {
        cx.regs(|block| block.model.int_raw |= IN_TOKEN_REC_IN_EP1);
    }
    let Answer::Data(pid, data) = answer(cx, bus, IN, number).await else { return };
    bus.send_next(&Packet::Data { pid, data }).await;
    // Without an ACK the data goes again with the next IN.
    match bus.response_receive().await {
        Some(Ok(Packet::Handshake(HandshakePid::Ack))) => {
            act(cx, |device, bus| device.sent(number, bus));
        }
        Some(Err(error)) => error_note(cx, error, 0),
        _ => {}
    }
}

/// How the device answers, after sending the answer if it is NAK or STALL.
async fn answer(cx: Cx, bus: &mut Bus, direction: usize, number: usize) -> Answer {
    let answer = cx.regs(|block| block.model.answer(direction, number));
    match answer {
        Answer::Nak => handshake(bus, HandshakePid::Nak).await,
        Answer::Stall => handshake(bus, HandshakePid::Stall).await,
        Answer::Nothing | Answer::Data(..) => {}
    }
    answer
}

/// Wait for the data packet of a SETUP or an OUT. One with an error gets no
/// answer (USB 2.0 section 8.4.6.3).
async fn data(cx: Cx, bus: &mut Bus) -> Option<(DataPid, Vec<u8>)> {
    match bus.response_receive().await? {
        Ok(Packet::Data { pid, data }) => Some((pid, data)),
        Ok(_) => None,
        Err(error) => {
            error_note(cx, error, CRC16_ERR);
            None
        }
    }
}

async fn handshake(bus: &mut Bus, pid: HandshakePid) {
    bus.send_next(&Packet::Handshake(pid)).await;
}
