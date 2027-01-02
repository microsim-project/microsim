//! The device's side of the bus: USB 2.0 chapter 8, and the endpoint list,
//! UM11126 rev 2.8 sections 40.8 and 43.7.

use std::pin::Pin;

use microsim_core::peripheral::{Rights, Size, task};
use microsim_core::sim::net::Drive;
use microsim_core::sim::{first, join};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::Context;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, PacketError, TokenPid};
use microsim_proto::usb::{Event, Role, Transceiver};

use super::{DEV_ADDR, DRIVES_K, DSUS, DSUS_C, Error, Kind, SETUP, State, Usb, Wires, clock_watch};
use crate::bus::Bus;
use crate::clocks::Function;
use crate::security::{self, Denied, Master};

type Cx = task::Cx<Bus<Usb>>;
type Line = Transceiver<Cx>;
type Part<'a> = Pin<Box<dyn Future<Output = ()> + Send + 'a>>;

/// A word of the endpoint list (figures 148 and 157, tables 763 and 830).
/// NBytes and the offset are where [`Kind`] says.
const ACTIVE: u32 = 1 << 31;
const DISABLED: u32 = 1 << 30;
const STALL: u32 = 1 << 29;
const TOGGLE_RESET: u32 = 1 << 28;
/// RF and TV: the rate feedback mode, or the value for the toggle.
const TOGGLE_VALUE: u32 = 1 << 27;
/// T: isochronous, or a periodic endpoint of USB1.
const PERIODIC: u32 = 1 << 26;
/// The offset counts in these.
const BLOCK: u32 = 64;
/// Where the list has the offset of the buffer for a SETUP.
const SETUP_BUFFER: u32 = 0x4;

/// What the controller of the erratum USB.5 stores at once, in bytes.
const STORED: usize = 8;

/// The most bytes of a packet, and of an isochronous one, at full speed (USB
/// 2.0 sections 5.6.3, 5.7.3 and 5.8.3, and table 748).
const MAX_PACKET: u32 = 64;
const MAX_ISOCHRONOUS: u32 = 1023;

/// Take part in what happens on the bus, for as long as the device is attached
/// to it.
pub(crate) async fn run(cx: Cx) {
    let Some(wires) = cx.regs(|bus| bus.block.wires) else { return };
    join(attach(cx, wires), clock_watch(cx)).await;
}

fn kind(cx: Cx) -> &'static Kind {
    state(cx, |state| state.kind)
}

/// Look at the state, and change it.
fn state<T>(cx: Cx, act: impl FnOnce(&mut State) -> T) -> T {
    cx.regs(|bus| act(&mut bus.block.state))
}

async fn attach(cx: Cx, wires: Wires) {
    loop {
        let either: [Part; 2] = [Box::pin(attached(cx, true)), Box::pin(skip(cx))];
        first(either).await;
        if let Err(what) = cx.access(|bus, cx| bus.block.attached_check(cx)) {
            return cx.fault(PeripheralFault::Unmodelled { what });
        }
        cx.drive(wires.pull_up, Drive::PullUp);
        let either: [Part; 2] = [Box::pin(attached(cx, false)), Box::pin(listen(cx, wires))];
        first(either).await;
        cx.drive(wires.pull_up, Drive::HighZ);
        wires.connection.release(&cx);
        state(cx, |state| {
            state.suspend_end();
            state.has_frame = false;
        });
    }
}

/// Wait for the device to be attached, or not.
async fn attached(cx: Cx, wanted: bool) {
    let vbus = cx.regs(|bus| bus.block.vbus);
    loop {
        let (written, changed) = (cx.written(), cx.changed(vbus));
        let (is_attached, drops_at) = cx.access(|bus, cx| {
            let drops_at = bus.block.vbus_follow(cx);
            (bus.block.state.is_attached(), drops_at)
        });
        if is_attached == wanted {
            return;
        }
        let mut waits: Vec<Part> = vec![Box::pin(written), Box::pin(changed)];
        if let Some(time) = drops_at {
            waits.push(Box::pin(Context::until(&cx, time)));
        }
        first(waits).await;
    }
}

async fn listen(cx: Cx, wires: Wires) {
    // The pull-up acts from here on.
    cx.clocks(1).await;
    let mut line = Transceiver::connect(cx, wires.connection, Role::Device);
    loop {
        let Some(event) = next_event(cx, &mut line).await else {
            line.resume_send(DRIVES_K).await;
            continue;
        };
        if matches!(event, Event::Suspend) {
            state(cx, |state| {
                state.devcmdstat |= DSUS;
                state.has_frame = false;
                state.change(DSUS_C);
            });
            continue;
        }
        // "It is reset to 0 on any activity."
        state(cx, State::suspend_end);
        match event {
            Event::Reset => state(cx, State::bus_reset),
            Event::Packet(Ok(Packet::Sof { frame })) => {
                cx.access(|bus, cx| bus.block.frame_start(frame, cx));
            }
            Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => {
                if state(cx, |state| state.has_address(address))
                    && let Err(what) = transact(cx, &mut line, pid, endpoint.into()).await
                {
                    cx.fault(PeripheralFault::Unmodelled { what });
                }
            }
            Event::Packet(Err(error)) => error_note(cx, error, Error::TokenCrc),
            // The others belong to a transaction with another device.
            _ => {}
        }
    }
}

/// Keep the ERR_CODE of `error`, in a packet whose CRC is `crc`'s.
fn error_note(cx: Cx, error: PacketError, crc: Error) {
    let code = match error {
        PacketError::Sync => Error::Sync,
        PacketError::BitStuff => Error::BitStuff,
        PacketError::Pid => Error::PidEncoding,
        // What is too short does not have the CRC at its end.
        PacketError::Crc | PacketError::Length => crc,
        PacketError::Eop | PacketError::Bytes => Error::TruncatedEop,
        _ => return,
    };
    state(cx, |state| state.error = code);
}

/// Wait for the next event on the bus, or, with `None`, for the program to wake
/// the host. What EPSKIP asks for is done meanwhile, and so between packets.
async fn next_event(cx: Cx, line: &mut Line) -> Option<Event> {
    let mut event = None;
    {
        let hears = async { event = Some(line.next_event().await) };
        let wakes = async {
            loop {
                let written = cx.written();
                if state(cx, |state| std::mem::take(&mut state.wakes)) {
                    return;
                }
                written.await;
            }
        };
        let either: [Part; 3] = [Box::pin(hears), Box::pin(wakes), Box::pin(skip(cx))];
        first(either).await;
    }
    event
}

/// "Writing 1 to one of these bits will indicate to hardware that it must
/// deactivate the buffer assigned to this endpoint and return control back to
/// the software. When hardware has deactivated the endpoint, it will clear this
/// bit, but it will not modify the EPINUSE bit" (table 756).
async fn skip(cx: Cx) {
    loop {
        let written = cx.written();
        let skip = state(cx, |state| state.skip);
        if skip == 0 {
            written.await;
            continue;
        }
        let number = skip.trailing_zeros() as usize;
        let is_there = number < 2 * kind(cx).endpoints;
        let done = if is_there { deactivate(cx, number).await } else { Ok(()) };
        if let Err(what) = done {
            return cx.fault(PeripheralFault::Unmodelled { what });
        }
        state(cx, |state| state.skip &= !(1 << number));
    }
}

async fn deactivate(cx: Cx, number: usize) -> Result<(), &'static str> {
    let entry = Entry::read(cx, number).await?;
    if entry.is_active() {
        store(cx, entry.address, entry.word & !ACTIVE).await?;
        state(cx, |state| state.interrupts |= 1 << number);
    }
    Ok(())
}

/// The word of the buffer that an endpoint uses.
#[derive(Clone, Copy)]
struct Entry {
    kind: &'static Kind,
    /// The endpoint's bit in the registers.
    number: usize,
    address: u32,
    word: u32,
}

impl Entry {
    /// That of the endpoint `number`, with Active clear if endpoint 0 has left
    /// the word as it is after a transfer.
    async fn read(cx: Cx, number: usize) -> Result<Entry, &'static str> {
        let address = state(cx, |state| {
            let buffer = state.in_use >> number & 1;
            state.list() + 8 * number as u32 + 4 * buffer
        });
        let mut word = load(cx, address).await?;
        if let Some(done) = state(cx, |state| state.done.get(number).copied().flatten()) {
            if done == word {
                word &= !ACTIVE;
            } else {
                state(cx, |state| state.done[number] = None);
            }
        }
        Ok(Entry { kind: kind(cx), number, address, word })
    }

    /// Endpoint 0 does not have the bit.
    fn is_disabled(self) -> bool {
        self.number >= 2 && self.word & DISABLED != 0
    }

    fn is_active(self) -> bool {
        self.word & ACTIVE != 0
    }

    /// It takes one packet for each buffer.
    fn is_periodic(self) -> bool {
        self.number >= 2 && self.word & PERIODIC != 0
    }

    fn is_isochronous(self) -> bool {
        self.is_periodic() && !self.is_interrupt()
    }

    /// It is an interrupt endpoint of USB1 whose toggle alternates.
    fn is_interrupt(self) -> bool {
        self.kind.is_high_speed && self.is_periodic() && self.word & TOGGLE_VALUE != 0
    }

    /// "The data toggle is fixed to 0 for all data packets."
    fn is_feedback(self) -> bool {
        self.number >= 2 && !self.is_periodic() && self.word & TOGGLE_VALUE != 0
    }

    /// NBytes.
    fn left(self) -> u32 {
        self.word >> self.kind.nbytes_at & self.kind.nbytes
    }

    fn buffer(self, cx: Cx) -> u32 {
        buffer(cx, self.word)
    }

    /// The PID of the next packet's data, after the toggle is reset if the word
    /// says so.
    fn pid(self, cx: Cx) -> Result<DataPid, &'static str> {
        let has = |bit| self.word & bit != 0;
        if self.is_isochronous() && has(TOGGLE_VALUE) {
            return Err("an isochronous USB endpoint with the RF bit set");
        }
        // "When the interrupt endpoint is in 'rate feedback mode', the TR bit
        // must always be set to 0."
        if self.is_feedback() && has(TOGGLE_RESET) {
            return Err("a USB endpoint with both TR and RF set");
        }
        if !self.toggles() {
            return Ok(DataPid::Data0);
        }
        // "For the other endpoints, the toggle can only be reset to 0."
        let value = self.number < 2 && has(TOGGLE_VALUE);
        Ok(state(cx, |state| {
            let bit = 1 << self.number;
            if has(TOGGLE_RESET) {
                state.toggles &= !bit;
                state.toggles |= if value { bit } else { 0 };
            }
            if state.toggles & bit == 0 { DataPid::Data0 } else { DataPid::Data1 }
        }))
    }

    /// Whether the PID alternates.
    fn toggles(self) -> bool {
        !self.is_isochronous() && !self.is_feedback()
    }

    /// Account for a packet of `length` bytes that went through, which is the
    /// last for the buffer if it is `short`.
    async fn advance(self, cx: Cx, length: u32, is_short: bool) -> Result<(), &'static str> {
        let Kind { is_high_speed, nbytes_at, nbytes, offset, .. } = *self.kind;
        let left = self.left() - length;
        // USB1 has "the rounded up integer value when the packet size is
        // divided by 64".
        let blocks = if is_high_speed { length.div_ceil(BLOCK) } else { length / BLOCK };
        let is_done = left == 0 || is_short;
        let mut word = self.word & !(TOGGLE_RESET | nbytes << nbytes_at | offset);
        word |= left << nbytes_at | (self.word + blocks) & offset;
        if is_done && self.number >= 2 {
            word &= !ACTIVE;
        }
        if load(cx, self.address).await? != self.word {
            let by = "a change of an active endpoint's word during a packet (UM11126 section \
                      40.8.3), which the USB device overwrites";
            cx.report(Finding::busy(Context::now(&cx), by));
        }
        store(cx, self.address, word).await?;
        state(cx, |state| {
            let bit = 1 << self.number;
            if self.toggles() {
                state.toggles ^= bit;
            }
            if !is_done {
                return;
            }
            state.interrupts |= bit;
            match state.done.get_mut(self.number) {
                Some(done) => *done = Some(word),
                None => state.in_use ^= bit & state.double,
            }
        });
        Ok(())
    }
}

/// The address of the buffer whose offset `word` has: "Bits 21 to 6 of the
/// buffer start address", and 16 to 6 for USB1.
fn buffer(cx: Cx, word: u32) -> u32 {
    state(cx, |state| state.buffers() | ((word & state.kind.offset) * BLOCK))
}

const NO_MEMORY: &str =
    "an endpoint list or a buffer of a USB device at an address that it cannot access";

/// The rights for an access to `address`. The secure AHB controller may refuse
/// USB0's, and does not have USB1 among the masters.
fn security_check(cx: Cx, address: u32, is_write: bool) -> Result<Rights, &'static str> {
    cx.access(|bus, cx| match bus.block.state.kind.function {
        Function::Usb0 => security::master_check(Master::Usb0, address, is_write, cx),
        _ => Ok(security::admitted(address, cx)),
    })
    .map_err(|denied| match denied {
        Denied::BusError => NO_MEMORY,
        Denied::Unmodelled(what) => what,
    })
}

async fn load(cx: Cx, address: u32) -> Result<u32, &'static str> {
    let rights = security_check(cx, address, false)?;
    cx.bus_read_as(rights, address, Size::Word).await.map_err(|_| NO_MEMORY)
}

async fn store(cx: Cx, address: u32, word: u32) -> Result<(), &'static str> {
    let rights = security_check(cx, address, true)?;
    cx.bus_write_as(rights, address, Size::Word, word).await.map_err(|_| NO_MEMORY)
}

/// Read `length` bytes from `address`, the start of a buffer.
async fn bytes_load(cx: Cx, address: u32, length: u32) -> Result<Vec<u8>, &'static str> {
    let mut bytes = Vec::new();
    for at in (address..address + length).step_by(4) {
        bytes.extend(load(cx, at).await?.to_le_bytes());
    }
    bytes.truncate(length as usize);
    Ok(bytes)
}

async fn bytes_store(cx: Cx, address: u32, bytes: &[u8]) -> Result<(), &'static str> {
    let (words, rest) = bytes.as_chunks();
    let mut address = address;
    for word in words {
        store(cx, address, u32::from_le_bytes(*word)).await?;
        address += 4;
    }
    for &byte in rest {
        let rights = security_check(cx, address, true)?;
        let written = cx.bus_write_as(rights, address, Size::Byte, byte.into()).await;
        written.map_err(|_| NO_MEMORY)?;
        address += 1;
    }
    Ok(())
}

/// Take part in the transaction that a token to `endpoint` starts.
async fn transact(
    cx: Cx,
    line: &mut Line,
    pid: TokenPid,
    endpoint: usize,
) -> Result<(), &'static str> {
    if endpoint >= kind(cx).endpoints {
        return Ok(());
    }
    cx.access(|bus, cx| bus.block.answer_check(cx))?;
    match pid {
        TokenPid::Setup if endpoint == 0 => setup(cx, line).await,
        // Full speed has no PING.
        TokenPid::Setup | TokenPid::Ping => Ok(()),
        TokenPid::Out => out(cx, line, 2 * endpoint).await,
        TokenPid::In => r#in(cx, line, 2 * endpoint + 1).await,
    }
}

/// Store the request of a SETUP, which a device always takes (USB 2.0 section
/// 8.4.6.4).
async fn setup(cx: Cx, line: &mut Line) -> Result<(), &'static str> {
    let Some((DataPid::Data0, data)) = data(cx, line).await else { return Ok(()) };
    // "In case the SETUP stage contains more than eight bytes, it will only
    // write the first eight bytes to memory."
    let Some(request) = data.first_chunk::<8>() else {
        return Err("a USB SETUP of less than eight bytes");
    };
    let word = load(cx, state(cx, |state| state.list() + SETUP_BUFFER)).await?;
    bytes_store(cx, buffer(cx, word), request).await?;
    handshake(line, HandshakePid::Ack).await;
    state(cx, |state| {
        state.devcmdstat |= SETUP;
        state.interrupts |= 1;
        // "The hardware resets the endpoint toggle to one for both directions
        // when a setup token is received."
        state.toggles |= 0b11;
        state.done = [None; 2];
    });
    Ok(())
}

/// The word of the endpoint `number`, if it takes part in the transaction. If
/// not, answer the host that.
async fn ready(cx: Cx, line: &mut Line, number: usize) -> Result<Option<Entry>, &'static str> {
    // "As long as this bit is set, all received IN and OUT tokens will be NAKed
    // by hardware."
    if number < 2 && state(cx, |state| state.devcmdstat & SETUP != 0) {
        nak(cx, line, number).await;
        return Ok(None);
    }
    let entry = Entry::read(cx, number).await?;
    if entry.is_disabled() {
        return Ok(None);
    }
    // "The active bit has always a higher priority than the stall bit."
    if entry.is_active() {
        return Ok(Some(entry));
    }
    if entry.is_isochronous() {
        if number % 2 == 1 {
            state(cx, |state| state.error = Error::Empty);
            line.send_next(&Packet::Data { pid: DataPid::Data0, data: Vec::new() }).await;
        }
    } else if entry.word & STALL != 0 {
        state(cx, |state| state.error = Error::Stall);
        handshake(line, HandshakePid::Stall).await;
    } else {
        nak(cx, line, number).await;
    }
    Ok(None)
}

const TOO_LONG: &str =
    "a USB packet that is longer than full speed has for the type of its endpoint";

/// Answer an OUT.
async fn out(cx: Cx, line: &mut Line, number: usize) -> Result<(), &'static str> {
    let Some((pid, mut data)) = data(cx, line).await else { return Ok(()) };
    let Some(entry) = ready(cx, line, number).await? else { return Ok(()) };
    let expected = entry.pid(cx)?;
    let is_isochronous = entry.is_isochronous();
    // A packet with the other PID is one that the device has already, whose
    // ACK the host missed (USB 2.0 section 8.6.3).
    if pid != expected && entry.toggles() {
        state(cx, |state| state.error = Error::WrongToggle);
        handshake(line, HandshakePid::Ack).await;
        return Ok(());
    }
    let length = data.len() as u32;
    if length > entry.left() {
        return Err("a USB packet that is longer than NBytes");
    }
    if length > MAX_PACKET && !is_isochronous {
        return Err(TOO_LONG);
    }
    if entry.kind.is_high_speed {
        data.resize(data.len().next_multiple_of(STORED), 0);
    }
    bytes_store(cx, entry.buffer(cx), &data).await?;
    if !is_isochronous {
        handshake(line, HandshakePid::Ack).await;
    }
    entry.advance(cx, length, entry.is_periodic() || length < MAX_PACKET).await
}

/// Answer an IN.
async fn r#in(cx: Cx, line: &mut Line, number: usize) -> Result<(), &'static str> {
    let Some(entry) = ready(cx, line, number).await? else { return Ok(()) };
    let pid = entry.pid(cx)?;
    let is_isochronous = entry.is_isochronous();
    let most = if is_isochronous { MAX_ISOCHRONOUS } else { MAX_PACKET };
    // By table 830 a periodic endpoint of USB1 has all of the buffer in a
    // packet.
    if entry.kind.is_high_speed && entry.is_periodic() && entry.left() > most {
        return Err(TOO_LONG);
    }
    let length = entry.left().min(most);
    let data = bytes_load(cx, entry.buffer(cx), length).await?;
    line.send_next(&Packet::Data { pid, data }).await;
    if length == 0 {
        state(cx, |state| state.error = Error::Empty);
    }
    if !is_isochronous {
        // Without an ACK the data goes again with the next IN.
        match line.response_receive().await {
            Some(Ok(Packet::Handshake(HandshakePid::Ack))) => {}
            other => {
                match other {
                    None => state(cx, |state| state.error = Error::TimeOut),
                    Some(Ok(_)) => state(cx, |state| state.error = Error::PacketUnexpected),
                    Some(Err(error)) => error_note(cx, error, Error::DataCrc),
                }
                return Ok(());
            }
        }
    }
    if number == 1 {
        state(cx, |state| state.address = (state.devcmdstat & DEV_ADDR) as u8);
    }
    entry.advance(cx, length, false).await
}

/// Wait for the data packet of a SETUP or an OUT. One with an error gets no
/// answer (USB 2.0 section 8.4.6.3).
async fn data(cx: Cx, line: &mut Line) -> Option<(DataPid, Vec<u8>)> {
    match line.response_receive().await {
        Some(Ok(Packet::Data { pid, data })) => return Some((pid, data)),
        Some(Ok(_)) => state(cx, |state| state.error = Error::PacketUnexpected),
        Some(Err(error)) => error_note(cx, error, Error::DataCrc),
        None => state(cx, |state| state.error = Error::TimeOut),
    }
    None
}

async fn nak(cx: Cx, line: &mut Line, number: usize) {
    handshake(line, HandshakePid::Nak).await;
    state(cx, |state| state.nak(number));
}

async fn handshake(line: &mut Line, pid: HandshakePid) {
    line.send_next(&Packet::Handshake(pid)).await;
}
