//! What the RADIO does from a START in the TXIDLE state to the END.

use microsim_core::sim::Time;
use microsim_core::sim::air::AirChange;

use super::packet::Coder;
use super::{Operation, PAYLOAD, RadioCx, act, byte_read};
use crate::interface::Refused;

/// Puts bits on the air.
struct Sender<'a> {
    cx: &'a RadioCx,
    /// The cycles of a bit.
    bit: u64,
    /// When the last of the bits so far has been sent.
    cycle: u64,
    time: Time,
}

impl Sender<'_> {
    /// Send the lowest `count` of `bits`.
    async fn send(&mut self, bits: u8, count: u32) {
        if count == 0 {
            return;
        }
        self.cycle += u64::from(count) * self.bit;
        self.cx.until(self.cycle).await;
        let from = self.time;
        self.time = self.cx.access(|_, bus| {
            bus.air_change(AirChange::Bits { bits, count, from });
            bus.time()
        });
    }

    /// Send the bytes of `bits`, of which there are `count`.
    async fn bytes_send(&mut self, bits: u64, count: u32) {
        for byte in 0..count / 8 {
            self.send((bits >> (8 * byte)) as u8, 8).await;
        }
    }
}

/// Send the packet of `operation`. EasyDMA reads each of its bytes as its first
/// bit goes out.
pub(super) async fn transmit(cx: &RadioCx, operation: Operation) {
    let Operation { format, start, time, .. } = operation;
    let mut sender = Sender { cx, bit: format.mode.bit(), cycle: start, time };
    let address = format.address(format.sent_to());
    sender.bytes_send(format.preamble_bits(address), format.preamble).await;
    // The last byte of the address, whose event comes a bit before its end.
    let first = address.count - 8;
    sender.bytes_send(address.bits, first).await;
    cx.until(sender.cycle + 7 * sender.bit).await;
    act(cx, |radio, io| {
        radio.address_pass(io);
        Ok(())
    });
    sender.send((address.bits >> first) as u8, 8).await;

    let mut coder = format.coder(address);
    let mut place = format.pointer();
    let mut length = 0;
    if format.s0 > 0 {
        let s0 = byte_read(cx, &mut place).await;
        sender.send(coder.encode(format.ordered(s0, 8), 8, true), 8).await;
    }
    if format.length > 0 {
        // "If any of these fields are configured to be less than 8 bits long,
        // the least significant bits of the fields are used."
        let bits = format.ordered(byte_read(cx, &mut place).await, format.length);
        length = format.ordered(bits, format.length);
        sender.send(coder.encode(bits, format.length, true), format.length).await;
    }
    if format.has_s1 {
        let s1 = byte_read(cx, &mut place).await;
        let bits = coder.encode(format.ordered(s1, format.s1), format.s1, true);
        sender.send(bits, format.s1).await;
    }
    if format.is_too_short(length) {
        act(cx, |_, _| Err(Refused::Undefined("a LENGTH that is less than that of the CRC in it")));
    }
    let (count, is_truncated) = format.payload(length);
    for _ in 0..count {
        let byte = byte_read(cx, &mut place).await;
        sender.send(coder.encode(format.ordered(byte, 8), 8, true), 8).await;
    }
    act(cx, |radio, io| {
        radio.is_truncated = is_truncated;
        io.event(PAYLOAD);
        Ok(())
    });

    crc_send(&mut sender, &mut coder, format.crc_bytes()).await;
    act(cx, |radio, io| radio.end(io, None));
}

/// Send the CRC of `count` bytes, the most significant bit first.
async fn crc_send(sender: &mut Sender<'_>, coder: &mut Coder, count: u32) {
    let crc = coder.crc.value;
    for byte in (0..count).rev() {
        let bits = ((crc >> (8 * byte)) as u8).reverse_bits();
        sender.send(coder.encode(bits, 8, false), 8).await;
    }
}
