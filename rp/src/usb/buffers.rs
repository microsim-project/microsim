//! What the controller does with an endpoint's buffers: RP2040 datasheet
//! sections 4.1.2.7 and 4.1.2.8.
//!
//! The endpoint control and buffer control registers are in the DPSRAM, and so
//! are the buffers. A bit for each endpoint and direction, as in BUFF_STATUS,
//! has IN of endpoint n at 2n, and OUT at 2n + 1.

use std::ops::Range;

use microsim_core::PeripheralFault;
use microsim_core::sim::Time;
use microsim_proto::usb::packet::DataPid;

use super::{EP0_DOUBLE_BUF, EP0_INT_1BUF, EP0_INT_2BUF, EP0_INT_NAK, EP0_INT_STALL};

// The endpoint control register (table 416).
const ENABLE: u32 = 1 << 31;
const DOUBLE_BUFFERED: u32 = 1 << 30;
const INT_1BUF: u32 = 1 << 29;
const INT_2BUF: u32 = 1 << 28;
const TYPE: u32 = 3 << 26;
const ISOCHRONOUS: u32 = 1 << 26;
const INT_STALL: u32 = 1 << 17;
const INT_NAK: u32 = 1 << 16;
const BASE: u32 = 0xFFC0;

// The buffer control register (table 417). Buffer 1 has the same bits as buffer
// 0 in the upper half, but for RESET_SELECT and STALL.
const FULL: u16 = 1 << 15;
const LAST: u16 = 1 << 14;
const DATA1: u16 = 1 << 13;
const RESET_SELECT: u32 = 1 << 12;
const STALL: u32 = 1 << 11;
const AVAILABLE: u16 = 1 << 10;
const LENGTH: u16 = 0x3FF;
/// Where the "Double buffer offset for Isochronous mode (0 = 128, 1 = 256, 2 =
/// 512, 3 = 1024)" is.
const OFFSET_SHIFT: u32 = 27;

/// "Data Buffers are typically 64 bytes long", which is the most for all but
/// isochronous endpoints (section 4.1.2.7).
const SIZE: usize = 64;

/// The endpoint 0's buffer 0 (table 415).
const EP0_BUFFER: usize = 0x100;

/// Where the buffer control registers are in the DPSRAM (table 415).
pub(super) const BUFFER_CONTROLS: Range<usize> = 0x80..0x100;
const HALVES: usize = (BUFFER_CONTROLS.end - BUFFER_CONTROLS.start) / 2;

/// When firmware last changed the bits that count with AVAILABLE, for each half
/// of the buffer control registers.
#[derive(Clone)]
pub(super) struct Settling([Time; HALVES]);

impl Default for Settling {
    fn default() -> Settling {
        Settling([Time::ZERO; HALVES])
    }
}

impl Settling {
    /// Firmware has changed the buffer control register at `register` from
    /// `old` to `new`, at `now`. Returns whether that sets an AVAILABLE before
    /// the other bits of its half have been there for `period`.
    ///
    /// STALL does not count. The rest of the register means nothing with it,
    /// and TinyUSB clears the rest as it sets it.
    pub fn is_early(
        &mut self,
        register: usize,
        old: u32,
        new: u32,
        now: Time,
        period: Time,
    ) -> bool {
        let first = (register - BUFFER_CONTROLS.start) / 2;
        let mut early = false;
        for (select, settled) in self.0[first..first + 2].iter_mut().enumerate() {
            let changed = ((old ^ new) & !STALL) >> (16 * select);
            if changed as u16 & !AVAILABLE != 0 {
                *settled = now;
            }
            let set = changed & new >> (16 * select);
            early |= set as u16 & AVAILABLE != 0 && now - *settled < period;
        }
        early
    }
}

/// An endpoint in one direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Endpoint {
    pub number: u8,
    pub is_out: bool,
}

impl Endpoint {
    fn index(self) -> usize {
        2 * usize::from(self.number) + usize::from(self.is_out)
    }

    /// Its bit in the registers that have one for each.
    pub fn bit(self) -> u32 {
        1 << self.index()
    }

    /// Where its buffer control register is (table 415).
    fn buffer_control(self) -> usize {
        0x80 + 4 * self.index()
    }

    /// Its endpoint control register. Endpoint 0 has none, and "the interrupt
    /// enable controls for EP0 come from SIE_CTRL" (section 4.1.2.7.3).
    fn control(self, sie_ctrl: u32, dpsram: &[u8]) -> u32 {
        if self.number != 0 {
            return word(dpsram, 4 * self.index());
        }
        let bits = [
            (EP0_DOUBLE_BUF, DOUBLE_BUFFERED),
            (EP0_INT_1BUF, INT_1BUF),
            (EP0_INT_2BUF, INT_2BUF),
            (EP0_INT_STALL, INT_STALL),
            (EP0_INT_NAK, INT_NAK),
        ];
        bits.iter()
            .filter(|(from, _)| sie_ctrl & from != 0)
            .fold(ENABLE | EP0_BUFFER as u32, |control, (_, to)| control | to)
    }
}

pub(super) fn word(dpsram: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(dpsram[at..at + 4].try_into().expect("a word is four bytes"))
}

/// What the controller answers to a token.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Answer {
    /// Nothing, as the endpoint is not enabled, or is isochronous and has no
    /// buffer.
    Nothing,
    Nak,
    Stall,
    /// It sends or fills this buffer.
    Data(Buffer),
}

/// A buffer that the processor has made available, as its half of the buffer
/// control register had it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Buffer {
    endpoint: Endpoint,
    /// 1 for buffer 1 of a double buffered endpoint.
    select: usize,
    control: u32,
    half: u16,
    /// Where it is in the DPSRAM.
    at: usize,
}

impl Buffer {
    /// Whether it is of an isochronous endpoint, which has neither handshakes
    /// nor a check of the data PID (sections 4.1.2.8.2 and 4.1.2.8.3).
    pub fn is_isochronous(&self) -> bool {
        self.control & TYPE == ISOCHRONOUS
    }

    pub fn pid(&self) -> DataPid {
        if self.half & DATA1 != 0 { DataPid::Data1 } else { DataPid::Data0 }
    }

    pub fn length(&self) -> usize {
        (self.half & LENGTH).into()
    }

    /// What it holds for an IN.
    pub fn data(&self, dpsram: &[u8]) -> Vec<u8> {
        dpsram[self.at..self.at + self.length()].to_vec()
    }
}

/// The state of the buffers that is not in the DPSRAM.
#[derive(Clone, Default)]
pub(super) struct Buffers {
    /// The endpoints whose next buffer is buffer 1.
    select: u32,
    /// The buffers that were completed and are to be handled, in order.
    completed: Vec<(Endpoint, usize)>,
    /// EP_ABORT and EP_ABORT_DONE.
    pub abort: u32,
    pub abort_done: u32,
    /// The endpoint that a transaction is going on with.
    pub busy: Option<Endpoint>,
    /// EP_STALL_ARM and EP_STATUS_STALL_NAK.
    pub stall_arm: u32,
    pub stall_nak: u32,
}

impl Buffers {
    /// BUFF_STATUS.
    pub fn status(&self) -> u32 {
        self.completed.iter().fold(0, |status, (endpoint, _)| status | endpoint.bit())
    }

    /// BUFF_CPU_SHOULD_HANDLE: of the endpoints whose bit is set in
    /// BUFF_STATUS, those whose buffer 1 is the one to handle.
    pub fn should_handle(&self) -> u32 {
        // The first of each endpoint's counts.
        let firsts = self.completed.iter().rev();
        firsts.fold(0, |bits, (endpoint, select)| {
            bits & !endpoint.bit() | if *select == 1 { endpoint.bit() } else { 0 }
        })
    }

    /// The processor has cleared `bits` of BUFF_STATUS: "The cleared
    /// BUFF_STATUS bit will be set again" if the endpoint's other buffer is
    /// done too (section 4.1.2.8.2).
    pub fn handled(&mut self, mut bits: u32) {
        self.completed.retain(|(endpoint, _)| {
            let first = bits & endpoint.bit() != 0;
            bits &= !endpoint.bit();
            !first
        });
    }

    /// Write EP_ABORT. An endpoint that is idle is safe at once.
    pub fn abort_set(&mut self, abort: u32) {
        let busy = self.busy.map_or(0, Endpoint::bit);
        self.abort_done |= abort & !self.abort & !busy;
        self.abort = abort;
    }

    /// The transaction in progress has ended.
    pub fn idle(&mut self) {
        if let Some(endpoint) = self.busy.take() {
            self.abort_done |= self.abort & endpoint.bit();
        }
    }

    /// What `endpoint` answers to a token, by its registers in the DPSRAM
    /// (sections 4.1.2.8.2 and 4.1.2.8.3).
    pub fn answer(
        &mut self,
        endpoint: Endpoint,
        sie_ctrl: u32,
        dpsram: &[u8],
    ) -> Result<Answer, PeripheralFault> {
        let control = endpoint.control(sie_ctrl, dpsram);
        if control & ENABLE == 0 {
            return Ok(Answer::Nothing);
        }
        let isochronous = control & TYPE == ISOCHRONOUS;
        let nak = |this: &mut Buffers| {
            // "Otherwise send NAK unless this is an Isochronous endpoint, in
            // which case go to idle."
            if isochronous {
                return Ok(Answer::Nothing);
            }
            this.stall_nak |= if control & INT_NAK != 0 { endpoint.bit() } else { 0 };
            Ok(Answer::Nak)
        };
        // "A NAK will be sent for every access to the endpoint until this bit
        // is cleared" (table 418).
        if self.abort & endpoint.bit() != 0 {
            return nak(self);
        }
        let buffers = word(dpsram, endpoint.buffer_control());
        let armed = endpoint.number != 0 || self.stall_arm & endpoint.bit() != 0;
        if buffers & STALL != 0 && armed {
            self.stall_nak |= if control & INT_STALL != 0 { endpoint.bit() } else { 0 };
            return Ok(Answer::Stall);
        }
        if buffers & RESET_SELECT != 0 {
            self.select &= !endpoint.bit();
        }
        let double = control & DOUBLE_BUFFERED != 0;
        let select = usize::from(double && self.select & endpoint.bit() != 0);
        let half = (buffers >> (16 * select)) as u16;
        // An IN needs a full buffer, and an OUT an empty one.
        if half & AVAILABLE == 0 || (half & FULL != 0) == endpoint.is_out {
            return nak(self);
        }
        // The length says how much of its space an isochronous buffer needs.
        let length = usize::from(half & LENGTH);
        let (offset, size) = match isochronous {
            true => (128 << (buffers >> OFFSET_SHIFT & 3), length),
            false => (SIZE, SIZE),
        };
        let at = (control & BASE) as usize + offset * select;
        if !isochronous && length > SIZE {
            return Err(PeripheralFault::Undefined {
                what: "a USB buffer of more than 64 bytes for an endpoint that is not isochronous",
            });
        }
        if at < EP0_BUFFER || at + size > dpsram.len() {
            return Err(PeripheralFault::Undefined {
                what: "a USB buffer outside the DPSRAM's space for buffers",
            });
        }
        Ok(Answer::Data(Buffer { endpoint, select, control, half, at }))
    }

    /// The transaction with `buffer` is over: the status phase of section
    /// 4.1.2.8.2. An OUT has brought `received`. Returns whether it was the
    /// last buffer of the transfer.
    pub fn complete(&mut self, buffer: Buffer, received: Option<&[u8]>, dpsram: &mut [u8]) -> bool {
        let Buffer { endpoint, select, control, half, at } = buffer;
        // "length, pid, and last_buff are set. Everything else is written to
        // zero."
        let mut status = half & (LAST | DATA1);
        match received {
            Some(data) => {
                dpsram[at..at + data.len()].copy_from_slice(data);
                status |= FULL | data.len() as u16;
            }
            None => status |= half & LENGTH,
        }
        // "it does a 16 bit write to the lower 2 bytes for buffer 0 and the
        // upper 2 bytes for buffer 1" (section 4.1.2.7.1).
        let register = endpoint.buffer_control() + 2 * select;
        dpsram[register..register + 2].copy_from_slice(&status.to_le_bytes());
        if control & DOUBLE_BUFFERED != 0 {
            self.select ^= endpoint.bit();
        }
        let tells = control & INT_1BUF != 0 || control & INT_2BUF != 0 && select == 1;
        if tells && !self.completed.contains(&(endpoint, select)) {
            self.completed.push((endpoint, select));
        }
        half & LAST != 0
    }
}
