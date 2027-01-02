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

use super::{EP0_DOUBLE_BUF, EP0_INT_1BUF, EP0_INT_2BUF, EP0_INT_NAK, EP0_INT_STALL, Variant};

// The endpoint control register (table 416).
const ENABLE: u32 = 1 << 31;
const DOUBLE_BUFFERED: u32 = 1 << 30;
const INT_1BUF: u32 = 1 << 29;
const INT_2BUF: u32 = 1 << 28;
const TYPE: u32 = 3 << 26;
const ISOCHRONOUS: u32 = 1 << 26;
const INTERRUPT: u32 = 3 << 26;
/// In host mode, "The interval the host controller should poll this endpoint",
/// in "ms - 1". Table 416 gives it the bits 25 to 16, and so does the Pico SDK.
const INTERVAL_SHIFT: u32 = 16;
const INTERVAL: u32 = 0x3FF << INTERVAL_SHIFT;
// In device mode.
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

/// The EPx control register of host mode (table 415).
const EPX_CONTROL: usize = 0x100;
/// What follows it is spare, and can hold data.
const HOST_BUFFERS: usize = 0x140;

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

    /// Where that is in host mode: one for each interrupt endpoint, for either
    /// direction, and the first for EPx (table 415).
    fn host_buffer_control(self) -> usize {
        0x80 + 8 * usize::from(self.number)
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

/// Where a buffer is, from its endpoint control and buffer control registers.
/// It has to be in `space`.
fn place(
    control: u32,
    buffers: u32,
    select: usize,
    space: Range<usize>,
) -> Result<usize, PeripheralFault> {
    let isochronous = control & TYPE == ISOCHRONOUS;
    // The length says how much of its space an isochronous buffer needs.
    let length = usize::from((buffers >> (16 * select)) as u16 & LENGTH);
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
    if at < space.start || at + size > space.end {
        return Err(PeripheralFault::Undefined {
            what: "a USB buffer outside the DPSRAM's space for buffers",
        });
    }
    Ok(at)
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

/// How a transaction of the host has ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum End<'a> {
    /// An OUT.
    Sent,
    /// An IN, with this data.
    Received(&'a [u8]),
    Stalled,
    /// Without success, for an interrupt or isochronous endpoint: "the buffer
    /// full bit will be set on completion even if the transfer was
    /// unsuccessful" (section 4.1.2.7.4).
    Failed,
}

impl Buffer {
    /// Whether a transaction that fails completes it: see [`End::Failed`].
    pub fn completes_on_failure(&self) -> bool {
        self.control & TYPE == ISOCHRONOUS || self.control & TYPE == INTERRUPT
    }

    /// Whether it is of an isochronous endpoint, which has neither handshakes
    /// nor a check of the data PID (sections 4.1.2.8.2 and 4.1.2.8.3).
    pub fn is_isochronous(&self) -> bool {
        self.control & TYPE == ISOCHRONOUS
    }

    pub fn is_out(&self) -> bool {
        self.endpoint.is_out
    }

    /// The number of its endpoint, which is 0 for EPx.
    pub fn endpoint(&self) -> u8 {
        self.endpoint.number
    }

    /// Whether it is the last of a transfer, by LAST_BUFF.
    pub fn is_last(&self) -> bool {
        self.half & LAST != 0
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
    /// The chip has erratum RP2040-E2.
    pub aborts_stick: bool,
    /// It has none of the RP2040's errata, and ends a transfer of the host at a
    /// short packet.
    is_rp2350: bool,
    /// A token to an aborted endpoint has come, by which "the USB device
    /// controller will reply with NAKs forever on all endpoints".
    pub stuck: bool,
    /// The endpoint that a transaction is going on with.
    pub busy: Option<Endpoint>,
    /// Host mode's buffer selector is at buffer 1.
    host_select: bool,
    /// The buffer that EPx was made ready with has been used, though its
    /// buffer control register does not show it: see
    /// [`Buffers::host_complete`].
    host_used: bool,
    /// The interrupt endpoints that the host still has to poll in this frame,
    /// with the bits of INT_EP_CTRL.
    polls: u32,
    /// The interrupt endpoint that had its turn last.
    polled: u8,
    /// For how many frames more each interrupt endpoint is not polled.
    waits: [u16; 16],
    /// EP_STALL_ARM and EP_STATUS_STALL_NAK.
    pub stall_arm: u32,
    pub stall_nak: u32,
}

impl Buffers {
    /// The state after reset.
    pub fn new(variant: &Variant) -> Buffers {
        let (aborts_stick, is_rp2350) = (variant.is_b1, variant.is_rp2350);
        Buffers { aborts_stick, is_rp2350, ..Buffers::default() }
    }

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
        if self.stuck || self.abort & endpoint.bit() != 0 {
            self.stuck |= self.aborts_stick;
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
        let at = place(control, buffers, select, EP0_BUFFER..dpsram.len())?;
        Ok(Answer::Data(Buffer { endpoint, select, control, half, at }))
    }

    /// Start a transfer with EPx, the endpoint of host mode.
    pub fn host_start(&mut self) {
        (self.host_select, self.host_used) = (false, false);
    }

    /// Firmware has written the EPx buffer control register.
    pub fn host_written(&mut self) {
        self.host_used = false;
    }

    /// Firmware has added `added` to the interrupt endpoints of INT_EP_CTRL.
    /// The next frame polls them.
    pub fn poll_added(&mut self, added: u32) {
        for (slot, wait) in self.waits.iter_mut().enumerate() {
            if added & 1 << slot != 0 {
                *wait = 0;
            }
        }
    }

    /// A frame has started: "Interrupt endpoints are polled by the controller
    /// once a SOF packet has been sent" (section 4.1.2.9.4). `active` is
    /// INT_EP_CTRL.
    pub fn poll_frame(&mut self, active: u32, dpsram: &[u8]) {
        if self.polls == 0 {
            self.polled = 0;
        }
        for (slot, wait) in self.waits.iter_mut().enumerate() {
            if active & 1 << slot == 0 {
                continue;
            }
            if *wait > 0 {
                *wait -= 1;
                continue;
            }
            self.polls |= 1 << slot;
            let control = word(dpsram, 8 * slot);
            // "Only applicable for interrupt endpoints."
            if control & TYPE == INTERRUPT {
                *wait = ((control & INTERVAL) >> INTERVAL_SHIFT) as u16;
            }
        }
    }

    /// Poll nothing more in this frame.
    pub fn poll_end(&mut self) {
        self.polls = 0;
    }

    /// The interrupt endpoint `slot` has had its turn in this frame.
    pub fn polled(&mut self, slot: u8) {
        self.polls &= !(1 << slot);
        self.polled = slot;
    }

    /// The next interrupt endpoint to poll in this frame, with its buffer:
    /// "The controller loops from 1 to 15", and "If not" one has an available
    /// buffer, it "will move onto the next" (section 4.1.2.9.4). `active` is
    /// INT_EP_CTRL, and `outs` has those that are for an OUT.
    pub fn poll_next(
        &mut self,
        active: u32,
        outs: u32,
        dpsram: &[u8],
    ) -> Result<Option<(u8, Buffer)>, PeripheralFault> {
        self.polls &= active;
        while self.polls != 0 {
            // Those that had no time left in the last frame are next.
            let rest = self.polls & !((2 << self.polled) - 1);
            let slot = if rest != 0 { rest } else { self.polls }.trailing_zeros() as u8;
            let endpoint = Endpoint { number: slot, is_out: outs & 1 << slot != 0 };
            if let Some(buffer) = self.host_buffer(endpoint, dpsram)? {
                return Ok(Some((slot, buffer)));
            }
            self.polled(slot);
        }
        Ok(None)
    }

    /// The next buffer of EPx for a transaction, if it is there.
    pub fn host_next(
        &self,
        is_out: bool,
        dpsram: &[u8],
    ) -> Result<Option<Buffer>, PeripheralFault> {
        if self.host_used {
            Ok(None)
        } else {
            self.host_buffer(Endpoint { number: 0, is_out }, dpsram)
        }
    }

    /// The next buffer of EPx, as endpoint 0, or of an interrupt endpoint: for
    /// an OUT a full one, and for an IN an empty one (sections 4.1.2.9.2 and
    /// 4.1.2.9.3).
    fn host_buffer(
        &self,
        endpoint: Endpoint,
        dpsram: &[u8],
    ) -> Result<Option<Buffer>, PeripheralFault> {
        let is_epx = endpoint.number == 0;
        let at = if is_epx { EPX_CONTROL } else { 8 * usize::from(endpoint.number) };
        let control = word(dpsram, at);
        if control & ENABLE == 0 {
            let what = "a USB transfer of the host without ENABLE in its endpoint control register";
            return Err(PeripheralFault::Unmodelled { what });
        }
        // "The buffer selector is not used when reading the buffer control
        // register" with a single buffer (section 4.1.2.9.2).
        // "Interrupt endpoints are only single buffered."
        let double = is_epx && control & DOUBLE_BUFFERED != 0;
        let select = usize::from(double && self.host_select);
        let buffers = word(dpsram, endpoint.host_buffer_control());
        let half = (buffers >> (16 * select)) as u16;
        if half & AVAILABLE == 0 || (half & FULL != 0) != endpoint.is_out {
            return Ok(None);
        }
        let at = place(control, buffers, select, HOST_BUFFERS..dpsram.len())?;
        Ok(Some(Buffer { endpoint, select, control, half, at }))
    }

    /// The host's transaction with `buffer` has ended as `end` says. Returns
    /// whether it was the last of the transfer.
    ///
    /// For EPx, the status goes to the half of the buffer control register that
    /// the buffer selector names. That flips "in single buffered mode too", so
    /// that it is the wrong half for every other packet of a transfer (erratum
    /// RP2040-E4). The half that firmware has written stays as it is then, and
    /// the model does not take it for another buffer.
    ///
    /// An interrupt endpoint has its status in the lower half, and does not
    /// flip the selector. But "the controller doesn't reset the buffer selector
    /// to zero", so that BUFF_CPU_SHOULD_HANDLE can name buffer 1 (erratum
    /// RP2040-E3).
    ///
    /// The RP2350 has neither. Its host ends the transfer with a short packet:
    /// "the current transfer will be stopped early" (RP2350 datasheet, table
    /// 1313).
    pub fn host_complete(&mut self, buffer: Buffer, end: End, dpsram: &mut [u8]) -> bool {
        let Buffer { endpoint, select, control, half, at } = buffer;
        let mut status = half & (LAST | DATA1);
        status |= match end {
            End::Sent => half & LENGTH,
            End::Received(data) => {
                dpsram[at..at + data.len()].copy_from_slice(data);
                FULL | data.len() as u16
            }
            // As measured on an RP2040 B1 for an IN: 0xe000, which has neither
            // the length nor STALL.
            End::Stalled if endpoint.is_out => 0,
            End::Stalled | End::Failed => FULL,
        };
        let is_epx = endpoint.number == 0;
        let selected = usize::from(self.host_select);
        let status_select = if is_epx { selected } else { 0 };
        let register = endpoint.host_buffer_control() + 2 * status_select;
        dpsram[register..register + 2].copy_from_slice(&status.to_le_bytes());
        if is_epx {
            self.host_used = select != status_select;
        }
        if end == End::Stalled {
            return true;
        }
        // "EPX is bit 0 & 1", and an OUT sets bit 0 too, as TinyUSB has it. An
        // interrupt endpoint has a bit for each direction.
        let endpoint = Endpoint { is_out: endpoint.is_out && !is_epx, ..endpoint };
        self.host_select ^= is_epx && (!self.is_rp2350 || control & DOUBLE_BUFFERED != 0);
        // "The device can send a zero length packet to the host to indicate
        // that it has no more data", which "BUFF_DONE" tells.
        let stops = match end {
            End::Received(data) if self.is_rp2350 => data.len() < buffer.length(),
            end => end == End::Received(&[]),
        };
        let is_second = status_select == 1 || stops;
        let tells = control & INT_1BUF != 0 || control & INT_2BUF != 0 && is_second;
        if tells && !self.completed.contains(&(endpoint, selected)) {
            self.completed.push((endpoint, selected));
        }
        half & LAST != 0 || stops
    }

    /// The transaction with `buffer` is over: the status phase of section
    /// 4.1.2.8.2. An OUT has brought `received`. Returns whether it was the
    /// last buffer of the transfer.
    ///
    /// If it `stops` at a short packet, "the buffer select will not be
    /// toggled", which is "to prevent any further transactions on that endpoint
    /// until the user has reset the buffer control registers" (RP2350
    /// datasheet, table 1313).
    pub fn complete(
        &mut self,
        buffer: Buffer,
        received: Option<&[u8]>,
        stops: bool,
        dpsram: &mut [u8],
    ) -> bool {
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
        if control & DOUBLE_BUFFERED != 0 && !stops {
            self.select ^= endpoint.bit();
        }
        let tells = control & INT_1BUF != 0 || control & INT_2BUF != 0 && select == 1;
        if tells && !self.completed.contains(&(endpoint, select)) {
            self.completed.push((endpoint, select));
        }
        half & LAST != 0
    }
}
