//! Time-triggered CAN: RM section 33.3.18, which is section 33.3.17 of V0.7,
//! and CAN_REFMSG, CAN_TTCR and CAN_TTTR.
//!
//! With TTEN set, a counter of 16 bits counts the bit times of CAN_ACBTR and
//! PRESC, divided by T_PRESC. It does not follow the node as that
//! resynchronises. Its value at the SOF of a frame is that frame's Sync_Mark,
//! which becomes the Ref_Mark once a reference message has arrived or was sent.
//! The cycle time is the counter less the Ref_Mark. It is the time stamp of a
//! message, and what the triggers go by.
//!
//! With TTTBM set, which is its reset value, the PTB and the three slots of the
//! STB are four slots that only triggers send. TBPTR says which one CAN_TBUF
//! has, and which one TBE and TBF empty and fill. With TTTBM clear the buffers
//! are as without TTEN, and the time trigger is the only one.
//!
//! A write of TT_TRIG arms the trigger, which TTYPE describes once its time has
//! come. The immediate one acts with the write.
// TODO: check on hardware what the manuals leave open, and the model decides:
// - Whether a trigger that is written before TTEN is set is armed by TTEN, as
//   here, and that an immediate one is lost then.
// - That the counter starts at 0 with TTEN, and the cycle time with it.
// - A trigger whose time a reference message skips waits for the next cycle,
//   and does not set TEIF.
// - TTIF is set too as TEIF tells that the slot is empty.
// - A stop trigger sets TEIF if the slot has been sent, and so is empty.
// - A single shot is sent once at most, whatever RETLIM and REALIM say, and
//   sets AIF if that fails.
// - A message that a stop trigger finds on the bus is sent to its end.
// - TBE drops a message that waits for the bus, and does not set AIF.
// - WTIF is set with TTTBM clear too, and by CAN_TTTR's reset value.

use microsim_core::PeripheralFault;
use microsim_proto::can::{Frame, Id};

use super::{AIF, LBME, LOM, RESERVED, Regs, TBSEL, TEIF, TTIF, TTTBM, WTIF, undefined};

/// CAN_REFMSG (section 33.4.9). REF_ID is at bit 0.
const REF_IDE: u32 = 1 << 31;
const REF_ID: u32 = 0x1FFF_FFFF;
/// "REF_ID[2:0] is fixed to 0 and its value is not checked".
const MASTER: u32 = 0b111;

// CAN_TTCR (section 33.4.10).
const T_PRESC: u32 = 25;
pub const TTEN: u32 = 1 << 24;
pub const TBE: u32 = 1 << 23;
pub const TBF: u32 = 1 << 22;
pub const TBPTR: u32 = 16;
pub const TEW: u32 = 12;
pub const TTYPE: u32 = 8;
const TTCR_BITS: u32 = 0x07FF_F73F;
/// The slots that TBPTR and TTPTR, which is at bit 0, can point at.
const SLOTS: u32 = 4;

// The codes of TTYPE.
pub const IMMEDIATE: u32 = 0;
pub const TIME: u32 = 1;
pub const SINGLE_SHOT: u32 = 2;
pub const START: u32 = 3;
pub const STOP: u32 = 4;

/// CAN_TTTR (section 33.4.11). TT_TRIG is at bit 0.
///
/// The value is that of the register. The table of its fields has TT_WTRIG at
/// 0xFFFF and TT_TRIG at 0 instead, in both versions of the manual.
// TODO: check on hardware which it is.
pub const TTTR_RESET: u32 = 0x0202_0003;
pub const TT_WTRIG: u32 = 16;

/// The registers of time-triggered CAN, and the counter.
#[derive(Clone)]
pub struct Schedule {
    refmsg: u32,
    /// CAN_TTCR but for TBE and TBF.
    ttcr: u32,
    tttr: u32,
    /// The cycle at which the counter was 0, and the cycles that it counts in.
    start: u64,
    per_tick: u64,
    /// Sync_Mark, of a frame that started with TTEN set, and Ref_Mark. These
    /// and the ones below are what a counter without a limit has.
    sync_mark: Option<u64>,
    ref_mark: u64,
    /// The trigger waits for its time.
    armed: bool,
    /// When the watch trigger last came.
    watched: Option<u64>,
    /// When the window of a single shot ends.
    window: Option<u64>,
    /// How many triggers have said to send a slot.
    fired: u64,
}

impl Default for Schedule {
    fn default() -> Self {
        Schedule {
            refmsg: 0,
            ttcr: 0,
            tttr: TTTR_RESET,
            start: 0,
            per_tick: 1,
            sync_mark: None,
            ref_mark: 0,
            armed: false,
            watched: None,
            window: None,
            fired: 0,
        }
    }
}

impl Schedule {
    /// TTEN.
    pub fn is_enabled(&self) -> bool {
        self.ttcr & TTEN != 0
    }

    /// The slot that TBPTR points at.
    pub fn pointer(&self) -> usize {
        (self.ttcr >> TBPTR & 0x3F) as usize
    }

    fn kind(&self) -> u32 {
        self.ttcr >> TTYPE & 0b111
    }

    fn trigger_time(&self) -> u16 {
        self.tttr as u16
    }

    fn watch_time(&self) -> u16 {
        (self.tttr >> TT_WTRIG) as u16
    }

    pub fn fired(&self) -> u64 {
        self.fired
    }

    /// CAN_MCR's RESET is set, which clears TTEN (table 33-5).
    pub fn stop(&mut self) {
        self.ttcr &= !TTEN;
        (self.sync_mark, self.armed, self.window) = (None, false, None);
    }

    fn count(&self, cycle: u64) -> u64 {
        (cycle - self.start) / self.per_tick
    }

    /// The cycle time as the counter is at `count`.
    fn cycle_time(&self, count: u64) -> u16 {
        count.wrapping_sub(self.ref_mark) as u16
    }

    /// When the cycle time is `time`, from `count` on.
    fn when(&self, time: u16, count: u64) -> u64 {
        count + u64::from(time.wrapping_sub(self.cycle_time(count)))
    }

    /// The cycle at which a trigger next has something to do. It may have
    /// passed.
    pub fn next(&self, now: u64) -> Option<u64> {
        if !self.is_enabled() {
            return None;
        }
        let count = self.count(now);
        let from = self.watched.map_or(count, |last| count.max(last + 1));
        let trigger = self.armed.then(|| self.when(self.trigger_time(), count));
        let next = [Some(self.when(self.watch_time(), from)), trigger, self.window];
        next.into_iter().flatten().min().map(|count| self.start + count * self.per_tick)
    }

    /// A frame has started, whose SOF began at `cycle`.
    pub fn start_of_frame(&mut self, cycle: u64) {
        let counts = self.is_enabled() && cycle >= self.start;
        self.sync_mark = counts.then(|| self.count(cycle));
    }

    /// `frame` has arrived or was sent: if it is a reference message, its
    /// Sync_Mark is the Ref_Mark.
    pub fn refer_to(&mut self, frame: &Frame) {
        let (id, ide) = match frame.id() {
            Id::Standard(id) => (id.into(), 0),
            Id::Extended(id) => (id, REF_IDE),
        };
        // "REF_IDE=0: REF_ID[10:0] is valid"
        let valid = if ide == 0 { 0x7FF } else { REF_ID };
        if (self.refmsg ^ (id | ide)) & (valid | REF_IDE) & !MASTER == 0
            && let Some(mark) = self.sync_mark
        {
            self.ref_mark = mark;
        }
    }

    /// The time stamp of the frame that has just ended: the cycle time at its
    /// SOF, which "is always 0 for the reference message" (V0.7 section
    /// 33.3.7).
    pub fn stamp(&self) -> Option<u16> {
        self.sync_mark.map(|mark| self.cycle_time(mark))
    }

    pub fn refmsg(&self) -> u32 {
        self.refmsg
    }

    pub fn refmsg_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(REF_IDE | REF_ID) != 0 {
            return Err(RESERVED);
        }
        self.refmsg = value & !MASTER;
        Ok(())
    }

    pub fn tttr(&self) -> u32 {
        self.tttr
    }
}

impl Regs {
    pub(super) fn ttcr(&self) -> u32 {
        self.time.ttcr | if self.transmit.is_emptying() { TBE } else { 0 }
    }

    /// Write CAN_TTCR at `cycle`. TBE and TBF are for the slot that the same
    /// write has TBPTR point at.
    ///
    /// Write operations to TBPTR "are only possible when TSFF = 0", which is
    /// the state of the slot that it points at. No more than one slot could be
    /// filled then. Puya's HAL points it at the next slot after it has filled
    /// one, as here.
    // TODO: check on hardware.
    pub(super) fn ttcr_write(&mut self, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        if value & !TTCR_BITS != 0 {
            return Err(RESERVED);
        }
        if value >> TBPTR & 0x3F >= SLOTS || value & 0x3F >= SLOTS {
            return undefined("a TBPTR or TTPTR of CAN_TTCR above the four slots");
        }
        if value >> TTYPE & 0b111 > STOP {
            return undefined("a reserved TTYPE of CAN_TTCR");
        }
        let (was_enabled, enables) = (self.time.is_enabled(), value & TTEN != 0);
        if enables && self.reset {
            return undefined("setting CAN_TTCR's TTEN, which CAN_MCR's RESET holds at 0");
        }
        if was_enabled && (value ^ self.time.ttcr) >> T_PRESC != 0 {
            return undefined("a change of CAN_TTCR's T_PRESC with TTEN set");
        }
        self.set_slotted(enables && self.mcr & TTTBM != 0)?;
        self.time.ttcr = value & !(TBE | TBF);
        if enables && !was_enabled {
            let timing = self.timing();
            let bit = u64::from(timing.prescaler) * u64::from(timing.quanta());
            self.time.start = cycle;
            self.time.per_tick = bit << (value >> T_PRESC & 0b11);
            (self.time.sync_mark, self.time.ref_mark, self.time.watched) = (None, 0, None);
            self.time.window = None;
        }
        if value & (TBE | TBF) != 0 {
            if !self.transmit.is_slotted() {
                return undefined("CAN_TTCR's TBE or TBF without TTEN and TTTBM");
            }
            // "TBE has a higher priority than TBF."
            if value & TBE != 0 {
                self.transmit.empty_slot(self.time.pointer());
            } else {
                self.transmit.slot_fill(self.time.pointer())?;
            }
        }
        Ok(())
    }

    /// Have triggers send the slots, or no longer.
    pub(super) fn set_slotted(&mut self, slotted: bool) -> Result<(), PeripheralFault> {
        self.transmit.set_slotted(slotted)?;
        if slotted {
            // Section 33.4.7: "TBSEL is reset to the reset value".
            self.mcr &= !TBSEL;
        }
        Ok(())
    }

    /// Write CAN_TTTR at `cycle`, which has the trigger wait for its time.
    pub(super) fn tttr_write(&mut self, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        self.time.tttr = value;
        self.time.armed = self.time.kind() != IMMEDIATE;
        if !self.time.is_enabled() {
            return Ok(());
        }
        let now = self.time.cycle_time(self.time.count(cycle));
        if self.ier & WTIF != 0 && self.time.watch_time() < now {
            self.ifr |= TEIF;
        }
        if self.time.kind() == IMMEDIATE {
            return self.trigger(cycle);
        }
        if self.time.trigger_time() < now {
            // "If the TT_TRIG value is less than the actual cycle time, TEIF is
            // set", and a stop trigger stops the message all the same.
            self.time.armed = false;
            self.ifr |= TEIF;
            if self.time.kind() == STOP {
                return self.trigger(cycle);
            }
        }
        Ok(())
    }

    /// Do what is due at `cycle`.
    pub(super) fn expire(&mut self, cycle: u64) -> Result<(), PeripheralFault> {
        let count = self.time.count(cycle);
        let now = self.time.cycle_time(count);
        if self.time.watched != Some(count) && now == self.time.watch_time() {
            self.time.watched = Some(count);
            self.ifr |= self.ier & WTIF;
        }
        if self.time.window.is_some_and(|end| count >= end) {
            self.time.window = None;
            if self.transmit.window_close() {
                self.ifr |= AIF;
            }
        }
        if self.time.armed && now == self.time.trigger_time() {
            self.time.armed = false;
            self.ifr |= self.ier & TTIF;
            match self.time.kind() {
                TIME => {}
                SINGLE_SHOT | START | STOP => return self.trigger(cycle),
                _ => return undefined("CAN_TTCR's TTYPE at 0 as a trigger's time comes"),
            }
        }
        Ok(())
    }

    /// The time of a trigger that sends or stops a slot has come.
    fn trigger(&mut self, cycle: u64) -> Result<(), PeripheralFault> {
        // Section 33.3.18.4: "only supports the time trigger method when
        // TTTBM=1". But section 33.3.18.1 has the slots, and triggers that send
        // them, with TTTBM set, and the buffers as without TTEN with it clear.
        // The former sentence is taken to mean TTTBM=0.
        // TODO: check on hardware.
        if !self.transmit.is_slotted() {
            return undefined("a CAN transmit trigger with CAN_MCR's TTTBM clear");
        }
        let (kind, slot) = (self.time.kind(), (self.time.ttcr & 0x3F) as usize);
        if kind == STOP {
            if !self.transmit.is_filled(slot) {
                self.ifr |= TEIF;
            } else if self.transmit.slot_stop(slot) {
                self.ifr |= AIF;
            }
            return Ok(());
        }
        if self.bus_off || self.mcr & (LOM | LBME) == LOM {
            return undefined("a CAN transmit trigger while bus off or with CAN_MCR's LOM set");
        }
        if !self.transmit.trigger(slot, kind == SINGLE_SHOT)? {
            // "If the pointing TB SLOT is marked empty, TEIF is set when the
            // trigger time is reached."
            self.ifr |= TEIF;
            return Ok(());
        }
        self.time.fired += 1;
        if kind == SINGLE_SHOT {
            let ticks = u64::from(self.time.ttcr >> TEW & 0xF) + 1;
            self.time.window = Some(self.time.count(cycle) + ticks);
        }
        Ok(())
    }
}
