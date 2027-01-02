//! The OS event timer, OSTIMER: UM11126 rev 2.8 chapter 30 and section 13.4.16.
//!
//! A counter of 42 bits counts the 32 kHz clock of the chip while CLOCKENABLE
//! of the PMC's OSTIMER register is set, and is read in Gray code. As it
//! becomes the value of the match registers, it sets a flag that can request
//! the interrupt. Its two halves are read one after the other, so that a carry
//! between is the firmware's to notice.
//!
//! A write to MATCH_H takes the value of both match registers to the comparator
//! "3 bus clocks" later, until which MATCH_WR_RDY is set.
//!
//! The counter "resets only on POR or a software reset", which is SOFTRESET of
//! the PMC's register, and goes on through all other resets. The other
//! registers are reset by each, and by OSTIMER_RST of PRESETCTRL1.
//!
//! With DPDWAKEUPENABLE of the PMC's register, a match that requests the
//! interrupt wakes the chip from deep power-down mode, if that has the timer as
//! a wake-up source. In that mode the timer keeps its supply, and its registers
//! what they have (section 13.3.6).
//!
//! A write to the match registers without the timer's clock is a finding.
//!
//! Not modelled, and faults: the capture registers, which take the counter as
//! the CPU executes SEV, and a write to the match registers before the last has
//! come through, which the manual tells not to do.
// TODO: measure on hardware: whether a match register written with the current
// value of the counter matches (the model: no), what the match registers are
// after reset (0xFFFFFFFF by the manual, 0 by the SVD), and what OSTIMER_RST
// resets.

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset, WaitFor};
use microsim_core::sim::Time;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{Function, RESERVED, is_clocked};
use crate::pmc::{DPDWAKEUPENABLE, SOFTRESET};
use crate::power::{self, LowPower};

const EVTIMERL: u32 = 0x00;
const EVTIMERH: u32 = 0x04;
const CAPTURE_L: u32 = 0x08;
const CAPTURE_H: u32 = 0x0C;
const MATCH_L: u32 = 0x10;
const MATCH_H: u32 = 0x14;
const OSEVENT_CTRL: u32 = 0x1C;

/// Table 588.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "EVTIMERL", offset: EVTIMERL, reset: Some(0) },
    Modelled { name: "EVTIMERH", offset: EVTIMERH, reset: Some(0) },
    Modelled { name: "MATCH_L", offset: MATCH_L, reset: Some(MATCH_RESET as u32) },
    Modelled { name: "MATCH_H", offset: MATCH_H, reset: Some((MATCH_RESET >> 32) as u32) },
    Modelled { name: "OSEVENT_CTRL", offset: OSEVENT_CTRL, reset: Some(0) },
];

/// OSEVENT_CTRL (table 595).
const OSTIMER_INTRFLAG: u32 = 1 << 0;
const OSTIMER_INTENA: u32 = 1 << 1;
const MATCH_WR_RDY: u32 = 1 << 2;

/// The values of the counter.
const VALUES: u64 = 1 << 42;
const MATCH_RESET: u64 = VALUES - 1;
/// The bits of the registers' higher halves.
const HIGH: u32 = 0x3FF;
/// The bus clocks that a match value takes to the comparator (table 595).
const TRANSFER: u64 = 3;

pub(crate) struct Ostimer {
    irq: u32,
    /// The cycle at which the counter was 0.
    zero_at: u64,
    /// The match registers, in Gray code.
    matching: u64,
    /// The cycle at which the counter is what the comparator has next.
    match_at: u64,
    /// When the comparator has the match registers.
    transferred_at: Time,
    flag: bool,
    enabled: bool,
}

fn gray(value: u64) -> u64 {
    value ^ value >> 1
}

fn gray_decode(mut value: u64) -> u64 {
    for shift in [32, 16, 8, 4, 2, 1] {
        value ^= value >> shift;
    }
    value
}

impl Ostimer {
    /// A timer that requests the interrupt `irq`, as after power-on at `cycle`.
    pub fn new(irq: u32, cycle: u64) -> Ostimer {
        let mut timer = Ostimer {
            irq,
            zero_at: cycle,
            matching: MATCH_RESET,
            match_at: 0,
            transferred_at: Time::ZERO,
            flag: false,
            enabled: false,
        };
        timer.match_from(cycle + 1);
        timer
    }

    /// Have the comparator take the match registers from the cycle `from` on.
    fn match_from(&mut self, from: u64) {
        let count = from.wrapping_sub(self.zero_at);
        self.match_at = from + gray_decode(self.matching).wrapping_sub(count) % VALUES;
    }

    /// Take in the clocks up to `cycle`.
    fn advance(&mut self, cycle: u64) {
        if self.match_at <= cycle {
            self.flag = true;
            self.match_at += ((cycle - self.match_at) / VALUES + 1) * VALUES;
        }
    }

    /// Reset what the counter is not.
    fn registers_reset(&mut self, cycle: u64) {
        *self = Ostimer { zero_at: self.zero_at, ..Ostimer::new(self.irq, cycle) };
        self.match_from(cycle + 1);
    }

    fn is_transferring(&self, cx: &BusCx) -> bool {
        cx.time() < self.transferred_at
    }
}

impl Block for Ostimer {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.advance(cx.cycle);
        let count = gray((cx.cycle - self.zero_at) % VALUES);
        Ok(match offset {
            EVTIMERL => count as u32,
            EVTIMERH => (count >> 32) as u32,
            CAPTURE_L | CAPTURE_H => {
                return Err(Refused::Unmodelled("the capture of the OS event timer by SEV"));
            }
            MATCH_L => self.matching as u32,
            MATCH_H => (self.matching >> 32) as u32,
            OSEVENT_CTRL => {
                let bits = [
                    (self.flag, OSTIMER_INTRFLAG),
                    (self.enabled, OSTIMER_INTENA),
                    (self.is_transferring(cx), MATCH_WR_RDY),
                ];
                bits.into_iter().filter(|(is_set, _)| *is_set).map(|(_, bit)| bit).sum()
            }
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.advance(cx.cycle);
        if let MATCH_L | MATCH_H = offset {
            if self.is_transferring(cx) {
                return Err(Refused::Unmodelled("a write to a match register before MATCH_WR_RDY"));
            }
            if !is_clocked(Function::Ostimer, cx) {
                cx.report(Finding::clock_stopped(cx.time(), "OSTIMER"));
            }
        }
        match offset {
            MATCH_L => self.matching = self.matching >> 32 << 32 | u64::from(value),
            MATCH_H if value & !HIGH != 0 => return Err(Refused::Unmodelled(RESERVED)),
            MATCH_H => {
                self.matching = self.matching & 0xFFFF_FFFF | u64::from(value) << 32;
                let bus = cx.chip_clock();
                let edge = bus.edge_at_or_after(cx.time());
                self.transferred_at = bus.time_of_edge(edge + TRANSFER);
                self.match_from(cx.clock.edge_at_or_after(self.transferred_at));
            }
            OSEVENT_CTRL if value & !(OSTIMER_INTRFLAG | OSTIMER_INTENA | MATCH_WR_RDY) != 0 => {
                return Err(Refused::Unmodelled(RESERVED));
            }
            OSEVENT_CTRL => {
                self.flag &= value & OSTIMER_INTRFLAG == 0;
                self.enabled = value & OSTIMER_INTENA != 0;
            }
            EVTIMERL | EVTIMERH | CAPTURE_L | CAPTURE_H => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) {
        if cause == Reset::PowerOn {
            self.zero_at = cx.cycle;
        }
        if cause != Reset::Standby {
            self.registers_reset(cx.cycle);
        }
        let edge = cx.clock.time_of_edge(cx.cycle);
        cx.shared_mut::<Shared>().always_on_edges[1] = Some(edge);
    }

    /// It runs on, unless its oscillator is powered down.
    fn sleep(&mut self, low_power: LowPower, cx: &mut BusCx) -> Result<(), Refused> {
        if self.enabled && !low_power.has_clock(Function::Ostimer, cx) {
            cx.report(Finding::clock_stopped(cx.time(), "OSTIMER"));
        }
        Ok(())
    }

    fn power_down(&mut self, low_power: LowPower, cx: &mut BusCx) -> Result<(), Refused> {
        self.sleep(low_power, cx)
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.registers_reset(cx.cycle);
        Ok(())
    }

    /// SOFTRESET stops the clock too. It resets the counter and OSEVENT_CTRL,
    /// and not the match registers (sections 30.6.1 to 30.6.7).
    fn poll(&mut self, cx: &mut BusCx) {
        self.advance(cx.cycle);
        let control = cx.shared::<Shared>().clocks.ostimer;
        if self.flag && self.enabled && control & DPDWAKEUPENABLE != 0 {
            power::wake(power::WAKEUP_OS_EVENT_TIMER, cx);
        }
        if control & SOFTRESET != 0 {
            (self.zero_at, self.flag, self.enabled) = (cx.cycle, false, false);
            self.match_from(cx.cycle + 1);
        }
    }

    fn waits(&self, _: &BusCx) -> Vec<WaitFor> {
        let waits = self.enabled && !self.flag;
        waits.then_some(WaitFor::Cycle(self.match_at)).into_iter().collect()
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.flag && self.enabled) << self.irq
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Consecutive values differ in one bit, and each has its own.
    #[test]
    fn gray_code_changes_one_bit_at_a_time_and_decodes() {
        for value in (0..1000).chain((0..42).map(|bit| 1 << bit)).chain([VALUES - 2]) {
            assert_eq!((gray(value) ^ gray(value + 1)).count_ones(), 1);
            assert_eq!(gray_decode(gray(value)), value);
        }
    }
}
