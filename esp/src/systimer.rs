//! The system timer: two counters of 52 bits at 16 MHz and three comparators.
//! TRM 1.4 chapter 10.
//!
//! The counters count CNT_CLK, "a fXTAL_CLK/3 clock ... in one count cycle and
//! a fXTAL_CLK/2 clock in another" (section 10.3), whatever the CPU and APB_CLK
//! run at, and while the clock of the registers is off. The longer cycle is the
//! first after the start of the simulation.
//!
//! SYSTIMER_TIMER_UNITn_UPDATE logs the count at the third edge of CNT_CLK, and
//! VALUE_VALID is clear until then. On an ESP32-C3 of revision 0.4 VALUE_VALID
//! was set between 130 and 260 ns after the write, by the phase of the two.
// TODO: measure on hardware the synchronisation of the loads, which takes no time
// here, and the edge whose count is logged.
//!
//! A comparator starts as its WORK_EN or its PERIOD_MODE is set, and as its
//! COMPn_LOAD is written: a target that it has met can be met again, and a
//! period starts from the count at that moment.
// TODO: measure on hardware whether a comparator in period mode starts again at
// COMPn_LOAD.
//!
//! The bits that stop a counter with the CPU do nothing, as no model stalls the
//! CPU.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::{Time, first};

use crate::block::{Block, Model, READ_ONLY, Refused, WRITE_ONLY, cycle_of};
use crate::clocks::Beat;

const CONF: u32 = 0x00;
const UNIT0_OP: u32 = 0x04;
const UNIT1_OP: u32 = 0x08;
const UNIT0_LOAD_HI: u32 = 0x0C;
const UNIT1_LOAD_LO: u32 = 0x18;
const TARGET0_HI: u32 = 0x1C;
const TARGET2_LO: u32 = 0x30;
const TARGET0_CONF: u32 = 0x34;
const TARGET2_CONF: u32 = 0x3C;
const UNIT0_VALUE_HI: u32 = 0x40;
const UNIT1_VALUE_LO: u32 = 0x4C;
const COMP0_LOAD: u32 = 0x50;
const COMP2_LOAD: u32 = 0x58;
const UNIT0_LOAD: u32 = 0x5C;
const UNIT1_LOAD: u32 = 0x60;
const INT_ENA: u32 = 0x64;
const INT_RAW: u32 = 0x68;
const INT_CLR: u32 = 0x6C;
const INT_ST: u32 = 0x70;
const DATE: u32 = 0xFC;

/// The fields of SYSTIMER_CONF_REG (register 10.1). TARGETn_WORK_EN is the bit
/// `TARGET0_WORK_EN - n`, and UNITn_WORK_EN is `UNIT0_WORK_EN - n`.
const TARGET0_WORK_EN: u32 = 24;
const UNIT0_WORK_EN: u32 = 30;
/// The bits that the register has, with SYSTIMER_CLK_FO and the stalls by a
/// core 1, which the SVD has.
const CONF_BITS: u32 = 0xFFC0_0001;

/// The fields of SYSTIMER_UNITn_OP_REG (registers 10.2 and 10.8).
const VALUE_VALID: u32 = 1 << 29;
/// The edges of CNT_CLK from an UPDATE to its log.
const LOG_EDGES: u64 = 3;
const UPDATE: u32 = 1 << 30;

/// The fields of SYSTIMER_TARGETn_CONF_REG (register 10.16).
const PERIOD: u32 = (1 << 26) - 1;
const PERIOD_MODE: u32 = 1 << 30;
const UNIT_SEL: u32 = 1 << 31;

/// A counter has 52 bits.
const MASK: u64 = (1 << 52) - 1;
/// A target that is not further back than this is over (table 10.4-2).
const PASSED: u64 = (1 << 51) - 1;

/// The edges of CNT_CLK up to `time`.
fn ticks(time: Time) -> u64 {
    Beat::XTAL.edges(time) * 2 / 5
}

/// The time of the edge of CNT_CLK that is the last of `ticks`.
fn time_of(ticks: u64) -> Time {
    Beat::XTAL.time_of(ticks.saturating_mul(5).div_ceil(2))
}

/// Change the low 32 bits of `value` if `is_low`, or else the 20 above.
fn part_set(value: &mut u64, is_low: bool, part: u32) {
    *value = match is_low {
        true => *value & !0xFFFF_FFFF | u64::from(part),
        false => u64::from(part & 0xF_FFFF) << 32 | *value & 0xFFFF_FFFF,
    };
}

fn part(value: u64, is_low: bool) -> u32 {
    if is_low { value as u32 } else { (value >> 32) as u32 }
}

#[derive(Clone, Copy)]
struct Unit {
    /// The count at the edge `from` of CNT_CLK.
    base: u64,
    from: u64,
    is_on: bool,
    /// UNITn_LOAD_HI and UNITn_LOAD_LO.
    load: u64,
    /// UNITn_VALUE_HI and UNITn_VALUE_LO.
    value: u64,
    /// The edge of CNT_CLK at which the count is logged.
    logs_at: Option<u64>,
    /// VALUE_VALID.
    is_valid: bool,
}

impl Unit {
    const fn new(is_on: bool) -> Unit {
        Unit { base: 0, from: 0, is_on, load: 0, value: 0, logs_at: None, is_valid: false }
    }

    /// The count at the edge `now` of CNT_CLK.
    fn count(&self, now: u64) -> u64 {
        if self.is_on { self.base.wrapping_add(now - self.from) & MASK } else { self.base }
    }

    fn count_set(&mut self, count: u64, now: u64) {
        (self.base, self.from) = (count, now);
    }

    /// Log the count, if it is due at the edge `now`.
    fn log(&mut self, now: u64) {
        if let Some(edge) = self.logs_at.filter(|&edge| edge <= now) {
            self.value = self.count(edge);
            self.logs_at = None;
            self.is_valid = true;
        }
    }
}

#[derive(Clone, Copy)]
struct Comparator {
    /// TARGETn_HI and TARGETn_LO.
    target: u64,
    /// SYSTIMER_TARGETn_CONF_REG.
    conf: u32,
    /// The target and the period that it compares with.
    loaded: u64,
    period: u64,
    /// The count at which the next alarm comes, if there is one.
    next: Option<u64>,
}

impl Comparator {
    const NEW: Comparator = Comparator { target: 0, conf: 0, loaded: 0, period: 0, next: None };

    fn unit(&self) -> usize {
        usize::from(self.conf & UNIT_SEL != 0)
    }

    /// Start to compare, with a counter that is at `count`.
    fn start(&mut self, count: u64) -> Result<(), Refused> {
        self.next = Some(match self.conf & PERIOD_MODE {
            0 => self.loaded,
            _ if self.period == 0 => {
                return Err(Refused::Undefined("an alarm with a period of 0"));
            }
            _ => count.wrapping_add(self.period) & MASK,
        });
        Ok(())
    }

    /// Whether an alarm has come as the counter is at `count`. Table 10.4-2.
    fn alarm(&mut self, count: u64) -> bool {
        let Some(next) = self.next else { return false };
        let passed = count.wrapping_sub(next) & MASK;
        if passed >= PASSED {
            return false;
        }
        self.next = (self.conf & PERIOD_MODE != 0)
            .then(|| next.wrapping_add((passed / self.period + 1) * self.period) & MASK);
        true
    }
}

#[derive(Clone)]
pub(crate) struct Systimer {
    /// The first of its interrupts among the sources of the interrupt matrix.
    source: u32,
    conf: u32,
    units: [Unit; 2],
    comparators: [Comparator; 3],
    int_ena: u32,
    int_raw: u32,
    date: u32,
}

impl Systimer {
    pub fn new(source: u32) -> Systimer {
        Systimer {
            source,
            conf: 0x4600_0000,
            units: [Unit::new(true), Unit::new(false)],
            comparators: [Comparator::NEW; 3],
            int_ena: 0,
            int_raw: 0,
            date: 0x0200_6171,
        }
    }

    /// Have the alarms that have come by `now`.
    fn advance(&mut self, now: u64) {
        for (n, comparator) in self.comparators.iter_mut().enumerate() {
            if comparator.alarm(self.units[comparator.unit()].count(now)) {
                self.int_raw |= 1 << n;
            }
        }
        for unit in &mut self.units {
            unit.log(now);
        }
    }

    /// The edge of CNT_CLK at which the next alarm comes.
    fn due(&self, now: u64) -> Option<u64> {
        let due = |comparator: &Comparator| {
            let unit = &self.units[comparator.unit()];
            let next = comparator.next.filter(|_| unit.is_on)?;
            Some(now + (next.wrapping_sub(unit.count(now)) & MASK))
        };
        self.comparators.iter().filter_map(due).min()
    }

    fn is_working(&self, comparator: usize) -> bool {
        self.conf >> (TARGET0_WORK_EN - comparator as u32) & 1 != 0
    }

    fn comparator_start(&mut self, n: usize, now: u64) -> Result<(), Refused> {
        if !self.is_working(n) {
            return Ok(());
        }
        let comparator = &mut self.comparators[n];
        comparator.start(self.units[comparator.unit()].count(now))
    }

    fn conf_set(&mut self, value: u32, now: u64) -> Result<(), Refused> {
        let before = std::mem::replace(&mut self.conf, value & CONF_BITS);
        for (n, unit) in self.units.iter_mut().enumerate() {
            let count = unit.count(now);
            unit.count_set(count, now);
            unit.is_on = value >> (UNIT0_WORK_EN - n as u32) & 1 != 0;
        }
        for n in 0..self.comparators.len() {
            if !self.is_working(n) {
                self.comparators[n].next = None;
            } else if before >> (TARGET0_WORK_EN - n as u32) & 1 == 0 {
                self.comparator_start(n, now)?;
            }
        }
        Ok(())
    }

    fn requests(&self) -> u32 {
        self.int_raw & self.int_ena
    }
}

impl Model for Systimer {
    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        self.advance(ticks(bus.time()));
        let index = |first: u32| ((offset - first) / 8) as usize;
        Ok(match offset {
            CONF => self.conf,
            UNIT0_OP | UNIT1_OP => {
                let unit = self.units[((offset - UNIT0_OP) / 4) as usize];
                if unit.is_valid { VALUE_VALID } else { 0 }
            }
            UNIT0_LOAD_HI..=UNIT1_LOAD_LO => {
                part(self.units[index(UNIT0_LOAD_HI)].load, offset.is_multiple_of(8))
            }
            TARGET0_HI..=TARGET2_LO => {
                part(self.comparators[index(TARGET0_HI)].target, offset.is_multiple_of(8))
            }
            TARGET0_CONF..=TARGET2_CONF => {
                self.comparators[((offset - TARGET0_CONF) / 4) as usize].conf
            }
            UNIT0_VALUE_HI..=UNIT1_VALUE_LO => {
                part(self.units[index(UNIT0_VALUE_HI)].value, !offset.is_multiple_of(8))
            }
            COMP0_LOAD..=UNIT1_LOAD => return Err(WRITE_ONLY),
            // ESP-IDF sets a bit of it with a read before the write, which
            // would clear other interrupts if it read anything but 0. So it is
            // on an ESP32-C3 of revision 0.4.
            INT_CLR => 0,
            INT_ENA => self.int_ena,
            INT_RAW => self.int_raw,
            INT_ST => self.requests(),
            DATE => self.date,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let now = ticks(bus.time());
        self.advance(now);
        let index = |first: u32| ((offset - first) / 8) as usize;
        match offset {
            CONF => self.conf_set(value, now)?,
            UNIT0_OP | UNIT1_OP => {
                if value & UPDATE != 0 {
                    let unit = &mut self.units[((offset - UNIT0_OP) / 4) as usize];
                    (unit.logs_at, unit.is_valid) = (Some(now + LOG_EDGES), false);
                }
            }
            UNIT0_LOAD_HI..=UNIT1_LOAD_LO => {
                part_set(
                    &mut self.units[index(UNIT0_LOAD_HI)].load,
                    offset.is_multiple_of(8),
                    value,
                );
            }
            TARGET0_HI..=TARGET2_LO => {
                let target = &mut self.comparators[index(TARGET0_HI)].target;
                part_set(target, offset.is_multiple_of(8), value);
            }
            TARGET0_CONF..=TARGET2_CONF => {
                let n = ((offset - TARGET0_CONF) / 4) as usize;
                let conf = value & (PERIOD | PERIOD_MODE | UNIT_SEL);
                let before = std::mem::replace(&mut self.comparators[n].conf, conf);
                if (before ^ conf) & PERIOD_MODE != 0 {
                    self.comparator_start(n, now)?;
                }
            }
            COMP0_LOAD..=COMP2_LOAD => {
                let n = ((offset - COMP0_LOAD) / 4) as usize;
                if value & 1 != 0 {
                    let comparator = &mut self.comparators[n];
                    comparator.loaded = comparator.target;
                    comparator.period = (comparator.conf & PERIOD).into();
                    self.comparator_start(n, now)?;
                }
            }
            UNIT0_LOAD | UNIT1_LOAD => {
                if value & 1 != 0 {
                    let unit = &mut self.units[((offset - UNIT0_LOAD) / 4) as usize];
                    unit.count_set(unit.load, now);
                }
            }
            INT_ENA => self.int_ena = value & 7,
            INT_CLR => self.int_raw &= !value,
            UNIT0_VALUE_HI..=UNIT1_VALUE_LO | INT_RAW | INT_ST => return Err(READ_ONLY),
            DATE => self.date = value,
            _ => return Err(Refused::NoModel),
        }
        // A target that is over is an alarm at once.
        self.advance(now);
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.requests()) << self.source
    }

    fn reset(&mut self, initial: &Self, _: Reset, bus: &mut BusCx) {
        self.clone_from(initial);
        self.released(bus);
    }

    /// UNIT0 counts from 0.
    fn released(&mut self, bus: &mut BusCx) {
        self.units[0].count_set(0, ticks(bus.time()));
    }
}

/// Have each alarm when it comes.
pub(crate) async fn run(cx: Cx<Block<Systimer>>) {
    loop {
        let due = cx.access(|block, bus| {
            let now = ticks(bus.time());
            block.model.advance(now);
            block.model.due(now)
        });
        let due = due.map(|tick| cx.until(cycle_of(&cx, time_of(tick))));
        first([cx.written(), cx.clock_changed()].into_iter().chain(due)).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Section 10.3: a clock of a third of XTAL_CLK "is generated in one count
    /// cycle" and of a half in another: cycles of 75 ns and 50 ns.
    #[test]
    fn the_counting_cycles_are_of_three_and_two_cycles_of_the_crystal() {
        for (tick, ns) in [(0, 0), (1, 75), (2, 125), (3, 200), (1000, 62_500), (1001, 62_575)] {
            let time = Time::from_ns(ns);
            assert_eq!((ticks(time), time_of(tick)), (tick, time));
            if tick > 0 {
                assert_eq!(ticks(time - Time::from_ps(1)), tick - 1);
            }
        }
    }
}
