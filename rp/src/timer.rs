//! The timers: RP2040 datasheet section 4.6 and RP2350 datasheet section
//! 12.8. Tables without a chip are those of the RP2040's.
//!
//! A timer has "A single 64-bit counter, incrementing once per
//! microsecond", or rather once per tick of a tick generator, which
//! firmware sets to a microsecond. That is the watchdog's on the RP2040, and
//! one of its own for each of the RP2350's two. The counter starts
//! at 0 when the reset controller lets the timer out of reset. It reads
//! through TIMERAWH and TIMERAWL, or through TIMELR, which latches the
//! high half for TIMEHR.
//!
//! Each of the four alarms fires when its register equals the low half of
//! the counter. It then disarms itself and raises its interrupt.
//! [`run`], an `async` function, waits for the next alarm.
//!
//! The wait is for a cycle of the system clock, worked out from the tick as it
//! is then. A change of either has it worked out again: see
//! [`Tree::set`](crate::clocks::Tree::set).
//!
//! The RP2350's also have SOURCE, to "ignore the tick and count clk_sys cycles
//! instead", and LOCKED, "to disable write access to timer".
//!
//! Not modelled, and faults: the timer on a tick generator whose setting
//! the datasheet does not define, pausing the timer, and a write to a locked
//! one, as the datasheet does not say whether the bus answers it with an error.
//! DBGPAUSE holds its value, as nothing here debugs the cores.

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::{Time, first};
use microsim_desc::Chip;

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::clocks::Tree;
use crate::clocks::gates::{self, Mask};

const TIMEHW: u32 = 0x00;
const TIMELW: u32 = 0x04;
const TIMEHR: u32 = 0x08;
const TIMELR: u32 = 0x0C;
/// ALARM0. The others follow, four bytes apart (table 548).
const ALARM0: u32 = 0x10;
const ALARM3: u32 = 0x1C;
const ARMED: u32 = 0x20;
const TIMERAWH: u32 = 0x24;
const TIMERAWL: u32 = 0x28;
const DBGPAUSE: u32 = 0x2C;
const PAUSE: u32 = 0x30;
const INTR: u32 = 0x34;
const INTE: u32 = 0x38;
const INTF: u32 = 0x3C;
const INTS: u32 = 0x40;

/// The RP2350's LOCKED and SOURCE, which are where the RP2040 has INTR and
/// INTE. The interrupt registers follow, [`MOVED`] bytes further on (RP2350
/// table 1338).
const LOCKED: u32 = 0x34;
const SOURCE: u32 = 0x38;
const MOVED: u32 = 8;

/// The alarms' bits in ARMED and in the interrupt registers.
const ALARMS: u32 = 0xF;
/// DBGPAUSE (table 560): DBG1 and DBG0, in bits 2 and 1, which reset to
/// 1.
const DBG: u32 = 0b110;

/// What the timers of a chip have of their own.
pub(crate) struct Variant {
    /// The registers the model implements.
    pub registers: &'static [Modelled],
    /// The name of each timer in RESETS, and its tick generator.
    clocks: &'static [(&'static str, usize)],
    /// The chip's gates, of which each has one for its `clk_sys`.
    gates: &'static gates::Layout,
    /// They have LOCKED and SOURCE.
    locks: bool,
    /// The reserved bits of DBGPAUSE that read as 1.
    dbgpause: u32,
}

#[cfg(feature = "rp2040")]
pub(crate) const RP2040: Variant = Variant {
    registers: REGISTERS,
    clocks: &[("TIMER", crate::clocks::WATCHDOG_TICK)],
    gates: &gates::RP2040,
    locks: false,
    dbgpause: 0,
};

/// RP2350 table 1350 has bit 0 of DBGPAUSE as reserved, without a value. Its
/// SVD has it as 1.
#[cfg(feature = "rp2350")]
pub(crate) const RP2350: Variant = Variant {
    registers: RP2350_REGISTERS,
    clocks: &[("TIMER0", crate::ticks::TIMER0), ("TIMER1", crate::ticks::TIMER0 + 1)],
    gates: &gates::RP2350,
    locks: true,
    dbgpause: 1,
};

impl Variant {
    /// What the timers of `chip` count, as after reset.
    pub(crate) fn counters(&self, chip: &Chip) -> Box<[Counter]> {
        let base = |name| chip.peripherals.iter().find(|timer| timer.name == name)?.base;
        let counter = |&(name, generator)| Counter {
            name,
            base: base(name).expect("a timer has an address"),
            generator,
            gate: self.gates.of_registers(name),
            stopped: None,
            zero: 0,
            of_clk_sys: false,
        };
        self.clocks.iter().map(counter).collect()
    }

    /// The RP2040's offset of the register at `offset`, which is not LOCKED or
    /// SOURCE.
    fn offset(&self, offset: u32) -> u32 {
        if self.locks && offset >= INTR + MOVED { offset - MOVED } else { offset }
    }
}

/// What a timer counts: a part of the [`Shared`] state, as the clocks depend on
/// it.
#[derive(Clone, Copy)]
pub(crate) struct Counter {
    /// The timer's name in RESETS.
    pub name: &'static str,
    /// The address of its registers.
    pub base: u32,
    /// Its tick generator.
    pub generator: usize,
    /// The gate of its `clk_sys`.
    gate: Mask,
    /// The tick at which that closed, while it is closed.
    stopped: Option<u64>,
    /// What it counts was at this count when its time was 0.
    zero: u64,
    /// It counts cycles of `clk_sys` in place of ticks.
    of_clk_sys: bool,
}

impl Counter {
    /// How far what it counts has come by `now`, at the cycle `cycle` of
    /// `clk_sys`.
    fn raw(&self, clocks: &Tree, cycle: u64, now: Time) -> u64 {
        if self.of_clk_sys { cycle } else { clocks.tick_count(self.generator, now) }
    }

    /// RESETS takes the timer out of reset: it counts from 0.
    pub(crate) fn release(&mut self, clocks: &Tree, now: Time) {
        self.zero = clocks.tick_count(self.generator, now);
        self.stopped = self.stopped.and(Some(self.zero));
    }

    /// Follow the gate of its `clk_sys` in `clocks`, which has changed at
    /// `now`: ticks that come while it is closed do not count.
    pub(crate) fn gate_follow(&mut self, clocks: &Tree, now: Time) {
        let tick = clocks.tick_count(self.generator, now);
        match (clocks.gates.has(self.gate), self.stopped) {
            (false, None) => self.stopped = Some(tick),
            (true, Some(stopped)) => {
                // Cycles of clk_sys do not count on without it.
                if !self.of_clk_sys {
                    self.zero = self.zero.wrapping_add(tick - stopped);
                }
                self.stopped = None;
            }
            _ => {}
        }
    }

    /// RESETS puts the timer into reset.
    pub(crate) fn hold(&mut self) {
        self.of_clk_sys = false;
    }
}

/// The registers that the model of the RP2040's implements.
#[cfg(feature = "rp2040")]
const REGISTERS: &[Modelled] = &[
    Modelled { name: "TIMEHW", offset: TIMEHW, reset: Some(0) },
    Modelled { name: "TIMELW", offset: TIMELW, reset: Some(0) },
    Modelled { name: "TIMEHR", offset: TIMEHR, reset: Some(0) },
    Modelled { name: "TIMELR", offset: TIMELR, reset: Some(0) },
    Modelled { name: "ALARM0", offset: ALARM0, reset: Some(0) },
    Modelled { name: "ALARM1", offset: ALARM0 + 4, reset: Some(0) },
    Modelled { name: "ALARM2", offset: ALARM0 + 8, reset: Some(0) },
    Modelled { name: "ALARM3", offset: ALARM3, reset: Some(0) },
    Modelled { name: "ARMED", offset: ARMED, reset: Some(0) },
    Modelled { name: "TIMERAWH", offset: TIMERAWH, reset: Some(0) },
    Modelled { name: "TIMERAWL", offset: TIMERAWL, reset: Some(0) },
    Modelled { name: "DBGPAUSE", offset: DBGPAUSE, reset: Some(DBG) },
    Modelled { name: "PAUSE", offset: PAUSE, reset: Some(0) },
    Modelled { name: "INTR", offset: INTR, reset: Some(0) },
    Modelled { name: "INTE", offset: INTE, reset: Some(0) },
    Modelled { name: "INTF", offset: INTF, reset: Some(0) },
    Modelled { name: "INTS", offset: INTS, reset: Some(0) },
];

/// Those of the RP2350's (table 1338).
#[cfg(feature = "rp2350")]
const RP2350_REGISTERS: &[Modelled] = &[
    Modelled { name: "TIMEHW", offset: TIMEHW, reset: Some(0) },
    Modelled { name: "TIMELW", offset: TIMELW, reset: Some(0) },
    Modelled { name: "TIMEHR", offset: TIMEHR, reset: Some(0) },
    Modelled { name: "TIMELR", offset: TIMELR, reset: Some(0) },
    Modelled { name: "ALARM0", offset: ALARM0, reset: Some(0) },
    Modelled { name: "ALARM1", offset: ALARM0 + 4, reset: Some(0) },
    Modelled { name: "ALARM2", offset: ALARM0 + 8, reset: Some(0) },
    Modelled { name: "ALARM3", offset: ALARM3, reset: Some(0) },
    Modelled { name: "ARMED", offset: ARMED, reset: Some(0) },
    Modelled { name: "TIMERAWH", offset: TIMERAWH, reset: Some(0) },
    Modelled { name: "TIMERAWL", offset: TIMERAWL, reset: Some(0) },
    Modelled { name: "DBGPAUSE", offset: DBGPAUSE, reset: Some(DBG | 1) },
    Modelled { name: "PAUSE", offset: PAUSE, reset: Some(0) },
    Modelled { name: "LOCKED", offset: LOCKED, reset: Some(0) },
    Modelled { name: "SOURCE", offset: SOURCE, reset: Some(0) },
    Modelled { name: "INTR", offset: INTR + MOVED, reset: Some(0) },
    Modelled { name: "INTE", offset: INTE + MOVED, reset: Some(0) },
    Modelled { name: "INTF", offset: INTF + MOVED, reset: Some(0) },
    Modelled { name: "INTS", offset: INTS + MOVED, reset: Some(0) },
];

#[derive(Clone)]
pub(crate) struct Timer {
    variant: &'static Variant,
    /// Which timer of the chip it is.
    index: usize,
    /// The number of each alarm's interrupt.
    interrupts: [u32; 4],
    /// What was written to TIMELW, for the write to TIMEHW.
    low: u32,
    /// The high half of the time at the last read of TIMELR.
    latched: u32,
    alarm: [u32; 4],
    /// The time from which each armed alarm waits for its match.
    since: [u64; 4],
    /// The cycle at which each alarm last fired.
    fired_at: [u64; 4],
    armed: u32,
    intr: u32,
    inte: u32,
    intf: u32,
    dbgpause: u32,
    locked: bool,
}

impl Timer {
    /// The timer `index` of the chip as after reset, with `interrupts` as the
    /// numbers of its alarms' interrupts.
    pub(crate) fn new(variant: &'static Variant, index: usize, interrupts: [u32; 4]) -> Timer {
        Timer {
            variant,
            index,
            interrupts,
            low: 0,
            latched: 0,
            alarm: [0; 4],
            since: [0; 4],
            fired_at: [0; 4],
            armed: 0,
            intr: 0,
            inte: 0,
            intf: 0,
            dbgpause: DBG,
            locked: false,
        }
    }

    /// The 64-bit counter at `cx.cycle`.
    fn time(&self, cx: &BusCx) -> Result<u64, Refused> {
        let (shared, now) = (cx.shared::<Shared>(), cx.time());
        let counter = shared.timers[self.index];
        if !counter.of_clk_sys && !shared.clocks.tick_defined(counter.generator, now) {
            return Err(Refused::Unmodelled("the timer on a tick generator with CYCLES of 0"));
        }
        Ok(counter.raw(&shared.clocks, cx.cycle, now).wrapping_sub(counter.zero))
    }

    /// Set the counter to `time`.
    fn time_set(&self, time: u64, cx: &mut BusCx) {
        let (cycle, now) = (cx.cycle, cx.time());
        let shared = cx.shared_mut::<Shared>();
        let counter = &mut shared.timers[self.index];
        counter.zero = counter.raw(&shared.clocks, cycle, now).wrapping_sub(time);
    }

    /// How many ticks after `since` the alarm `index` matches: "the alarm
    /// fires when TIMER_ALARM0 == TIMELR" (table 548).
    fn ahead(&self, index: usize) -> u64 {
        u64::from(self.alarm[index].wrapping_sub(self.since[index] as u32))
    }

    /// Fire the armed alarms that have matched by `cx.cycle`: "The alarm
    /// will disarm itself once it fires".
    fn fire(&mut self, cx: &BusCx) {
        let Ok(time) = self.time(cx) else { return };
        for index in 0..4 {
            let bit = 1 << index;
            if self.armed & bit != 0 && self.ahead(index) <= time.wrapping_sub(self.since[index]) {
                self.armed &= !bit;
                self.intr |= bit;
                self.fired_at[index] = cx.cycle;
            }
        }
    }

    /// The cycle of the system clock at which the next armed alarm
    /// matches, if the tick generator runs.
    fn next(&self, cx: &BusCx) -> Option<u64> {
        let (shared, now) = (cx.shared::<Shared>(), cx.time());
        let armed = (0..4).filter(|index| self.armed & 1 << index != 0);
        let time = armed.map(|index| self.since[index] + self.ahead(index)).min()?;
        let counter = shared.timers[self.index];
        let count = time.wrapping_add(counter.zero);
        if counter.of_clk_sys {
            return Some(count);
        }
        let at = shared.clocks.time_of_tick(counter.generator, count, now)?;
        Some(cx.clock.edge_at_or_after(at))
    }

    /// Have the counter go on from its time with what SOURCE, written as
    /// `value`, selects (RP2350 table 1353).
    fn source_set(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let of_clk_sys = value & 1 != 0;
        if cx.shared::<Shared>().timers[self.index].of_clk_sys != of_clk_sys {
            let time = self.time(cx)?;
            cx.shared_mut::<Shared>().timers[self.index].of_clk_sys = of_clk_sys;
            self.time_set(time, cx);
        }
        Ok(())
    }
}

/// Fire the alarms as they match, for as long as the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Timer>>) {
    loop {
        let next = cx.access(|timer, bus| {
            if timer.in_reset(bus) {
                return None;
            }
            timer.block.fire(bus);
            timer.block.next(bus)
        });
        match next {
            Some(cycle) => drop(first([cx.until(cycle), cx.written(), cx.clock_changed()]).await),
            None => cx.written().await,
        }
    }
}

impl Block for Timer {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.fire(cx);
        match offset {
            LOCKED if self.variant.locks => return Ok(self.locked.into()),
            SOURCE if self.variant.locks => {
                return Ok(cx.shared::<Shared>().timers[self.index].of_clk_sys.into());
            }
            _ => {}
        }
        match self.variant.offset(offset) {
            // Type WF in tables 549 and 550, which do not say what a read
            // gives.
            TIMEHW | TIMELW => Err(Refused::Unmodelled("a read of a write-only register")),
            // "reading the L register latches the value in the H
            // register" (section 4.6.2).
            TIMELR => {
                let time = self.time(cx)?;
                self.latched = (time >> 32) as u32;
                Ok(time as u32)
            }
            TIMEHR => Ok(self.latched),
            ALARM0..=ALARM3 => Ok(self.alarm[((offset - ALARM0) / 4) as usize]),
            ARMED => Ok(self.armed),
            TIMERAWH => Ok((self.time(cx)? >> 32) as u32),
            TIMERAWL => Ok(self.time(cx)? as u32),
            DBGPAUSE => Ok(self.dbgpause | self.variant.dbgpause),
            PAUSE => Ok(0),
            INTR => Ok(self.intr),
            INTE => Ok(self.inte),
            INTF => Ok(self.intf),
            INTS => Ok(self.intr & self.inte | self.intf),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.fire(cx);
        if self.variant.locks && offset == LOCKED {
            // "Once set, cannot be cleared (without a reset)" (RP2350 table
            // 1352).
            self.locked |= value & 1 != 0;
            return Ok(());
        }
        if self.locked {
            return Err(Refused::Unmodelled("a write to a timer that is locked"));
        }
        if self.variant.locks && offset == SOURCE {
            self.source_set(value, cx)?;
            return Ok(());
        }
        match self.variant.offset(offset) {
            // "writes do not get copied to time until timehw is written"
            // (table 548).
            TIMELW => self.low = value,
            TIMEHW => {
                let time = u64::from(value) << 32 | u64::from(self.low);
                self.time_set(time, cx);
                self.since = [time; 4];
            }
            // "Writing the time to the ALARM register sets the ARMED bit
            // as a side effect" (section 4.6.3).
            ALARM0..=ALARM3 => {
                let index = ((offset - ALARM0) / 4) as usize;
                self.since[index] = self.time(cx)?;
                self.alarm[index] = value;
                self.armed |= 1 << index;
                self.fire(cx);
            }
            // "writing ones here will disarm immediately without waiting
            // to fire" (table 548).
            ARMED => self.armed &= !value,
            DBGPAUSE => self.dbgpause = value & DBG,
            PAUSE if value & 1 != 0 => return Err(Refused::Unmodelled("pausing the timer")),
            PAUSE => {}
            // Type WC in table 562: a 1 clears the bit.
            INTR => self.intr &= !value,
            INTE => self.inte = value & ALARMS,
            INTF => self.intf = value & ALARMS,
            TIMEHR | TIMELR | TIMERAWH | TIMERAWL | INTS => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn clears(&self, offset: u32) -> u32 {
        if self.variant.locks && offset == LOCKED {
            return 0;
        }
        match self.variant.offset(offset) {
            ARMED | INTR => !0,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        *self = Timer::new(self.variant, self.index, self.interrupts);
    }

    /// An alarm that fires at one clock edge requests its interrupt from
    /// the next.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = (0..4).filter(|&index| {
            let bit = 1 << index;
            self.intr & self.inte & bit != 0 && self.fired_at[index] < cycle || self.intf & bit != 0
        });
        requested.fold(0, |lines, index| lines | 1 << self.interrupts[index])
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_arm::scs::exception::IRQ0;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::Time;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::in_u1;

    const TIMER: u32 = 0x4005_4000;
    const TIMEHW: u32 = TIMER;
    const TIMELW: u32 = TIMER + 0x04;
    const TIMEHR: u32 = TIMER + 0x08;
    const TIMELR: u32 = TIMER + 0x0C;
    const ALARM0: u32 = TIMER + 0x10;
    const ARMED: u32 = TIMER + 0x20;
    const TIMERAWH: u32 = TIMER + 0x24;
    const TIMERAWL: u32 = TIMER + 0x28;
    const DBGPAUSE: u32 = TIMER + 0x2C;
    const PAUSE: u32 = TIMER + 0x30;
    const INTR: u32 = TIMER + 0x34;
    const INTE: u32 = TIMER + 0x38;
    const INTF: u32 = TIMER + 0x3C;
    const INTS: u32 = TIMER + 0x40;

    const CLK_REF_CTRL: u32 = 0x4000_8030;
    const TICK: u32 = 0x4005_802C;

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "TIMER".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// An RP2040 whose reference clock is its 12 MHz crystal, with a tick
    /// every 12 cycles of it, which is a microsecond, and the timer out
    /// of reset.
    fn chip() -> Standalone {
        let mut chip = crate::tests::chip_with_xosc();
        chip.write(CLK_REF_CTRL, Size::Word, 2).unwrap();
        chip.write(TICK, Size::Word, 1 << 9 | 12).unwrap();
        crate::tests::release(&mut chip, "TIMER");
        chip
    }

    /// Run the chip for `us` microseconds.
    fn run(chip: &mut Standalone, us: u64) {
        let until = chip.now() + Time::from_us(us);
        chip.advance_to(until).unwrap();
    }

    /// The registers have their reset values once the timer is out of reset.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 551 to 565: every register
    /// resets to 0, but for DBGPAUSE, at offset 0x02c, whose DBG0 and DBG1,
    /// bits 1 and 2, reset to 1.
    #[test]
    fn the_timer_starts_at_zero_with_no_alarm_armed() {
        let mut chip = chip();
        for register in [TIMELR, TIMEHR, TIMERAWL, TIMERAWH, ARMED, PAUSE, INTR, INTE, INTF, INTS] {
            assert_eq!(chip.read(register, Size::Word), Ok(0), "{register:#x}");
        }
        for alarm in 0..4 {
            assert_eq!(chip.read(ALARM0 + 4 * alarm, Size::Word), Ok(0));
        }
        assert_eq!(chip.read(DBGPAUSE, Size::Word), Ok(0b110));
    }

    /// The counter counts the ticks of the watchdog's tick generator.
    ///
    /// Section 4.6.1: "A single 64-bit counter, incrementing once per
    /// microsecond", from "a one microsecond reference that is generated in the
    /// Watchdog". Section 4.7.2: the tick is clk_ref "divided internally", by
    /// CYCLES of TICK (table 571). Table 548: TIMERAWL, at offset 0x028, is a
    /// "Raw read from bits 31:0 of time".
    #[test]
    fn the_counter_counts_microseconds_from_a_tick_of_a_microsecond() {
        let mut chip = chip();
        run(&mut chip, 1000);
        assert_eq!(chip.read(TIMERAWL, Size::Word), Ok(1000));
        run(&mut chip, 234);
        assert_eq!(chip.read(TIMERAWL, Size::Word), Ok(1234));
        // Half as many cycles to a tick make the counter twice as fast.
        chip.write(TICK, Size::Word, 1 << 9 | 6).unwrap();
        run(&mut chip, 100);
        assert_eq!(chip.read(TIMERAWL, Size::Word), Ok(1434));
    }

    /// The counter stands still while the tick generator is stopped.
    ///
    /// Section 4.6.4: "The Watchdog tick (see Section 4.7.2. Tick generation)
    /// must be running for the timer to start counting." Table 571: ENABLE, bit
    /// 9 of TICK, is "start / stop tick generation".
    #[test]
    fn the_counter_stands_still_without_a_tick() {
        let mut chip = chip();
        run(&mut chip, 50);
        chip.write(TICK, Size::Word, 12).unwrap();
        run(&mut chip, 1000);
        assert_eq!(chip.read(TIMERAWL, Size::Word), Ok(50));
        chip.write(TICK, Size::Word, 1 << 9 | 12).unwrap();
        run(&mut chip, 10);
        assert_eq!(chip.read(TIMERAWL, Size::Word), Ok(60));
    }

    /// The timer cannot be read on a tick generator that is enabled with CYCLES
    /// of 0.
    ///
    /// Table 571: ENABLE of TICK resets to 1 and CYCLES to 0. The datasheet
    /// does not say what the generator does then.
    #[test]
    fn the_timer_on_the_tick_generator_as_it_is_after_reset_is_not_modelled() {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "TIMER");
        let what = unmodelled("the timer on a tick generator with CYCLES of 0");
        assert_eq!(chip.read(TIMERAWL, Size::Word), Err(what.clone()));
        assert_eq!(chip.write(ALARM0, Size::Word, 100), Err(what));
        // What does not need the time works.
        assert_eq!(chip.write(INTE, Size::Word, 1), Ok(()));
    }

    /// A write of the time sets the counter when its high half is written, and
    /// a read of the low half latches the high half.
    ///
    /// Section 4.6.2: the pairs "are used by accessing the lower register, L,
    /// followed by the higher register, H. In the read case, reading the L
    /// register latches the value in the H register". Table 548: TIMELW "writes
    /// do not get copied to time until timehw is written", and TIMERAWH is a
    /// raw read "(no side effects)".
    #[test]
    fn the_time_is_written_and_read_as_two_halves() {
        let mut chip = chip();
        chip.write(TIMELW, Size::Word, 0xFFFF_FFF0).unwrap();
        run(&mut chip, 5);
        assert_eq!(chip.read(TIMERAWL, Size::Word), Ok(5));
        chip.write(TIMEHW, Size::Word, 7).unwrap();
        assert_eq!(chip.read(TIMELR, Size::Word), Ok(0xFFFF_FFF0));
        // The low half wraps into the high half.
        run(&mut chip, 0x20);
        assert_eq!(chip.read(TIMERAWH, Size::Word), Ok(8));
        assert_eq!(chip.read(TIMERAWL, Size::Word), Ok(0x10));
        // The latched high half is that of the read of the low half.
        assert_eq!(chip.read(TIMEHR, Size::Word), Ok(7));
        assert_eq!(chip.read(TIMELR, Size::Word), Ok(0x10));
        assert_eq!(chip.read(TIMEHR, Size::Word), Ok(8));
    }

    /// An alarm is armed by writing its time, fires when the counter reaches
    /// it, and disarms itself.
    ///
    /// Section 4.6.3: "Writing the time to the ALARM register sets the ARMED
    /// bit as a side effect", and "Once the alarm has fired, the ARMED bit will
    /// be set to 0". Table 548: "the alarm fires when TIMER_ALARM0 == TIMELR".
    /// Table 562: ALARM_0 is bit 0 of INTR, and the others follow.
    #[test]
    fn an_alarm_fires_when_the_counter_reaches_its_time() {
        let mut chip = chip();
        chip.write(ALARM0, Size::Word, 100).unwrap();
        chip.write(ALARM0 + 8, Size::Word, 300).unwrap();
        assert_eq!(chip.read(ARMED, Size::Word), Ok(0b101));
        run(&mut chip, 99);
        assert_eq!(chip.read(INTR, Size::Word), Ok(0));
        run(&mut chip, 1);
        assert_eq!(chip.read(INTR, Size::Word), Ok(0b001));
        assert_eq!(chip.read(ARMED, Size::Word), Ok(0b100));
        run(&mut chip, 200);
        assert_eq!(chip.read(INTR, Size::Word), Ok(0b101));
        assert_eq!(chip.read(ARMED, Size::Word), Ok(0));
        assert_eq!(chip.read(ALARM0 + 8, Size::Word), Ok(300));
    }

    /// An alarm matches only the low half of the counter.
    ///
    /// Section 4.6.3: "The alarms match on the lower 32 bits of the 64-bit
    /// counter".
    #[test]
    fn an_alarm_before_the_low_half_fires_after_it_has_wrapped() {
        let mut chip = chip();
        chip.write(TIMELW, Size::Word, 0xFFFF_FF00).unwrap();
        chip.write(TIMEHW, Size::Word, 0).unwrap();
        chip.write(ALARM0, Size::Word, 0x10).unwrap();
        run(&mut chip, 0x10F);
        assert_eq!(chip.read(INTR, Size::Word), Ok(0));
        run(&mut chip, 1);
        assert_eq!(chip.read(INTR, Size::Word), Ok(1));
        assert_eq!(chip.read(TIMERAWH, Size::Word), Ok(1));
    }

    /// An alarm that is disarmed does not fire.
    ///
    /// Table 548: "writing ones here will disarm immediately without waiting to
    /// fire". Table 557: ARMED is bits 3 to 0, and write-to-clear.
    #[test]
    fn a_disarmed_alarm_does_not_fire() {
        let mut chip = chip();
        chip.write(ALARM0, Size::Word, 100).unwrap();
        chip.write(ALARM0 + 4, Size::Word, 100).unwrap();
        chip.write(ARMED, Size::Word, 0b01).unwrap();
        assert_eq!(chip.read(ARMED, Size::Word), Ok(0b10));
        run(&mut chip, 200);
        assert_eq!(chip.read(INTR, Size::Word), Ok(0b10));
    }

    /// An alarm that has fired requests its interrupt while that is enabled,
    /// until it is cleared.
    ///
    /// Section 4.6.3: "Enable the interrupt at the timer with a write to the
    /// appropriate alarm bit in INTE", and "To clear the latched interrupt,
    /// write a 1 to the appropriate bit in INTR". Table 81: TIMER_IRQ_0 to
    /// TIMER_IRQ_3 are interrupts 0 to 3. Tables 563 and 565: INTE is the
    /// "Interrupt Enable", and INTS the "Interrupt status after masking &
    /// forcing".
    #[test]
    fn a_fired_alarm_requests_its_interrupt_while_it_is_enabled() {
        let mut chip = chip();
        chip.write(INTE, Size::Word, 0b0100).unwrap();
        chip.write(ALARM0 + 4, Size::Word, 10).unwrap();
        chip.write(ALARM0 + 8, Size::Word, 10).unwrap();
        run(&mut chip, 20);
        assert_eq!(chip.read(INTR, Size::Word), Ok(0b0110));
        assert_eq!(chip.read(INTS, Size::Word), Ok(0b0100));
        let pending: Vec<bool> = (0..4).map(|irq| chip.cpu.scs.is_pending(IRQ0 + irq)).collect();
        assert_eq!(pending, [false, false, true, false]);
        chip.write(INTR, Size::Word, 0b0100).unwrap();
        assert_eq!(chip.read(INTR, Size::Word), Ok(0b0010));
        assert_eq!(chip.read(INTS, Size::Word), Ok(0));
    }

    /// The atomic clear of ARMED and INTR clears the alarms it names, and no
    /// others.
    ///
    /// Section 2.1.2: "Addr + 0x3000 : atomic bitmask clear on write". Tables
    /// 557 and 562: a write of 1 clears a bit.
    #[test]
    fn an_atomic_clear_disarms_and_clears_the_alarms_it_names() {
        let mut chip = chip();
        for alarm in 0..3 {
            chip.write(ALARM0 + 4 * alarm, Size::Word, 10).unwrap();
        }
        chip.write(ARMED + 0x3000, Size::Word, 0b001).unwrap();
        assert_eq!(chip.read(ARMED, Size::Word), Ok(0b110));
        run(&mut chip, 20);
        assert_eq!(chip.read(INTR, Size::Word), Ok(0b110));
        chip.write(INTR + 0x3000, Size::Word, 0b010).unwrap();
        assert_eq!(chip.read(INTR, Size::Word), Ok(0b100));
    }

    /// A forced interrupt is requested without an alarm.
    ///
    /// Table 564: INTF is the "Interrupt Force". Table 565: INTS is the status
    /// "after masking & forcing".
    #[test]
    fn a_forced_interrupt_is_requested_without_an_alarm() {
        let mut chip = chip();
        chip.write(INTF, Size::Word, 0b1000).unwrap();
        assert_eq!(chip.read(INTS, Size::Word), Ok(0b1000));
        assert_eq!(chip.read(INTR, Size::Word), Ok(0));
        run(&mut chip, 1);
        assert!(chip.cpu.scs.is_pending(IRQ0 + 3));
    }

    /// An armed alarm follows a change of the tick, sooner or later than
    /// before.
    ///
    /// Table 548: "the alarm fires when TIMER_ALARM0 == TIMELR", whatever the
    /// tick has been. Table 222: CLK_REF_DIV is at offset 0x34 of CLOCKS.
    #[test]
    fn an_armed_alarm_follows_a_change_of_the_tick() {
        for changes in [[(TICK, 1 << 9 | 2), (TICK, 1 << 9 | 12)], [(0x4000_8034, 2 << 8); 2]] {
            let mut chip = chip();
            chip.write(ALARM0, Size::Word, 100).unwrap();
            for (register, value) in changes {
                run(&mut chip, 10);
                chip.write(register, Size::Word, value).unwrap();
            }
            loop {
                let fired = chip.read(INTR, Size::Word).unwrap();
                let time = chip.read(TIMERAWL, Size::Word).unwrap();
                assert_eq!(fired != 0, time >= 100, "{time}");
                if fired != 0 {
                    break;
                }
                let next = chip.now() + Time::from_ns(500);
                chip.advance_to(next).unwrap();
            }
        }
    }

    /// An alarm waits while the tick does not run, and goes on with it.
    ///
    /// Table 541: bit 9 of TICK starts the generator.
    #[test]
    fn an_armed_alarm_waits_for_a_tick_that_is_stopped() {
        let mut chip = chip();
        chip.write(INTE, Size::Word, 1).unwrap();
        chip.write(ALARM0, Size::Word, 20).unwrap();
        chip.write(TICK, Size::Word, 6).unwrap();
        run(&mut chip, 100);
        assert_eq!(chip.read(INTR, Size::Word), Ok(0));
        chip.write(TICK, Size::Word, 1 << 9 | 6).unwrap();
        run(&mut chip, 25);
        // Before a read of a register, which has the timer look at the time.
        assert!(chip.cpu.scs.is_pending(IRQ0));
        assert_eq!(chip.read(INTR, Size::Word), Ok(1));
    }

    /// Pausing the timer is a fault, and the registers that only read cannot be
    /// written.
    ///
    /// Table 561: PAUSE, bit 0 of the register at offset 0x030, is "Set high to
    /// pause the timer". Tables 549 to 552, 558 and 559: TIMEHW and TIMELW are
    /// write-only, and TIMEHR, TIMELR, TIMERAWH and TIMERAWL read-only.
    #[test]
    fn pausing_the_timer_and_accesses_against_a_registers_type_are_not_modelled() {
        let mut chip = chip();
        assert_eq!(chip.write(PAUSE, Size::Word, 1), Err(unmodelled("pausing the timer")));
        assert_eq!(chip.write(PAUSE, Size::Word, 0), Ok(()));
        let read_only = unmodelled("a write to a read-only register");
        for register in [TIMEHR, TIMELR, TIMERAWH, TIMERAWL, INTS] {
            assert_eq!(chip.write(register, Size::Word, 0), Err(read_only.clone()));
        }
        let write_only = unmodelled("a read of a write-only register");
        for register in [TIMEHW, TIMELW] {
            assert_eq!(chip.read(register, Size::Word), Err(write_only.clone()));
        }
        // DBGPAUSE holds its two bits.
        chip.write(DBGPAUSE, Size::Word, 0xFFFF_FFFD).unwrap();
        assert_eq!(chip.read(DBGPAUSE, Size::Word), Ok(0b100));
    }

    /// A reset of the timer disarms its alarms and starts the counter at 0
    /// again.
    ///
    /// Table 203: TIMER is bit 21 of RESET, at 0x4000c000. Section 2.14.1: a
    /// peripheral in reset has its registers at their reset values.
    #[test]
    fn the_timer_counts_from_zero_again_after_a_reset() {
        let mut chip = chip();
        chip.write(INTE, Size::Word, 1).unwrap();
        chip.write(ALARM0, Size::Word, 5000).unwrap();
        run(&mut chip, 1000);
        chip.write(0x4000_C000 + 0x2000, Size::Word, 1 << 21).unwrap();
        run(&mut chip, 1000);
        chip.write(0x4000_C000 + 0x3000, Size::Word, 1 << 21).unwrap();
        run(&mut chip, 10);
        assert_eq!(chip.read(TIMERAWL, Size::Word), Ok(10));
        assert_eq!(chip.read(ARMED, Size::Word), Ok(0));
        assert_eq!(chip.read(INTE, Size::Word), Ok(0));
        // A reset of the chip does the same.
        chip.write(ALARM0, Size::Word, 5000).unwrap();
        assert_eq!(chip.reset(Reset::External), Ok(()));
        crate::tests::release(&mut chip, "TIMER");
        assert_eq!(chip.read(ARMED, Size::Word), Ok(0));
    }
}
