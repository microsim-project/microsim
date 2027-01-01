//! The watchdog: RP2040 datasheet section 4.7, and RP2350 datasheet section
//! 12.9. Sections are the RP2040's, but where they say so.
//!
//! "The watchdog is a countdown timer that can restart parts of the chip if it
//! reaches zero." The counter counts down by two at each tick of the tick
//! generator, on every revision (erratum RP2040-E1). It stands still while
//! ENABLE is clear.
//!
//! WDSEL of the [power-on state machine](crate::psm) chooses what a watchdog
//! reset resets: the blocks from the first one selected on. The model has the
//! resets from the ring oscillator, the crystal oscillator or the clock
//! generators on. The last is what the Pico SDK selects. All of them reset the
//! processors and every peripheral that RESETS holds. A block before the first
//! one keeps running as it is, so the oscillators can stay on. With nothing
//! selected, the RP2040's sets REASON and the chip goes on, as an RP2040 B1
//! does, but for a fault if WDSEL of [RESETS](crate::resets) is set. Any other
//! reset that leaves the clock generators alone is a fault, and so is one with
//! a divisor of `clk_ref` or `clk_sys`, as section 2.13.1 has "Clock dividers
//! which must keep on running" and does not say what that keeps.
//!
//! TIME of CTRL is to have "the current value" of the counter (section 4.7.3).
//! On the RP2040 B1 it always read as 0, and so it does here. The Pico SDK says
//! of it that it has "the last value set", "due to a h/w bug".
//!
//! The watchdog itself "is reset by rst_n_run", so all of its registers keep
//! what they hold over its own reset. The scratch registers, SCRATCH0 to
//! SCRATCH7, are there for that. The boot ROM looks in the last four for a
//! magic number that sends it to code elsewhere.
//!
//! TICK sets up the tick generator, which divides `clk_ref` down "to
//! generate a tick (nominally 1 μs)" (section 4.7.2) for the watchdog and
//! the timer. The generator is with the chip's clocks, in
//! [`Tree`](crate::clocks::Tree). A read of TICK is a fault, as the model
//! does not have its COUNT field, the generator's count within a tick.
//!
//! The RP2350's counts down by one at each tick of the generator that its
//! [TICKS](crate::ticks) has for it, so it has no TICK. A block that WDSEL
//! selects there has everything after it reset too, as the state machine
//! "restarts from a point selected by the PSM WDSEL register" (RP2350 section
//! 7.4.1). So what the Pico SDK selects, all but the oscillators, resets them
//! as well, for the cores' cold reset and the OTP come before them.
//!
//! That is a "WATCHDOG RESET PSM", which RP2350 section 7.3.1 has among the
//! chip-level resets that clear the scratch registers. Section 12.9.5 has them
//! "store information between soft resets", and the boot ROM finds its boot
//! vector there after such a reset (section 5.2.4), so here they keep what they
//! hold. The chip-level resets that WDSEL of POWMAN selects have no model.
//!
//! The PAUSE bits hold their value, as nothing here debugs the cores.
//!
//! The block is polled and has no `async` function, as its wait depends on the
//! clocks, and the chip polls it after each change of them.
// TODO: check on hardware what a LOAD of 0 does while the watchdog is enabled,
// and whether any of what was measured on the RP2040 is so on the RP2350.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Reset, WaitFor, WaitRequest};

use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{Tree, WATCHDOG_TICK, gates};
use crate::{Shared, ticks};

const CTRL: u32 = 0x000;
const LOAD: u32 = 0x004;
const REASON: u32 = 0x008;

/// SCRATCH0. The others follow, four bytes apart (table 566).
const SCRATCH0: u32 = 0x00C;

const TICK: u32 = 0x02C;
/// TICK (table 571): ENABLE, "start / stop tick generation", in bit 9, and
/// CYCLES, the "Total number of clk_tick cycles before the next tick", in bits
/// 8 to 0.
const TICK_ENABLE: u32 = 1 << 9;
const TICK_CYCLES: u32 = 0x1FF;

/// TRIGGER: "Trigger a watchdog reset" (table 567).
const TRIGGER: u32 = 1 << 31;
/// ENABLE: "When not enabled the watchdog timer is paused" (table 567).
const ENABLE: u32 = 1 << 30;
/// PAUSE_DBG1, PAUSE_DBG0 and PAUSE_JTAG, which reset to 1 (table 567).
const PAUSE: u32 = 0b111 << 24;
/// TIME in CTRL, and LOAD (tables 567 and 568).
const TIME: u32 = 0xFF_FFFF;

/// The bits of REASON (table 569).
const TIMER: u32 = 1 << 0;
const FORCE: u32 = 1 << 1;

/// What differs between the chips' watchdogs.
pub(crate) struct Variant {
    /// The registers the model implements. The others are faults.
    pub(crate) registers: &'static [Modelled],
    /// The tick generator that it counts the ticks of.
    generator: usize,
    /// It sets that up itself, in TICK.
    has_tick: bool,
    /// How much a tick takes off the counter.
    step: u32,
    /// It is known from a chip what it does where the datasheet does not say,
    /// or is wrong. TIME and LOAD read as 0. It does nothing if it is enabled
    /// with its counter at 0. If WDSEL of the state machine selects nothing, it
    /// fires and the chip goes on.
    measured: bool,
}

pub(crate) const RP2040: Variant = Variant {
    registers: REGISTERS,
    generator: WATCHDOG_TICK,
    has_tick: true,
    // Erratum RP2040-E1.
    step: 2,
    measured: true,
};

/// RP2350 datasheet section 12.9. "The maximum setting is 0xffffff which
/// corresponds to approximately 16 seconds" (table 1358), so a tick of a
/// microsecond takes off 1.
pub(crate) const RP2350: Variant = Variant {
    registers: REGISTERS.split_at(REGISTERS.len() - 1).0,
    generator: ticks::WATCHDOG,
    has_tick: false,
    step: 1,
    measured: false,
};

const UNDEFINED: &str = "the watchdog on a tick generator with CYCLES of 0";

/// The registers of the RP2040's, of which the RP2350's has all but the last.
const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(PAUSE) },
    // A read is a fault on the RP2350.
    Modelled { name: "LOAD", offset: LOAD, reset: None },
    Modelled { name: "REASON", offset: REASON, reset: Some(0) },
    Modelled { name: "SCRATCH0", offset: SCRATCH0, reset: Some(0) },
    Modelled { name: "SCRATCH1", offset: SCRATCH0 + 4, reset: Some(0) },
    Modelled { name: "SCRATCH2", offset: SCRATCH0 + 8, reset: Some(0) },
    Modelled { name: "SCRATCH3", offset: SCRATCH0 + 12, reset: Some(0) },
    Modelled { name: "SCRATCH4", offset: SCRATCH0 + 16, reset: Some(0) },
    Modelled { name: "SCRATCH5", offset: SCRATCH0 + 20, reset: Some(0) },
    Modelled { name: "SCRATCH6", offset: SCRATCH0 + 24, reset: Some(0) },
    Modelled { name: "SCRATCH7", offset: SCRATCH0 + 28, reset: Some(0) },
    // A read is a fault.
    Modelled { name: "TICK", offset: TICK, reset: None },
];

pub(crate) struct Watchdog {
    variant: &'static Variant,
    scratch: [u32; 8],
    /// ENABLE and the PAUSE bits of CTRL.
    ctrl: u32,
    reason: u32,
    /// What the counter had at the tick `since`, or has while ENABLE is clear.
    /// An enabled counter at 0 has fired, and stays there.
    count: u32,
    /// The count of the tick generator from which the counter counts.
    since: u64,
    /// The clocks that the watchdog's reset leaves, once it has fired.
    leaves: Option<Tree>,
    /// The cycle that the chip is to poll the block at.
    waits: Option<u64>,
    /// How often the system clock had changed when the block last asked for a
    /// poll at its next change.
    clock_waits: Option<usize>,
    waker: Option<Waker>,
}

impl Watchdog {
    pub(crate) fn new(variant: &'static Variant) -> Watchdog {
        Watchdog {
            variant,
            scratch: [0; 8],
            ctrl: PAUSE,
            reason: 0,
            count: 0,
            since: 0,
            leaves: None,
            waits: None,
            clock_waits: None,
            waker: None,
        }
    }

    fn scratch(&mut self, offset: u32) -> Result<&mut u32, Refused> {
        let register = offset.checked_sub(SCRATCH0).ok_or(Refused::NoModel)? / 4;
        self.scratch.get_mut(register as usize).ok_or(Refused::NoModel)
    }

    /// Whether the counter counts, if the tick generator runs.
    fn counts(&self) -> bool {
        self.ctrl & ENABLE != 0 && self.count != 0
    }

    /// The counter at `cx.cycle`.
    fn time(&self, cx: &BusCx) -> Result<u32, Refused> {
        if !self.counts() {
            return Ok(self.count);
        }
        let (clocks, now) = (&cx.shared::<Shared>().clocks, cx.clock.time_of_edge(cx.cycle));
        if !clocks.tick_defined(self.variant.generator, now) {
            return Err(Refused::Unmodelled(UNDEFINED));
        }
        let ticks = clocks.tick_count(self.variant.generator, now) - self.since;
        Ok(u64::from(self.count).saturating_sub(ticks * u64::from(self.variant.step)) as u32)
    }

    /// Have the counter go on from `count` at `cx.cycle`.
    fn count_from(&mut self, count: u32, cx: &BusCx) -> Result<(), Refused> {
        if self.ctrl & ENABLE != 0 && count == 0 && !self.variant.measured {
            return Err(Refused::Unmodelled("a watchdog that is enabled with its counter at 0"));
        }
        self.count = count;
        let now = cx.clock.time_of_edge(cx.cycle);
        self.since = cx.shared::<Shared>().clocks.tick_count(self.variant.generator, now);
        self.time(cx).map(drop)
    }

    /// Reset what the PSM's WDSEL selects, for `reason`: "Logs the reason for
    /// the last reset" (table 569).
    fn fire(&mut self, reason: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if self.variant.measured && !cx.shared::<Shared>().watchdog_resets.any {
            if cx.shared::<Shared>().resets_wdsel != 0 {
                let what = "a watchdog reset of what WDSEL of RESETS selects alone";
                return Err(Refused::Unmodelled(what));
            }
            (self.reason, self.count) = (reason, 0);
            return Ok(());
        }
        let (shared, now) = (cx.shared::<Shared>(), cx.clock.time_of_edge(cx.cycle));
        let leaves = shared.clocks.after_watchdog(shared.watchdog_resets, now);
        self.leaves = Some(leaves.map_err(Refused::Unmodelled)?);
        self.reason = reason;
        self.count = 0;
        cx.hold_in_reset(Reset::Watchdog);
        Ok(())
    }

    /// Fire if the counter has reached 0 by `cx.cycle`.
    fn expire(&mut self, cx: &mut BusCx) -> Result<(), Refused> {
        match self.counts() && self.time(cx)? == 0 {
            true => self.fire(TIMER, cx),
            false => Ok(()),
        }
    }

    /// The cycle at which the counter reaches 0, if the tick generator runs.
    fn expires_at(&self, cx: &BusCx) -> Option<u64> {
        if !self.counts() {
            return None;
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let tick = self.since + u64::from(self.count.div_ceil(self.variant.step));
        let at = cx.shared::<Shared>().clocks.time_of_tick(self.variant.generator, tick, now)?;
        Some(cx.clock.edge_at_or_after(at))
    }
}

impl Block for Watchdog {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CTRL if self.variant.measured => Ok(self.ctrl),
            CTRL => Ok(self.ctrl | self.time(cx)?),
            // Type WF in table 568, which does not say what a read gives.
            LOAD if self.variant.measured => Ok(0),
            LOAD => Err(Refused::Unmodelled("a read of a write-only register")),
            REASON => Ok(self.reason),
            TICK if self.variant.has_tick => {
                Err(Refused::Unmodelled("a read of TICK, whose COUNT is the running count"))
            }
            _ => Ok(*self.scratch(offset)?),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.expire(cx)?;
        match offset {
            CTRL => {
                let (time, old) = (self.time(cx)?, self.ctrl);
                self.ctrl = value & (ENABLE | PAUSE);
                if (old ^ self.ctrl) & ENABLE != 0 {
                    self.count_from(time, cx)?;
                }
                match value & TRIGGER != 0 {
                    true => self.fire(FORCE, cx),
                    false => Ok(()),
                }
            }
            LOAD if value & TIME == 0 && self.ctrl & ENABLE != 0 => {
                Err(Refused::Unmodelled("a LOAD of 0 while the watchdog is enabled"))
            }
            LOAD => self.count_from(value & TIME, cx),
            REASON => Err(Refused::Unmodelled("a write to a read-only register")),
            TICK if self.variant.has_tick => {
                let (enabled, cycles) = (value & TICK_ENABLE != 0, value & TICK_CYCLES);
                let clocks = &cx.shared::<Shared>().clocks;
                clocks.with_tick(WATCHDOG_TICK, enabled, cycles).set(cx)?;
                self.time(cx).map(drop)
            }
            _ => {
                *self.scratch(offset)? = value;
                Ok(())
            }
        }
    }

    /// RESETS has no reset for the watchdog (table 203).
    fn reset(&mut self) {}

    /// RUN and power-on "will reset the scratch registers" (section 4.7.4).
    /// They keep "information between soft resets of the chip".
    ///
    /// After a reset by the watchdog the clocks are as it leaves them.
    fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        // The chip has forgotten the waits.
        (self.waits, self.clock_waits) = (None, None);
        if matches!(cause, Reset::PowerOn | Reset::External) {
            *self = Watchdog { waker: self.waker.take(), ..Watchdog::new(self.variant) };
        }
        if let Some(clocks) = self.leaves.take() {
            clocks.set(cx).unwrap_or_else(|_| unreachable!("clk_sys runs from the oscillator"));
        }
    }

    /// The chip polls the block after each change of the clocks too, which
    /// moves the cycle at which the counter reaches 0.
    fn poll(&mut self, cx: &mut BusCx) {
        let gate = gates::of_registers("WATCHDOG");
        if self.counts() && !cx.shared::<Shared>().clocks.gates.has(gate) {
            let what = "the watchdog without its clock while it is enabled";
            return cx.fault(PeripheralFault::Unmodelled { what });
        }
        if let Err(Refused::Unmodelled(what)) = self.expire(cx) {
            return cx.fault(PeripheralFault::Unmodelled { what });
        }
        let at = self.expires_at(cx);
        let Some(waker) = &self.waker else { return };
        // The edges after a change of the system clock fall at other times.
        let changes = cx.clock.changes();
        if at.is_some() && self.clock_waits != Some(changes) {
            cx.wait(WaitRequest::Wait(1, WaitFor::Clock, waker.clone()));
            self.clock_waits = Some(changes);
        }
        // A wait whose cycle has come is over.
        let waits = self.waits.filter(|&cycle| cycle > cx.cycle);
        if at == waits {
            return;
        }
        if let Some(cycle) = waits {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
        }
        if let Some(cycle) = at {
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
        self.waits = at;
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::Time;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::in_u1;

    const WATCHDOG: u32 = 0x4005_8000;
    const CTRL: u32 = WATCHDOG;
    const LOAD: u32 = WATCHDOG + 0x04;
    const REASON: u32 = WATCHDOG + 0x08;
    const SCRATCH0: u32 = WATCHDOG + 0x0C;
    const TICK: u32 = WATCHDOG + 0x2C;

    const CLK_REF_CTRL: u32 = 0x4000_8030;
    const CLK_SYS_DIV: u32 = 0x4000_8040;
    const RESET: u32 = 0x4000_C000;
    /// WDSEL of the power-on state machine.
    const WDSEL: u32 = 0x4001_0008;
    const XOSC_STATUS: u32 = 0x4002_4004;
    const ROSC_DIV: u32 = 0x4006_0010;
    const CHIP_RESET: u32 = 0x4006_4008;

    const ENABLE: u32 = 1 << 30;
    /// What the Pico SDK selects: "everything apart from ROSC and XOSC"
    /// (section 4.7.5.1).
    const SDK: u32 = 0x1_FFFC;

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "WATCHDOG".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// An RP2040 whose reference clock is its 12 MHz crystal, with a tick every
    /// 12 cycles of it, which is a microsecond.
    fn chip() -> Standalone {
        let mut chip = crate::tests::chip_with_xosc();
        chip.write(CLK_REF_CTRL, Size::Word, 2).unwrap();
        chip.write(TICK, Size::Word, 1 << 9 | 12).unwrap();
        chip
    }

    /// A [`chip`] of `revision`, whose tick comes from its ring oscillator,
    /// every 13 cycles or 2 us.
    fn chip_of(revision: &str) -> Standalone {
        // nop, and a branch back to it.
        let rom = crate::tests::rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
        let config = crate::tests::config(&rom).revision(revision).unwrap();
        let mut chip = Standalone::new(config).unwrap();
        chip.write(TICK, Size::Word, 1 << 9 | 13).unwrap();
        chip
    }

    /// Have the watchdog count down from `load`, and reset what the Pico SDK
    /// has it reset.
    fn enable(chip: &mut Standalone, load: u32) {
        chip.write(WDSEL, Size::Word, SDK).unwrap();
        chip.write(LOAD, Size::Word, load).unwrap();
        chip.write(CTRL, Size::Word, ENABLE).unwrap();
    }

    /// Run the chip for `us` microseconds.
    fn run(chip: &mut Standalone, us: u64) {
        let until = chip.now() + Time::from_us(us);
        chip.advance_to(until).unwrap();
    }

    /// A scratch register holds what is written to it.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 570: SCRATCH0 to SCRATCH7, at
    /// offsets 0x00c to 0x028, can be read and written and reset to 0.
    #[test]
    fn a_scratch_register_holds_what_is_written() {
        let mut chip = crate::tests::chip();
        for register in 0..8 {
            let address = WATCHDOG + 0x0C + 4 * register;
            assert_eq!(chip.read(address, Size::Word), Ok(0), "SCRATCH{register}");
            chip.write(address, Size::Word, 0xB007_C0D3 + register).unwrap();
        }
        for register in 0..8 {
            let address = WATCHDOG + 0x0C + 4 * register;
            assert_eq!(chip.read(address, Size::Word), Ok(0xB007_C0D3 + register));
        }
    }

    /// The tick generator takes the setting written to TICK.
    ///
    /// Table 571: ENABLE is bit 9 of TICK, at offset 0x02c, and CYCLES bits 8
    /// to 0. Section 4.7.2: the tick is "nominally 1 μs", so with clk_ref from
    /// a 12 MHz crystal it takes 12 cycles.
    #[test]
    fn the_tick_generator_takes_its_setting() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(WATCHDOG + 0x2C, Size::Word, 1 << 9 | 12), Ok(()));
    }

    /// A read of TICK is a fault, as the model does not have the count within a
    /// tick.
    ///
    /// Table 571: COUNT, bits 19 to 11 of TICK, is "the remaining number
    /// clk_tick cycles before the next tick is generated", and RUNNING is bit
    /// 10. Their reset values are "undef".
    #[test]
    fn the_tick_generators_running_count_is_not_modelled() {
        let mut chip = crate::tests::chip();
        let what = "a read of TICK, whose COUNT is the running count";
        assert_eq!(
            chip.read(WATCHDOG + 0x2C, Size::Word),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "WATCHDOG".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
    }

    /// CTRL and REASON have their reset values, and LOAD reads as 0.
    ///
    /// Tables 567 to 569: the PAUSE bits, 26 to 24 of CTRL, reset to 1, and the
    /// rest of CTRL and REASON to 0. LOAD has the type WF, and the datasheet
    /// does not say what a read of it gives. It was 0 on an RP2040 B1.
    #[test]
    fn the_watchdog_starts_paused_with_no_reason() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0x0700_0000));
        assert_eq!(chip.read(REASON, Size::Word), Ok(0));
        chip.write(LOAD, Size::Word, 0x1234).unwrap();
        assert_eq!(chip.read(LOAD, Size::Word), Ok(0));
    }

    /// TIME of CTRL reads as 0, with the counter stopped and while it counts.
    ///
    /// Section 4.7.3 says otherwise: "The current value can be seen in
    /// CTRL.TIME". On an RP2040 B1 it was 0 in every read, before and after a
    /// LOAD and while the watchdog counted.
    #[test]
    fn time_reads_as_0() {
        let mut chip = chip();
        chip.write(LOAD, Size::Word, 2000).unwrap();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0x0700_0000));
        chip.write(CTRL, Size::Word, ENABLE).unwrap();
        run(&mut chip, 100);
        assert_eq!(chip.read(CTRL, Size::Word), Ok(ENABLE));
    }

    /// The counter counts down by two at each tick while it is enabled, and
    /// keeps its value while it is not.
    ///
    /// Section B.6.1, RP2040-E1: "the counter is decremented twice per tick,
    /// instead of once per tick", on B0, B1 and B2. Table 567: "When not
    /// enabled the watchdog timer is paused". On an RP2040 B1, a LOAD of 1000
    /// fired after 500 ticks.
    #[test]
    fn the_counter_loses_two_at_each_tick_while_it_is_enabled() {
        for revision in ["B0", "B1", "B2"] {
            let mut chip = chip_of(revision);
            chip.write(LOAD, Size::Word, 0xFF00_0000 | 1000).unwrap();
            run(&mut chip, 50);
            // A tick is 2 us, so 500 of them are a millisecond.
            chip.write(CTRL, Size::Word, ENABLE).unwrap();
            run(&mut chip, 100);
            chip.write(CTRL, Size::Word, 0).unwrap();
            run(&mut chip, 2000);
            chip.write(CTRL, Size::Word, ENABLE).unwrap();
            run(&mut chip, 896);
            assert_eq!(chip.read(REASON, Size::Word), Ok(0), "{revision}");
            run(&mut chip, 8);
            assert_eq!(chip.read(REASON, Size::Word), Ok(1), "{revision}");
        }
    }

    /// The watchdog resets the chip once its counter reaches 0, and says so in
    /// REASON.
    ///
    /// Section 4.7.1: it "can restart parts of the chip if it reaches zero".
    /// Section 4.7: LOAD "corresponds to" half as many ticks (table 566). Table
    /// 569: TIMER is bit 0 of REASON. Section 2.14: every peripheral is held in
    /// reset again. Section 2.13.2: the CHIP_RESET register "is not affected by
    /// reset coming from the power-on state machine", so HAD_POR, bit 8, stays.
    #[test]
    fn the_watchdog_resets_the_chip_when_its_counter_reaches_zero() {
        let mut chip = chip();
        crate::tests::release(&mut chip, "PADS_BANK0");
        enable(&mut chip, 2 * 100);
        run(&mut chip, 98);
        assert_eq!(chip.chip.last_reset(), None);
        assert_ne!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF));
        run(&mut chip, 4);
        assert_eq!(chip.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Watchdog));
        assert!(!chip.chip.held_in_reset());
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF));
        assert_eq!(chip.read(REASON, Size::Word), Ok(1));
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }

    /// An odd LOAD takes the tick in which the counter passes 0.
    ///
    /// Section B.6.1: the counter is decremented twice per tick.
    #[test]
    fn an_odd_counter_reaches_zero_within_its_last_tick() {
        for (load, us) in [(199, 100), (200, 100), (201, 101)] {
            let mut chip = chip();
            let start = chip.now();
            enable(&mut chip, load);
            run(&mut chip, 200);
            let (_, cycle) = chip.chip.last_reset().unwrap();
            let after = chip.time_of_cycle(cycle) - start;
            // The first tick may come at once.
            assert!(after <= Time::from_us(us) && after > Time::from_us(us - 2), "{after:?}");
        }
    }

    /// A write of LOAD in time keeps the watchdog from firing.
    ///
    /// Section 4.7.1: "The programmer must periodically write a value to the
    /// watchdog to stop it from reaching zero."
    #[test]
    fn a_counter_that_is_loaded_in_time_does_not_fire() {
        let mut chip = chip();
        enable(&mut chip, 200);
        for _ in 0..5 {
            run(&mut chip, 90);
            chip.write(LOAD, Size::Word, 200).unwrap();
        }
        assert_eq!(chip.chip.last_reset(), None);
        run(&mut chip, 110);
        assert!(chip.chip.last_reset().is_some());
    }

    /// TRIGGER resets the chip at once, whether the counter is enabled or not.
    ///
    /// Table 567: TRIGGER, bit 31 of CTRL, is "Trigger a watchdog reset". Table
    /// 569: FORCE is bit 1 of REASON.
    #[test]
    fn a_trigger_resets_the_chip_at_once() {
        let mut chip = chip();
        chip.write(WDSEL, Size::Word, SDK).unwrap();
        // At the alias for the atomic set, as the Pico SDK does.
        chip.write(CTRL + 0x2000, Size::Word, 1 << 31).unwrap();
        run(&mut chip, 2);
        assert_eq!(chip.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Watchdog));
        assert_eq!(chip.read(REASON, Size::Word), Ok(2));
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0x0700_0000));
    }

    /// The watchdog's registers and those of the power-on state machine keep
    /// their values over a watchdog reset, and lose them at one by RUN. The
    /// watchdog does not fire again.
    ///
    /// Section 4.7.1: "The watchdog is reset by rst_n_run". Section 4.7.4: the
    /// scratch registers "store information between soft resets of the chip".
    /// Section 2.13.1: the power-on state machine is "taken out of reset when
    /// the Chip-Level Reset subsystem confirms" the supply and RUN. Table 569:
    /// "Both bits are zero for the case of a hardware reset."
    #[test]
    fn the_watchdogs_registers_outlast_its_own_reset() {
        let mut chip = chip();
        chip.write(SCRATCH0, Size::Word, 0x1234_5678).unwrap();
        enable(&mut chip, 200);
        run(&mut chip, 1000);
        let (_, cycle) = chip.chip.last_reset().unwrap();
        assert!(chip.time_of_cycle(cycle) + Time::from_us(800) < chip.now(), "it fires once");
        assert_eq!(chip.read(SCRATCH0, Size::Word), Ok(0x1234_5678));
        assert_eq!(chip.read(CTRL, Size::Word), Ok(ENABLE));
        assert_eq!(chip.read(WDSEL, Size::Word), Ok(SDK));
        chip.reset(Reset::External).unwrap();
        for (register, value) in [(SCRATCH0, 0), (CTRL, 0x0700_0000), (REASON, 0), (WDSEL, 0)] {
            assert_eq!(chip.read(register, Size::Word), Ok(value), "{register:#x}");
        }
    }

    /// An oscillator that WDSEL does not select runs on over the reset, and the
    /// chip starts from the ring oscillator as it is then. One that WDSEL
    /// selects is as after power-on, and so is one after it.
    ///
    /// Section 2.13.4: "if a peripheral in the power-on state machine has the
    /// WDSEL bit set, every peripheral after it in the power-on sequence will
    /// also be reset". Section 2.13.2: the ring oscillator comes first, the
    /// crystal oscillator second and the clock generators third, and "clk_ref
    /// is running from the ring oscillator".
    #[test]
    fn an_oscillator_that_is_not_selected_runs_on() {
        for (wdsel, rosc_runs_on, xosc_runs_on) in [
            (SDK, true, true),
            (SDK | 1 << 1, true, false),
            (1 << 2, true, true),
            (1, false, false),
        ] {
            let mut chip = chip();
            // The ring oscillator divided by 8, and not by 16.
            chip.write(ROSC_DIV, Size::Word, 0xAA0 + 8).unwrap();
            chip.write(WDSEL, Size::Word, wdsel).unwrap();
            chip.write(CTRL, Size::Word, 1 << 31).unwrap();
            run(&mut chip, 2);
            let hz = if rosc_runs_on { 13_000_000 } else { 6_500_000 };
            let cycles = chip.cycles();
            let second = chip.time_of_cycle(cycles + hz) - chip.time_of_cycle(cycles);
            assert_eq!(second, Time::from_ms(1000), "{wdsel:#x}");
            let div = if rosc_runs_on { 0xAA8 } else { 0xAA0 + 16 };
            assert_eq!(chip.read(ROSC_DIV, Size::Word), Ok(div), "{wdsel:#x}");
            // STABLE is bit 31 of the XOSC's STATUS (table 255).
            let stable = chip.read(XOSC_STATUS, Size::Word).unwrap() >> 31 == 1;
            assert_eq!(stable, xosc_runs_on, "{wdsel:#x}");
            assert_eq!(chip.read(CLK_REF_CTRL, Size::Word), Ok(0), "{wdsel:#x}");
        }
    }

    /// The counter follows a change of the tick and of the system clock.
    ///
    /// Section 4.7.2: the tick is clk_ref, divided by CYCLES of TICK.
    #[test]
    fn the_counter_follows_a_change_of_the_clocks() {
        let mut chip = chip();
        enable(&mut chip, 2 * 1000);
        run(&mut chip, 100);
        // Half as many cycles to a tick: 900 ticks take 450 us.
        chip.write(TICK, Size::Word, 1 << 9 | 6).unwrap();
        run(&mut chip, 100);
        // clk_ref, and clk_sys with it, from the ring oscillator at 6.5 MHz:
        // 700 ticks of 6 cycles take 646 us.
        chip.write(CLK_REF_CTRL, Size::Word, 0).unwrap();
        run(&mut chip, 640);
        assert_eq!(chip.chip.last_reset(), None);
        run(&mut chip, 10);
        assert!(chip.chip.last_reset().is_some());
    }

    /// The counter stands still while the tick generator is stopped.
    ///
    /// Table 571: ENABLE, bit 9 of TICK, is "start / stop tick generation".
    #[test]
    fn the_counter_stands_still_without_a_tick() {
        let mut chip = chip();
        enable(&mut chip, 200);
        run(&mut chip, 50);
        chip.write(TICK, Size::Word, 12).unwrap();
        run(&mut chip, 1000);
        assert_eq!(chip.chip.last_reset(), None);
        chip.write(TICK, Size::Word, 1 << 9 | 12).unwrap();
        run(&mut chip, 60);
        assert!(chip.chip.last_reset().is_some());
    }

    /// The watchdog on a tick generator that is enabled with CYCLES of 0, as
    /// after reset (table 571), and a LOAD of 0 while it is enabled are faults,
    /// as the datasheet does not say what they do.
    #[test]
    fn a_watchdog_whose_time_is_not_defined_is_not_modelled() {
        let mut chip = crate::tests::chip();
        chip.write(LOAD, Size::Word, 100).unwrap();
        let what = "the watchdog on a tick generator with CYCLES of 0";
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE), Err(unmodelled(what)));
        let mut chip = self::chip();
        enable(&mut chip, 100);
        let what = "a LOAD of 0 while the watchdog is enabled";
        assert_eq!(chip.write(LOAD, Size::Word, 0), Err(unmodelled(what)));
    }

    /// One that is enabled with its counter at 0 does not fire. The datasheet
    /// does not say so: an RP2040 B1 had nothing new in REASON 10 us later.
    #[test]
    fn a_watchdog_enabled_at_0_does_not_fire() {
        let mut chip = chip();
        enable(&mut chip, 0);
        run(&mut chip, 100);
        assert_eq!(chip.read(REASON, Size::Word), Ok(0));
        assert_eq!(chip.chip.last_reset(), None);
    }

    /// With nothing in WDSEL the watchdog fires, and the chip goes on.
    ///
    /// Table 200: WDSEL resets to 0. Table 569: TIMER is bit 0 of REASON, and
    /// FORCE bit 1. An RP2040 B1 set each, and the later one alone stayed set.
    #[test]
    fn with_nothing_selected_the_chip_goes_on() {
        let mut chip = chip();
        chip.write(LOAD, Size::Word, 200).unwrap();
        chip.write(CTRL, Size::Word, ENABLE).unwrap();
        run(&mut chip, 90);
        assert_eq!(chip.read(REASON, Size::Word), Ok(0));
        run(&mut chip, 20);
        assert_eq!(chip.read(REASON, Size::Word), Ok(1));
        assert_eq!(chip.read(CTRL, Size::Word), Ok(ENABLE));
        chip.write(CTRL, Size::Word, ENABLE | 1 << 31).unwrap();
        assert_eq!(chip.read(REASON, Size::Word), Ok(2));
        assert_eq!(chip.chip.last_reset(), None);
    }

    /// WDSEL of RESETS is a fault then. On an RP2040 B1 it had the watchdog
    /// reset its peripherals alone, for a moment: RESET was 0 after a TRIGGER,
    /// and a slice's TOP had its reset value.
    ///
    /// Table 204: WDSEL, at offset 0x004, with a bit for each.
    #[test]
    fn a_reset_of_what_wdsel_of_resets_selects_alone_is_not_modelled() {
        let mut chip = chip();
        chip.write(RESET + 4, Size::Word, 1 << 14).unwrap();
        let what = "a watchdog reset of what WDSEL of RESETS selects alone";
        assert_eq!(chip.write(CTRL, Size::Word, 1 << 31), Err(unmodelled(what)));
    }

    /// A watchdog reset is a fault if it resets blocks but leaves the clock
    /// generators alone, or comes while one that keeps running has a divisor.
    ///
    /// Section 2.13.1: "Clock dividers which must keep on running" are not
    /// reset with the power-on state machine.
    #[test]
    fn a_reset_that_leaves_the_clocks_alone_is_not_modelled() {
        let what = "a watchdog reset for which WDSEL of the PSM leaves the clock generators \
                    or RESETS alone";
        for wdsel in [1 << 3, 1 << 15] {
            let mut chip = chip();
            chip.write(WDSEL, Size::Word, wdsel).unwrap();
            assert_eq!(chip.write(CTRL, Size::Word, 1 << 31), Err(unmodelled(what)));
        }
        let mut chip = chip();
        chip.write(WDSEL, Size::Word, 1 << 15).unwrap();
        chip.write(LOAD, Size::Word, 20).unwrap();
        chip.write(CTRL, Size::Word, ENABLE).unwrap();
        let until = chip.now() + Time::from_us(20);
        assert_eq!(chip.advance_to(until), Err(unmodelled(what)));

        let mut chip = self::chip();
        chip.write(CLK_SYS_DIV, Size::Word, 2 << 8).unwrap();
        chip.write(WDSEL, Size::Word, SDK).unwrap();
        let what = "a watchdog reset while clk_ref or clk_sys has a divisor";
        assert_eq!(chip.write(CTRL, Size::Word, 1 << 31), Err(unmodelled(what)));
    }
}
