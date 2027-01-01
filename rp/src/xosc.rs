//! The crystal oscillator: RP2040 datasheet section 2.16, and RP2350 datasheet
//! section 8.2. Sections and tables are the RP2040's where nothing else is
//! said.
//!
//! The crystal is a part of the board, between XIN and XOUT. "The XOSC is
//! disabled on chip startup" (section 2.16.2). When the firmware enables it, it
//! looks for the crystal with [`crystal_circuit`], and takes its frequency from
//! it. A circuit that is not a crystal's faults, and so does a crystal outside
//! the range that FREQ_RANGE selects, naming the part. What changes on the
//! board while the oscillator is enabled is not looked at.
//!
//! STABLE of STATUS is set after the delay of STARTUP, counted in periods of
//! the crystal. A real crystal takes its own time to start, "of the order of a
//! few milliseconds", and has no periods to count before that. So the delay
//! comes after the start-up time of a crystal that gives one. An RP2040 B1 on a
//! Raspberry Pi Pico took 5.2 ms with a delay of 1 ms, and 1 ms with a crystal
//! that still swung.
//!
//! The load capacitors and the damping resistor are not checked.
//!
//! A clock on XIN takes the place of the crystal: "XIN can also be used as a
//! single-ended CMOS clock input, with XOUT disconnected" (section 1.4.2).
//! While the oscillator is disabled, the clock is its output, up to 50 MHz, and
//! STATUS stays 0. If the firmware enables the oscillator all the same, STABLE
//! is set once the clock has made the periods of the delay. The clock has to be
//! in the range that CTRL selects then. See
//! [`crate::clocks::inputs`].
//!
//! The datasheets do not define the reset values of CTRL and STARTUP. On the
//! RP2350, reading one before the firmware has written it is a fault, as is
//! enabling the oscillator before STARTUP is written. The RP2040 has the values
//! of an RP2040 B1.
//!
//! That chip also decides what STATUS reads on the RP2040: FREQ_RANGE is 1, and
//! ENABLED is clear while the crystal starts.
//!
//! An invalid ENABLE "will enable the oscillator" too (table 260), and sets
//! BADWRITE. The Pico SDK enables it so, by selecting the range alone, and
//! writes STARTUP only then. The delay counts from that write here, and STATUS
//! faults before it. After a reset by the watchdog that leaves the oscillator
//! on, the SDK writes both again. STARTUP then has the same value already, and
//! the oscillator stays stable.
//!
//! On the RP2350, "An invalid setting will retain the previous value" (table
//! 631) of ENABLE and of FREQ_RANGE, and sets BADWRITE too. STATUS has the
//! range there, and reading it before one is selected is a fault.
//!
//! DORMANT of the RP2040 stops the oscillator, and the chip with it, until
//! something wakes them: see [`crate::clocks::dormant`]. Reading it is a fault,
//! as its value is not defined.
//!
//! Not modelled, and faults: enabling the oscillator on a board without a
//! crystal or a clock, enabling or disabling it while something runs from it,
//! another range while it is enabled, an invalid FREQ_RANGE other than 0 on the
//! RP2040, the RP2350's dormant mode and the counter.
// TODO: check on hardware from when the delay counts if STARTUP is changed with
// the oscillator enabled, and whether ENABLED is set before STABLE, once the
// crystal swings. On an RP2040 B1 it was clear for the first 0.2 ms of 5.2.

use std::ops::RangeInclusive;

use microsim_core::chip::oscillator::crystal_circuit;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::dormant::{self, Oscillator};
use crate::clocks::{self, Pll, inputs};

const CTRL: u32 = 0x000;
const STATUS: u32 = 0x004;
const DORMANT: u32 = 0x008;
const STARTUP: u32 = 0x00C;

/// ENABLE, bits 23 to 12 of CTRL: 0xfab (4011) is ENABLE and 0xd1e (3358)
/// DISABLE (table 260).
const ENABLE: u32 = 0xFAB << 12;
const DISABLE: u32 = 0xD1E << 12;
/// FREQ_RANGE, bits 11 to 0 of CTRL: 0xaa0 (2720) is 1_15MHZ. The RP2350's
/// other ranges follow.
const RANGE_1_15MHZ: u32 = 0xAA0;

/// STABLE: "Oscillator is running and stable" (table 261).
const STABLE: u32 = 1 << 31;
/// ENABLED: "Oscillator is enabled but not necessarily running and
/// stable".
const ENABLED: u32 = 1 << 12;
/// BADWRITE: "An invalid value has been written to CTRL_ENABLE or
/// CTRL_FREQ_RANGE", cleared by writing 1.
const BADWRITE: u32 = 1 << 24;

/// X4: "Multiplies the startup_delay by 4" (table 263).
const X4: u32 = 1 << 20;
/// DELAY: "in multiples of 256*xtal_period".
const DELAY: u32 = 0x3FFF;

/// What an RP2040 B1 read from CTRL and STARTUP before firmware had written
/// them. Tables 260 and 263 have "undef" for their fields.
const RP2040_CTRL_RESET: u32 = DISABLE | 0xFA5;
const RP2040_STARTUP_RESET: u32 = 0xC4;
/// What it always read from FREQ_RANGE of STATUS, which "always reads 0" by
/// table 261.
const RP2040_RANGE: u32 = 1;

/// The registers of the RP2040's that the model implements. The others are
/// faults.
pub(crate) const RP2040_REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(RP2040_CTRL_RESET) },
    Modelled { name: "STATUS", offset: STATUS, reset: Some(RP2040_RANGE) },
    Modelled { name: "DORMANT", offset: DORMANT, reset: None },
    Modelled { name: "STARTUP", offset: STARTUP, reset: Some(RP2040_STARTUP_RESET) },
];

/// Those of the RP2350's.
pub(crate) const RP2350_REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: None },
    Modelled { name: "STATUS", offset: STATUS, reset: Some(0) },
    Modelled { name: "STARTUP", offset: STARTUP, reset: None },
];

/// The crystal oscillator of a chip.
pub(crate) struct Variant {
    /// The crystals of each FREQ_RANGE, from [`RANGE_1_15MHZ`] on.
    ranges: &'static [RangeInclusive<u64>],
    /// The faults of a crystal and of a clock on XIN outside the range.
    outside: [&'static str; 2],
    /// An invalid ENABLE or FREQ_RANGE leaves what is in force, and STATUS has
    /// the range.
    keeps_invalid: bool,
    /// The DORMANT state has a model.
    goes_dormant: bool,
    /// CTRL and STARTUP after reset, if they are known.
    resets: [Option<u32>; 2],
}

/// The crystals of the RP2040: "1 MHz to 15 MHz crystals" (its datasheet,
/// section 2.16.1).
pub(crate) const RP2040_CRYSTAL_HZ: RangeInclusive<u64> = 1_000_000..=15_000_000;

/// Table 260.
pub(crate) static RP2040: Variant = Variant {
    ranges: &[RP2040_CRYSTAL_HZ],
    outside: [
        "a crystal outside the 1 to 15 MHz of the chip's datasheet",
        "a clock on XIN outside 1 to 15 MHz with the crystal oscillator enabled",
    ],
    keeps_invalid: false,
    goes_dormant: true,
    resets: [Some(RP2040_CTRL_RESET), Some(RP2040_STARTUP_RESET)],
};

/// The RP2350 datasheet's table 631. The names of the last two ranges go to 60
/// and to 100 MHz, but the chip "supports 1 MHz to 50 MHz crystals" (section
/// 8.2.1).
pub(crate) static RP2350: Variant = Variant {
    ranges: &[
        1_000_000..=15_000_000,
        10_000_000..=30_000_000,
        25_000_000..=50_000_000,
        40_000_000..=50_000_000,
    ],
    outside: [
        "a crystal outside the range that FREQ_RANGE selects, or of more than 50 MHz",
        "a clock on XIN outside the range that FREQ_RANGE selects, with the crystal oscillator \
         enabled",
    ],
    keeps_invalid: true,
    goes_dormant: false,
    resets: [None, None],
};

pub(crate) struct Xosc {
    variant: &'static Variant,
    /// The range in force, by its place among the chip's, once the firmware has
    /// selected one. The RP2040 has only one.
    range: Option<usize>,
    /// CTRL and STARTUP, if they are known, and whether the firmware has
    /// written STARTUP.
    ctrl: Option<u32>,
    startup: Option<u32>,
    startup_written: bool,
    /// The oscillator is enabled, and STARTUP has not been written.
    awaits_startup: bool,
    /// BADWRITE.
    bad_write: bool,
}

impl Xosc {
    pub(crate) fn new(variant: &'static Variant) -> Xosc {
        let [ctrl, startup] = variant.resets;
        Xosc {
            variant,
            range: (!variant.keeps_invalid).then_some(0),
            ctrl,
            startup,
            startup_written: false,
            awaits_startup: false,
            bad_write: false,
        }
    }

    /// Take a write of CTRL.
    ///
    /// The boot ROM of a B2 chip enables the oscillator with a FREQ_RANGE of 0
    /// before USB boot. An RP2040 B1 started with that, and set BADWRITE.
    fn control(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let code = (value & 0xFFF).wrapping_sub(RANGE_1_15MHZ) as usize;
        let range = Some(code).filter(|&code| code < self.variant.ranges.len());
        let enable = match value & 0x00FF_F000 {
            ENABLE => Some(true),
            DISABLE => Some(false),
            _ => None,
        };
        if range.is_none() && value & 0xFFF != 0 && !self.variant.keeps_invalid {
            return unmodelled("an invalid FREQ_RANGE");
        }
        let enabled = cx.shared::<Shared>().clocks.xosc.is_some();
        let range = range.or(self.range);
        if (enabled || self.awaits_startup) && enable != Some(false) && range != self.range {
            return unmodelled("another FREQ_RANGE while the crystal oscillator is enabled");
        }
        let before = std::mem::replace(&mut self.range, range);
        let done = match enable {
            Some(false) => self.disable(cx),
            Some(true) => self.enable(true, cx),
            None if self.variant.keeps_invalid => Ok(()),
            None => self.enable(false, cx),
        };
        if done.is_err() {
            self.range = before;
            return done;
        }
        self.bad_write |= enable.is_none() || code >= self.variant.ranges.len();
        self.ctrl = Some(value & 0x00FF_FFFF);
        Ok(())
    }

    fn disable(&mut self, cx: &mut BusCx) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let tree = cx.shared::<Shared>().clocks;
        if tree.plls != [Pll::Off; 2] {
            return unmodelled("disabling the crystal oscillator while a PLL runs from it");
        }
        if tree.runs_from_xosc() {
            return unmodelled(
                "disabling the crystal oscillator while a clock generator runs from it",
            );
        }
        tree.with_xosc(None).set(cx)?;
        self.awaits_startup = false;
        Ok(())
    }

    /// Enable the oscillator if it is not, by a `valid` ENABLE or by another.
    fn enable(&mut self, valid: bool, cx: &mut BusCx) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let tree = cx.shared::<Shared>().clocks;
        if tree.xosc.is_some() {
            return Ok(());
        }
        if tree.plls != [Pll::Off; 2] || tree.runs_from_xosc() {
            return unmodelled("enabling the crystal oscillator while the chip runs from XIN");
        }
        if !valid && !self.startup_written {
            self.awaits_startup = true;
            return Ok(());
        }
        let Some(startup) = self.startup else {
            return unmodelled("the start-up delay before STARTUP is written");
        };
        tree.with_xosc(Some(self.start(startup, cx)?)).set(cx)
    }

    /// The oscillator, enabled now with `startup` in STARTUP, on the crystal
    /// between XIN and XOUT or on the clock on XIN.
    ///
    /// A crystal without its load capacitors is a finding. Table 258 gives the
    /// recommended crystal a load capacitance of 10 pF, and the chip's
    /// datasheet gives the pins none. The schematic of the Raspberry Pi Pico,
    /// figure 19 of its datasheet, has 15 pF at either end.
    fn start(&self, startup: u32, cx: &mut BusCx) -> Result<clocks::Xosc, Refused> {
        let Some(range) = self.range.map(|range| &self.variant.ranges[range]) else {
            return Err(Refused::Unmodelled("the crystal oscillator before a FREQ_RANGE is set"));
        };
        let [crystal_outside, clock_outside] = self.variant.outside;
        let pins = cx.shared::<Shared>().crystal;
        let periods = periods(startup);
        let now = cx.clock.time_of_edge(cx.cycle);
        let Some(circuit) = crystal_circuit(cx.nets, pins)? else {
            if cx.nets.reading_wave(cx.shared::<Shared>().xin).clock().is_none() {
                let what = "the crystal oscillator on a board without a crystal";
                return Err(Refused::Unmodelled(what));
            }
            let outside = clock_outside;
            return on_clock(periods, now, (range, outside), cx).map_err(Refused::Unmodelled);
        };
        let refused = |what| Err(Refused::Circuit { part: circuit.component, what });
        let hz = circuit.crystal.frequency.as_hz();
        if !range.contains(&hz) {
            return refused(crystal_outside);
        }
        let start_up = circuit.crystal.start_up.unwrap_or(Time::ZERO);
        for finding in circuit.missing_capacitors(pins, now, "the crystal oscillator") {
            cx.report(finding);
        }
        let stable_at = now + start_up + delay(startup, hz);
        Ok(clocks::Xosc { stable_at, hz, start_up, on_clock: false })
    }
}

impl Block for Xosc {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let undefined =
            Refused::Unmodelled("a read of a register whose reset value is not defined");
        match offset {
            CTRL => self.ctrl.ok_or(undefined),
            STATUS if self.awaits_startup => Err(Refused::Unmodelled(
                "the state of an oscillator enabled before STARTUP is written",
            )),
            STATUS if self.variant.keeps_invalid && self.range.is_none() => Err(undefined),
            STATUS => {
                let keeps_invalid = self.variant.keeps_invalid;
                let range = match self.range {
                    Some(range) if keeps_invalid => range as u32,
                    _ => RP2040_RANGE,
                };
                let state = match cx.shared::<Shared>().clocks.xosc {
                    Some(xosc) if cx.clock.time_of_edge(cx.cycle) >= xosc.stable_at => {
                        STABLE | ENABLED
                    }
                    Some(_) if keeps_invalid => ENABLED,
                    _ => 0,
                };
                let bad_write = if self.bad_write { BADWRITE } else { 0 };
                Ok(state | bad_write | range)
            }
            // Table 262 has "undef" for its reset.
            DORMANT if self.variant.goes_dormant => Err(undefined),
            STARTUP => self.startup.ok_or(undefined),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let tree = cx.shared::<Shared>().clocks;
        match offset {
            CTRL => self.control(value, cx),
            // The other bits are read-only.
            STATUS => {
                self.bad_write &= value & BADWRITE == 0;
                Ok(())
            }
            DORMANT if self.variant.goes_dormant && value == dormant::DORMANT => {
                // The chip does not run from an oscillator that is off.
                let on = self.startup.zip(tree.xosc);
                let restart = on.map(|(startup, on)| on.start_up + delay(startup, on.hz));
                tree.stop(Oscillator::Crystal, restart.unwrap_or(Time::ZERO), cx)
            }
            DORMANT if self.variant.goes_dormant => Ok(()),
            STARTUP if tree.xosc.is_some() && self.startup != Some(value & (X4 | DELAY)) => {
                unmodelled("a change of the start-up delay while the oscillator is enabled")
            }
            STARTUP => {
                if self.awaits_startup {
                    tree.with_xosc(Some(self.start(value, cx)?)).set(cx)?;
                    self.awaits_startup = false;
                }
                (self.startup, self.startup_written) = (Some(value & (X4 | DELAY)), true);
                Ok(())
            }
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the crystal oscillator.
    fn clears(&self, offset: u32) -> u32 {
        match offset {
            STATUS => !0,
            _ => 0,
        }
    }

    fn reset(&mut self) {}

    /// A watchdog reset that does not select the oscillator leaves it as it is.
    fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        let resets = cx.shared::<Shared>().watchdog_resets;
        if cause != Reset::Watchdog || resets.xosc {
            *self = Xosc::new(self.variant);
        }
    }
}

/// How many periods of the crystal the delay of `startup`, STARTUP, takes: at
/// most 2^24.
fn periods(startup: u32) -> u64 {
    let times = if startup & X4 != 0 { 4 } else { 1 };
    u64::from(startup & DELAY) * 256 * times
}

/// How long that is with a crystal of `hz`.
fn delay(startup: u32, hz: u64) -> Time {
    Time::from_ps(periods(startup) * 1_000_000_000_000 / hz)
}

/// The oscillator, enabled at `now` on the clock on XIN, with a start-up delay
/// of `periods`: it "specifies how many clock cycles must be seen" (section
/// 2.16.3).
fn on_clock(
    periods: u64,
    now: Time,
    (range, outside): (&RangeInclusive<u64>, &'static str),
    cx: &BusCx,
) -> Result<clocks::Xosc, &'static str> {
    let clock = inputs::on_xin(cx.shared::<Shared>(), cx.nets)?.clock;
    let hz = clock.hz().filter(|hz| range.contains(hz)).ok_or(outside)?;
    let seen = clock.rises().nth_after(now, periods.max(1));
    let stable_at = seen.ok_or("a clock on XIN whose edges are after all time")?;
    Ok(clocks::Xosc { stable_at, hz, start_up: Time::ZERO, on_clock: true })
}

#[cfg(all(test, feature = "rp2040"))]
mod clock_tests;

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::Time;
    use microsim_core::sim::net::{Crystal, Element};
    use microsim_core::units::{Capacitance, Frequency, Resistance};
    use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};

    use crate::tests::{crystal_add, in_u1};

    const XOSC: u32 = 0x4002_4000;
    const CTRL: u32 = XOSC;
    const STATUS: u32 = XOSC + 0x04;
    const STARTUP: u32 = XOSC + 0x0C;

    const ENABLE: u32 = 0xFAB_AA0;
    const DISABLE: u32 = 0xD1E_AA0;
    const STABLE: u32 = 1 << 31;
    const ENABLED: u32 = 1 << 12;
    /// What FREQ_RANGE of STATUS always reads.
    const RANGE: u32 = 1;

    fn unmodelled(what: &'static str) -> Fault {
        let fault = PeripheralFault::Unmodelled { what };
        in_u1(ComponentFault::Peripheral { peripheral: "XOSC".into(), fault })
    }

    /// The XOSC's fault over the part `reference` of the board, which is
    /// `what`.
    fn over(reference: &str, what: &'static str) -> Fault {
        let part = Component { reference: reference.into(), value: None };
        in_u1(ComponentFault::Circuit { peripheral: "XOSC".into(), part: part.into(), what })
    }

    fn chip() -> Standalone {
        crate::tests::chip_with_crystal()
    }

    /// What enabling the oscillator gives, with the start-up delay of 1 ms of a
    /// 12 MHz crystal.
    fn enable(chip: &mut Standalone) -> Result<(), Fault> {
        chip.write(STARTUP, Size::Word, 47)?;
        chip.write(CTRL, Size::Word, ENABLE)
    }

    /// The crystal oscillator is disabled and not stable after reset.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.16.2: "The XOSC is
    /// disabled on chip startup". Table 261: STABLE, bit 31 of STATUS at offset
    /// 0x004, resets to 0, ENABLED, bit 12, "resets to 0", and FREQ_RANGE
    /// "always reads 0". An RP2040 B1 always read 1 from that. The datasheet
    /// does not define the reset values of CTRL and STARTUP, which are that
    /// chip's too.
    #[test]
    fn the_oscillator_is_disabled_after_reset() {
        let mut chip = chip();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0xD1_EFA5));
        assert_eq!(chip.read(STARTUP, Size::Word), Ok(0xC4));
    }

    /// An enabled oscillator becomes stable once the crystal has made the
    /// periods of the start-up delay.
    ///
    /// Section 2.16.3: STARTUP "specifies how many clock cycles must be seen
    /// from the crystal before it can be used. This is specified in multiples
    /// of 256", and "When the timer expires, the STATUS_STABLE flag will be
    /// set". With "a 12 MHz crystal and a 1 ms wait time" the value
    /// is 47, which is 12,032 periods of 83.33 ns. Table 260: 0xfab (4011) in
    /// bits 23 to 12 of CTRL is ENABLE, and 0xaa0 (2720) in bits 11 to 0 is the
    /// range of 1 to 15 MHz. An RP2040 B1 had ENABLED clear just after it was
    /// enabled, and 0.2 ms later.
    #[test]
    fn the_oscillator_is_stable_once_the_crystal_has_made_the_periods_of_the_start_up_delay() {
        let mut chip = chip();
        assert_eq!(chip.write(STARTUP, Size::Word, 47), Ok(()));
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE), Ok(()));
        assert_eq!(chip.read(CTRL, Size::Word), Ok(ENABLE));
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        // 47 * 256 / 12 MHz is 1,002,666 ns.
        let start = chip.now();
        chip.advance_to(start + Time::from_ns(1_002_500)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        chip.advance_to(start + Time::from_ns(1_003_000)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE));
    }

    /// The X4 bit makes the start-up delay four times as long.
    ///
    /// Table 263: X4, bit 20 of STARTUP at offset 0x00c, "Multiplies the
    /// startup_delay by 4", and DELAY is bits 13 to 0.
    #[test]
    fn the_x4_bit_makes_the_start_up_delay_four_times_as_long() {
        let mut chip = chip();
        assert_eq!(chip.write(STARTUP, Size::Word, 1 << 20 | 47), Ok(()));
        assert_eq!(chip.read(STARTUP, Size::Word), Ok(1 << 20 | 47));
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE), Ok(()));
        let start = chip.now();
        chip.advance_to(start + Time::from_ns(4_010_000)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        chip.advance_to(start + Time::from_ns(4_011_000)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE));
    }

    /// A disabled oscillator is not stable, and takes the whole start-up delay
    /// again when enabled.
    ///
    /// Table 260: 0xd1e (3358) in ENABLE is DISABLE. A stopped oscillator
    /// starts anew.
    #[test]
    fn a_disabled_oscillator_is_not_stable_and_takes_the_delay_again_when_enabled() {
        let mut chip = chip();
        assert_eq!(chip.write(STARTUP, Size::Word, 47), Ok(()));
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE), Ok(()));
        let start = chip.now();
        chip.advance_to(start + Time::from_ms(2)).unwrap();
        assert_eq!(chip.write(CTRL, Size::Word, DISABLE), Ok(()));
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE), Ok(()));
        chip.advance_to(start + Time::from_ms(3)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        chip.advance_to(start + Time::from_us(3_010)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE));
    }

    /// Disabling the oscillator while a PLL or a clock generator runs from it
    /// is a fault.
    ///
    /// Section 2.18.1: "On both PLLs, the FREF (reference) input is connected
    /// to the crystal oscillator's XI input". Table 260: a clock that runs from
    /// the oscillator stops with it, and "DISABLE may lock-up the chip". Table
    /// 221: 2 in SRC of CLK_REF_CTRL, at offset 0x30 of CLOCKS, is xosc_clksrc.
    #[test]
    fn disabling_the_oscillator_under_a_pll_or_a_clock_is_not_modelled() {
        let mut chip = crate::tests::chip_with_xosc();
        chip.write(0x4000_8030, Size::Word, 2).unwrap();
        assert_eq!(
            chip.write(CTRL, Size::Word, DISABLE),
            Err(unmodelled(
                "disabling the crystal oscillator while a clock generator runs from it"
            ))
        );
        chip.write(0x4000_8030, Size::Word, 0).unwrap();
        // The system PLL, with a feedback divider of 125, locks.
        chip.write(0x4002_8008, Size::Word, 125).unwrap();
        chip.write(0x4002_8004, Size::Word, 0x0C).unwrap();
        assert_eq!(
            chip.write(CTRL, Size::Word, DISABLE),
            Err(unmodelled("disabling the crystal oscillator while a PLL runs from it"))
        );
        assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE));
    }

    /// Enabling the oscillator on a board without a crystal is a fault.
    ///
    /// The crystal is on the board, between XIN and XOUT. Without one the
    /// oscillator does not start, and firmware that waits for STABLE waits
    /// forever.
    #[test]
    fn enabling_the_oscillator_on_a_board_without_a_crystal_is_not_modelled() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(STARTUP, Size::Word, 47), Ok(()));
        assert_eq!(
            chip.write(CTRL, Size::Word, ENABLE),
            Err(unmodelled("the crystal oscillator on a board without a crystal"))
        );
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
    }

    /// An oscillator that is enabled as it is after reset, but for a FREQ_RANGE
    /// of 0, starts with the delay that STARTUP has then, and sets BADWRITE.
    ///
    /// Table 261: BADWRITE, bit 24 of STATUS, is set by "An invalid value" of
    /// FREQ_RANGE. An RP2040 B1 was stable 4.2 ms after a write of 0xfab000,
    /// with STARTUP at 0xc4, and a crystal that still swung. The delay is 196 *
    /// 256 / 12 MHz, which is 4.18 ms.
    #[test]
    fn the_oscillator_starts_with_a_range_of_0_and_the_delay_it_has_after_reset() {
        let mut chip = chip();
        assert_eq!(chip.write(CTRL, Size::Word, 0xFAB_000), Ok(()));
        let start = chip.now();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE | 1 << 24));
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0xFAB_000));
        chip.advance_to(start + Time::from_us(4_180)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE | 1 << 24));
        chip.advance_to(start + Time::from_us(4_182)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE | 1 << 24));
    }

    /// An invalid value in FREQ_RANGE of CTRL is a fault.
    ///
    /// Table 260: it "will retain the previous value", and sets BADWRITE (table
    /// 261). 0xaa1 (2721) is RESERVED_1.
    #[test]
    fn an_invalid_frequency_range_is_not_modelled() {
        let mut chip = chip();
        assert_eq!(chip.write(STARTUP, Size::Word, 47), Ok(()));
        assert_eq!(
            chip.write(CTRL, Size::Word, 0xFAB_AA1),
            Err(unmodelled("an invalid FREQ_RANGE"))
        );
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
    }

    /// The atomic clear of BADWRITE clears it, and that of another bit does
    /// not.
    ///
    /// Section 2.1.2: "Addr + 0x3000 : atomic bitmask clear on write". Table
    /// 261: BADWRITE is WC.
    #[test]
    fn an_atomic_clear_of_badwrite_clears_it() {
        let mut chip = chip();
        chip.write(STARTUP, Size::Word, 47).unwrap();
        chip.write(CTRL, Size::Word, 0x123_AA0).unwrap();
        chip.write(STATUS + 0x3000, Size::Word, 1).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE | 1 << 24));
        chip.write(STATUS + 0x3000, Size::Word, 1 << 24).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
    }

    /// An invalid value in ENABLE of CTRL enables the oscillator and sets
    /// BADWRITE, which writing 1 clears.
    ///
    /// Table 260: "An invalid setting will enable the oscillator". Table 261:
    /// BADWRITE, bit 24 of STATUS, is WC, "An invalid value has been written to
    /// CTRL_ENABLE or CTRL_FREQ_RANGE".
    #[test]
    fn an_invalid_enable_enables_the_oscillator_and_sets_badwrite() {
        let mut chip = chip();
        chip.write(STARTUP, Size::Word, 47).unwrap();
        chip.write(CTRL, Size::Word, 0x123_AA0).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE | 1 << 24));
        chip.write(STATUS, Size::Word, 0).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE | 1 << 24));
        chip.write(STATUS, Size::Word, 1 << 24).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        chip.advance_to(chip.sim.now() + Time::from_us(1003)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE));
    }

    /// The Pico SDK's `xosc_init`, of its version 2.3.1, selects the range
    /// alone, writes STARTUP and then sets ENABLE. The delay counts from the
    /// write of STARTUP, before which STATUS has no model: the datasheet does
    /// not say when the oscillator is stable without a delay.
    #[test]
    fn the_oscillator_can_be_enabled_before_the_start_up_delay_is_written() {
        let mut chip = chip();
        chip.write(CTRL, Size::Word, 0xAA0).unwrap();
        let what = "the state of an oscillator enabled before STARTUP is written";
        assert_eq!(chip.read(STATUS, Size::Word), Err(unmodelled(what)));

        let mut chip = self::chip();
        chip.write(CTRL, Size::Word, 0xAA0).unwrap();
        chip.write(STARTUP, Size::Word, 47).unwrap();
        let started = chip.sim.now();
        chip.write(CTRL + 0x2000, Size::Word, 0xFAB << 12).unwrap();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(ENABLE));
        chip.advance_to(started + Time::from_us(1002)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE | 1 << 24));
        chip.advance_to(started + Time::from_us(1003)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE | 1 << 24));
    }

    /// Disabling the oscillator before STARTUP is written leaves it off.
    ///
    /// Table 260: 0xd1e (3358) is DISABLE.
    #[test]
    fn an_oscillator_disabled_before_the_start_up_delay_is_written_stays_off() {
        let mut chip = chip();
        chip.write(CTRL, Size::Word, 0xAA0).unwrap();
        chip.write(CTRL, Size::Word, DISABLE).unwrap();
        chip.write(STARTUP, Size::Word, 47).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE | 1 << 24));
    }

    /// A change of the start-up delay while the oscillator is enabled is a
    /// fault.
    ///
    /// The delay counts from when the oscillator starts. The datasheet does not
    /// say what a change while it counts does.
    #[test]
    fn the_start_up_delay_cannot_be_changed_while_the_oscillator_is_enabled() {
        let mut chip = chip();
        assert_eq!(chip.write(STARTUP, Size::Word, 47), Ok(()));
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE), Ok(()));
        assert_eq!(
            chip.write(STARTUP, Size::Word, 48),
            Err(unmodelled("a change of the start-up delay while the oscillator is enabled"))
        );
        // A write of what it holds is no change.
        assert_eq!(chip.write(STARTUP, Size::Word, 47), Ok(()));
    }

    /// A reset of the chip disables the oscillator.
    ///
    /// Section 2.16.2: "The XOSC is disabled on chip startup".
    #[test]
    fn a_chip_reset_disables_the_oscillator() {
        let mut chip = chip();
        assert_eq!(chip.write(STARTUP, Size::Word, 47), Ok(()));
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE), Ok(()));
        assert_eq!(chip.reset(Reset::External), Ok(()));
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
    }

    /// Enabling the oscillator with a crystal outside 1 to 15 MHz is a fault.
    ///
    /// Section 2.16.1: "The RP2040 supports 1 MHz to 15 MHz crystals".
    #[test]
    fn a_crystal_outside_1_to_15_megahertz_is_a_fault() {
        let what = "a crystal outside the 1 to 15 MHz of the chip's datasheet";
        for (hz, expected) in [
            (999_999, Err(over("Y1", what))),
            (1_000_000, Ok(())),
            (15_000_000, Ok(())),
            (15_000_001, Err(over("Y1", what))),
        ] {
            let mut chip = crate::tests::chip();
            crystal_add(&mut chip, Crystal::new(Frequency::from_hz(hz)));
            assert_eq!(enable(&mut chip), expected, "{hz} Hz");
        }
    }

    /// The oscillator starts with load capacitors and a damping resistor, as a
    /// board has them.
    ///
    /// Section 2.16.1.1: the recommended crystal has a load capacitance of 10
    /// pF, and "that particular damping resistor" is tuned for it.
    #[test]
    fn the_oscillator_starts_with_load_capacitors_and_a_damping_resistor() {
        let mut chip = crate::tests::chip();
        let gnd = chip.rails.gnd;
        let [xin, xout] = crate::rp2040::CRYSTAL.map(|pin| chip.pad(pin).unwrap());
        let far = chip.sim.net_add("Y1.3");
        let mut place = |reference: &str, element| {
            chip.sim.component_build(reference, None).element_add(element);
        };
        let crystal = Crystal::new(Frequency::from_mhz(12));
        let (capacitance, resistance) = (Capacitance::from_pf(15), Resistance::from_ohms(1_000));
        place("Y1", Element::Crystal { ends: [xin, far], crystal });
        place("C1", Element::Capacitor { ends: [xin, gnd], capacitance });
        place("C2", Element::Capacitor { ends: [far, gnd], capacitance });
        place("R1", Element::Resistor { ends: [far, xout], resistance });
        assert_eq!(enable(&mut chip), Ok(()));
    }

    /// A crystal without its load capacitors is a finding.
    ///
    /// Table 258: the recommended crystal has a load capacitance of 10 pF. The
    /// Raspberry Pi Pico has C16 and C17 for it, of 15 pF (Pico datasheet build
    /// d9d02bdfeecd figure 19).
    #[test]
    fn a_crystal_without_load_capacitors_is_a_finding() {
        let mut chip = crate::tests::chip();
        let ends = crate::rp2040::CRYSTAL.map(|pin| chip.pad(pin).unwrap());
        let crystal = Crystal::new(Frequency::from_mhz(12));
        chip.sim.component_build("Y1", None).element_add(Element::Crystal { ends, crystal });
        let fault = enable(&mut chip).unwrap_err().to_string();
        let what = "the crystal oscillator started without a load capacitor on XIN";
        assert!(fault.contains(what), "{fault}");
    }

    /// A part on XIN that a crystal's circuit does not have is a fault that
    /// names it.
    #[test]
    fn a_part_that_does_not_belong_on_the_oscillators_pins_is_a_fault() {
        let mut chip = chip();
        let ends = [chip.pad("XIN").unwrap(), chip.rails.vcc];
        let resistance = Resistance::from_ohms(10_000);
        let element = Element::Resistor { ends, resistance };
        chip.sim.component_build("R1", None).element_add(element);
        let what = "a part that a crystal's circuit does not have there";
        assert_eq!(enable(&mut chip), Err(over("R1", what)));
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
    }

    /// The delay of STARTUP counts the periods of a crystal from when it
    /// swings.
    ///
    /// Section 2.16.2: "The XOSC is not immediately usable because it takes
    /// time for the oscillations to build to sufficient amplitude. This time
    /// will be dependent on the chosen crystal". Section 2.16.3: 47 in STARTUP
    /// with a 12 MHz crystal is a delay of "just over 1 ms". An RP2040 B1 on a
    /// Raspberry Pi Pico was stable after 5.2 ms with that.
    #[test]
    fn the_start_up_delay_counts_from_when_the_crystal_swings() {
        let crystal = Crystal::new(Frequency::from_mhz(12));
        let crystal = Crystal { start_up: Some(Time::from_us(4_200)), ..crystal };
        let mut chip = crate::tests::chip_with(crystal);
        enable(&mut chip).unwrap();
        let start = chip.now();
        chip.advance_to(start + Time::from_us(5_202)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        chip.advance_to(start + Time::from_us(5_203)).unwrap();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE));
    }
}
