//! The ring oscillator: RP2040 datasheet section 2.17, and RP2350 datasheet
//! section 8.3. Sections and tables are the RP2040's where nothing else is
//! said.
//!
//! The oscillator clocks the chip from power-up. Its frequency after
//! reset is the parameter fROSC of the chip's description: "During boot the
//! ROSC runs at a nominal 6.5 MHz and is guaranteed to be in the range
//! 1.8 MHz to 12 MHz" (section 2.17.1).
//!
//! The limits of the clocks that come from it are judged by its actual
//! frequency, and not by the nominal one. "The user must take care to avoid
//! exceeding the maximum frequencies" as it varies (section 2.15.2.1).
//!
//! Two of the three things that set the frequency are modelled:
//!
//! - The divider, DIV, which divides by 16 after reset, or on the RP2350 by 8.
//!   So the ring itself runs at 16 or 8 times the frequency after reset.
//! - The range, FREQ_RANGE of CTRL, which shortens the ring. "The behaviour has
//!   not been fully characterised but the MEDIUM range will be approximately
//!   1.33 times the LOW RANGE, the HIGH range will be 2 times the LOW range"
//!   (section 2.17.3). An RP2040 B1 ran at 5.37, 6.56 and 8.80 MHz in them,
//!   which is 1.22 and 1.64 times, and the model takes that. A range of 0,
//!   which the Pico SDK and the boot ROM write, was the LOW range there.
//!
//! The drive strengths of FREQA and FREQB are the third, and "will not
//! have a linear effect on frequency". The datasheet has no numbers for
//! them, so the registers hold only the default strength.
//!
//! The RP2350 can randomise the strength of two stages, and does so after reset
//! from revision A3 on. That "will increase the frequency by up to 22% of the
//! default" (section 8.3.6), from moment to moment. DS0_RANDOM and DS1_RANDOM
//! hold what is written, and the frequency is steady all the same: it is
//! fROSC's, which the datasheet gives "without randomisation". RANDOM holds the
//! seed that is written to it.
//!
//! The oscillator can be disabled while nothing runs from it, and "starts
//! immediately" (section 2.17.2) as it is enabled again. DORMANT
//! stops it, and the chip with it, until something wakes them: see
//! [`crate::clocks::dormant`].
//!
//! Not modelled, and faults: a drive strength other than the default, a
//! range that is lower than the one before while something runs from the
//! oscillator, as "the clock output will glitch" (table 266), the TOOHIGH
//! range, which "should not be used", invalid values but a range of 0, the
//! phase-shifted output, the random bit and the
//! counter.
// TODO: check on an RP2350 what has been measured on an RP2040: the ratios of
// the ranges, a range of 0, and what CTRL and STATUS read after reset.

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::RING_OFF;
use crate::clocks::dormant::{self, Oscillator};

const CTRL: u32 = 0x000;
const FREQA: u32 = 0x004;
const FREQB: u32 = 0x008;
/// RANDOM, which the RP2350 has.
const SEED: u32 = 0x00C;
/// Its value after reset (the RP2350 datasheet's table 641).
const SEED_RESET: u32 = 0x3F04_B16D;

/// ENABLE, bits 23 to 12 of CTRL: 0xfab (4011) is ENABLE and 0xd1e (3358)
/// DISABLE (table 266).
const ENABLE: u32 = 0xFAB << 12;
const DISABLE: u32 = 0xD1E << 12;
/// FREQ_RANGE, bits 11 to 0 of CTRL. It resets to 0xaa0, which is none of
/// its four codes. "The default LOW range" (section 2.17.3) is what it
/// selects, as does 0.
const RANGE: u32 = 0xFFF;
const RANGE_RESET: u32 = 0xAA0;
const LOW: u32 = 0xFA4;
const MEDIUM: u32 = 0xFA5;
const HIGH: u32 = 0xFA7;
const TOOHIGH: u32 = 0xFA6;

/// PASSWD, bits 31 to 16 of FREQA and FREQB: "Set to 0x9696 to apply the
/// settings" (table 267).
const PASS: u32 = 0x9696 << 16;
/// The drive strengths, three bits for each of four stages.
const DRIVE: u32 = 0x7777;

/// STATUS (table 272): STABLE, "Oscillator is running and stable",
/// DIV_RUNNING, "post-divider is running", and ENABLED. The last two
/// transition "to 1 during chip startup".
const RUNNING: u32 = 1 << 31 | 1 << 16 | 1 << 12;
/// BADWRITE: "An invalid value has been written to CTRL_ENABLE or
/// CTRL_FREQ_RANGE", cleared by writing 1.
const BADWRITE: u32 = 1 << 24;

/// How long the oscillator takes to restart from the DORMANT state: "the
/// start-up time is very short (approximately 1 μs)" (section 2.17.7).
const RESTART: Time = Time::from_us(1);

/// The ring oscillator of a chip.
pub(crate) struct Variant {
    /// The registers the model implements. The others are faults.
    pub(crate) registers: &'static [Modelled],
    /// The offsets of DIV and STATUS.
    div: u32,
    status: u32,
    /// The offset of DORMANT, if the DORMANT state has a model.
    dormant: Option<u32>,
    /// What DIV has to be written with, plus the divisor.
    div_pass: u32,
    /// DIV's bits that are not reserved.
    div_bits: u32,
    /// The highest divisor, which 0 stands for.
    div_most: u32,
    div_reset: u32,
    /// DS0_RANDOM and DS1_RANDOM of FREQA, if it has them.
    random: u32,
    /// ENABLE and BADWRITE after reset.
    enable_reset: u32,
    bad_write_reset: bool,
}

/// Tables 265 to 272: DIV is "set to 0xaa0 + div", and "this register resets to
/// div=16" (table 270).
///
/// The tables have no reset value of ENABLE, and 0 for BADWRITE. An RP2040 B1
/// read 0xfffaa0 from CTRL before firmware had written it, and had BADWRITE
/// set.
pub(crate) static RP2040: Variant = Variant {
    registers: &[
        Modelled { name: "CTRL", offset: CTRL, reset: Some(0xFFF << 12 | RANGE_RESET) },
        Modelled { name: "FREQA", offset: FREQA, reset: Some(0) },
        Modelled { name: "FREQB", offset: FREQB, reset: Some(0) },
        Modelled { name: "DORMANT", offset: 0x00C, reset: None },
        Modelled { name: "DIV", offset: 0x010, reset: Some(0xAA0 + 16) },
        // As after start-up, not as table 272 has it for reset.
        Modelled { name: "STATUS", offset: 0x018, reset: None },
    ],
    div: 0x010,
    status: 0x018,
    dormant: Some(0x00C),
    div_pass: 0xAA0,
    div_bits: 0xFFF,
    div_most: 32,
    div_reset: 16,
    random: 0,
    enable_reset: 0xFFF << 12,
    bad_write_reset: true,
};

/// The RP2350 datasheet's tables 637 to 645.
///
/// They disagree with its text on the divider: "this register resets to div=32"
/// (table 643), but "The default divisor is 8" (section 8.3.7), as section
/// 8.3.2 and appendix C.2.2 have it too.
pub(crate) static RP2350: Variant = Variant {
    registers: &[
        Modelled { name: "CTRL", offset: CTRL, reset: Some(ENABLE | RANGE_RESET) },
        // It differs by the chip's revision (section 8.3.3).
        Modelled { name: "FREQA", offset: FREQA, reset: None },
        Modelled { name: "FREQB", offset: FREQB, reset: Some(0) },
        Modelled { name: "RANDOM", offset: SEED, reset: Some(SEED_RESET) },
        Modelled { name: "DORMANT", offset: 0x010, reset: None },
        Modelled { name: "DIV", offset: 0x014, reset: Some(0xAA00 + 8) },
        Modelled { name: "STATUS", offset: 0x01C, reset: None },
    ],
    div: 0x014,
    status: 0x01C,
    dormant: Some(0x010),
    div_pass: 0xAA00,
    div_bits: 0xFFFF,
    div_most: 256,
    div_reset: 8,
    random: RANDOM,
    enable_reset: ENABLE,
    bad_write_reset: false,
};

/// DS0_RANDOM and DS1_RANDOM of FREQA (the RP2350 datasheet's table 639).
pub(crate) const RANDOM: u32 = 1 << 7 | 1 << 3;

pub(crate) struct Rosc {
    variant: &'static Variant,
    freqa_reset: u32,
    enabled: bool,
    /// CTRL, and BADWRITE.
    ctrl: u32,
    bad_write: bool,
    freqa: u32,
    freqb: u32,
    seed: u32,
    /// What the divider divides by.
    div: u32,
}

/// How far up a range is, and how many times the frequency of the LOW
/// range it gives, as a fraction.
fn range(code: u32) -> Option<(u32, (u64, u64))> {
    match code {
        0 | RANGE_RESET | LOW => Some((0, (1, 1))),
        MEDIUM => Some((1, (122, 100))),
        HIGH => Some((2, (164, 100))),
        _ => None,
    }
}

impl Rosc {
    /// The oscillator of the chip that has `variant`, as after reset, with
    /// `freqa` in FREQA.
    pub(crate) fn new(variant: &'static Variant, freqa: u32) -> Rosc {
        let div = variant.div_reset;
        Rosc {
            variant,
            freqa_reset: freqa,
            enabled: true,
            ctrl: variant.enable_reset | RANGE_RESET,
            bad_write: variant.bad_write_reset,
            freqa,
            freqb: 0,
            seed: SEED_RESET,
            div,
        }
    }

    /// Take a new CTRL and divider, and give the chip's clocks the frequency
    /// they come to, if the oscillator is `enabled`. The ring oscillator's
    /// frequency after reset is that of the lowest range over the divider's
    /// reset value.
    fn retune(
        &mut self,
        enabled: bool,
        ctrl: u32,
        div: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        let (_, (times, over)) =
            range(ctrl & RANGE).ok_or(Refused::Unmodelled("an invalid FREQ_RANGE"))?;
        let tree = cx.shared::<Shared>().clocks;
        let ring_hz = tree.start.rosc_hz * u64::from(self.variant.div_reset);
        let hz = ring_hz * times / (over * u64::from(div));
        tree.with_rosc(if enabled { Ok(hz) } else { Err(RING_OFF) }).set(cx)?;
        (self.enabled, self.ctrl, self.div) = (enabled, ctrl & 0x00FF_FFFF, div);
        Ok(())
    }

    /// Take a write of CTRL.
    ///
    /// The Pico SDK enables the oscillator with a FREQ_RANGE of 0
    /// (`rosc_restart` of its version 2.3.1), waits for STABLE and runs the
    /// chip from it. The boot ROM of a B2 chip does so too, before USB boot.
    fn control(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let runs = cx.shared::<Shared>().clocks.runs_from_rosc();
        let step = |ctrl: u32| range(ctrl & RANGE).map(|(step, _)| step);
        match value & (0xFFF << 12) {
            DISABLE if runs => {
                unmodelled("disabling the ring oscillator while a clock generator runs from it")
            }
            DISABLE => self.retune(false, value, self.div, cx),
            ENABLE if value & RANGE == TOOHIGH => unmodelled("the TOOHIGH range"),
            // Nothing sees the output glitch if nothing runs from it.
            ENABLE if runs && step(value).is_some_and(|new| Some(new) < step(self.ctrl)) => {
                unmodelled("a change of the range downwards, which glitches")
            }
            ENABLE => self.retune(true, value, self.div, cx),
            _ => unmodelled("a value of ENABLE other than those that enable and disable"),
        }
    }
}

impl Block for Rosc {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CTRL => Ok(self.ctrl),
            FREQA => Ok(self.freqa),
            FREQB => Ok(self.freqb),
            SEED if self.variant.random != 0 => Ok(self.seed),
            _ if offset == self.variant.div => {
                Ok(self.variant.div_pass + self.div % self.variant.div_most)
            }
            _ if offset == self.variant.status => {
                let running = if self.enabled { RUNNING } else { 0 };
                Ok(running | if self.bad_write { BADWRITE } else { 0 })
            }
            _ if Some(offset) == self.variant.dormant => {
                Err(Refused::Unmodelled("a read of DORMANT, whose value is not defined"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let random = if offset == FREQA { self.variant.random } else { 0 };
        match offset {
            CTRL => self.control(value, cx),
            _ if Some(offset) == self.variant.dormant => match value {
                dormant::DORMANT => {
                    let tree = cx.shared::<Shared>().clocks;
                    tree.stop(Oscillator::Ring, RESTART, cx)
                }
                // "An invalid write will also select WAKE" (table 269).
                _ => Ok(()),
            },
            FREQA | FREQB if value & !(DRIVE | random) != PASS => {
                unmodelled("a write of the drive strengths without the password")
            }
            FREQA | FREQB if value & DRIVE != 0 => {
                unmodelled("a drive strength other than the default")
            }
            FREQA => {
                self.freqa = value;
                Ok(())
            }
            FREQB => {
                self.freqb = value;
                Ok(())
            }
            SEED if self.variant.random != 0 => {
                self.seed = value;
                Ok(())
            }
            // "div = 0 divides by 32", "div = 1-31 divides by div", and
            // "any other value sets div=31" (table 270). On the RP2350 they are
            // 256, 1 to 255 and 256 (table 643). The bits above are
            // reserved, and the RP2350's boot ROM writes 0x0fabaa02 from
            // revision A3 on.
            _ if offset == self.variant.div => {
                let most = self.variant.div_most;
                match (value & self.variant.div_bits).wrapping_sub(self.variant.div_pass) {
                    0 => self.retune(self.enabled, self.ctrl, most, cx),
                    div if div < most => self.retune(self.enabled, self.ctrl, div, cx),
                    _ => unmodelled("an invalid DIV"),
                }
            }
            // The other bits are read-only.
            _ if offset == self.variant.status => {
                self.bad_write &= value & BADWRITE == 0;
                Ok(())
            }
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the ring oscillator.
    fn reset(&mut self) {}

    /// A watchdog reset that does not select the oscillator leaves it as it is.
    fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        let resets = cx.shared::<Shared>().watchdog_resets;
        if cause != Reset::Watchdog || resets.rosc {
            *self = Rosc::new(self.variant, self.freqa_reset);
        }
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::param::Param;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use super::RING_OFF;
    use crate::rp2040::{Config, device};
    use crate::tests::{in_u1, rom};

    const ROSC: u32 = 0x4006_0000;
    const CTRL: u32 = ROSC;
    const FREQA: u32 = ROSC + 0x04;
    const FREQB: u32 = ROSC + 0x08;
    const DIV: u32 = ROSC + 0x10;
    const STATUS: u32 = ROSC + 0x18;

    const ENABLE: u32 = 0xFAB << 12;
    const DISABLE: u32 = 0xD1E << 12;
    const LOW: u32 = 0xFA4;
    const MEDIUM: u32 = 0xFA5;
    const HIGH: u32 = 0xFA7;
    const TOOHIGH: u32 = 0xFA6;
    const PASS: u32 = 0x9696 << 16;

    /// The ring oscillator's nominal frequency, section 2.17.1.
    const ROSC_HZ: u64 = 6_500_000;

    fn unmodelled(what: &'static str) -> Result<(), Fault> {
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "ROSC".into(),
            fault: PeripheralFault::Unmodelled { what },
        }))
    }

    fn chip() -> Standalone {
        crate::tests::chip()
    }

    fn hz(chip: &Standalone) -> u64 {
        chip.chip.clock().hz()
    }

    /// After reset the ring oscillator is enabled, in its lowest range, and
    /// divided by 16.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 266: FREQ_RANGE, bits 11 to 0
    /// of CTRL at offset 0x000, resets to 0xaa0. The reset value of ENABLE is
    /// not defined, and was 0xfff on an RP2040 B1. Tables 267 and 268: FREQA
    /// and FREQB reset to 0. Table 270: DIV "resets to div=16", and is "set to
    /// 0xaa0
    /// + div".
    #[test]
    fn the_oscillator_is_enabled_in_its_lowest_range_and_divided_by_16_after_reset() {
        let mut chip = chip();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0xFF_FAA0));
        assert_eq!(chip.read(FREQA, Size::Word), Ok(0));
        assert_eq!(chip.read(FREQB, Size::Word), Ok(0));
        assert_eq!(chip.read(DIV, Size::Word), Ok(0xAA0 + 16));
        assert_eq!(hz(&chip), ROSC_HZ);
    }

    /// Section 2.17.1: "During boot the ROSC runs at a nominal 6.5 MHz and is
    /// guaranteed to be in the range 1.8 MHz to 12 MHz."
    #[test]
    fn the_oscillator_runs_at_18_to_12_mhz_after_reset() {
        let after_reset = |param| {
            let config = Config::new(device(), &rom()).core_1_held().param("fROSC", param).unwrap();
            hz(&Standalone::new(config).unwrap())
        };
        assert_eq!(after_reset(Param::Minimum), 1_800_000);
        assert_eq!(after_reset(Param::Typical), ROSC_HZ);
        assert_eq!(after_reset(Param::Maximum), 12_000_000);
        assert!((1_800_000..=12_000_000).contains(&after_reset(Param::Random)));
    }

    /// Section 2.15.2.1: "The frequency will vary with PVT ... so the user must
    /// take care to avoid exceeding the maximum frequencies", of which that of
    /// clk_sys is 133 MHz (section 2.15.3.1). Undivided, the ring is 16 times
    /// as fast as after reset: 104 MHz nominally, and 192 MHz on the fastest
    /// chip.
    #[test]
    fn a_fast_oscillator_exceeds_the_highest_clk_sys_where_a_nominal_one_does_not() {
        let undivided = |param| {
            let config = Config::new(device(), &rom()).core_1_held().param("fROSC", param).unwrap();
            Standalone::new(config).unwrap().write(DIV, Size::Word, 0xAA0 + 1)
        };
        assert_eq!(undivided(Param::Typical), Ok(()));
        assert_eq!(undivided(Param::Maximum), unmodelled("a clk_sys of more than 133 MHz"));
    }

    /// STATUS reads as that of a running and stable oscillator with BADWRITE,
    /// which a write clears.
    ///
    /// Table 272: STABLE is bit 31 of STATUS at offset 0x018, DIV_RUNNING bit
    /// 16 and ENABLED bit 12. A write can only clear BADWRITE, bit 24, which
    /// was set on an RP2040 B1 before firmware had written CTRL.
    #[test]
    fn the_status_is_that_of_a_running_and_stable_oscillator() {
        let mut chip = chip();
        assert_eq!(chip.read(STATUS, Size::Word), Ok(0x8101_1000));
        assert_eq!(chip.write(STATUS, Size::Word, 1 << 24), Ok(()));
        assert_eq!(chip.read(STATUS, Size::Word), Ok(0x8001_1000));
    }

    /// A higher range raises the frequency by 1.22 for MEDIUM and 1.64 for
    /// HIGH.
    ///
    /// Section 2.17.3: "the MEDIUM range will be approximately 1.33 times the
    /// LOW RANGE, the HIGH range will be 2 times the LOW range". "The default
    /// LOW range" is that of reset. Table 266: 0xfa4 is LOW, 0xfa5 MEDIUM,
    /// 0xfa7 HIGH.
    ///
    /// An RP2040 B1 ran at 5.37, 6.56 and 8.80 MHz, which decides the ratios.
    ///
    /// The sources disagree on which range the 6.5 MHz of section 2.17.1 belong
    /// to. embassy-rp 0.10.0 takes them as those of "medium range with divider
    /// 16", and so did the chip measured. The model follows the datasheet, as
    /// the frequency is well within its limits either way, and a parameter of
    /// the chip.
    #[test]
    fn a_higher_range_raises_the_frequency_by_the_ratio_measured() {
        let mut chip = chip();
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE | LOW), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ);
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE | MEDIUM), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ * 122 / 100);
        assert_eq!(chip.read(CTRL, Size::Word), Ok(ENABLE | MEDIUM));
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE | HIGH), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ * 164 / 100);
    }

    /// Lowering the range is a fault, unless nothing runs from the oscillator.
    ///
    /// Section 2.17.3: the output does not glitch on the way up, "However, that
    /// is not true when going back down the frequency range".
    #[test]
    fn lowering_the_range_is_not_modelled() {
        let mut chip = chip();
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE | HIGH), Ok(()));
        assert_eq!(
            chip.write(CTRL, Size::Word, ENABLE | MEDIUM),
            unmodelled("a change of the range downwards, which glitches")
        );
        assert_eq!(hz(&chip), ROSC_HZ * 164 / 100);
        let mut chip = chip_on_xosc();
        for range in [HIGH, MEDIUM] {
            assert_eq!(chip.write(CTRL, Size::Word, ENABLE | range), Ok(()));
        }
        assert_eq!(chip.write(0x4000_8030, Size::Word, 0), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ * 122 / 100);
    }

    /// The TOOHIGH range, an invalid one and an invalid ENABLE are faults.
    ///
    /// Section 2.17.3: the TOOHIGH range "should not be used because the
    /// internal logic of the ROSC will not run at that frequency". Table 266:
    /// it is 0xfa6, and "An invalid setting will enable the oscillator".
    #[test]
    fn the_range_that_is_too_high_and_invalid_values_are_not_modelled() {
        let mut chip = chip();
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE | TOOHIGH), unmodelled("the TOOHIGH range"));
        assert_eq!(
            chip.write(CTRL, Size::Word, ENABLE | 0x123),
            unmodelled("an invalid FREQ_RANGE")
        );
        assert_eq!(
            chip.write(CTRL, Size::Word, LOW),
            unmodelled("a value of ENABLE other than those that enable and disable")
        );
        assert_eq!(hz(&chip), ROSC_HZ);
    }

    /// A chip that runs from its crystal oscillator.
    fn chip_on_xosc() -> Standalone {
        let mut chip = crate::tests::chip_with_xosc();
        // CLK_REF_CTRL: SRC of the crystal oscillator.
        chip.write(0x4000_8030, Size::Word, 2).unwrap();
        chip
    }

    /// An oscillator that nothing runs from can be disabled, and is stable at
    /// once when it is enabled again, in any range.
    ///
    /// Table 266: 0xd1e in ENABLE is DISABLE. Section 2.17.2: "The ROSC starts
    /// immediately and responds immediately to the frequency controls". Table
    /// 272 has STABLE, DIV_RUNNING and ENABLED.
    #[test]
    fn an_oscillator_that_nothing_runs_from_can_be_disabled() {
        let mut chip = chip_on_xosc();
        chip.write(STATUS, Size::Word, 1 << 24).unwrap();
        for range in [HIGH, LOW] {
            assert_eq!(chip.write(CTRL, Size::Word, ENABLE | range), Ok(()));
            assert_eq!(chip.read(STATUS, Size::Word), Ok(0x8001_1000));
            assert_eq!(chip.write(CTRL, Size::Word, DISABLE | range), Ok(()));
            assert_eq!(chip.read(CTRL, Size::Word), Ok(DISABLE | range));
            assert_eq!(chip.read(STATUS, Size::Word), Ok(0));
        }
        let off = chip.write(0x4000_8030, Size::Word, 0).unwrap_err().to_string();
        assert!(off.contains(RING_OFF), "{off}");
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE | MEDIUM), Ok(()));
        assert_eq!(chip.write(0x4000_8030, Size::Word, 0), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ * 122 / 100);
    }

    /// Section 2.17.1: "The ROSC can be disabled after the system clocks have
    /// been switched to the XOSC".
    #[test]
    fn disabling_the_oscillator_that_the_chip_runs_from_is_not_modelled() {
        assert_eq!(
            chip().write(CTRL, Size::Word, DISABLE | LOW),
            unmodelled("disabling the ring oscillator while a clock generator runs from it")
        );
    }

    /// A FREQ_RANGE of 0 is the LOW range, whether the oscillator was disabled
    /// or runs, and does not set BADWRITE.
    ///
    /// `rosc_restart` of the Pico SDK writes it, after which
    /// `runtime_init_clocks` has the chip run from the oscillator. The
    /// datasheet has nothing on 0. An RP2040 B1 ran at 5.37 MHz with it after
    /// each of the ranges, as with LOW, and BADWRITE stayed clear.
    #[test]
    fn a_range_of_0_is_the_lowest() {
        let mut chip = chip_on_xosc();
        chip.write(STATUS, Size::Word, 1 << 24).unwrap();
        for range in [LOW, MEDIUM] {
            for before in [DISABLE, ENABLE] {
                assert_eq!(chip.write(CTRL, Size::Word, ENABLE | range), Ok(()));
                assert_eq!(chip.write(CTRL, Size::Word, before | range), Ok(()));
                assert_eq!(chip.write(CTRL, Size::Word, ENABLE), Ok(()));
                assert_eq!(chip.read(CTRL, Size::Word), Ok(ENABLE));
                assert_eq!(chip.read(STATUS, Size::Word), Ok(0x8001_1000));
                assert_eq!(chip.write(0x4000_8030, Size::Word, 0), Ok(()));
                assert_eq!(hz(&chip), ROSC_HZ);
                assert_eq!(chip.write(0x4000_8030, Size::Word, 2), Ok(()));
            }
        }
    }

    /// The divider divides the ring by the value that follows its password, and
    /// 0 divides by 32.
    ///
    /// Table 270: "div = 0 divides by 32", "div = 1-31 divides by div". Section
    /// 2.17.4: "DIV can be changed while the ROSC is running, the output clock
    /// will change frequency without glitching". After reset it divides by 16.
    #[test]
    fn the_divider_divides_the_ring_by_what_follows_its_password() {
        let mut chip = chip();
        assert_eq!(chip.write(DIV, Size::Word, 0xAA0 + 8), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ * 2);
        assert_eq!(chip.read(DIV, Size::Word), Ok(0xAA0 + 8));
        assert_eq!(chip.write(DIV, Size::Word, 0xAA0 + 1), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ * 16);
        assert_eq!(chip.write(DIV, Size::Word, 0xAA0), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ / 2);
        assert_eq!(chip.read(DIV, Size::Word), Ok(0xAA0));
    }

    /// A divider without its password is a fault.
    ///
    /// Table 270: "any other value sets div=31". Table 272 has BADWRITE for "An
    /// invalid value has been written to" DIV, which has no model.
    #[test]
    fn a_divider_without_its_password_is_not_modelled() {
        let mut chip = chip();
        assert_eq!(chip.write(DIV, Size::Word, 16), unmodelled("an invalid DIV"));
        assert_eq!(chip.write(DIV, Size::Word, 0xAA0 + 32), unmodelled("an invalid DIV"));
        assert_eq!(hz(&chip), ROSC_HZ);
    }

    /// Writing the default drive strengths with the password leaves the
    /// frequency as it is.
    ///
    /// Tables 267 and 268: PASSWD, bits 31 to 16, is "Set to 0x9696 to apply
    /// the settings". A drive strength of 0 is the default (section 2.17.3), so
    /// the frequency stays.
    #[test]
    fn the_default_drive_strengths_can_be_written_with_the_password() {
        let mut chip = chip();
        for register in [FREQA, FREQB] {
            assert_eq!(chip.write(register, Size::Word, PASS), Ok(()));
            assert_eq!(chip.read(register, Size::Word), Ok(PASS));
        }
        assert_eq!(hz(&chip), ROSC_HZ);
    }

    /// Other drive strengths, or a write without the password, are faults.
    ///
    /// Section 2.17.3: more drive "will not have a linear effect on frequency".
    /// The datasheet does not say what effect it has. Tables 267 and 268: a
    /// write without the password "will set all drive strengths to 0".
    #[test]
    fn other_drive_strengths_are_not_modelled() {
        let mut chip = chip();
        for register in [FREQA, FREQB] {
            assert_eq!(
                chip.write(register, Size::Word, PASS | 0x0010),
                unmodelled("a drive strength other than the default")
            );
            assert_eq!(
                chip.write(register, Size::Word, 0),
                unmodelled("a write of the drive strengths without the password")
            );
        }
    }

    /// A change of the oscillator's divider reaches the system clock through
    /// the clock generators.
    ///
    /// The generators divide what the oscillator gives them: clk_sys through
    /// clk_ref divided by 2 here (table 222, CLK_REF_DIV at offset 0x34 of
    /// CLOCKS, INT in bits 9 to 8).
    #[test]
    fn a_change_of_the_oscillator_reaches_the_system_clock_through_the_generators() {
        let mut chip = chip();
        assert_eq!(chip.write(0x4000_8034, Size::Word, 2 << 8), Ok(()));
        assert_eq!(chip.write(DIV, Size::Word, 0xAA0 + 4), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ * 4 / 2);
    }

    /// A reset of the chip returns the oscillator to its frequency after reset.
    ///
    /// Tables 266 and 270: FREQ_RANGE resets to 0xaa0 and DIV to 16.
    #[test]
    fn a_chip_reset_returns_the_oscillator_to_its_frequency_after_reset() {
        let mut chip = chip();
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE | HIGH), Ok(()));
        assert_eq!(chip.write(DIV, Size::Word, 0xAA0 + 4), Ok(()));
        assert_eq!(chip.reset(Reset::External), Ok(()));
        assert_eq!(hz(&chip), ROSC_HZ);
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0xFF_FAA0));
        assert_eq!(chip.read(DIV, Size::Word), Ok(0xAA0 + 16));
    }
}
