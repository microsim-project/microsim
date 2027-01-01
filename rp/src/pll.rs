//! The PLLs: RP2040 datasheet section 2.18, and RP2350 datasheet section 8.6,
//! which has the same limits. Sections and tables are the RP2040's.
//!
//! The chip has two, the system PLL and the USB PLL, with the same
//! registers. A PLL multiplies its reference, which "is routed directly
//! from the crystal oscillator", in an oscillator of its own, the VCO,
//! and divides that with two post dividers. Its "final output frequency
//! FOUTPOSTDIV can then be calculated as (FREF / REFDIV) × FBDIV /
//! (POSTDIV1 × POSTDIV2)" (section 2.18.2).
//!
//! A PLL that is powered up with its VCO locks, if its dividers keep to the
//! limits of section 2.18.2. Ones that do not are faults. The datasheet does
//! not say how long that takes, and the model has what an RP2040 B1 took. With
//! its post dividers powered up as well, the PLL then gives its output to the
//! clock generators, through the [`Tree`](crate::clocks::Tree).
//!
//! The VCO of a PLL that runs cannot be powered down alone: an RP2040 B1 stayed
//! locked with VCOPD set, and its output went on.
//!
//! The RP2350's CS has LOCK_N too, "PLL is not locked", and four registers of
//! an interrupt that it requests. A PLL here does not lose its lock, so LOCK_N
//! reads 0, and the registers have no model.
// TODO: check on hardware whether LOCK_N is set while the PLL is starting. Table
// 669 of the RP2350's datasheet says that it "should never normally be set".
//!
//! Not modelled, and faults: starting a PLL before the crystal oscillator
//! is stable, the bypass, a change of REFDIV or FBDIV while the VCO runs,
//! where the "output will be unpredictable" (table 276), and any change
//! of the output while `clk_sys` runs from it.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use crate::bus::{Block, Modelled, Refused};
use crate::{Shared, clocks};

const CS: u32 = 0x000;
const PWR: u32 = 0x004;
const FBDIV_INT: u32 = 0x008;
const PRIM: u32 = 0x00C;

/// CS (table 276): LOCK, "PLL is locked", in bit 31, BYPASS in bit 8 and
/// REFDIV in bits 5 to 0.
const LOCK: u32 = 1 << 31;
const BYPASS: u32 = 1 << 8;
const REFDIV: u32 = 0x3F;

/// PWR (table 277): the power-downs of the VCO, the post dividers, the
/// DSM and the PLL. Of the DSM's, "Nothing is achieved by setting this
/// low".
const VCOPD: u32 = 1 << 5;
const POSTDIVPD: u32 = 1 << 3;
const DSMPD: u32 = 1 << 2;
const PD: u32 = 1 << 0;

/// FBDIV_INT (table 278): bits 11 to 0.
const FBDIV: u32 = 0xFFF;

/// PRIM (table 279): POSTDIV1 in bits 18 to 16 and POSTDIV2 in bits 14 to
/// 12.
const POSTDIV1: u32 = 7 << 16;
const POSTDIV2: u32 = 7 << 12;

/// How long a PLL takes to lock.
///
/// An RP2040 B1 took 48.9 to 49.6 µs in eight runs, with the VCO at 1200 MHz or
/// 1500 MHz.
pub(crate) const LOCK_TIME: Time = Time::from_us(49);

/// The registers the model implements.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CS", offset: CS, reset: Some(1) },
    Modelled { name: "PWR", offset: PWR, reset: Some(VCOPD | POSTDIVPD | DSMPD | PD) },
    Modelled { name: "FBDIV_INT", offset: FBDIV_INT, reset: Some(0) },
    Modelled { name: "PRIM", offset: PRIM, reset: Some(POSTDIV1 | POSTDIV2) },
];

#[derive(Clone, Copy)]
pub(crate) struct Pll {
    /// Which of the [`Tree`](crate::clocks::Tree)'s PLLs this is.
    index: usize,
    cs: u32,
    pwr: u32,
    fbdiv: u32,
    prim: u32,
}

impl Pll {
    /// The PLL `index` of the tree, as after reset.
    pub(crate) fn new(index: usize) -> Pll {
        Pll {
            index,
            cs: 1,
            pwr: VCOPD | POSTDIVPD | DSMPD | PD,
            fbdiv: 0,
            prim: POSTDIV1 | POSTDIV2,
        }
    }

    /// What the PLL gives with these registers and a reference of
    /// `fref` hertz, if it is locked from `locked_at` on, or why it has none,
    /// or what about them has no model.
    ///
    /// The limits are those of section 2.18.2 and table 275: a reference
    /// of at least 5 MHz after its divider, a feedback divider of 16 to
    /// 320, and a VCO at 750 MHz to 1600 MHz.
    fn gives(
        &self,
        fref: Result<u64, &'static str>,
        locked_at: Time,
    ) -> Result<clocks::Pll, &'static str> {
        if self.cs & BYPASS != 0 {
            return Err("the bypass of a PLL");
        }
        let fref = fref?;
        let (refdiv, fbdiv) = (u64::from(self.cs & REFDIV), u64::from(self.fbdiv));
        if refdiv == 0 {
            return Err("a REFDIV of 0, for which the behaviour is undefined");
        }
        if fref / refdiv < 5_000_000 {
            return Err("a PLL with a reference of less than 5 MHz");
        }
        if !(16..=320).contains(&fbdiv) {
            return Err("a PLL with a feedback divider outside 16 to 320");
        }
        let vco = fref * fbdiv / refdiv;
        if !(750_000_000..=1_600_000_000).contains(&vco) {
            return Err("a PLL with its VCO outside 750 MHz to 1600 MHz");
        }
        if self.pwr & POSTDIVPD != 0 {
            return Ok(clocks::Pll::Locked(locked_at));
        }
        let post =
            u64::from((self.prim & POSTDIV1) >> 16) * u64::from((self.prim & POSTDIV2) >> 12);
        if post == 0 {
            return Err("a post divider of 0");
        }
        Ok(clocks::Pll::Out(vco / post, locked_at))
    }
}

impl Block for Pll {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CS => {
                let locked_at = cx.shared::<Shared>().clocks.plls[self.index].locked_at();
                let locked = locked_at.is_some_and(|at| at <= cx.time());
                Ok(self.cs | if locked { LOCK } else { 0 })
            }
            PWR => Ok(self.pwr),
            FBDIV_INT => Ok(self.fbdiv),
            PRIM => Ok(self.prim),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let new = match offset {
            CS => Pll { cs: value & (BYPASS | REFDIV), ..*self },
            PWR => Pll { pwr: value & (VCOPD | POSTDIVPD | DSMPD | PD), ..*self },
            FBDIV_INT => Pll { fbdiv: value & FBDIV, ..*self },
            PRIM => Pll { prim: value & (POSTDIV1 | POSTDIV2), ..*self },
            _ => return Err(Refused::NoModel),
        };
        let tree = cx.shared::<Shared>().clocks;
        let was = tree.plls[self.index];
        // VCOPD does not stop it.
        let stopped_by = if was == clocks::Pll::Off { PD | VCOPD } else { PD };
        let runs = new.pwr & stopped_by == 0;
        let running = was != clocks::Pll::Off && runs;
        if running && (new.cs, new.fbdiv) != (self.cs, self.fbdiv) {
            return Err(Refused::Unmodelled("a change of REFDIV or FBDIV while the VCO runs"));
        }
        let locked_at = was.locked_at().unwrap_or(cx.time() + LOCK_TIME);
        let gives = match new.cs & BYPASS {
            0 if !runs => Ok(clocks::Pll::Off),
            _ => new.gives(tree.pll_reference(cx), locked_at),
        };
        let gives = gives.map_err(Refused::Unmodelled)?;
        let stops = !matches!(gives, clocks::Pll::Out(..));
        let changes = gives != was && !(stops && tree.survives_its_pll());
        if tree.runs_from_pll(self.index) && changes {
            return Err(Refused::Unmodelled("a change of the PLL that clk_sys runs from"));
        }
        tree.with_pll(self.index, gives).set(cx)?;
        *self = new;
        Ok(())
    }

    /// The reset controller turns the PLL off in the tree.
    fn reset(&mut self) {
        *self = Pll::new(self.index);
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::Time;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::{in_u1, pll_lock};

    const PLL_SYS: u32 = 0x4002_8000;
    const PLL_USB: u32 = 0x4002_C000;
    const CS: u32 = 0x0;
    const PWR: u32 = 0x4;
    const FBDIV_INT: u32 = 0x8;
    const PRIM: u32 = 0xC;
    const CLK_SYS_CTRL: u32 = 0x4000_803C;

    const LOCK: u32 = 1 << 31;
    /// PWR with only the DSM powered down, and with the post dividers powered
    /// down too.
    const ON: u32 = 0x04;
    const VCO_ON: u32 = 0x0C;

    fn unmodelled(peripheral: &str, what: &'static str) -> Result<(), Fault> {
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: peripheral.into(),
            fault: PeripheralFault::Unmodelled { what },
        }))
    }

    /// An RP2040 with a stable crystal oscillator of 12 MHz and both PLLs out
    /// of reset.
    fn chip() -> Standalone {
        crate::tests::chip_with_xosc()
    }

    /// Both PLLs are powered down and unlocked after reset.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 276 to 279: CS, at offset
    /// 0x000, resets with LOCK and BYPASS at 0 and REFDIV at 1, PWR, at 0x004,
    /// with VCOPD, POSTDIVPD, DSMPD and PD at 1, FBDIV_INT, at 0x008, to 0, and
    /// PRIM, at 0x00c, with both post dividers at 7. Section 2.18.4
    /// has the system PLL at 0x40028000 and the USB PLL at 0x4002c000.
    #[test]
    fn both_plls_are_powered_down_after_reset() {
        let mut chip = chip();
        for pll in [PLL_SYS, PLL_USB] {
            assert_eq!(chip.read(pll + CS, Size::Word), Ok(1));
            assert_eq!(chip.read(pll + PWR, Size::Word), Ok(0x2D));
            assert_eq!(chip.read(pll + FBDIV_INT, Size::Word), Ok(0));
            assert_eq!(chip.read(pll + PRIM, Size::Word), Ok(0x0007_7000));
        }
    }

    /// A PLL locks once it and its VCO are both powered up, and each PLL locks
    /// on its own.
    ///
    /// Table 276: LOCK, bit 31 of CS, is "PLL is locked". Table 277: PD is bit
    /// 0 of PWR and VCOPD bit 5. Section 2.18.2: with a 12 MHz crystal,
    /// "setting FBDIV to 100 would synthesise a 1200 MHz VCO frequency".
    #[test]
    fn a_pll_locks_once_it_and_its_vco_are_powered_up() {
        let mut chip = chip();
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 100).unwrap();
        assert_eq!(chip.read(PLL_SYS + CS, Size::Word), Ok(1));
        // Powering up the PLL without its VCO does not lock it.
        chip.write(PLL_SYS + PWR, Size::Word, 0x2C).unwrap();
        assert_eq!(chip.read(PLL_SYS + CS, Size::Word), Ok(1));
        chip.write(PLL_SYS + PWR, Size::Word, VCO_ON).unwrap();
        pll_lock(&mut chip);
        assert_eq!(chip.read(PLL_SYS + CS, Size::Word), Ok(LOCK | 1));
        assert_eq!(chip.read(PLL_SYS + PWR, Size::Word), Ok(VCO_ON));
        // The other PLL is its own.
        assert_eq!(chip.read(PLL_USB + CS, Size::Word), Ok(1));
        chip.write(PLL_SYS + PWR, Size::Word, 0x2D).unwrap();
        assert_eq!(chip.read(PLL_SYS + CS, Size::Word), Ok(1));
    }

    /// A PLL takes 49 µs to lock, before which nothing can run from it.
    ///
    /// Table 276: "wait for lock=1 before using it". An RP2040 B1 took 48.9 to
    /// 49.6 µs.
    #[test]
    fn a_pll_takes_a_while_to_lock() {
        let mut chip = chip();
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 100).unwrap();
        let start = chip.now();
        chip.write(PLL_SYS + PWR, Size::Word, ON).unwrap();
        // The post dividers change nothing about it.
        chip.write(PLL_SYS + PRIM, Size::Word, 6 << 16 | 2 << 12).unwrap();
        chip.advance_to(start + Time::from_ns(48_800)).unwrap();
        assert_eq!(chip.read(PLL_SYS + CS, Size::Word), Ok(1));
        let early = unmodelled("CLOCKS", "a clock from a PLL that is not locked");
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 1), early);
        chip.advance_to(start + Time::from_ns(49_500)).unwrap();
        assert_eq!(chip.read(PLL_SYS + CS, Size::Word), Ok(LOCK | 1));
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 1), Ok(()));
    }

    /// VCOPD of a PLL that runs does nothing.
    ///
    /// Table 277: VCOPD is "PLL VCO powerdown". An RP2040 B1 whose clk_sys ran
    /// from the PLL went on at 125 MHz with it set, and had LOCK.
    #[test]
    fn a_running_pll_goes_on_with_its_vco_powered_down() {
        let mut chip = chip();
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 125).unwrap();
        chip.write(PLL_SYS + PRIM, Size::Word, 6 << 16 | 2 << 12).unwrap();
        chip.write(PLL_SYS + PWR, Size::Word, ON).unwrap();
        pll_lock(&mut chip);
        chip.write(CLK_SYS_CTRL, Size::Word, 1).unwrap();
        assert_eq!(chip.write(PLL_SYS + PWR, Size::Word, ON | 1 << 5), Ok(()));
        assert_eq!(chip.read(PLL_SYS + PWR, Size::Word), Ok(0x24));
        assert_eq!(chip.read(PLL_SYS + CS, Size::Word), Ok(LOCK | 1));
        assert_eq!(chip.chip.clock().hz(), 125_000_000);
    }

    /// A PLL's output is its reference times the feedback divider over the two
    /// post dividers.
    ///
    /// Section 2.18.2: the output is "( FREF / REFDIV ) × FBDIV / ( POSTDIV1 ×
    /// POSTDIV2 )", and with a 12 MHz crystal and an FBDIV of 100, "A POSTDIV1
    /// value of 6 and a POSTDIV2 value of 2 would divide this by 12 in total,
    /// producing a clean 100 MHz". Table 279: POSTDIV1 is bits 18 to 16 of PRIM
    /// and POSTDIV2 bits 14 to 12. Table 224: 0 in AUXSRC of CLK_SYS_CTRL is
    /// the system PLL, and 1 in SRC selects it.
    #[test]
    fn the_output_is_the_reference_times_the_feedback_divider_over_the_post_dividers() {
        let mut chip = chip();
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 100).unwrap();
        chip.write(PLL_SYS + PWR, Size::Word, VCO_ON).unwrap();
        chip.write(PLL_SYS + PRIM, Size::Word, 6 << 16 | 2 << 12).unwrap();
        chip.write(PLL_SYS + PWR, Size::Word, ON).unwrap();
        pll_lock(&mut chip);
        chip.write(CLK_SYS_CTRL, Size::Word, 1).unwrap();
        assert_eq!(chip.chip.clock().hz(), 100_000_000);
    }

    /// The reference divider divides the reference before the VCO multiplies
    /// it.
    ///
    /// Table 276: REFDIV, bits 5 to 0 of CS, "Divides the PLL input reference
    /// clock". 12 MHz / 2 * 200 is 1200 MHz, which the post dividers divide by
    /// 4 * 3.
    #[test]
    fn the_reference_divider_divides_the_reference() {
        let mut chip = chip();
        chip.write(PLL_SYS + CS, Size::Word, 2).unwrap();
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 200).unwrap();
        chip.write(PLL_SYS + PRIM, Size::Word, 4 << 16 | 3 << 12).unwrap();
        chip.write(PLL_SYS + PWR, Size::Word, ON).unwrap();
        pll_lock(&mut chip);
        chip.write(CLK_SYS_CTRL, Size::Word, 1).unwrap();
        assert_eq!(chip.chip.clock().hz(), 100_000_000);
    }

    /// A PLL whose dividers break the limits of the datasheet is a fault.
    ///
    /// Section 2.18.2: "Minimum reference frequency ( FREF / REFDIV ) is 5
    /// MHz", "Oscillator frequency ( FOUTVCO ) must be in the range 750 MHz ->
    /// 1600 MHz", "Feedback divider ( FBDIV ) must be in the range 16 -> 320",
    /// and with a 12 MHz crystal "FBDIV must remain in the range 63 -> 133".
    /// Table 276: "Behaviour is undefined for div=0".
    #[test]
    fn a_pll_outside_its_limits_is_not_modelled() {
        let cases = [
            (1, 62, "a PLL with its VCO outside 750 MHz to 1600 MHz"),
            (1, 134, "a PLL with its VCO outside 750 MHz to 1600 MHz"),
            (1, 15, "a PLL with a feedback divider outside 16 to 320"),
            (1, 321, "a PLL with a feedback divider outside 16 to 320"),
            (3, 320, "a PLL with a reference of less than 5 MHz"),
            (0, 100, "a REFDIV of 0, for which the behaviour is undefined"),
        ];
        for (refdiv, fbdiv, what) in cases {
            let mut chip = chip();
            chip.write(PLL_USB + CS, Size::Word, refdiv).unwrap();
            chip.write(PLL_USB + FBDIV_INT, Size::Word, fbdiv).unwrap();
            assert_eq!(chip.write(PLL_USB + PWR, Size::Word, VCO_ON), unmodelled("PLL_USB", what));
            assert_eq!(chip.read(PLL_USB + CS, Size::Word), Ok(refdiv));
        }
        for fbdiv in [63, 133] {
            let mut chip = chip();
            chip.write(PLL_USB + FBDIV_INT, Size::Word, fbdiv).unwrap();
            assert_eq!(chip.write(PLL_USB + PWR, Size::Word, VCO_ON), Ok(()));
        }
    }

    /// Starting a PLL before the crystal oscillator is stable is a fault.
    ///
    /// Section 2.15.2.2: "software must wait for the XOSC_STABLE flag to be set
    /// before starting the PLLs".
    #[test]
    fn starting_a_pll_before_the_crystal_oscillator_is_stable_is_not_modelled() {
        let mut chip = crate::tests::chip_with_crystal();
        crate::tests::release(&mut chip, "PLL_SYS");
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 100).unwrap();
        let what = "a clock from a crystal oscillator that is not stable";
        assert_eq!(chip.write(PLL_SYS + PWR, Size::Word, VCO_ON), unmodelled("PLL_SYS", what));
    }

    /// A change of REFDIV or FBDIV while the VCO runs, and the bypass, are
    /// faults.
    ///
    /// Table 276: "PLL output will be unpredictable during refdiv changes, wait
    /// for lock=1 before using it", and with BYPASS, bit 8, "the output will
    /// glitch". The datasheet does not say when LOCK returns.
    #[test]
    fn a_change_of_a_running_plls_dividers_and_the_bypass_are_not_modelled() {
        let mut chip = chip();
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 100).unwrap();
        chip.write(PLL_SYS + PWR, Size::Word, VCO_ON).unwrap();
        let change = "a change of REFDIV or FBDIV while the VCO runs";
        assert_eq!(chip.write(PLL_SYS + FBDIV_INT, Size::Word, 120), unmodelled("PLL_SYS", change));
        assert_eq!(chip.write(PLL_SYS + CS, Size::Word, 2), unmodelled("PLL_SYS", change));
        let bypass = "the bypass of a PLL";
        assert_eq!(chip.write(PLL_USB + CS, Size::Word, 1 << 8 | 1), unmodelled("PLL_USB", bypass));
        // Writing the same values again changes nothing.
        assert_eq!(chip.write(PLL_SYS + FBDIV_INT, Size::Word, 100), Ok(()));
    }

    /// A change of the PLL that the system clock runs from is a fault, and the
    /// other PLL stays free.
    ///
    /// Section 2.15.2.5: "the PLL output cannot be used during changes to the
    /// reference clock divider, the output dividers or the bypass mode".
    #[test]
    fn a_pll_that_the_system_clock_runs_from_cannot_be_changed() {
        let mut chip = chip();
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 100).unwrap();
        chip.write(PLL_SYS + PRIM, Size::Word, 6 << 16 | 2 << 12).unwrap();
        chip.write(PLL_SYS + PWR, Size::Word, ON).unwrap();
        pll_lock(&mut chip);
        chip.write(CLK_SYS_CTRL, Size::Word, 1).unwrap();
        let what = "a change of the PLL that clk_sys runs from";
        assert_eq!(
            chip.write(PLL_SYS + PRIM, Size::Word, 5 << 16 | 2 << 12),
            unmodelled("PLL_SYS", what)
        );
        assert_eq!(chip.write(PLL_SYS + PWR, Size::Word, 0x2D), unmodelled("PLL_SYS", what));
        assert_eq!(chip.chip.clock().hz(), 100_000_000);
        // The other PLL is free.
        chip.write(PLL_USB + FBDIV_INT, Size::Word, 100).unwrap();
        assert_eq!(chip.write(PLL_USB + PWR, Size::Word, ON), Ok(()));
    }

    /// A reset of the chip powers the PLLs down, and the system clock is the
    /// ring oscillator's again.
    ///
    /// Tables 276 and 277: CS resets with REFDIV at 1, and PWR with VCOPD,
    /// POSTDIVPD, DSMPD and PD at 1. Section 2.13.2: after reset "clk_sys is
    /// running from clk_ref".
    #[test]
    fn a_chip_reset_powers_the_plls_down() {
        let mut chip = chip();
        chip.write(PLL_SYS + FBDIV_INT, Size::Word, 100).unwrap();
        chip.write(PLL_SYS + PRIM, Size::Word, 6 << 16 | 2 << 12).unwrap();
        chip.write(PLL_SYS + PWR, Size::Word, ON).unwrap();
        pll_lock(&mut chip);
        chip.write(CLK_SYS_CTRL, Size::Word, 1).unwrap();
        assert_eq!(chip.reset(Reset::External), Ok(()));
        assert_eq!(chip.chip.clock().hz(), 6_500_000);
        crate::tests::release(&mut chip, "PLL_SYS");
        assert_eq!(chip.read(PLL_SYS + CS, Size::Word), Ok(1));
        assert_eq!(chip.read(PLL_SYS + PWR, Size::Word), Ok(0x2D));
    }
}
