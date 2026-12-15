//! The clocks block: RP2040 datasheet section 2.15.
//!
//! The reference clock and the system clock have their generators.
//! `clk_ref` runs from the ring oscillator or the crystal oscillator,
//! divided by a whole number. `clk_sys` runs from `clk_ref`, or from its
//! auxiliary source, which is one of the PLLs or of the oscillators,
//! divided by a whole number. The system clock is the chip's clock here:
//! a write that changes its frequency changes how long the chip's cycles
//! are from then on.
//!
//! The oscillators and the PLLs have their own registers, see
//! [`crate::rosc`], [`crate::xosc`] and [`crate::pll`]. What they and the
//! generators come to together is the [`Tree`], which the chip's
//! peripherals share.
//!
//! Not modelled, and faults: the auxiliary source of `clk_ref`, a clock
//! on a pin, a source that gives no clock, a `clk_sys` above the 133 MHz
//! that the chip is made for, a fractional divisor, a change of the
//! auxiliary source while it is selected, which "will glitch" (table
//! 224), the resus circuit, and the other generators. The
//! wake enable registers, WAKE_EN0 and WAKE_EN1, hold only every clock
//! enabled, as after reset: nothing here can stop a peripheral's clock
//! yet.
// TODO: the glitchless multiplexer "does not switch instantaneously", and
// SELECTED "may briefly show all-0s" (table 223). The datasheet does not
// say for how long. The model switches at once.

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;

use crate::bus::{Block, Modelled, Refused};
use crate::{Shared, resets};

const CLK_REF_CTRL: u32 = 0x030;
const CLK_REF_DIV: u32 = 0x034;
const CLK_REF_SELECTED: u32 = 0x038;
const CLK_SYS_CTRL: u32 = 0x03C;
const CLK_SYS_DIV: u32 = 0x040;
const CLK_SYS_SELECTED: u32 = 0x044;
const CLK_SYS_RESUS_CTRL: u32 = 0x078;
const WAKE_EN0: u32 = 0x0A0;
const WAKE_EN1: u32 = 0x0A4;

/// The clock enables of WAKE_EN0 (table 248): every bit.
const WAKE_EN0_CLOCKS: u32 = 0xFFFF_FFFF;
/// The clock enables of WAKE_EN1 (table 249): bits 14 to 0. The others
/// are reserved.
const WAKE_EN1_CLOCKS: u32 = 0x0000_7FFF;

/// CLK_REF_CTRL (table 221): AUXSRC in bits 6 and 5, and SRC in bits 1
/// and 0, where 0 is the ring oscillator, 1 the auxiliary source and 2
/// the crystal oscillator.
const REF_AUXSRC: u32 = 3 << 5;
const REF_SRC: u32 = 3;
const REF_SRC_ROSC: u32 = 0;
const REF_SRC_XOSC: u32 = 2;
/// CLK_REF_DIV (table 222): INT in bits 9 and 8.
const REF_INT: u32 = 3 << 8;
/// CLK_SYS_CTRL (table 224): AUXSRC in bits 7 to 5, where 0 is the system
/// PLL, 1 the USB PLL, 2 the ring oscillator and 3 the crystal
/// oscillator, and SRC in bit 0, where 0 is `clk_ref` and 1 the auxiliary
/// source.
const SYS_AUXSRC: u32 = 7 << 5;
const SYS_SRC: u32 = 1;
/// The most that `clk_sys` may be: the chip's clock generators have
/// "maximum frequencies", and "For the system PLL this is 133 MHz"
/// (section 2.18.2).
const SYS_MAX_HZ: u64 = 133_000_000;
/// CLK_SYS_DIV (table 225): INT in bits 31 to 8, and FRAC below.
const SYS_FRAC: u32 = 0xFF;
/// CLK_SYS_RESUS_CTRL (table 238): TIMEOUT in bits 7 to 0. ENABLE, FRCE
/// and CLEAR, bits 8, 12 and 16, are the resus circuit's.
const RESUS_TIMEOUT: u32 = 0xFF;
const RESUS: u32 = 1 << 16 | 1 << 12 | 1 << 8;

/// The registers the model implements. The others are faults. The wake
/// enables reset with every clock enabled (section 2.15.3.5).
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CLK_REF_CTRL", offset: CLK_REF_CTRL, reset: Some(0) },
    Modelled { name: "CLK_REF_DIV", offset: CLK_REF_DIV, reset: Some(1 << 8) },
    Modelled { name: "CLK_REF_SELECTED", offset: CLK_REF_SELECTED, reset: Some(1) },
    Modelled { name: "CLK_SYS_CTRL", offset: CLK_SYS_CTRL, reset: Some(0) },
    Modelled { name: "CLK_SYS_DIV", offset: CLK_SYS_DIV, reset: Some(1 << 8) },
    Modelled { name: "CLK_SYS_SELECTED", offset: CLK_SYS_SELECTED, reset: Some(1) },
    Modelled { name: "CLK_SYS_RESUS_CTRL", offset: CLK_SYS_RESUS_CTRL, reset: Some(0xFF) },
    Modelled { name: "WAKE_EN0", offset: WAKE_EN0, reset: Some(WAKE_EN0_CLOCKS) },
    Modelled { name: "WAKE_EN1", offset: WAKE_EN1, reset: Some(WAKE_EN1_CLOCKS) },
];

/// What a PLL gives the clock generators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Pll {
    /// Its oscillator is powered down.
    Off,
    /// It is locked, with its post dividers powered down.
    Locked,
    /// It is locked, and its output has this frequency, in hertz.
    Out(u64),
}

/// The chip's clocks: the frequencies of the oscillators and the PLLs,
/// and the registers of the generators that choose among them and divide
/// them.
#[derive(Clone, Copy)]
pub(crate) struct Tree {
    /// The frequency of the ring oscillator's output after reset, in
    /// hertz.
    pub(crate) nominal_rosc_hz: u64,
    /// The frequency of the ring oscillator's output, in hertz.
    rosc_hz: u64,
    /// The frequency of the board's crystal, in hertz, if it has one.
    pub(crate) crystal_hz: Option<u64>,
    /// When the crystal oscillator is stable, if it is enabled.
    pub(crate) xosc_stable_at: Option<Time>,
    /// The system PLL and the USB PLL.
    pub(crate) plls: [Pll; 2],
    ref_ctrl: u32,
    ref_div: u32,
    sys_ctrl: u32,
    sys_div: u32,
}

impl Tree {
    /// As after reset, with the ring oscillator at `rosc_hz` and a crystal
    /// of `crystal_hz`, if the board has one: "clk_ref is running from the
    /// ring oscillator with no divider. clk_sys is running from clk_ref"
    /// (section 2.13.2).
    pub(crate) fn new(rosc_hz: u64, crystal_hz: Option<u64>) -> Tree {
        Tree {
            nominal_rosc_hz: rosc_hz,
            rosc_hz,
            crystal_hz,
            xosc_stable_at: None,
            plls: [Pll::Off; 2],
            ref_ctrl: 0,
            ref_div: 1 << 8,
            sys_ctrl: 0,
            sys_div: 1 << 8,
        }
    }

    /// The tree with the ring oscillator's output at `rosc_hz`.
    pub(crate) fn with_rosc(self, rosc_hz: u64) -> Tree {
        Tree { rosc_hz, ..self }
    }

    /// The tree with the crystal oscillator stable at `stable_at`, or
    /// disabled.
    pub(crate) fn with_xosc(self, stable_at: Option<Time>) -> Tree {
        Tree { xosc_stable_at: stable_at, ..self }
    }

    /// The tree with `pll` as what the PLL `index` gives.
    pub(crate) fn with_pll(mut self, index: usize, pll: Pll) -> Tree {
        self.plls[index] = pll;
        self
    }

    /// The tree with the PLLs off that RESETS holds in reset, going by
    /// `held`, its RESET register.
    pub(crate) fn without_plls(mut self, held: u32) -> Tree {
        for (pll, name) in self.plls.iter_mut().zip(["PLL_SYS", "PLL_USB"]) {
            if held & resets::bit(name).expect("RESETS has the PLLs") != 0 {
                *pll = Pll::Off;
            }
        }
        self
    }

    /// The frequency of the crystal oscillator at `now`, in hertz, if its
    /// output can be used: "software must wait for the XOSC_STABLE flag
    /// to be set before starting the PLLs and before changing any clock
    /// generators to use it" (section 2.15.2.2).
    pub(crate) fn xosc_hz(&self, now: Time) -> Option<u64> {
        self.xosc_stable_at.filter(|&at| now >= at).and(self.crystal_hz)
    }

    /// Whether `clk_sys` runs from the PLL `index`.
    pub(crate) fn runs_from_pll(&self, index: usize) -> bool {
        self.sys_ctrl & SYS_SRC != 0 && (self.sys_ctrl & SYS_AUXSRC) >> 5 == index as u32
    }

    /// The frequency of `clk_sys` at `now`, in hertz, or what about the
    /// tree has no model.
    ///
    /// An INT of 0 is a division "by 2^16" (tables 222 and 225). A
    /// frequency that is not a whole number of hertz is rounded down.
    fn sys_hz(&self, now: Time) -> Result<u64, &'static str> {
        let xosc = self.xosc_hz(now).ok_or("a clock from a crystal oscillator that is not stable");
        let divisor = |int: u32| if int == 0 { 1 << 16 } else { u64::from(int) };
        let ref_source = match self.ref_ctrl & REF_SRC {
            REF_SRC_ROSC => self.rosc_hz,
            REF_SRC_XOSC => xosc?,
            _ => return Err("clk_ref from its auxiliary source"),
        };
        let ref_hz = ref_source / divisor((self.ref_div & REF_INT) >> 8);
        let pll = |index: usize| match self.plls[index] {
            Pll::Out(hz) => Ok(hz),
            _ => Err("clk_sys from a PLL that has no output"),
        };
        let source = match (self.sys_ctrl & SYS_SRC, (self.sys_ctrl & SYS_AUXSRC) >> 5) {
            (0, _) => ref_hz,
            (_, 0) => pll(0)?,
            (_, 1) => pll(1)?,
            (_, 2) => self.rosc_hz,
            (_, 3) => xosc?,
            _ => return Err("clk_sys from a clock on a pin"),
        };
        if self.sys_div & SYS_FRAC != 0 {
            return Err("a fractional divisor of clk_sys");
        }
        Ok(source / divisor(self.sys_div >> 8))
    }

    /// Make this the chip's clocks, if the model has what it asks for,
    /// and change the chip's clock if `clk_sys` is another now. For the
    /// register write that changed an oscillator or a generator.
    pub(crate) fn set(self, cx: &mut BusCx) -> Result<(), Refused> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let hz = self.sys_hz(now).map_err(Refused::Unmodelled)?;
        if hz == 0 {
            return Err(Refused::Unmodelled("a clk_sys of less than 1 Hz"));
        }
        if hz > SYS_MAX_HZ {
            return Err(Refused::Unmodelled("a clk_sys of more than 133 MHz"));
        }
        cx.shared_mut::<Shared>().clocks = self;
        if hz != cx.clock.hz() {
            cx.set_frequency(cx.cycle, hz);
        }
        Ok(())
    }
}

/// The registers of CLOCKS that are not in the [`Tree`].
pub(crate) struct Clocks {
    resus_timeout: u32,
}

impl Default for Clocks {
    fn default() -> Self {
        Clocks { resus_timeout: 0xFF }
    }
}

impl Block for Clocks {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let tree = cx.shared::<Shared>().clocks;
        match offset {
            CLK_REF_CTRL => Ok(tree.ref_ctrl),
            CLK_REF_DIV => Ok(tree.ref_div),
            // "one decoded bit for each of the clock sources enumerated
            // in the CTRL SRC field" (tables 223 and 226).
            CLK_REF_SELECTED => Ok(1 << (tree.ref_ctrl & REF_SRC)),
            CLK_SYS_CTRL => Ok(tree.sys_ctrl),
            CLK_SYS_DIV => Ok(tree.sys_div),
            CLK_SYS_SELECTED => Ok(1 << (tree.sys_ctrl & SYS_SRC)),
            CLK_SYS_RESUS_CTRL => Ok(self.resus_timeout),
            // Every clock is enabled, as a write of anything else is
            // refused. The datasheet does not say what the reserved bits
            // of WAKE_EN1 read. They read 0 here, as in the reset value
            // that Raspberry Pi's SVD gives.
            WAKE_EN0 => Ok(WAKE_EN0_CLOCKS),
            WAKE_EN1 => Ok(WAKE_EN1_CLOCKS),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let read_only = Err(Refused::Unmodelled("a write to a read-only register"));
        let enabled = |clocks: u32| match value & clocks == clocks {
            true => Ok(()),
            false => Err(Refused::Unmodelled("a clock disabled in wake mode (WAKE_EN0, WAKE_EN1)")),
        };
        let tree = cx.shared::<Shared>().clocks;
        match offset {
            CLK_REF_CTRL => Tree { ref_ctrl: value & (REF_AUXSRC | REF_SRC), ..tree }.set(cx),
            CLK_REF_DIV => Tree { ref_div: value & REF_INT, ..tree }.set(cx),
            CLK_SYS_CTRL => {
                let new = value & (SYS_AUXSRC | SYS_SRC);
                let aux_selected = tree.sys_ctrl & new & SYS_SRC != 0;
                if aux_selected && (tree.sys_ctrl ^ new) & SYS_AUXSRC != 0 {
                    return Err(Refused::Unmodelled(
                        "a change of the auxiliary source of clk_sys while it is selected",
                    ));
                }
                Tree { sys_ctrl: new, ..tree }.set(cx)
            }
            CLK_SYS_DIV => Tree { sys_div: value, ..tree }.set(cx),
            // Read-only in tables 223 and 226, which do not say what a
            // write does.
            CLK_REF_SELECTED | CLK_SYS_SELECTED => read_only,
            CLK_SYS_RESUS_CTRL if value & RESUS != 0 => {
                Err(Refused::Unmodelled("the resus circuit"))
            }
            CLK_SYS_RESUS_CTRL => {
                self.resus_timeout = value & RESUS_TIMEOUT;
                Ok(())
            }
            WAKE_EN0 => enabled(WAKE_EN0_CLOCKS),
            WAKE_EN1 => enabled(WAKE_EN1_CLOCKS),
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the clocks.
    fn reset(&mut self) {}

    /// The chip's clock and the tree return to what they are after reset
    /// with the chip.
    fn chip_reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Clocks::default();
    }
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::Fault;
    use microsim_core::peripheral::Size;

    const CLOCKS: u32 = 0x4000_8000;
    const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
    const CLK_REF_DIV: u32 = CLOCKS + 0x34;
    const CLK_REF_SELECTED: u32 = CLOCKS + 0x38;
    const CLK_SYS_CTRL: u32 = CLOCKS + 0x3C;
    const CLK_SYS_DIV: u32 = CLOCKS + 0x40;
    const CLK_SYS_SELECTED: u32 = CLOCKS + 0x44;
    const CLK_SYS_RESUS_CTRL: u32 = CLOCKS + 0x78;
    const PLL_SYS: u32 = 0x4002_8000;
    const PLL_USB: u32 = 0x4002_C000;
    const WAKE_EN0: u32 = 0x4000_80A0;
    const WAKE_EN1: u32 = 0x4000_80A4;

    /// The ring oscillator's frequency in the chip's description.
    const ROSC_HZ: u64 = 6_500_000;

    fn unmodelled(what: &'static str) -> Result<(), Fault> {
        Err(Fault::UnmodelledIn { peripheral: "CLOCKS".into(), what })
    }

    fn chip() -> Standalone {
        crate::tests::chip()
    }

    /// Every clock is enabled in wake mode after reset.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 248 and 249: every bit of WAKE_EN0, at offset
    /// 0x0a0, and bits 14 to 0 of WAKE_EN1, at 0x0a4, reset to 1. Section 2.15.3.5: "by default all
    /// clocks are enabled".
    #[test]
    fn every_clock_is_enabled_in_wake_mode_after_reset() {
        let mut chip = chip();
        assert_eq!(chip.read(WAKE_EN0, Size::Word), Ok(0xFFFF_FFFF));
        assert_eq!(chip.read(WAKE_EN1, Size::Word), Ok(0x0000_7FFF));
    }

    /// Writing all ones to the wake enable registers, as the boot ROM does, changes nothing.
    ///
    /// Table 249 has bits 31 to 15 of WAKE_EN1 as reserved.
    #[test]
    fn enabling_every_clock_again_changes_nothing() {
        let mut chip = chip();
        for register in [WAKE_EN0, WAKE_EN1] {
            assert_eq!(chip.write(register, Size::Word, 0xFFFF_FFFF), Ok(()));
        }
        assert_eq!(chip.read(WAKE_EN0, Size::Word), Ok(0xFFFF_FFFF));
        assert_eq!(chip.read(WAKE_EN1, Size::Word), Ok(0x0000_7FFF));
    }

    /// Disabling a clock in wake mode is a fault.
    ///
    /// Section 2.15.3.5: the registers "enable the clocks when the system is awake". Stopping a
    /// peripheral's clock has no model.
    #[test]
    fn disabling_a_clock_is_not_modelled() {
        let unmodelled = Err(Fault::UnmodelledIn {
            peripheral: "CLOCKS".into(),
            what: "a clock disabled in wake mode (WAKE_EN0, WAKE_EN1)",
        });
        // CLK_SYS_SIO, and CLK_SYS_XOSC.
        assert_eq!(chip().write(WAKE_EN0, Size::Word, !(1 << 23)), unmodelled);
        assert_eq!(chip().write(WAKE_EN1, Size::Word, 0x3FFF), unmodelled);
    }

    /// After reset the system clock is the ring oscillator's, through clk_ref.
    ///
    /// Section 2.13.2: "In the initial configuration clk_ref is running from the ring oscillator
    /// with no divider. clk_sys is running from clk_ref." Tables 221 to 226 give the registers
    /// after reset, with both SELECTED registers at 1: the first source of each. Table 221 has the
    /// reset value of SRC of CLK_REF_CTRL as undef. The model reads 0, the ring oscillator, which
    /// section 2.13.2 and CLK_REF_SELECTED agree on.
    #[test]
    fn after_reset_the_system_clock_is_the_ring_oscillators() {
        let mut chip = chip();
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
        for (register, value) in [
            (CLK_REF_CTRL, 0),
            (CLK_REF_DIV, 1 << 8),
            (CLK_REF_SELECTED, 1),
            (CLK_SYS_CTRL, 0),
            (CLK_SYS_DIV, 1 << 8),
            (CLK_SYS_SELECTED, 1),
        ] {
            assert_eq!(chip.read(register, Size::Word), Ok(value), "{register:#x}");
        }
    }

    /// The dividers of clk_ref and clk_sys both divide the system clock, and 0 divides by 2^16.
    ///
    /// Table 222: INT, bits 9 and 8 of CLK_REF_DIV, is the "Integer component of the divisor, 0 ->
    /// divide by 2^16". Table 225: INT of CLK_SYS_DIV is bits 31 to 8. Section 2.15.3.3: "All
    /// dividers support on-the-fly divisor changes".
    #[test]
    fn the_dividers_of_both_generators_slow_the_system_clock() {
        let mut chip = chip();
        chip.write(CLK_REF_DIV, Size::Word, 2 << 8 | 0xFF).unwrap();
        assert_eq!(chip.read(CLK_REF_DIV, Size::Word), Ok(2 << 8));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ / 2);
        chip.write(CLK_SYS_DIV, Size::Word, 5 << 8).unwrap();
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ / 10);
        chip.write(CLK_REF_DIV, Size::Word, 0).unwrap();
        chip.write(CLK_SYS_DIV, Size::Word, 1 << 8).unwrap();
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ / 65536);
    }

    /// A change of the system clock's divider changes the length of the cycles after the write
    /// only.
    ///
    /// Section 2.15.3.3: the divider does this "by synchronising the divisor change to the end of
    /// the clock cycle". A cycle before the write keeps its time, and those after it have the new
    /// length: 6.5 MHz divided by 13 is 500 kHz.
    #[test]
    fn a_change_of_the_system_clock_holds_from_the_write_on() {
        let mut chip = chip();
        chip.run(13).unwrap();
        let (cycle, time) = (chip.cycles(), chip.now());
        chip.write(CLK_SYS_DIV, Size::Word, 13 << 8).unwrap();
        assert_eq!(chip.time_of_cycle(cycle), time);
        let later = chip.time_of_cycle(cycle + 1_000_000);
        assert_eq!(later.as_ps() - time.as_ps(), 2_000_000_000_000);
    }

    /// The system clock runs from clk_ref or from its auxiliary source, as SRC of CLK_SYS_CTRL
    /// selects.
    ///
    /// Table 224: SRC of CLK_SYS_CTRL, bit 0, is 0 for clk_ref and 1 for clksrc_clk_sys_aux, and
    /// AUXSRC, bits 7 to 5, is 2 for rosc_clksrc. Table 226: CLK_SYS_SELECTED has "one decoded bit
    /// for each of the clock sources enumerated in the CTRL SRC field". The auxiliary source does
    /// not pass the divider of clk_ref.
    #[test]
    fn the_system_clock_runs_from_the_reference_clock_or_from_its_auxiliary_source() {
        let mut chip = chip();
        chip.write(CLK_REF_DIV, Size::Word, 2 << 8).unwrap();
        chip.write(CLK_SYS_CTRL, Size::Word, 2 << 5).unwrap();
        assert_eq!(chip.read(CLK_SYS_SELECTED, Size::Word), Ok(1));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ / 2);
        chip.write(CLK_SYS_CTRL, Size::Word, 2 << 5 | 1).unwrap();
        assert_eq!(chip.read(CLK_SYS_CTRL, Size::Word), Ok(2 << 5 | 1));
        assert_eq!(chip.read(CLK_SYS_SELECTED, Size::Word), Ok(2));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
    }

    /// The reference clock runs from the crystal oscillator once that is stable.
    ///
    /// Table 221: SRC of CLK_REF_CTRL, bits 1 and 0, is 2 for xosc_clksrc. Table 223:
    /// CLK_REF_SELECTED has "one decoded bit for each of the clock sources". Section 2.15.2.2:
    /// "software must wait for the XOSC_STABLE flag to be set" before "changing any clock
    /// generators to use it".
    #[test]
    fn the_reference_clock_runs_from_the_crystal_oscillator_once_that_is_stable() {
        let unstable = "a clock from a crystal oscillator that is not stable";
        let mut chip = crate::tests::chip_with_crystal();
        assert_eq!(chip.write(CLK_REF_CTRL, Size::Word, 2), unmodelled(unstable));
        let mut chip = crate::tests::chip_with_xosc();
        chip.write(CLK_REF_CTRL, Size::Word, 2).unwrap();
        assert_eq!(chip.read(CLK_REF_SELECTED, Size::Word), Ok(1 << 2));
        assert_eq!(chip.chip.clock().hz(), 12_000_000);
        chip.write(CLK_REF_DIV, Size::Word, 3 << 8).unwrap();
        assert_eq!(chip.chip.clock().hz(), 4_000_000);
    }

    /// The system clock runs from either PLL or from the crystal oscillator as its auxiliary
    /// source.
    ///
    /// Table 224: AUXSRC of CLK_SYS_CTRL is 0 for clksrc_pll_sys, 1 for clksrc_pll_usb and 3 for
    /// xosc_clksrc. Section 2.18.3: the system PLL gives 125 MHz as "12MHz * 125 = 1500MHz / 6 /
    /// 2", and the USB PLL 48 MHz as "12MHz * 100 = 1200MHz / 5 / 5". The source is changed with
    /// the glitchless multiplexer on clk_ref, as AUXSRC "will glitch when switching".
    #[test]
    fn the_system_clock_runs_from_a_pll_or_from_the_crystal_oscillator() {
        let mut chip = crate::tests::chip_with_xosc();
        for (pll, fbdiv, prim) in
            [(PLL_SYS, 125, 6 << 16 | 2 << 12), (PLL_USB, 100, 5 << 16 | 5 << 12)]
        {
            chip.write(pll + 0x8, Size::Word, fbdiv).unwrap();
            chip.write(pll + 0xC, Size::Word, prim).unwrap();
            chip.write(pll + 0x4, Size::Word, 0x04).unwrap();
        }
        for (auxsrc, hz) in [(0, 125_000_000), (1, 48_000_000), (3, 12_000_000)] {
            chip.write(CLK_SYS_CTRL, Size::Word, auxsrc << 5).unwrap();
            chip.write(CLK_SYS_CTRL, Size::Word, auxsrc << 5 | 1).unwrap();
            assert_eq!(chip.read(CLK_SYS_SELECTED, Size::Word), Ok(2));
            assert_eq!(chip.chip.clock().hz(), hz);
            chip.write(CLK_SYS_CTRL, Size::Word, auxsrc << 5).unwrap();
        }
        // The divider divides a PLL's clock as any other.
        chip.write(CLK_SYS_DIV, Size::Word, 5 << 8).unwrap();
        chip.write(CLK_SYS_CTRL, Size::Word, 1).unwrap();
        assert_eq!(chip.chip.clock().hz(), 25_000_000);
    }

    /// A system clock from a PLL that gives no output is a fault.
    ///
    /// Section 2.15.2.5: "When a PLL is started, its output cannot be used until the PLL locks". A
    /// PLL that is powered down, as after reset, or whose post dividers are, gives no clock.
    #[test]
    fn a_system_clock_from_a_pll_without_an_output_is_not_modelled() {
        let none = "clk_sys from a PLL that has no output";
        let mut chip = crate::tests::chip_with_xosc();
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 1), unmodelled(none));
        // Locked, with the post dividers powered down.
        chip.write(PLL_USB + 0x8, Size::Word, 100).unwrap();
        chip.write(PLL_USB + 0x4, Size::Word, 0x0C).unwrap();
        chip.write(CLK_SYS_CTRL, Size::Word, 1 << 5).unwrap();
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 1 << 5 | 1), unmodelled(none));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
    }

    /// A system clock above 133 MHz is a fault.
    ///
    /// Section 2.18.2: "the maximum frequencies of the chip's clock generators (attached to
    /// FOUTPOSTDIV) must be respected. For the system PLL this is 133 MHz". Here it gives 12 MHz *
    /// 125 / 6, which is 250 MHz, and half of that is allowed.
    #[test]
    fn a_system_clock_above_133_megahertz_is_not_modelled() {
        let mut chip = crate::tests::chip_with_xosc();
        chip.write(PLL_SYS + 0x8, Size::Word, 125).unwrap();
        chip.write(PLL_SYS + 0xC, Size::Word, 6 << 16 | 1 << 12).unwrap();
        chip.write(PLL_SYS + 0x4, Size::Word, 0x04).unwrap();
        let fast = "a clk_sys of more than 133 MHz";
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 1), unmodelled(fast));
        chip.write(CLK_SYS_DIV, Size::Word, 2 << 8).unwrap();
        chip.write(CLK_SYS_CTRL, Size::Word, 1).unwrap();
        assert_eq!(chip.chip.clock().hz(), 125_000_000);
    }

    /// The other clock sources, a change of a selected auxiliary source and a fractional divisor
    /// are faults.
    ///
    /// Tables 221 and 224 list the other sources: the auxiliary source of clk_ref, and the clock
    /// inputs, which are 4 and 5 in AUXSRC of CLK_SYS_CTRL. Table 224: AUXSRC "will glitch when
    /// switching". Section 2.15.3.3: a fractional divisor "yields a jittery clock".
    #[test]
    fn the_other_sources_and_a_fractional_divisor_are_not_modelled() {
        let mut chip = chip();
        let aux = "clk_ref from its auxiliary source";
        assert_eq!(chip.write(CLK_REF_CTRL, Size::Word, 1), unmodelled(aux));
        // The auxiliary source can be chosen while it is not selected.
        chip.write(CLK_REF_CTRL, Size::Word, 1 << 5).unwrap();
        assert_eq!(chip.read(CLK_REF_CTRL, Size::Word), Ok(1 << 5));
        assert_eq!(chip.read(CLK_REF_SELECTED, Size::Word), Ok(1));
        chip.write(CLK_SYS_CTRL, Size::Word, 4 << 5).unwrap();
        let pin = "clk_sys from a clock on a pin";
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 4 << 5 | 1), unmodelled(pin));
        chip.write(CLK_SYS_CTRL, Size::Word, 2 << 5 | 1).unwrap();
        let glitch = "a change of the auxiliary source of clk_sys while it is selected";
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 3 << 5 | 1), unmodelled(glitch));
        let fraction = "a fractional divisor of clk_sys";
        assert_eq!(chip.write(CLK_SYS_DIV, Size::Word, 1 << 8 | 0x80), unmodelled(fraction));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
    }

    /// The resus timeout holds what is written to it, and enabling, forcing or clearing a resus is
    /// a fault.
    ///
    /// Table 238: TIMEOUT is bits 7 to 0 of CLK_SYS_RESUS_CTRL and resets to 0xff. ENABLE, FRCE and
    /// CLEAR are bits 8, 12 and 16.
    #[test]
    fn the_resus_timeout_holds_its_value_and_the_circuit_is_not_modelled() {
        let mut chip = chip();
        assert_eq!(chip.read(CLK_SYS_RESUS_CTRL, Size::Word), Ok(0xFF));
        chip.write(CLK_SYS_RESUS_CTRL, Size::Word, 0).unwrap();
        assert_eq!(chip.read(CLK_SYS_RESUS_CTRL, Size::Word), Ok(0));
        for bit in [8, 12, 16] {
            let resus = unmodelled("the resus circuit");
            assert_eq!(chip.write(CLK_SYS_RESUS_CTRL, Size::Word, 1 << bit), resus);
        }
    }

    /// A write to CLK_REF_SELECTED or CLK_SYS_SELECTED is a fault.
    ///
    /// Tables 223 and 226 have the SELECTED registers as read-only and do not say what a write
    /// does.
    #[test]
    fn a_write_to_a_selected_register_is_not_modelled() {
        let mut chip = chip();
        for register in [CLK_REF_SELECTED, CLK_SYS_SELECTED] {
            let read_only = unmodelled("a write to a read-only register");
            assert_eq!(chip.write(register, Size::Word, 1), read_only);
        }
    }

    /// A reset of the chip returns the system clock to the ring oscillator, undivided.
    ///
    /// Section 2.12.5: a reset of the chip. Section 2.13.2 has the clocks as they are after it.
    #[test]
    fn a_reset_of_the_chip_returns_the_system_clock_to_the_ring_oscillator() {
        let mut chip = chip();
        chip.write(CLK_SYS_DIV, Size::Word, 4 << 8).unwrap();
        chip.reset(microsim_core::peripheral::Reset::External).unwrap();
        assert_eq!(chip.read(CLK_SYS_DIV, Size::Word), Ok(1 << 8));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
    }
}
