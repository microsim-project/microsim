//! The clocks: UM11126 rev 2.8 sections 4.5 and 4.6 and figures 5 and 6.
//!
//! The internal oscillators are the FRO, with an output of 96 MHz and one of
//! 12 MHz that is divided down from it, one of 1 MHz and one of 32 kHz. The
//! board can have a crystal of 16 to 32 MHz and one of 32.768 kHz. MAINCLKSELA
//! and MAINCLKSELB select the main clock from them and from the PLLs, which are
//! in [`crate::pll`], and AHBCLKDIV divides it for the CPU, the buses and the
//! memories. That is the chip's clock here: a write that changes its frequency
//! changes how long the chip's cycles are from then on.
//!
//! The registers are those of SYSCON, ANACTRL and the PMC. What they come to
//! together is the [`Tree`], which the chip's peripherals share.
//!
//! FCCLKSEL and HSLSPICLKSEL select the function clock of each Flexcomm
//! interface, which FLEXFRGnCTRL divides by a fraction but for the high-speed
//! SPI. The fraction's clock has periods of one length here, the average: by
//! section 33.7.2.1 it suppresses edges of its input "as evenly as is
//! practical".
//!
//! A system clock above what the flash keeps up with, by FLASHTIM of FMCCR, or
//! above what the chip is made for is a finding. After reset, FLASHTIM is 0,
//! "for system clock rates up to 11 MHz" (table 113), at a clock of 12 MHz.
//! That is not reported until the firmware makes it faster.
//!
//! Not modelled, and faults: a source that gives no clock, and stopping or
//! resetting the divider of the system clock, the clock on the pin MCLK, and
//! fractional dividers with a DIV other than 0xFF.
// TODO: measure on hardware how long the FRO's outputs take to start and how
// long a selection takes, which "is internally synchronized". Here both happen
// at once. Also what CLOCKGENUPDATELOCKOUT does: by table 112 its reset value
// freezes the clock configuration, which the manual has the firmware change
// without a word about it.
// TODO: the flash has no wait states here. Measure what FLASHTIM and the
// buffers of the flash accelerator cost.

use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::{Rate, Time};
use microsim_core::{Finding, FindingKind};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::pads::{HIGH_SPEED, INTERFACES};
use crate::pll::{Pll, Register};
use crate::pmc::{
    CLOCKENABLE, MAIN, OSC32KPD, OSTIMER_RESET, PDEN, PDEN_FRO32K, PDEN_PLL0, PDEN_PLL0_SSCG,
    PDEN_PLL1, PDEN_USBHSPHY, PDEN_XTAL32K, PDRUNCFG0_RESET, SOFTRESET,
};
use crate::usbphy::Phy;

const MAINCLKSELA: u32 = 0x280;
const MAINCLKSELB: u32 = 0x284;
const PLL0CLKSEL: u32 = 0x290;
/// The first of two each.
const SYSTICKCLKSEL: u32 = 0x260;
const SYSTICKCLKDIV: u32 = 0x300;
const ADCCLKSEL: u32 = 0x2A4;
const PLL1CLKSEL: u32 = 0x294;
const USB0CLKSEL: u32 = 0x2A8;
/// The first of eight.
const CTIMERCLKSEL: u32 = 0x26C;
const FCCLKSEL: u32 = 0x2B0;
const HSLSPICLKSEL: u32 = 0x2D0;
const SCTCLKSEL: u32 = 0x2F0;
const TRACECLKDIV: u32 = 0x308;
/// The first of eight.
const FLEXFRGCTRL: u32 = 0x320;
const AHBCLKDIV: u32 = 0x380;
const FROHFDIV: u32 = 0x388;
const WDTCLKDIV: u32 = 0x38C;
const ADCCLKDIV: u32 = 0x394;
const USB0CLKDIV: u32 = 0x398;
const SCTCLKDIV: u32 = 0x3B4;
const PLL0CLKDIV: u32 = 0x3C4;
const FMCCR: u32 = 0x400;
const PLL1CTRL: u32 = 0x560;
const PLL1STAT: u32 = 0x564;
const PLL1NDEC: u32 = 0x568;
const PLL1MDEC: u32 = 0x56C;
const PLL1PDEC: u32 = 0x570;
const PLL0CTRL: u32 = 0x580;
const PLL0STAT: u32 = 0x584;
const PLL0NDEC: u32 = 0x588;
const PLL0PDEC: u32 = 0x58C;
const PLL0SSCG0: u32 = 0x590;
const PLL0SSCG1: u32 = 0x594;
const CLOCK_CTRL: u32 = 0xA18;

/// SEL of a clock source select register, and its value for no clock.
const SEL: u32 = 7;
const NO_CLOCK: u32 = 7;
/// SEL of FCCLKSEL and CTIMERCLKSEL for the clock on the pin MCLK.
const MCLK: u32 = 5;
/// FLEXFRGnCTRL (table 94): DIV, of which 0xFF gives a denominator of 256 and
/// "all other values are not supported", and MULT.
const FRG_DIV: u32 = 0xFF;
const FRG_MULT_AT: u32 = 8;
/// "The FRG maximum allowed output frequency is 100 MHz" (section 4.5.49).
const FRG_MAX_HZ: u64 = 100_000_000;
/// A divider (table 102): DIV, which divides by one more, RESET, HALT and
/// REQFLAG, which only reads.
const DIV: u32 = 0xFF;
/// That of WDTCLKDIV (table 105).
const WATCHDOG_DIV: u32 = 0x3F;
/// That of ADCCLKDIV (table 106).
const ADC_DIV: u32 = 7;
const DIV_RESET: u32 = 1 << 29;
const DIV_HALT: u32 = 1 << 30;

/// FMCCR (table 113): FLASHTIM, whose 0xB is the last that the table has,
/// PREFOVR, PREFEN, ACCEL, DATACFG and FETCHCFG, of which 3 is reserved.
const FLASHTIM_AT: u32 = 12;
const FLASHTIM: u32 = 0x1F << FLASHTIM_AT;
const FMCCR_BITS: u32 = FLASHTIM | 0x7F;
const PREFEN: u32 = 1 << 5;
const FMCCR_RESET: u32 = 0x1A;
/// The fastest system clock for each FLASHTIM, in hertz.
const FLASH_HZ: [u64; 12] = {
    const MHZ: u64 = 1_000_000;
    [
        11 * MHZ,
        22 * MHZ,
        33 * MHZ,
        44 * MHZ,
        55 * MHZ,
        66 * MHZ,
        77 * MHZ,
        88 * MHZ,
        100 * MHZ,
        115 * MHZ,
        130 * MHZ,
        150 * MHZ,
    ]
};

/// The bits of CLOCK_CTRL (table 140). Bit 0 is reserved, but can be written.
const CLOCK_CTRL_BITS: u32 = 0x3FF;
const FRO1MHZ_CLK_ENA: u32 = 1 << 6;
const PLU_DEGLITCH_CLK_ENA: u32 = 1 << 9;
const CLKIN_ENA: u32 = 1 << 5;
const FRO1MHZ_UTICK_ENA: u32 = 1 << 2;

/// FRO192M_CTRL (table 279). Its reset value is that of table 275.
const ENA_12MHZCLK: u32 = 1 << 14;
const ENA_96MHZCLK: u32 = 1 << 30;
const USBCLKADJ: u32 = 1 << 24;
const DAC_TRIM_AT: u32 = 16;
const DAC_TRIM: u32 = 0xFF << DAC_TRIM_AT;
const DAC_TRIM_RESET: u32 = FRO192M_CTRL_RESET & DAC_TRIM;
/// "A single step of the DAC_TRIM is roughly equivalent to 0.1% of the selected
/// FRO frequency": this many of them are all of it.
const TRIM_STEPS: u64 = 1000;
/// "Writing zero prevents the Flash from working."
const FLASH_CLOCK: u32 = 1 << 15;
pub(crate) const FRO192M_CTRL_RESET: u32 = 0x0080_D01A;

/// XO32M_CTRL (table 282), with GM, AMP, OSC_CAP_IN and OSC_CAP_OUT, which tune
/// the main crystal oscillator and do nothing here. Its reset value is that of
/// table 275.
const XO32M_TUNING: u32 = 0x003F_FFEE;
const ENABLE_PLL_USB_OUT: u32 = 1 << 23;
const ENABLE_SYSTEM_CLK_OUT: u32 = 1 << 24;
pub(crate) const XO32M_CTRL_RESET: u32 = 0x0021_428A;

/// The registers of SYSCON that are modelled here.
pub(crate) const SYSCON_REGISTERS: &[Modelled] = &[
    Modelled { name: "MAINCLKSELA", offset: MAINCLKSELA, reset: Some(0) },
    Modelled { name: "MAINCLKSELB", offset: MAINCLKSELB, reset: Some(0) },
    Modelled { name: "SYSTICKCLKSEL0", offset: SYSTICKCLKSEL, reset: Some(NO_CLOCK) },
    Modelled { name: "SYSTICKCLKSEL1", offset: SYSTICKCLKSEL + 0x04, reset: Some(NO_CLOCK) },
    Modelled { name: "SYSTICKCLKDIV0", offset: SYSTICKCLKDIV, reset: Some(DIV_HALT) },
    Modelled { name: "SYSTICKCLKDIV1", offset: SYSTICKCLKDIV + 0x04, reset: Some(DIV_HALT) },
    Modelled { name: "PLL0CLKSEL", offset: PLL0CLKSEL, reset: Some(7) },
    Modelled { name: "PLL1CLKSEL", offset: PLL1CLKSEL, reset: Some(7) },
    Modelled { name: "CTIMERCLKSEL0", offset: CTIMERCLKSEL, reset: Some(NO_CLOCK) },
    Modelled { name: "CTIMERCLKSEL1", offset: CTIMERCLKSEL + 0x04, reset: Some(NO_CLOCK) },
    Modelled { name: "CTIMERCLKSEL2", offset: CTIMERCLKSEL + 0x08, reset: Some(NO_CLOCK) },
    Modelled { name: "CTIMERCLKSEL3", offset: CTIMERCLKSEL + 0x0C, reset: Some(NO_CLOCK) },
    Modelled { name: "CTIMERCLKSEL4", offset: CTIMERCLKSEL + 0x10, reset: Some(NO_CLOCK) },
    Modelled { name: "ADCCLKSEL", offset: ADCCLKSEL, reset: Some(NO_CLOCK) },
    Modelled { name: "USB0CLKSEL", offset: USB0CLKSEL, reset: Some(NO_CLOCK) },
    Modelled { name: "FCCLKSEL0", offset: FCCLKSEL, reset: Some(NO_CLOCK) },
    Modelled { name: "FCCLKSEL1", offset: FCCLKSEL + 0x04, reset: Some(NO_CLOCK) },
    Modelled { name: "FCCLKSEL2", offset: FCCLKSEL + 0x08, reset: Some(NO_CLOCK) },
    Modelled { name: "FCCLKSEL3", offset: FCCLKSEL + 0x0C, reset: Some(NO_CLOCK) },
    Modelled { name: "FCCLKSEL4", offset: FCCLKSEL + 0x10, reset: Some(NO_CLOCK) },
    Modelled { name: "FCCLKSEL5", offset: FCCLKSEL + 0x14, reset: Some(NO_CLOCK) },
    Modelled { name: "FCCLKSEL6", offset: FCCLKSEL + 0x18, reset: Some(NO_CLOCK) },
    Modelled { name: "FCCLKSEL7", offset: FCCLKSEL + 0x1C, reset: Some(NO_CLOCK) },
    Modelled { name: "HSLSPICLKSEL", offset: HSLSPICLKSEL, reset: Some(NO_CLOCK) },
    Modelled { name: "SCTCLKSEL", offset: SCTCLKSEL, reset: Some(NO_CLOCK) },
    Modelled { name: "FLEXFRG0CTRL", offset: FLEXFRGCTRL, reset: Some(FRG_DIV) },
    Modelled { name: "FLEXFRG1CTRL", offset: FLEXFRGCTRL + 0x04, reset: Some(FRG_DIV) },
    Modelled { name: "FLEXFRG2CTRL", offset: FLEXFRGCTRL + 0x08, reset: Some(FRG_DIV) },
    Modelled { name: "FLEXFRG3CTRL", offset: FLEXFRGCTRL + 0x0C, reset: Some(FRG_DIV) },
    Modelled { name: "FLEXFRG4CTRL", offset: FLEXFRGCTRL + 0x10, reset: Some(FRG_DIV) },
    Modelled { name: "FLEXFRG5CTRL", offset: FLEXFRGCTRL + 0x14, reset: Some(FRG_DIV) },
    Modelled { name: "FLEXFRG6CTRL", offset: FLEXFRGCTRL + 0x18, reset: Some(FRG_DIV) },
    Modelled { name: "FLEXFRG7CTRL", offset: FLEXFRGCTRL + 0x1C, reset: Some(FRG_DIV) },
    Modelled { name: "TRACECLKDIV", offset: TRACECLKDIV, reset: Some(DIV_HALT) },
    Modelled { name: "AHBCLKDIV", offset: AHBCLKDIV, reset: Some(0) },
    Modelled { name: "FROHFDIV", offset: FROHFDIV, reset: Some(DIV_HALT) },
    Modelled { name: "WDTCLKDIV", offset: WDTCLKDIV, reset: Some(DIV_HALT) },
    Modelled { name: "ADCCLKDIV", offset: ADCCLKDIV, reset: Some(DIV_HALT) },
    Modelled { name: "USB0CLKDIV", offset: USB0CLKDIV, reset: Some(DIV_HALT) },
    Modelled { name: "SCTCLKDIV", offset: SCTCLKDIV, reset: Some(DIV_HALT) },
    Modelled { name: "PLL0CLKDIV", offset: PLL0CLKDIV, reset: Some(DIV_HALT) },
    Modelled { name: "FMCCR", offset: FMCCR, reset: Some(FMCCR_RESET) },
    Modelled { name: "PLL1CTRL", offset: PLL1CTRL, reset: Some(0) },
    Modelled { name: "PLL1STAT", offset: PLL1STAT, reset: Some(0) },
    Modelled { name: "PLL1NDEC", offset: PLL1NDEC, reset: Some(0) },
    Modelled { name: "PLL1MDEC", offset: PLL1MDEC, reset: Some(0) },
    Modelled { name: "PLL1PDEC", offset: PLL1PDEC, reset: Some(0) },
    Modelled { name: "PLL0CTRL", offset: PLL0CTRL, reset: Some(0) },
    Modelled { name: "PLL0STAT", offset: PLL0STAT, reset: Some(0) },
    Modelled { name: "PLL0NDEC", offset: PLL0NDEC, reset: Some(0) },
    Modelled { name: "PLL0PDEC", offset: PLL0PDEC, reset: Some(0) },
    Modelled { name: "PLL0SSCG0", offset: PLL0SSCG0, reset: Some(0) },
    Modelled { name: "PLL0SSCG1", offset: PLL0SSCG1, reset: Some(0) },
    Modelled { name: "CLOCK_CTRL", offset: CLOCK_CTRL, reset: Some(0) },
];

/// What the USB needs (section 40.4.7).
pub(crate) const USB_HZ: u64 = 48_000_000;
/// How far from that a clock may be for the USB to hear its host, as a part of
/// the frequency. A receiver finds its place again at each edge, which bit
/// stuffing has at least every seventh bit, so this is half a bit in seven.
const USB_HEARS: u64 = 14;

/// The nominal frequency of the FRO's fast output.
pub(crate) const FRO_HF_HZ: u64 = 96_000_000;
/// By how much its slow output is divided down from that.
const FRO_12M_DIVIDER: u64 = 8;
/// The nominal frequency of the 1 MHz FRO.
pub(crate) const FRO_1M_HZ: u64 = 1_000_000;

/// The nominal frequency of the 32 kHz FRO.
pub(crate) const FRO_32K_HZ: u64 = 32_768;

/// What a clock can come from, by the names of figures 5 and 6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Source {
    Fro12m,
    Fro1m,
    /// The 1 MHz FRO in front of the bits of CLOCK_CTRL, which is always on.
    Fro1mUngated,
    FroHf,
    /// The main crystal oscillator.
    ClkIn,
    Pll0,
    Pll1,
    /// One of the 32 kHz oscillators.
    Osc32k,
}

/// What the DC-DC converter gives after reset, in mV (table 298).
pub(crate) const DCDC_MV_RESET: u32 = 1100;

/// How fast the internal oscillators of a chip run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Fros {
    /// The FRO's fast output, of nominally [`FRO_HF_HZ`].
    pub hf: Rate,
    /// The one of nominally [`FRO_1M_HZ`].
    pub slow: Rate,
    /// The one of nominally [`FRO_32K_HZ`].
    pub fro_32k: Rate,
}

/// What has a function clock, and so a domain of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Function {
    /// A Flexcomm interface, by its number.
    Flexcomm(usize),
    /// A CTIMER.
    Ctimer(usize),
    /// The micro-tick timer.
    Utick,
    Rtc,
    /// The OS event timer.
    Ostimer,
    /// The watchdog.
    Wwdt,
    Adc,
    Usb0,
    /// The high-speed port, clocked by its PHY.
    Usb1,
    /// The SysTick of a CPU, by its number, with CLKSOURCE clear. It is in the
    /// core, not on the bus.
    Systick(usize),
}

/// How many of them are on the bus, which are the first.
pub(crate) const PERIPHERALS: usize = INTERFACES + TIMERS + 7;
/// How many of them there are.
pub(crate) const FUNCTIONS: usize = PERIPHERALS + CPUS;
const CPUS: usize = 2;
/// Those that a reset does not stop.
pub(crate) const ALWAYS_ON: [Function; 2] = [Function::Rtc, Function::Ostimer];
/// The CTIMERs.
pub(crate) const TIMERS: usize = 5;

impl Function {
    /// Its number among all of them.
    pub fn index(self) -> usize {
        match self {
            Function::Flexcomm(interface) => interface,
            Function::Ctimer(timer) => INTERFACES + timer,
            Function::Utick => INTERFACES + TIMERS,
            Function::Rtc => INTERFACES + TIMERS + 1,
            Function::Ostimer => INTERFACES + TIMERS + 2,
            Function::Wwdt => INTERFACES + TIMERS + 3,
            Function::Adc => INTERFACES + TIMERS + 4,
            Function::Usb0 => INTERFACES + TIMERS + 5,
            Function::Usb1 => INTERFACES + TIMERS + 6,
            Function::Systick(cpu) => PERIPHERALS + cpu,
        }
    }

    pub fn all() -> impl Iterator<Item = Function> {
        let timers = (0..TIMERS).map(Function::Ctimer);
        (0..INTERFACES)
            .map(Function::Flexcomm)
            .chain(timers)
            .chain([Function::Utick])
            .chain(ALWAYS_ON)
            .chain([Function::Wwdt, Function::Adc, Function::Usb0, Function::Usb1])
            .chain((0..CPUS).map(Function::Systick))
    }
}

/// The bits of PDCTRL0 for the 1 MHz FRO and the FRO, which PDRUNCFG0 has as
/// reserved (table 321).
const OFF_FRO1M: u32 = 1 << 4;
const OFF_FRO192M: u32 = 1 << 5;

/// A crystal oscillator that is powered up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Crystal {
    pub hz: u64,
    /// When it runs steadily.
    pub ready_at: Time,
}

/// The chip's clocks: its oscillators, and the registers that choose among
/// them and divide them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Tree {
    fros: Fros,
    main_a: u32,
    main_b: u32,
    /// That of the trace port, which has no model, so that this does nothing.
    /// NXP's start-up code writes to it.
    trace_div: u32,
    /// SYSTICKCLKSEL0 and 1, and SYSTICKCLKDIV0 and 1.
    systick_select: [u32; CPUS],
    systick_div: [u32; CPUS],
    ahb_div: u32,
    fro_hf_div: u32,
    watchdog_div: u32,
    pll0_div: u32,
    adc_select: u32,
    adc_div: u32,
    usb0_select: u32,
    usb0_div: u32,
    /// The clock that the SCTimer has as its input 7.
    sct_select: u32,
    sct_div: u32,
    /// FCCLKSEL0 to 7 and HSLSPICLKSEL.
    flexcomm: [u32; INTERFACES],
    /// CTIMERCLKSEL0 to 4.
    timers: [u32; TIMERS],
    /// FLEXFRG0CTRL to FLEXFRG7CTRL.
    fractions: [u32; HIGH_SPEED],
    fmccr: u32,
    clock_ctrl: u32,
    fro192m_ctrl: u32,
    xo32m_ctrl: u32,
    pub pll0: Pll,
    pub pll1: Pll,
    /// The PHY of USB1.
    pub phy: Phy,
    /// PDRUNCFG0 of the PMC.
    pub powered_down: u32,
    /// The main crystal oscillator, if it is powered up.
    pub main_crystal: Option<Crystal>,
    /// The 32 kHz crystal oscillator, if it is powered up.
    pub slow_crystal: Option<Crystal>,
    /// The 32 kHz clock comes from the crystal, by RTCOSC32K of the PMC.
    pub on_slow_crystal: bool,
    /// The RTC has the oscillator of the 32 kHz clock run, by RTC_OSC_PD.
    pub rtc_oscillator: bool,
    /// The register OSTIMER of the PMC.
    pub ostimer: u32,
    /// What the DC-DC converter gives, in mV, by DCDC0 of the PMC.
    pub dcdc_mv: u32,
    /// In deep-sleep mode, the blocks that are off, by the bits of PDCTRL0. See
    /// [`crate::power`].
    asleep: Option<u32>,
}

impl Tree {
    /// As after reset.
    pub fn new(fros: Fros) -> Tree {
        Tree {
            fros,
            main_a: 0,
            main_b: 0,
            trace_div: DIV_HALT,
            systick_select: [NO_CLOCK; CPUS],
            systick_div: [DIV_HALT; CPUS],
            ahb_div: 0,
            fro_hf_div: DIV_HALT,
            watchdog_div: DIV_HALT,
            pll0_div: DIV_HALT,
            adc_select: NO_CLOCK,
            adc_div: DIV_HALT,
            usb0_select: NO_CLOCK,
            usb0_div: DIV_HALT,
            sct_select: NO_CLOCK,
            sct_div: DIV_HALT,
            flexcomm: [NO_CLOCK; INTERFACES],
            timers: [NO_CLOCK; TIMERS],
            fractions: [FRG_DIV; HIGH_SPEED],
            fmccr: FMCCR_RESET,
            clock_ctrl: 0,
            fro192m_ctrl: FRO192M_CTRL_RESET,
            xo32m_ctrl: XO32M_CTRL_RESET,
            pll0: Pll::new(true),
            pll1: Pll::new(false),
            phy: Phy::RESET,
            powered_down: PDRUNCFG0_RESET,
            main_crystal: None,
            slow_crystal: None,
            on_slow_crystal: false,
            rtc_oscillator: true,
            ostimer: OSTIMER_RESET,
            dcdc_mv: DCDC_MV_RESET,
            asleep: None,
        }
    }

    /// What the register of SYSCON at `offset` reads as at `now`, if it is one
    /// of the clocks'.
    pub fn read(&self, offset: u32, now: Time) -> Option<u32> {
        if let Some((pll, register)) = pll_register(offset) {
            let pll = if pll == Source::Pll0 { &self.pll0 } else { &self.pll1 };
            return Some(pll.read(register, now));
        }
        Some(match offset {
            MAINCLKSELA => self.main_a,
            MAINCLKSELB => self.main_b,
            TRACECLKDIV => self.trace_div,
            AHBCLKDIV => self.ahb_div,
            FROHFDIV => self.fro_hf_div,
            WDTCLKDIV => self.watchdog_div,
            PLL0CLKDIV => self.pll0_div,
            ADCCLKSEL => self.adc_select,
            ADCCLKDIV => self.adc_div,
            USB0CLKSEL => self.usb0_select,
            USB0CLKDIV => self.usb0_div,
            SCTCLKSEL => self.sct_select,
            SCTCLKDIV => self.sct_div,
            FMCCR => self.fmccr,
            CLOCK_CTRL => self.clock_ctrl,
            _ => {
                let registers: [(u32, &[u32]); 5] = [
                    (SYSTICKCLKSEL, &self.systick_select),
                    (SYSTICKCLKDIV, &self.systick_div),
                    (CTIMERCLKSEL, &self.timers),
                    (FCCLKSEL, &self.flexcomm),
                    (FLEXFRGCTRL, &self.fractions),
                ];
                let mut found = registers
                    .into_iter()
                    .filter_map(|(first, registers)| registers.get(word(offset, first)?));
                *found.next()?
            }
        })
    }

    /// The clocks after a write to the register of SYSCON at `offset`, if it is
    /// one of the clocks'.
    pub fn written(mut self, offset: u32, value: u32) -> Option<Result<Tree, &'static str>> {
        if let Some((pll, register)) = pll_register(offset) {
            let pll = if pll == Source::Pll0 { &mut self.pll0 } else { &mut self.pll1 };
            return Some(pll.write(register, value).map(|()| self));
        }
        let (register, bits) = match offset {
            MAINCLKSELA => (&mut self.main_a, SEL),
            MAINCLKSELB => (&mut self.main_b, SEL),
            SYSTICKCLKSEL | 0x264 => {
                (&mut self.systick_select[(offset - SYSTICKCLKSEL) as usize / 4], SEL)
            }
            SYSTICKCLKDIV | 0x304 => {
                let divider = &mut self.systick_div[(offset - SYSTICKCLKDIV) as usize / 4];
                (divider, DIV | DIV_RESET | DIV_HALT)
            }
            TRACECLKDIV => (&mut self.trace_div, DIV | DIV_RESET | DIV_HALT),
            AHBCLKDIV => (&mut self.ahb_div, DIV | DIV_RESET | DIV_HALT),
            FROHFDIV => (&mut self.fro_hf_div, DIV | DIV_RESET | DIV_HALT),
            WDTCLKDIV => (&mut self.watchdog_div, WATCHDOG_DIV | DIV_RESET | DIV_HALT),
            PLL0CLKDIV => (&mut self.pll0_div, DIV | DIV_RESET | DIV_HALT),
            ADCCLKSEL if value == 3 => return Some(Err("the reserved source of ADCCLKSEL")),
            ADCCLKSEL => (&mut self.adc_select, SEL),
            ADCCLKDIV => (&mut self.adc_div, ADC_DIV | DIV_RESET | DIV_HALT),
            USB0CLKSEL => (&mut self.usb0_select, SEL),
            USB0CLKDIV => (&mut self.usb0_div, DIV | DIV_RESET | DIV_HALT),
            SCTCLKSEL if value == MCLK => {
                return Some(Err("a function clock from the pin MCLK"));
            }
            SCTCLKSEL => (&mut self.sct_select, SEL),
            SCTCLKDIV => (&mut self.sct_div, DIV | DIV_RESET | DIV_HALT),
            FMCCR => (&mut self.fmccr, FMCCR_BITS),
            CLOCK_CTRL => (&mut self.clock_ctrl, CLOCK_CTRL_BITS),
            _ => match [CTIMERCLKSEL, FCCLKSEL, FLEXFRGCTRL].map(|first| word(offset, first)) {
                [Some(timer), ..] if timer < TIMERS => {
                    if value == MCLK {
                        return Some(Err("a function clock from the pin MCLK"));
                    }
                    (&mut self.timers[timer], SEL)
                }
                [_, Some(interface), _] if interface < INTERFACES => {
                    if interface != HIGH_SPEED && value == MCLK {
                        return Some(Err("a function clock from the pin MCLK"));
                    }
                    (&mut self.flexcomm[interface], SEL)
                }
                [.., Some(interface)] if interface < HIGH_SPEED => {
                    if value & DIV != FRG_DIV {
                        return Some(Err("a DIV of FLEXFRGnCTRL other than 0xFF"));
                    }
                    (&mut self.fractions[interface], FRG_DIV | 0xFF << FRG_MULT_AT)
                }
                _ => return None,
            },
        };
        *register = value;
        Some(if value & !bits == 0 { Ok(self) } else { Err(RESERVED) })
    }

    /// Whether the SCTimer's input 7 has a clock (table 89).
    pub fn has_sct_clock(&self) -> bool {
        self.sct_select < 4 && self.sct_div & DIV_HALT == 0
    }

    /// FRO192M_CTRL of ANACTRL.
    pub fn fro192m_ctrl(&self) -> u32 {
        self.fro192m_ctrl
    }

    /// The clocks with `value` in FRO192M_CTRL.
    pub fn with_fro192m_ctrl(self, value: u32) -> Result<Tree, &'static str> {
        if value & FLASH_CLOCK == 0 {
            return Err("an FRO192M_CTRL with bit 15 clear, which stops the flash");
        }
        let modelled = ENA_12MHZCLK | ENA_96MHZCLK | USBCLKADJ | DAC_TRIM;
        if (value ^ FRO192M_CTRL_RESET) & !modelled != 0 {
            return Err("a change of FRO192M_CTRL but of its enables, USBCLKADJ and DAC_TRIM");
        }
        let current = self.fro192m_ctrl & DAC_TRIM;
        // "If USBCLKADJ = 1, this field is read-only".
        let trim = if value & USBCLKADJ != 0 { current } else { value & DAC_TRIM };
        if trim != current && trim != DAC_TRIM_RESET {
            return Err("a DAC_TRIM of FRO192M_CTRL that is neither its own nor that after reset");
        }
        Ok(Tree { fro192m_ctrl: value & !DAC_TRIM | trim, ..self })
    }

    /// The FRO's fast output, as DAC_TRIM has it.
    fn fro_hf(&self) -> Rate {
        let steps = u64::from((self.fro192m_ctrl & DAC_TRIM) >> DAC_TRIM_AT);
        let reset = u64::from(DAC_TRIM_RESET >> DAC_TRIM_AT);
        let hz = self.fros.hf.hz * (TRIM_STEPS + steps - reset) / TRIM_STEPS;
        Rate { hz, ..self.fros.hf }
    }

    /// The clocks after the USB has compared the FRO with two starts of a frame
    /// that its host sent, a millisecond apart, if that changes them.
    ///
    /// "If this bit is set and the USB peripheral is enabled to full-speed
    /// device mode, the USB block will provide FRO clock adjustments to lock it
    /// to the host clock using the SOF packets" (table 279). The host's clock
    /// is exact here.
    // TODO: measure on hardware how many frames that takes. Here it is one.
    pub fn adjusted(self) -> Option<Tree> {
        if self.fro192m_ctrl & USBCLKADJ == 0 {
            return None;
        }
        let reset = u64::from(DAC_TRIM_RESET >> DAC_TRIM_AT);
        let hz = self.fros.hf.hz;
        let parts = (FRO_HF_HZ * TRIM_STEPS + hz / 2) / hz;
        let steps = (parts + reset).saturating_sub(TRIM_STEPS).min(0xFF) as u32;
        let fro192m_ctrl = self.fro192m_ctrl & !DAC_TRIM | steps << DAC_TRIM_AT;
        (fro192m_ctrl != self.fro192m_ctrl).then_some(Tree { fro192m_ctrl, ..self })
    }

    /// XO32M_CTRL of ANACTRL.
    pub fn xo32m_ctrl(&self) -> u32 {
        self.xo32m_ctrl
    }

    /// The clocks with `value` in XO32M_CTRL.
    pub fn with_xo32m_ctrl(self, value: u32) -> Result<Tree, &'static str> {
        let modelled = XO32M_TUNING | ENABLE_PLL_USB_OUT | ENABLE_SYSTEM_CLK_OUT;
        if (value ^ XO32M_CTRL_RESET) & !modelled != 0 {
            return Err("the slave mode or the bypass of the main crystal oscillator, or a \
                        reserved bit of XO32M_CTRL");
        }
        Ok(Tree { xo32m_ctrl: value, ..self })
    }

    /// Whether the filter of the PLU has its clocks (table 140).
    pub fn has_filter_clock(&self) -> bool {
        self.clock_ctrl & PLU_DEGLITCH_CLK_ENA != 0
    }

    /// The clocks in deep-sleep mode with the blocks `off` powered down: "the
    /// main clock and all peripheral clocks are disabled" (section 13.3.4) but
    /// for those from an oscillator that stays on.
    pub fn in_deep_sleep(mut self, off: u32) -> Tree {
        self.asleep = Some(off);
        self.powered_down |= off & PDEN;
        if self.powered_down & MAIN != 0 {
            self.main_crystal = None;
        }
        self.slow_crystal_settle();
        self
    }

    /// The clocks with PDRUNCFG0 as `value`, out of deep-sleep mode.
    pub fn powered(self, value: u32) -> Tree {
        Tree { powered_down: value, asleep: None, ..self }
    }

    /// Whether the chip is in deep-sleep mode.
    pub fn is_asleep(&self) -> bool {
        self.asleep.is_some()
    }

    /// Whether deep-sleep mode has the block `bit` off.
    fn sleeps(&self, bit: u32) -> bool {
        self.asleep.is_some_and(|off| off & bit != 0)
    }

    /// Whether the system clock is the 12 MHz FRO, undivided, which NXP's power
    /// library selects before a low-power mode.
    pub fn is_on_fro_12m(&self) -> bool {
        self.main_source() == Ok(Source::Fro12m) && self.ahb_div == 0
    }

    /// Whether the FRO gives either of its clocks.
    pub fn fro_runs(&self) -> bool {
        self.fro192m_ctrl & (ENA_12MHZCLK | ENA_96MHZCLK) != 0
    }

    /// The frequency of `source` at `now`, or why it gives no clock.
    pub fn rate(&self, source: Source, now: Time) -> Result<Rate, &'static str> {
        let on = |on: bool, rate: Rate, why| if on { Ok(rate) } else { Err(why) };
        match source {
            Source::Fro12m | Source::FroHf if self.sleeps(OFF_FRO192M) => {
                Err("a clock from the FRO, which is off in deep-sleep mode")
            }
            Source::Fro1m | Source::Fro1mUngated if self.sleeps(OFF_FRO1M) => {
                Err("a clock from the 1 MHz FRO, which is off in deep-sleep mode")
            }
            Source::Fro12m => on(
                self.fro192m_ctrl & ENA_12MHZCLK != 0,
                self.fro_hf().derived(FRO_HF_HZ / FRO_12M_DIVIDER),
                "a clock from the 12 MHz FRO, which is off (FRO192M_CTRL)",
            ),
            Source::FroHf => on(
                self.fro192m_ctrl & ENA_96MHZCLK != 0,
                self.fro_hf(),
                "a clock from the 96 MHz FRO, which is off (FRO192M_CTRL)",
            ),
            Source::Fro1m => on(
                self.clock_ctrl & FRO1MHZ_CLK_ENA != 0,
                self.fros.slow,
                "a clock from the 1 MHz FRO, which is off (CLOCK_CTRL)",
            ),
            Source::Fro1mUngated => Ok(self.fros.slow),
            Source::ClkIn => {
                let crystal = self.main_crystal.filter(|crystal| now >= crystal.ready_at);
                let crystal = crystal.ok_or(
                    "a clock from the main crystal oscillator, which does not run or not yet",
                )?;
                on(
                    self.clock_ctrl & CLKIN_ENA != 0
                        && self.xo32m_ctrl & ENABLE_SYSTEM_CLK_OUT != 0,
                    crystal.hz.into(),
                    "a clock from the main crystal oscillator without CLKIN_ENA of CLOCK_CTRL or \
                     ENABLE_SYSTEM_CLK_OUT of XO32M_CTRL",
                )
            }
            Source::Pll0 => self.pll0.rate(now),
            Source::Pll1 => self.pll1.rate(now),
            Source::Osc32k if self.on_slow_crystal => {
                let crystal = self.slow_crystal.filter(|crystal| now >= crystal.ready_at);
                let why =
                    "a clock from the 32 kHz crystal oscillator, which does not run or not yet";
                Ok(crystal.ok_or(why)?.hz.into())
            }
            Source::Osc32k => on(
                self.powered_down & PDEN_FRO32K == 0 || self.slow_oscillator_needed(),
                self.fros.fro_32k,
                "a clock from the 32 kHz FRO, which is off (PDRUNCFG0, the PMC's OSTIMER and \
                 the RTC's CTRL)",
            ),
        }
    }

    /// Whether the RTC or the OS event timer has the oscillator of the 32 kHz
    /// clock run, by RTC_OSC_PD and OSC32KPD.
    fn slow_oscillator_needed(&self) -> bool {
        self.rtc_oscillator || self.ostimer & OSC32KPD == 0
    }

    /// Have the 32 kHz crystal oscillator stop if nothing powers it any more:
    /// neither PDRUNCFG0, which has to start it, nor the RTC or the OS
    /// event timer while it is the 32 kHz clock.
    pub fn slow_crystal_settle(&mut self) {
        let is_held = self.on_slow_crystal && self.slow_oscillator_needed();
        if self.powered_down & PDEN_XTAL32K != 0 && !is_held {
            self.slow_crystal = None;
        }
    }

    /// Power the PLLs up or down, by PDRUNCFG0, or have them go on. PLL0 takes
    /// M from its spread spectrum block, so it needs that too.
    fn plls_power(&mut self, now: Time) -> Result<(), &'static str> {
        use Source::*;
        let input = |tree: &Tree, select: u32| {
            let source = [Fro12m, ClkIn, Fro1m, Osc32k].get(select as usize);
            tree.rate(*source.ok_or("a PLL without an input (PLL0CLKSEL and PLL1CLKSEL)")?, now)
        };
        let (input0, input1) = (input(self, self.pll0.source()), input(self, self.pll1.source()));
        let up0 = self.powered_down & (PDEN_PLL0 | PDEN_PLL0_SSCG) == 0;
        self.pll0.power(up0, input0, now)?;
        self.pll1.power(self.powered_down & PDEN_PLL1 == 0, input1, now)
    }

    /// The source of the main clock.
    fn main_source(&self) -> Result<Source, &'static str> {
        use Source::*;
        let source = match self.main_b {
            0 => [Fro12m, ClkIn, Fro1m, FroHf].get(self.main_a as usize),
            other => [Pll0, Pll1, Osc32k].get(other as usize - 1),
        };
        source.copied().ok_or("a source of the main clock that it does not have")
    }

    /// The main clock at `now`.
    pub fn main(&self, now: Time) -> Result<Rate, &'static str> {
        self.rate(self.main_source()?, now)
    }

    /// The system clock at `now`, "for the AHB, the APB bridges, the CPUs",
    /// which is the chip's here.
    ///
    /// In deep-sleep mode it is the one before and after, as the cycles of the
    /// chip count on.
    pub fn system(&self, now: Time) -> Result<Rate, &'static str> {
        if self.ahb_div & (DIV_RESET | DIV_HALT) != 0 {
            return Err("stopping the system clock in AHBCLKDIV");
        }
        let main = Tree { asleep: None, ..*self }.main(now)?;
        Ok(main.derived(main.nominal_hz / u64::from(self.ahb_div + 1)))
    }

    /// The source of the clock of `function`, by the register that selects it,
    /// and the divider behind it.
    fn function_source(&self, function: Function) -> Option<(Source, u32)> {
        use Source::*;
        Some(match function {
            Function::Flexcomm(interface) => match self.flexcomm[interface] {
                0 => (self.main_source().ok()?, 0),
                1 => (Pll0, self.pll0_div),
                2 => (Fro12m, 0),
                3 => (FroHf, self.fro_hf_div),
                4 => (Fro1m, 0),
                6 => (Osc32k, 0),
                _ => return None,
            },
            Function::Ctimer(timer) => match self.timers[timer] {
                0 => (self.main_source().ok()?, 0),
                1 => (Pll0, 0),
                3 => (FroHf, 0),
                4 => (Fro1m, 0),
                6 => (Osc32k, 0),
                _ => return None,
            },
            Function::Utick if self.clock_ctrl & FRO1MHZ_UTICK_ENA == 0 => return None,
            Function::Utick => (Fro1mUngated, 0),
            Function::Rtc if !self.rtc_oscillator => return None,
            Function::Ostimer if self.ostimer & (SOFTRESET | CLOCKENABLE) != CLOCKENABLE => {
                return None;
            }
            Function::Rtc | Function::Ostimer => (Osc32k, 0),
            Function::Wwdt => (Fro1mUngated, self.watchdog_div),
            Function::Adc => match self.adc_select {
                0 => (self.main_source().ok()?, self.adc_div),
                1 => (Pll0, self.adc_div),
                2 => (FroHf, self.adc_div),
                _ => return None,
            },
            Function::Usb0 => match self.usb0_select {
                0 => (self.main_source().ok()?, self.usb0_div),
                1 => (Pll0, self.usb0_div),
                3 => (FroHf, self.usb0_div),
                5 => (Pll1, self.usb0_div),
                _ => return None,
            },
            Function::Usb1 => return None,
            Function::Systick(cpu) => match self.systick_select[cpu] {
                0 => (self.main_source().ok()?, self.systick_div[cpu]),
                1 => (Fro1m, 0),
                2 => (Osc32k, 0),
                _ => return None,
            },
        })
    }

    /// Whether `function` has the main clock.
    fn is_on_main(&self, function: Function) -> bool {
        0 == match function {
            Function::Flexcomm(interface) => self.flexcomm[interface],
            Function::Ctimer(timer) => self.timers[timer],
            Function::Adc => self.adc_select,
            Function::Usb0 => self.usb0_select,
            Function::Systick(cpu) => self.systick_select[cpu],
            _ => return false,
        }
    }

    /// The crystal, if the PHY of USB1 has it and the power for its PLL.
    fn phy_crystal(&self) -> Option<Crystal> {
        let has_clock = self.xo32m_ctrl & ENABLE_PLL_USB_OUT != 0;
        let is_powered = self.powered_down & PDEN_USBHSPHY == 0;
        self.main_crystal.filter(|_| has_clock && is_powered)
    }

    /// Whether the PLL of the PHY has locked.
    pub fn phy_is_locked(&self, now: Time) -> bool {
        self.phy.has_pll() && self.phy_crystal().is_some_and(|crystal| now >= crystal.ready_at)
    }

    /// The clock that the PHY has for USB1: a tenth of its PLL's (section
    /// 44.6.18).
    fn phy_clock(&self, now: Time) -> Option<(Rate, Time)> {
        let (factor, crystal) = (self.phy.factor()?, self.phy_crystal()?);
        Some(((crystal.hz * factor / 10).into(), crystal.ready_at.max(now)))
    }

    /// The function clock of `function`, and the time from which it runs, now
    /// or once its source is ready. None if it has none.
    pub fn function(&self, function: Function, now: Time) -> Option<(Rate, Time)> {
        use Source::*;
        if function == Function::Usb1 {
            return self.phy_clock(now);
        }
        if self.is_asleep() && self.is_on_main(function) {
            return None;
        }
        let (source, divider) = self.function_source(function)?;
        if divider & (DIV_RESET | DIV_HALT) != 0 {
            return None;
        }
        let ready_at = match source {
            Pll0 => self.pll0.ready_at(),
            Pll1 => self.pll1.ready_at(),
            ClkIn => self.main_crystal.map(|crystal| crystal.ready_at),
            Osc32k if self.on_slow_crystal => self.slow_crystal.map(|crystal| crystal.ready_at),
            _ => None,
        };
        let from = ready_at.map_or(now, |ready_at| ready_at.max(now));
        let rate = self.rate(source, from).ok()?;
        let divided = rate.nominal_hz / u64::from((divider & DIV) + 1);
        let fraction = match function {
            Function::Flexcomm(interface) => self.fractions.get(interface),
            _ => None,
        };
        let mult = fraction.map_or(0, |fraction| fraction >> FRG_MULT_AT);
        Some((rate.derived(divided * 256 / (256 + u64::from(mult))), from))
    }

    /// How the domain of `function` ticks, and from when. That of the USB is at
    /// 48 MHz if its clock is near that, as its bits have to be on the edges,
    /// and does not tick otherwise.
    fn domain(&self, function: Function, now: Time) -> Option<(Rate, Time)> {
        let (rate, from) = self.function(function, now)?;
        if !matches!(function, Function::Usb0 | Function::Usb1) {
            return Some((rate, from));
        }
        let is_near = rate.hz.abs_diff(USB_HZ) <= USB_HZ / USB_HEARS;
        is_near.then_some((USB_HZ.into(), from))
    }

    /// How far the clock of the USB controller `function` is from 48 MHz, in
    /// hertz, if it is near.
    pub fn usb_deviation(&self, function: Function, now: Time) -> Option<u64> {
        self.domain(function, now).filter(|&(_, from)| from <= now)?;
        Some(self.function(function, now)?.0.hz.abs_diff(USB_HZ))
    }

    /// Whether the SysTick of `cpu` has a divided main clock that is too fast
    /// for it: "the CPU clock must be at least 2.5 times faster than the
    /// divider output" (table 576).
    fn systick_too_fast(&self, cpu: usize, now: Time) -> bool {
        let clock = self.function(Function::Systick(cpu), now);
        let Some((rate, _)) = clock.filter(|_| self.systick_select[cpu] == 0) else { return false };
        self.system(now).is_ok_and(|system| 2 * system.nominal_hz < 5 * rate.nominal_hz)
    }

    /// Have the function clocks, which were those of `old`, run as this says.
    fn functions_set(&self, old: &Tree, cx: &mut BusCx) {
        let now = cx.time();
        for function in Function::all() {
            if old.domain(function, now) != self.domain(function, now) {
                self.function_run(function, cx);
            }
        }
    }

    /// Have the domain of `function` run as this says, or stop.
    pub fn function_run(&self, function: Function, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        let domain = shared.function_clocks[function.index()];
        let interface = match function {
            Function::Flexcomm(interface) => Some(interface),
            _ => None,
        };
        let doubled = interface.is_some_and(|interface| shared.doubled[interface]);
        let Some((rate, from)) = self.domain(function, cx.time()) else {
            cx.oscillator_stop(domain);
            return;
        };
        if interface.is_some() && rate.nominal_hz > FRG_MAX_HZ {
            speed_report(cx, "a function clock of a Flexcomm interface above 100 MHz");
        }
        let hz = if doubled { 2 * rate.hz } else { rate.hz };
        let first = from + Time::from_ps(1_000_000_000_000 / hz);
        cx.oscillator_switch(domain, OscillatorSource::Own { hz, first });
    }

    /// Have the domains of [`ALWAYS_ON`] that this has run go on after a reset,
    /// with the edges that they had.
    pub fn functions_resume(&self, cx: &mut BusCx) {
        let (now, shared) = (cx.time(), cx.shared::<Shared>());
        let (domains, edges) = (shared.function_clocks, shared.always_on_edges);
        for (function, edge) in ALWAYS_ON.into_iter().zip(edges) {
            match (self.function(function, now), edge) {
                (Some((rate, from)), Some(phase)) if from <= now => {
                    let source = OscillatorSource::Phased { hz: rate.hz, phase, lead: None };
                    cx.oscillator_switch(domains[function.index()], source);
                }
                (Some(_), _) => self.function_run(function, cx),
                (None, _) => {}
            }
        }
    }

    /// Whether the flash is read ahead, by FMCCR.
    pub fn prefetches(&self) -> bool {
        self.fmccr & PREFEN != 0
    }

    /// The fastest system clock that the flash keeps up with, by FLASHTIM.
    fn flash_hz(&self) -> Result<u64, &'static str> {
        let time = (self.fmccr & FLASHTIM) >> FLASHTIM_AT;
        let limit = FLASH_HZ.get(time as usize).copied();
        limit.ok_or("a FLASHTIM of FMCCR above 11, which the manual does not have")
    }

    /// Make this the chip's clocks, if the model has what it asks for, and
    /// change the chip's clock if the system clock is another now.
    pub fn set(mut self, cx: &mut BusCx) -> Result<(), Refused> {
        let (now, shared) = (cx.time(), cx.shared::<Shared>());
        let (old, max_hz) = (shared.clocks, shared.max_hz);
        self.slow_crystal_settle();
        self.plls_power(now).map_err(Refused::Unmodelled)?;
        let system = self.system(now).map_err(Refused::Unmodelled)?;
        let flash_hz = self.flash_hz().map_err(Refused::Unmodelled)?;
        if self.fmccr & 3 == 3 || self.fmccr >> 2 & 3 == 3 {
            return Err(Refused::Unmodelled("a reserved setting of FETCHCFG or DATACFG"));
        }
        let before = (old.system(now), old.flash_hz());
        let faster = before.0.map_or(0, |rate| rate.nominal_hz) < system.nominal_hz;
        if system.nominal_hz > flash_hz && (faster || before.1 > Ok(flash_hz)) {
            speed_report(cx, "a system clock too fast for the flash's access time (FLASHTIM)");
        }
        if system.nominal_hz > max_hz && faster {
            speed_report(cx, "a system clock above the chip's highest frequency");
        }
        let lower = self.dcdc_mv < old.dcdc_mv;
        if self.dcdc_mv < dcdc_mv_needed(system.nominal_hz) && (faster || lower) {
            speed_report(cx, "a system clock too fast for the voltage of the DC-DC converter");
        }
        if (0..CPUS).any(|cpu| self.systick_too_fast(cpu, now) && !old.systick_too_fast(cpu, now)) {
            speed_report(cx, "a divided SysTick clock above the CPU clock / 2.5");
        }
        self.functions_set(&old, cx);
        cx.shared_mut::<Shared>().clocks = self;
        if before.0 != Ok(system) {
            cx.frequency_set(cx.cycle, system);
        }
        Ok(())
    }
}

/// Whether `function` has its clock now.
pub(crate) fn is_clocked(function: Function, cx: &BusCx) -> bool {
    let now = cx.time();
    let clock = cx.shared::<Shared>().clocks.function(function, now);
    clock.is_some_and(|(_, from)| from <= now)
}

/// Report each change of the clock of `function`, and each stop, while its
/// peripheral is `at_work`, which says by what name.
pub(crate) async fn clock_watch<B: Block>(
    cx: &Cx<Bus<B>>,
    function: Function,
    at_work: impl Fn(&B) -> Option<&'static str>,
) {
    let mut last = None;
    loop {
        cx.access(|bus, cx| {
            let now = cx.time();
            let clock = cx.shared::<Shared>().clocks.function(function, now);
            let hz = clock.map(|(rate, _)| rate.hz);
            if let Some(by) = at_work(&bus.block)
                && last.is_some()
                && hz != last
            {
                cx.report(match hz {
                    Some(_) => Finding::clock_changed(now, by),
                    None => Finding::clock_stopped(now, by),
                });
            }
            last = hz;
        });
        cx.clock_changed().await;
    }
}

/// The least that the DC-DC converter has to give for a system clock of `hz`,
/// in mV (table 316). What a chip needs within the table's ranges is up to its
/// silicon.
fn dcdc_mv_needed(hz: u64) -> u32 {
    if hz <= 100_000_000 {
        1000
    } else if hz <= 130_000_000 {
        1025
    } else {
        1050
    }
}

/// The number of the register at `offset` among those from `first` on.
fn word(offset: u32, first: u32) -> Option<usize> {
    offset.checked_sub(first).map(|offset| offset as usize / 4)
}

/// The PLL whose register is at `offset` of SYSCON, and which that is.
fn pll_register(offset: u32) -> Option<(Source, Register)> {
    use Source::{Pll0, Pll1};
    Some(match offset {
        PLL0CLKSEL => (Pll0, Register::Source),
        PLL0CTRL => (Pll0, Register::Ctrl),
        PLL0STAT => (Pll0, Register::Stat),
        PLL0NDEC => (Pll0, Register::Ndec),
        PLL0PDEC => (Pll0, Register::Pdec),
        PLL0SSCG0 => (Pll0, Register::M),
        PLL0SSCG1 => (Pll0, Register::Sscg1),
        PLL1CLKSEL => (Pll1, Register::Source),
        PLL1CTRL => (Pll1, Register::Ctrl),
        PLL1STAT => (Pll1, Register::Stat),
        PLL1NDEC => (Pll1, Register::Ndec),
        PLL1MDEC => (Pll1, Register::M),
        PLL1PDEC => (Pll1, Register::Pdec),
        _ => return None,
    })
}

/// Setting reserved bits of a register, "only zero should be written".
pub(crate) const RESERVED: &str = "setting a reserved bit";

pub(crate) fn speed_report(cx: &mut BusCx, by: &'static str) {
    let (kind, time) = (FindingKind::SpeedGrade, cx.time());
    cx.report(Finding { kind, net: None, time, by, component: () });
}
