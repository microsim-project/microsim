//! The clocks: UM11126 rev 2.8 sections 4.5 and 4.6 and figures 5 and 6.
//!
//! The internal oscillators are the FRO, with an output of 96 MHz and one of
//! 12 MHz that is divided down from it, and one of 1 MHz. MAINCLKSELA and
//! MAINCLKSELB select the main clock from them, and AHBCLKDIV divides it for
//! the CPU, the buses and the memories. That is the chip's clock here: a write
//! that changes its frequency changes how long the chip's cycles are from then
//! on.
//!
//! The registers are those of SYSCON and ANACTRL. What they come to together is
//! the [`Tree`], which the chip's peripherals share.
//!
//! A system clock above what the flash keeps up with, by FLASHTIM of FMCCR, or
//! above what the chip is made for is a finding. After reset, FLASHTIM is 0,
//! "for system clock rates up to 11 MHz" (table 113), at a clock of 12 MHz.
//! That is not reported until the firmware makes it faster.
//!
//! Not modelled, and faults: a source that gives no clock, and stopping or
//! resetting the divider of the system clock.
// TODO: measure on hardware how long the FRO's outputs take to start and how
// long a selection takes, which "is internally synchronized". Here both happen
// at once. Also what CLOCKGENUPDATELOCKOUT does: by table 112 its reset value
// freezes the clock configuration, which the manual has the firmware change
// without a word about it.
// TODO: the flash has no wait states here. Measure what FLASHTIM and the
// buffers of the flash accelerator cost.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Rate;
use microsim_core::{Finding, FindingKind};

use crate::Shared;
use crate::bus::{Modelled, Refused};

const MAINCLKSELA: u32 = 0x280;
const MAINCLKSELB: u32 = 0x284;
const AHBCLKDIV: u32 = 0x380;
const FMCCR: u32 = 0x400;
const CLOCK_CTRL: u32 = 0xA18;

/// SEL of a clock source select register.
const SEL: u32 = 7;
/// A divider (table 102): DIV, which divides by one more, RESET, HALT and
/// REQFLAG, which only reads.
const DIV: u32 = 0xFF;
const DIV_RESET: u32 = 1 << 29;
const DIV_HALT: u32 = 1 << 30;

/// FMCCR (table 113): FLASHTIM, whose 0xB is the last that the table has,
/// PREFOVR, PREFEN, ACCEL, DATACFG and FETCHCFG, of which 3 is reserved.
const FLASHTIM_AT: u32 = 12;
const FLASHTIM: u32 = 0x1F << FLASHTIM_AT;
const FMCCR_BITS: u32 = FLASHTIM | 0x7F;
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

/// FRO192M_CTRL (table 279). Its reset value is that of table 275.
const ENA_12MHZCLK: u32 = 1 << 14;
const ENA_96MHZCLK: u32 = 1 << 30;
/// "Writing zero prevents the Flash from working."
const FLASH_CLOCK: u32 = 1 << 15;
pub(crate) const FRO192M_CTRL_RESET: u32 = 0x0080_D01A;

/// The registers of SYSCON that are modelled here.
pub(crate) const SYSCON_REGISTERS: &[Modelled] = &[
    Modelled { name: "MAINCLKSELA", offset: MAINCLKSELA, reset: Some(0) },
    Modelled { name: "MAINCLKSELB", offset: MAINCLKSELB, reset: Some(0) },
    Modelled { name: "AHBCLKDIV", offset: AHBCLKDIV, reset: Some(0) },
    Modelled { name: "FMCCR", offset: FMCCR, reset: Some(FMCCR_RESET) },
    Modelled { name: "CLOCK_CTRL", offset: CLOCK_CTRL, reset: Some(0) },
];

/// The nominal frequency of the FRO's fast output.
pub(crate) const FRO_HF_HZ: u64 = 96_000_000;
/// By how much its slow output is divided down from that.
const FRO_12M_DIVIDER: u64 = 8;
/// The nominal frequency of the 1 MHz FRO.
pub(crate) const FRO_1M_HZ: u64 = 1_000_000;

/// What a clock can come from, by the names of figures 5 and 6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Source {
    Fro12m,
    Fro1m,
    FroHf,
    /// The main crystal oscillator.
    ClkIn,
    Pll0,
    Pll1,
    /// One of the 32 kHz oscillators.
    Osc32k,
}

/// How fast the internal oscillators of a chip run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Fros {
    /// The FRO's fast output, of nominally [`FRO_HF_HZ`].
    pub hf: Rate,
    /// The one of nominally [`FRO_1M_HZ`].
    pub slow: Rate,
}

impl Fros {
    /// The 12 MHz output, which the chip starts from.
    pub fn fro_12m(&self) -> Rate {
        self.hf.derived(FRO_HF_HZ / FRO_12M_DIVIDER)
    }
}

/// The chip's clocks: its oscillators, and the registers that choose among
/// them and divide them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Tree {
    fros: Fros,
    main_a: u32,
    main_b: u32,
    ahb_div: u32,
    fmccr: u32,
    clock_ctrl: u32,
    fro192m_ctrl: u32,
}

impl Tree {
    /// As after reset.
    pub fn new(fros: Fros) -> Tree {
        Tree {
            fros,
            main_a: 0,
            main_b: 0,
            ahb_div: 0,
            fmccr: FMCCR_RESET,
            clock_ctrl: 0,
            fro192m_ctrl: FRO192M_CTRL_RESET,
        }
    }

    /// The register of SYSCON at `offset`, if it is one of the clocks'.
    pub fn read(&self, offset: u32) -> Option<u32> {
        Some(match offset {
            MAINCLKSELA => self.main_a,
            MAINCLKSELB => self.main_b,
            AHBCLKDIV => self.ahb_div,
            FMCCR => self.fmccr,
            CLOCK_CTRL => self.clock_ctrl,
            _ => return None,
        })
    }

    /// The clocks after a write to the register of SYSCON at `offset`, if it is
    /// one of the clocks'.
    pub fn written(mut self, offset: u32, value: u32) -> Option<Result<Tree, &'static str>> {
        let (register, bits) = match offset {
            MAINCLKSELA => (&mut self.main_a, SEL),
            MAINCLKSELB => (&mut self.main_b, SEL),
            AHBCLKDIV => (&mut self.ahb_div, DIV | DIV_RESET | DIV_HALT),
            FMCCR => (&mut self.fmccr, FMCCR_BITS),
            CLOCK_CTRL => (&mut self.clock_ctrl, CLOCK_CTRL_BITS),
            _ => return None,
        };
        *register = value;
        Some(if value & !bits == 0 { Ok(self) } else { Err(RESERVED) })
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
        if (value ^ FRO192M_CTRL_RESET) & !(ENA_12MHZCLK | ENA_96MHZCLK) != 0 {
            return Err("a change of FRO192M_CTRL but of ENA_12MHZCLK and ENA_96MHZCLK");
        }
        Ok(Tree { fro192m_ctrl: value, ..self })
    }

    /// Whether the FRO gives either of its clocks.
    pub fn fro_runs(&self) -> bool {
        self.fro192m_ctrl & (ENA_12MHZCLK | ENA_96MHZCLK) != 0
    }

    /// The frequency of `source`, or why it gives no clock.
    pub fn rate(&self, source: Source) -> Result<Rate, &'static str> {
        let on = |on: bool, rate: Rate, why| if on { Ok(rate) } else { Err(why) };
        match source {
            Source::Fro12m => on(
                self.fro192m_ctrl & ENA_12MHZCLK != 0,
                self.fros.fro_12m(),
                "a clock from the 12 MHz FRO, which is off (FRO192M_CTRL)",
            ),
            Source::FroHf => on(
                self.fro192m_ctrl & ENA_96MHZCLK != 0,
                self.fros.hf,
                "a clock from the 96 MHz FRO, which is off (FRO192M_CTRL)",
            ),
            Source::Fro1m => on(
                self.clock_ctrl & FRO1MHZ_CLK_ENA != 0,
                self.fros.slow,
                "a clock from the 1 MHz FRO, which is off (CLOCK_CTRL)",
            ),
            Source::ClkIn => Err("a clock from the main crystal oscillator"),
            Source::Pll0 => Err("a clock from PLL0"),
            Source::Pll1 => Err("a clock from PLL1"),
            Source::Osc32k => Err("a clock from a 32 kHz oscillator"),
        }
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

    /// The main clock.
    pub fn main(&self) -> Result<Rate, &'static str> {
        self.rate(self.main_source()?)
    }

    /// The system clock, "for the AHB, the APB bridges, the CPUs", which is the
    /// chip's here.
    pub fn system(&self) -> Result<Rate, &'static str> {
        if self.ahb_div & (DIV_RESET | DIV_HALT) != 0 {
            return Err("stopping the system clock in AHBCLKDIV");
        }
        let main = self.main()?;
        Ok(main.derived(main.nominal_hz / u64::from(self.ahb_div + 1)))
    }

    /// The fastest system clock that the flash keeps up with, by FLASHTIM.
    fn flash_hz(&self) -> Result<u64, &'static str> {
        let time = (self.fmccr & FLASHTIM) >> FLASHTIM_AT;
        let limit = FLASH_HZ.get(time as usize).copied();
        limit.ok_or("a FLASHTIM of FMCCR above 11, which the manual does not have")
    }

    /// Make this the chip's clocks, if the model has what it asks for, and
    /// change the chip's clock if the system clock is another now.
    pub fn set(self, cx: &mut BusCx) -> Result<(), Refused> {
        let shared = cx.shared::<Shared>();
        let (old, max_hz) = (shared.clocks, shared.max_hz);
        let system = self.system().map_err(Refused::Unmodelled)?;
        let flash_hz = self.flash_hz().map_err(Refused::Unmodelled)?;
        if self.fmccr & 3 == 3 || self.fmccr >> 2 & 3 == 3 {
            return Err(Refused::Unmodelled("a reserved setting of FETCHCFG or DATACFG"));
        }
        let before = (old.system(), old.flash_hz());
        let faster = before.0.map_or(0, |rate| rate.nominal_hz) < system.nominal_hz;
        if system.nominal_hz > flash_hz && (faster || before.1 > Ok(flash_hz)) {
            speed_report(cx, "a system clock too fast for the flash's access time (FLASHTIM)");
        }
        if system.nominal_hz > max_hz && faster {
            speed_report(cx, "a system clock above the chip's highest frequency");
        }
        cx.shared_mut::<Shared>().clocks = self;
        if before.0 != Ok(system) {
            cx.frequency_set(cx.cycle, system);
        }
        Ok(())
    }
}

/// Setting reserved bits of a register, "only zero should be written".
const RESERVED: &str = "setting a reserved bit";

fn speed_report(cx: &mut BusCx, by: &'static str) {
    let (kind, time) = (FindingKind::SpeedGrade, cx.time());
    cx.report(Finding { kind, net: None, time, by, component: () });
}
