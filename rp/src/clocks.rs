//! The clocks block: RP2040 datasheet section 2.15, and RP2350 datasheet
//! section 8.1. What differs by the chip is in [`variant`]. Sections and tables
//! are the RP2040's where nothing else is said.
//!
//! The reference clock and the system clock have their generators.
//! `clk_ref` runs from the ring oscillator, the crystal oscillator or its
//! auxiliary source, which is the USB PLL or a clock on a pin, divided by a
//! whole number. `clk_sys` runs from `clk_ref`, or from its auxiliary source,
//! which is one of the PLLs, one of the oscillators or a clock on a pin,
//! divided by a whole number. The system clock is the chip's clock here:
//! a write that changes its frequency changes how long the chip's cycles
//! are from then on.
//!
//! The oscillators and the PLLs have their own registers, see
//! [`crate::rosc`], [`crate::xosc`] and [`crate::pll`]. What they and the
//! generators come to together is the [`Tree`], which the chip's
//! peripherals share.
//!
//! The clocks of the peripherals, `clk_peri`, `clk_usb`, `clk_adc` and
//! `clk_rtc`, have generators with an enable and an auxiliary source.
//! They hold their settings, and an enabled one has to have a source that
//! gives a clock. The UARTs and the SPIs run from `clk_peri`, the USB
//! controller from `clk_usb`, the ADC from `clk_adc` and the RTC from
//! `clk_rtc`. The clock outputs, `clk_gpout0` to `clk_gpout3`, have such
//! generators too: see [`outputs`].
//!
//! `clk_peri` is a clock domain of the chip for each of the UARTs and the SPIs.
//! It follows the system clock if that is its source, and has edges
//! of its own from any other, the first a period after the write that selects
//! it. From a clock on a pin, it has the edges of that. While its generator is
//! disabled, it is stopped.
// TODO: measure on hardware how long a generator takes to start and stop,
// and the phase of clk_peri from a PLL against clk_sys from the same one.
//!
//! The tree has the watchdog's tick generator too, which counts cycles
//! of `clk_ref` for the timer.
//!
//! A clock that comes in on a pin, GPIN0 or GPIN1, can be the auxiliary source
//! of every generator, and one on XIN stands in for the crystal oscillator's:
//! see [`inputs`].
//!
//! The frequency counter measures any of these clocks: see [`counter`].
//!
//! The DORMANT state stops all of them: see [`dormant`].
//!
//! The resus circuit has `clk_sys` run from `clk_ref` if its PLL stops: see
//! [`resus`].
//!
//! Each destination of a clock has a gate, and the SLEEP state gates of its
//! own: see [`gates`].
//!
//! Not modelled, and faults: a source that gives no clock, a `clk_sys` above
//! the 133 MHz that the RP2040 is made for or the RP2350's 150 MHz, a
//! fractional divisor, a change of an auxiliary source while it is selected or
//! its generator enabled, which "will glitch" (table 224), the KILL, NUDGE and
//! PHASE of a generator.
// TODO: the glitchless multiplexer "does not switch instantaneously", and
// SELECTED "may briefly show all-0s" (table 223). The datasheet does not
// say for how long. The model switches at once.

mod counter;
pub(crate) mod dormant;
pub(crate) mod gates;
pub(crate) mod inputs;
pub(crate) mod outputs;
mod resus;
pub(crate) mod variant;

use std::task::Waker;

use counter::Counter;
use dormant::Still;
use gates::{AtWork, Gated, Gates, PERI, To};
use microsim_core::chip::{DomainId, OscillatorSource};
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;
use microsim_core::sim::net::Square;
use microsim_core::{Finding, FindingKind, PeripheralFault};
#[cfg(feature = "rp2350")]
use microsim_riscv::hazard3::mcu::STALL;
use outputs::{Output, Wire};
use resus::Resus;
use variant::Variant;

use crate::bus::{Block, Bus, Refused, Requests};
use crate::psm::WatchdogResets;
use crate::rtc::RtcClock;
use crate::{Shared, spi, uart};

const CLK_REF_CTRL: u32 = 0x030;
const CLK_REF_DIV: u32 = 0x034;
const CLK_REF_SELECTED: u32 = 0x038;
const CLK_SYS_CTRL: u32 = 0x03C;
const CLK_SYS_DIV: u32 = 0x040;
const CLK_SYS_SELECTED: u32 = 0x044;
/// Where the DIV of `clk_peri` would be, which has no divider: the registers
/// (section 2.15.7) go from CLK_PERI_CTRL at 0x048 to CLK_PERI_SELECTED at
/// 0x050. The Pico SDK configures every clock alike (`clock_configure` of
/// section 2.15.6): it reads this, does the same whatever it reads, and writes
/// a divisor of 1.
const CLK_PERI_NO_DIV: u32 = 0x04C;
/// A divisor of 1 in a generator's DIV.
const DIV_1: u32 = 1 << 8;

/// CLK_REF_CTRL (table 221): AUXSRC in bits 6 and 5, and SRC in bits 1
/// and 0, where 0 is the ring oscillator, 1 the auxiliary source and 2
/// the crystal oscillator.
const REF_AUXSRC: u32 = 3 << 5;
const REF_SRC: u32 = 3;
const REF_SRC_ROSC: u32 = 0;
const REF_SRC_AUX: u32 = 1;
const REF_SRC_XOSC: u32 = 2;
/// CLK_SYS_CTRL (table 224): AUXSRC in bits 7 to 5, and SRC in bit 0, where 0
/// is `clk_ref` and 1 the auxiliary source.
const SYS_AUXSRC: u32 = 7 << 5;
const SYS_SRC: u32 = 1;
/// The control register of a generator without a glitchless multiplexer
/// (tables 209, 227, 229, 232 and 235): NUDGE in bit 20, PHASE in bits 17 and
/// 16, ENABLE in bit 11, KILL in bit 10, and AUXSRC. `clk_peri` has no
/// NUDGE and no PHASE. AUXSRC is bits 8 to 5 in those of the clock outputs, and
/// bits 7 to 5 in the others, whose bit 8 is reserved.
const NUDGE: u32 = 1 << 20;
const PHASE: u32 = 3 << 16;
const ENABLE: u32 = 1 << 11;
const KILL: u32 = 1 << 10;
const AUXSRC: u32 = 15 << 5;

/// What a clock generator can run from.
#[derive(Clone, Copy)]
enum Source {
    /// `clk_sys`.
    Sys,
    /// `clk_ref`.
    Ref,
    /// The clock of the generator among the chip's at this place, which
    /// does not run from another of them.
    Clock(usize),
    PllSys,
    PllUsb,
    /// The ring oscillator, or its phase-shifted output, which has the
    /// same frequency.
    Rosc,
    Xosc,
    /// The low-power oscillator, which only the RP2350 has.
    Lposc,
    /// One without a model, and what it is.
    Untold(&'static str),
    /// The clock on GPIN0 or GPIN1.
    Pin(usize),
}

/// A clock's frequency: `hz` over `divider`.
#[derive(Clone, Copy)]
struct Rate {
    hz: u64,
    divider: u64,
    /// It is high for half of its period.
    even: bool,
    /// The clock on a pin that it is, undivided, whose edges are known.
    on_pin: Option<Square>,
}

impl Rate {
    /// The clock over `divider` more, by a generator with its duty cycle
    /// correction as `corrected`.
    ///
    /// "The divider operates on the rising edge of the input clock and so does
    /// not generate an even duty cycle clock when dividing by odd numbers." The
    /// correction shifts "the falling edge of the output clock to the falling
    /// edge of the input clock" then, and "will not operate when dividing by an
    /// even number" (section 2.15.3.4).
    fn divided_by(self, divider: u64, corrected: bool) -> Rate {
        let even = match divider {
            1 => self.even,
            _ if divider.is_multiple_of(2) => true,
            _ => self.even && corrected,
        };
        let on_pin = self.on_pin.filter(|_| divider == 1);
        Rate { divider: self.divider * divider, even, on_pin, ..self }
    }

    /// Whether it is the same clock as `other`, as far as its edges are known.
    fn is(self, other: Rate) -> bool {
        (self.hz, self.divider, self.on_pin) == (other.hz, other.divider, other.on_pin)
    }

    /// The frequency in hertz, rounded down.
    fn hz(self) -> u64 {
        self.hz / self.divider
    }
}

/// The places of `clk_peri`, `clk_usb` and `clk_adc` among a chip's generators.
const CLK_PERI: usize = 0;
const CLK_USB: usize = 1;
const CLK_ADC: usize = 2;
const CLK_RTC: usize = 3;

/// The clock of the USB controller, which "requires clk_usb to be running at 48
/// MHz" (section 4.1.2.1), and of the ADC, which "requires a 48 MHz clock"
/// (section 4.9.2).
pub(crate) const USB_HZ: u64 = 48_000_000;

/// The place of `clk_gpout0` among a chip's generators.
const OUTPUTS: usize = 4;

/// How many tick generators the chips have at most: the RP2350's six.
const TICKERS: usize = 6;

/// The RP2040's one tick generator, which its watchdog has.
pub(crate) const WATCHDOG_TICK: usize = 0;

/// Picoseconds in a second.
const PS: u128 = 1_000_000_000_000;

/// What a tick generator does: it divides `clk_ref` "to generate a tick
/// (nominally 1 μs)" for the watchdog and the timer (section 4.7.2).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Tick {
    /// It is disabled, or `clk_ref` does not run.
    Stopped,
    /// It is enabled with CYCLES of 0, for which the datasheet has
    /// nothing.
    Undefined,
    /// A tick every `cycles` cycles of a `clk_ref` of `ref_hz` hertz.
    Every { cycles: u64, ref_hz: u64 },
}

/// A tick generator: its enable, how many cycles of `clk_ref` it takes for a
/// tick, and how many ticks it has made.
#[derive(Clone, Copy)]
pub(crate) struct Ticker {
    pub(crate) enabled: bool,
    pub(crate) cycles: u32,
    /// How many ticks it had made at `at`, when it last changed how it ticks.
    ticks: u64,
    at: Time,
}

impl Ticker {
    const OFF: Ticker = Ticker { enabled: false, cycles: 0, ticks: 0, at: Time::ZERO };
}

/// What `clk_peri` runs from.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Peri {
    /// `clk_sys`, undivided.
    Sys,
    /// Another source or a divided one, of this many hertz, with the edges of a
    /// clock on a pin if it is one.
    Own(u64, Option<Square>),
}

/// What a PLL gives the clock generators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Pll {
    /// Its oscillator is powered down.
    Off,
    /// It is locked from this time on, with its post dividers powered down.
    Locked(Time),
    /// Its output has this frequency, in hertz, and it is locked from this time
    /// on.
    Out(u64, Time),
}

impl Pll {
    /// When it is locked, if it is powered up.
    pub(crate) fn locked_at(self) -> Option<Time> {
        match self {
            Pll::Off => None,
            Pll::Locked(at) | Pll::Out(_, at) => Some(at),
        }
    }
}

/// Why nothing can run from the crystal oscillator.
pub(crate) const UNSTABLE: &str = "a clock from a crystal oscillator that is not stable";

/// Why nothing can run from a PLL that is off, or whose post dividers are, and
/// from a generator without ENABLE.
const NO_OUTPUT: &str = "a clock from a PLL that has no output";
/// Why nothing can run from a PLL before it has locked.
const UNLOCKED: &str = "a clock from a PLL that is not locked";
const DISABLED: &str = "a clock from a generator that is disabled";

/// Why nothing can run from the ring oscillator while it is disabled.
pub(crate) const RING_OFF: &str = "a clock from the ring oscillator while it is disabled";

/// The crystal oscillator, while it is enabled.
#[derive(Clone, Copy)]
pub(crate) struct Xosc {
    /// When it is stable.
    pub(crate) stable_at: Time,
    /// The frequency of its crystal or of the clock on XIN, in hertz.
    pub(crate) hz: u64,
    /// How long its crystal takes to swing.
    pub(crate) start_up: Time,
    /// It runs from a clock on XIN, and not from a crystal.
    pub(crate) on_clock: bool,
}

/// What the clocks of a chip are after its reset.
#[derive(Clone, Copy)]
pub(crate) struct Start {
    /// The frequency of the ring oscillator's output, in hertz.
    pub(crate) rosc_hz: u64,
    /// The frequency of the low-power oscillator, in hertz, if the chip has
    /// one.
    pub(crate) lposc_hz: Option<u64>,
    /// CLK_SYS_CTRL.
    pub(crate) sys_ctrl: u32,
}

/// The chip's clocks: the frequencies of the oscillators and the PLLs,
/// and the registers of the generators that choose among them and divide
/// them.
#[derive(Clone, Copy)]
pub(crate) struct Tree {
    variant: &'static Variant,
    pub(crate) start: Start,
    /// The frequency of the ring oscillator's output, in hertz, or why nothing
    /// can run from it.
    pub(crate) rosc: Result<u64, &'static str>,
    /// The crystal oscillator, if it is enabled.
    pub(crate) xosc: Option<Xosc>,
    /// The system PLL and the USB PLL.
    pub(crate) plls: [Pll; 2],
    /// The clocks on GPIN0, GPIN1 and XIN, of those that something runs from.
    pins: [Option<Square>; 3],
    ref_ctrl: u32,
    ref_div: u32,
    sys_ctrl: u32,
    sys_div: u32,
    /// CTRL and DIV of each of the chip's generators.
    ctrl: [u32; 8],
    div: [u32; 8],
    resus: Resus,
    /// The gates of the clocks at their destinations.
    pub(crate) gates: Gates,
    /// The last standstill of the clocks, in the DORMANT state.
    still: Option<Still>,
    /// The tick generators: the RP2040's [`WATCHDOG_TICK`] alone, or the
    /// RP2350's in the order of its TICKS.
    pub(crate) tickers: [Ticker; TICKERS],
}

impl Tree {
    /// As after reset, as `start` has it: "clk_ref is running from the ring
    /// oscillator with no divider. clk_sys is running from clk_ref" (section
    /// 2.13.2), or on the RP2350 as its revision has it. No tick generator
    /// runs.
    pub(crate) fn new(variant: &'static Variant, start: Start) -> Tree {
        let div_1 = 1 << variant.int_at;
        Tree {
            variant,
            start,
            rosc: Ok(start.rosc_hz),
            xosc: None,
            plls: [Pll::Off; 2],
            pins: [None; 3],
            ref_ctrl: 0,
            ref_div: div_1,
            sys_ctrl: start.sys_ctrl,
            sys_div: div_1,
            ctrl: [0; 8],
            div: [div_1; 8],
            resus: Resus::new(),
            gates: Gates::new(variant.gates),
            still: None,
            tickers: [Ticker::OFF; TICKERS],
        }
    }

    /// The tree with the ring oscillator's output at `rosc`, in hertz, or why
    /// nothing can run from it.
    pub(crate) fn with_rosc(self, rosc: Result<u64, &'static str>) -> Tree {
        Tree { rosc, ..self }
    }

    /// The tree with the crystal oscillator as `xosc`, or disabled.
    pub(crate) fn with_xosc(self, xosc: Option<Xosc>) -> Tree {
        Tree { xosc, ..self }
    }

    /// The tree with `pll` as what the PLL `index` gives.
    pub(crate) fn with_pll(mut self, index: usize, pll: Pll) -> Tree {
        self.plls[index] = pll;
        self
    }

    /// The tree with the PLLs off that are `held` in reset.
    pub(crate) fn without_plls(mut self, held: [bool; 2]) -> Tree {
        for (pll, _) in self.plls.iter_mut().zip(held).filter(|&(_, held)| held) {
            *pll = Pll::Off;
        }
        self
    }

    /// The crystal oscillator's output at `now`, if it can be used: "software
    /// must wait for the XOSC_STABLE flag to be set before starting the PLLs
    /// and before changing any clock generators to use it" (section 2.15.2.2).
    ///
    /// While it is disabled, that is the clock on XIN.
    fn xosc_rate(&self, now: Time) -> Result<Rate, &'static str> {
        let on_pin = self.pins[inputs::XIN];
        let hz = match self.xosc {
            Some(xosc) => (now >= xosc.stable_at).then_some(xosc.hz),
            None => on_pin.and_then(Square::hz),
        };
        Ok(Rate { hz: hz.ok_or(UNSTABLE)?, divider: 1, even: true, on_pin })
    }

    /// Whether `clk_sys` runs from the PLL `index`, by way of `clk_ref` or not.
    pub(crate) fn runs_from_pll(&self, index: usize) -> bool {
        let source = match self.sys_source() {
            Ok(Source::Ref) => self.ref_source(),
            source => source,
        };
        match source {
            Ok(Source::PllSys) => index == 0,
            Ok(Source::PllUsb) => index == 1,
            _ => false,
        }
    }

    /// The source that `clk_ref` runs from.
    fn ref_source(&self) -> Result<Source, &'static str> {
        match self.ref_ctrl & REF_SRC {
            REF_SRC_ROSC => Ok(Source::Rosc),
            REF_SRC_AUX => selected(self.variant.ref_sources, (self.ref_ctrl & REF_AUXSRC) >> 5),
            REF_SRC_XOSC => Ok(Source::Xosc),
            _ => self.variant.ref_src_3.ok_or("an SRC of clk_ref that it does not have"),
        }
    }

    /// The source that `clk_sys` runs from.
    fn sys_source(&self) -> Result<Source, &'static str> {
        if self.resus.resussed {
            return Ok(Source::Ref);
        }
        match self.sys_ctrl & SYS_SRC {
            0 => Ok(Source::Ref),
            _ => selected(self.variant.sys_sources, (self.sys_ctrl & SYS_AUXSRC) >> 5),
        }
    }

    /// Whether a generator that runs has a source that `is` it.
    fn runs_from(&self, is: impl Fn(Source) -> bool) -> bool {
        let enabled = (0..self.ctrl.len()).filter(|&index| self.ctrl[index] & ENABLE != 0);
        let sources = [self.ref_source(), self.sys_source()].into_iter();
        sources.chain(enabled.map(|index| self.aux(index))).flatten().any(is)
    }

    /// Whether a generator that runs has the ring oscillator as its source.
    pub(crate) fn runs_from_rosc(&self) -> bool {
        self.runs_from(|source| matches!(source, Source::Rosc))
    }

    /// Whether a generator that runs has the crystal oscillator as its source.
    pub(crate) fn runs_from_xosc(&self) -> bool {
        self.runs_from(|source| matches!(source, Source::Xosc))
    }

    /// The frequency of a source at `now`, or why it gives no clock that the
    /// model has.
    fn rate(&self, source: Source, now: Time) -> Result<Rate, &'static str> {
        let own = |hz| Ok(Rate { hz, divider: 1, even: true, on_pin: None });
        let pll = |index: usize| match self.plls[index] {
            Pll::Out(_, locked_at) if now < locked_at => Err(UNLOCKED),
            Pll::Out(hz, _) => own(hz),
            _ => Err(NO_OUTPUT),
        };
        match source {
            Source::Sys => self.sys_rate(now),
            Source::Ref => self.ref_rate(now),
            Source::Clock(index) => self.generator_rate(index, now),
            Source::PllSys => pll(0),
            Source::PllUsb => pll(1),
            Source::Rosc => own(self.rosc?),
            Source::Lposc => own(self.start.lposc_hz.ok_or("a clock from an LPOSC")?),
            Source::Untold(what) => Err(what),
            Source::Xosc => self.xosc_rate(now),
            Source::Pin(index) => {
                let clock = self.pins[index].ok_or(inputs::NO_CLOCK)?;
                let hz = clock.hz().ok_or(inputs::NOT_WHOLE)?;
                Ok(Rate { hz, divider: 1, even: true, on_pin: Some(clock) })
            }
        }
    }

    /// The frequency of a source at `now`, in hertz, rounded down.
    fn source_hz(&self, source: Source, now: Time) -> Result<u64, &'static str> {
        self.rate(source, now).map(Rate::hz)
    }

    /// `clk_ref` at `now`, or what about the tree has no model.
    fn ref_rate(&self, now: Time) -> Result<Rate, &'static str> {
        let divider = self.variant.divisor(self.ref_div, self.variant.ref_int);
        Ok(self.rate(self.ref_source()?, now)?.divided_by(divider, false))
    }

    /// `clk_sys` at `now`, which is a whole number of hertz here, or what about
    /// the tree has no model.
    fn sys_rate(&self, now: Time) -> Result<Rate, &'static str> {
        let rate = self.rate(self.sys_source()?, now)?;
        if self.resus.resussed {
            return Ok(Rate { hz: rate.hz(), divider: 1, ..rate });
        }
        if self.sys_div & self.variant.frac() != 0 {
            return Err("a fractional divisor of clk_sys");
        }
        let rate = rate.divided_by(self.variant.divisor(self.sys_div, !0), false);
        Ok(Rate { hz: rate.hz(), divider: 1, ..rate })
    }

    /// The clock of the generator `index` at `now`, one of those before
    /// [`OUTPUTS`], or why it gives none.
    fn generator_rate(&self, index: usize, now: Time) -> Result<Rate, &'static str> {
        if self.ctrl[index] & ENABLE == 0 {
            return Err(DISABLED);
        }
        let rate = self.rate(self.aux(index)?, now)?;
        Ok(rate.divided_by(self.divisor(index), false))
    }

    /// What the generator `index` divides by. One without a divider passes its
    /// source on.
    fn divisor(&self, index: usize) -> u64 {
        match self.variant.generators[index].div_bits {
            0 => 1,
            bits => self.variant.divisor(self.div[index], bits),
        }
    }

    /// The source that AUXSRC of the generator `index` selects.
    fn aux(&self, index: usize) -> Result<Source, &'static str> {
        selected(self.variant.generators[index].sources, (self.ctrl[index] & AUXSRC) >> 5)
    }

    /// The frequency of `clk_ref` at `now`, in hertz, or what about the
    /// tree has no model.
    pub(crate) fn ref_hz(&self, now: Time) -> Result<u64, &'static str> {
        self.ref_rate(now).map(Rate::hz)
    }

    /// Whether `clk_ref` runs from the crystal oscillator at `now`.
    pub(crate) fn ref_is_xosc(&self, now: Time) -> bool {
        matches!(self.ref_source(), Ok(Source::Xosc)) && self.ref_hz(now).is_ok()
    }

    /// What the tick generator `which` does at `now`.
    fn ticking(&self, which: usize, now: Time) -> Tick {
        let Ticker { enabled, cycles, .. } = self.tickers[which];
        match (enabled && self.gates.has_ticks(), u64::from(cycles), self.ref_hz(now)) {
            (false, ..) | (.., Ok(0) | Err(_)) => Tick::Stopped,
            (_, 0, _) => Tick::Undefined,
            (_, cycles, Ok(ref_hz)) => Tick::Every { cycles, ref_hz },
        }
    }

    /// Whether the datasheet says what the tick generator `which` does with its
    /// setting. It does not for an enabled one with CYCLES of 0, as the
    /// RP2040's is after reset.
    pub(crate) fn tick_defined(&self, which: usize, now: Time) -> bool {
        self.ticking(which, now) != Tick::Undefined
    }

    /// Whether the tick generator `which` makes ticks at `now`.
    pub(crate) fn is_ticking(&self, which: usize, now: Time) -> bool {
        matches!(self.ticking(which, now), Tick::Every { .. })
    }

    /// How many ticks the generator `which` has made by `now`.
    pub(crate) fn tick_count(&self, which: usize, now: Time) -> u64 {
        let Ticker { ticks, at, .. } = self.tickers[which];
        let Tick::Every { cycles, ref_hz } = self.ticking(which, now) else { return ticks };
        let elapsed = u128::from((self.time_awake(now) - at).as_ps());
        ticks + (elapsed * u128::from(ref_hz) / (u128::from(cycles) * PS)) as u64
    }

    /// When the generator `which` makes the tick that brings its count to
    /// `count`, if it runs and has not made it yet.
    pub(crate) fn time_of_tick(&self, which: usize, count: u64, now: Time) -> Option<Time> {
        let Ticker { ticks, at, .. } = self.tickers[which];
        let Tick::Every { cycles, ref_hz } = self.ticking(which, now) else { return None };
        let ahead = u128::from(count.checked_sub(ticks)?);
        let ps = (ahead * u128::from(cycles) * PS).div_ceil(u128::from(ref_hz));
        Some(self.time_of_awake(at + Time::from_ps(ps as u64)))
    }

    /// The tree with the tick generator `which` `enabled`, or not, and making a
    /// tick of `cycles` cycles.
    pub(crate) fn with_tick(mut self, which: usize, enabled: bool, cycles: u32) -> Tree {
        self.tickers[which] = Ticker { enabled, cycles, ..self.tickers[which] };
        self
    }

    /// What a watchdog reset at `now` leaves that resets the blocks `resets` of
    /// the power-on state machine, or what about it has no model.
    ///
    /// "The clk_ref is running from the ring oscillator" again, and the
    /// oscillators keep running if they are not reset. So does the tick
    /// generator, which is the watchdog's.
    pub(crate) fn after_watchdog(
        &self,
        resets: WatchdogResets,
        now: Time,
    ) -> Result<Tree, &'static str> {
        if !resets.rest {
            return Err("a watchdog reset for which WDSEL of the PSM leaves the clock generators \
                        or RESETS alone");
        }
        let mut tree = Tree::new(self.variant, self.start);
        if self.variant.tick_outlasts_watchdog {
            tree.tickers = self.settled().tickers;
        }
        let divided = (self.ref_div, self.sys_div) != (tree.ref_div, tree.sys_div);
        if divided && self.variant.dividers_outlast_watchdog {
            return Err("a watchdog reset while clk_ref or clk_sys has a divisor");
        }
        if !resets.rosc {
            tree.rosc = self.rosc;
        }
        if !resets.xosc {
            tree.xosc = self.xosc;
        }
        tree.sys_hz(now).map(|_| tree)
    }

    /// The frequency of `clk_sys` at `now`, in hertz, or what about the
    /// tree has no model.
    ///
    /// An INT of 0 is a division "by 2^16" (tables 222 and 225). A
    /// frequency that is not a whole number of hertz is rounded down.
    pub(crate) fn sys_hz(&self, now: Time) -> Result<u64, &'static str> {
        self.sys_rate(now).map(Rate::hz)
    }

    /// The frequency of `clk_peri` at `now`, in hertz, if it is enabled
    /// and its source gives a clock.
    pub(crate) fn peri_hz(&self, now: Time) -> Option<u64> {
        self.hz(CLK_PERI, now)
    }

    /// What `clk_peri` runs from at `now`, if it is enabled and its source
    /// gives a clock.
    fn peri(&self, now: Time) -> Option<Peri> {
        let hz = self.peri_hz(now)?;
        Some(match self.aux(CLK_PERI) {
            Ok(Source::Sys) if self.divisor(CLK_PERI) == 1 => Peri::Sys,
            Ok(Source::Pin(index)) => Peri::Own(hz, self.pins[index]),
            Ok(Source::Xosc) => Peri::Own(hz, self.pins[inputs::XIN]),
            _ => Peri::Own(hz, None),
        })
    }

    /// The frequency of `clk_peri` at `to` at `now`, if the clock reaches that.
    fn peri_hz_at(&self, to: To, now: Time) -> Option<u64> {
        self.peri_hz(now).filter(|_| self.gates.reaches(to))
    }

    /// Have the clock domain of `clk_peri` at `to` run as these clocks say,
    /// where the clocks were `old` before.
    fn peri_run(&self, to: To, old: &Tree, now: Time, cx: &mut BusCx) {
        let at = |tree: &Tree| tree.peri(now).filter(|_| tree.gates.reaches(to));
        let (peri, domain) = (at(self), cx.shared::<Shared>().clk_peri[to.peri()]);
        if peri == at(old) {
            return;
        }
        match peri {
            None => cx.oscillator_stop(domain),
            Some(Peri::Sys) => cx.oscillator_switch(domain, OscillatorSource::Chip),
            Some(Peri::Own(hz, on_pin)) => {
                let edge = on_pin.and_then(|clock| clock.rises().nth_after(now, 1));
                let first = edge.unwrap_or(now + Time::from_ps(PS as u64 / hz));
                cx.oscillator_switch(domain, OscillatorSource::Own { hz, first });
            }
        }
    }

    /// Whether `clk_usb` is at 48 MHz at `now`, within the 0.25% that USB 2.0
    /// section 7.1.11 allows a full-speed device.
    pub(crate) fn usb_runs(&self, now: Time) -> bool {
        self.runs_at_48_mhz(CLK_USB, now)
    }

    /// Whether `clk_usb` and `clk_sys` have the same frequency at `now`.
    pub(crate) fn usb_is_as_sys(&self, now: Time) -> bool {
        self.sys_hz(now).ok() == self.hz(CLK_USB, now)
    }

    /// Whether `clk_adc` is at 48 MHz at `now`, as near as `clk_usb` has to be.
    /// The datasheet gives no limits for it.
    pub(crate) fn adc_runs(&self, now: Time) -> bool {
        self.runs_at_48_mhz(CLK_ADC, now)
    }

    fn runs_at_48_mhz(&self, generator: usize, now: Time) -> bool {
        let to = if generator == CLK_USB { To::Usb } else { To::Adc };
        self.gates.reaches(to)
            && self.hz(generator, now).is_some_and(|hz| hz.abs_diff(USB_HZ) <= USB_HZ / 400)
    }

    /// The frequency of `generator` at `now`, in hertz, if it is enabled and
    /// its source gives a clock.
    fn hz(&self, generator: usize, now: Time) -> Option<u64> {
        self.generator_rate(generator, now).ok().map(Rate::hz)
    }

    /// Have `domain`, that of `generator`, run at 48 MHz or stop as these
    /// clocks say, where the clocks were `old` before.
    fn run_at_48_mhz(
        &self,
        generator: usize,
        domain: DomainId,
        old: &Tree,
        now: Time,
        cx: &mut BusCx,
    ) {
        let runs = self.runs_at_48_mhz(generator, now);
        if runs == old.runs_at_48_mhz(generator, now) {
            return;
        }
        if runs {
            let first = now + Time::from_ps(PS as u64 / USB_HZ);
            cx.oscillator_switch(domain, OscillatorSource::Own { hz: USB_HZ, first });
        } else {
            cx.oscillator_stop(domain);
        }
    }

    /// `clk_rtc` at `now`, if its generator is enabled and it reaches the RTC.
    /// INT of CLK_RTC_DIV
    /// divides its source, "0 -> divide by 2^16" (table 236). The fraction is
    /// 0, as one that is not faults.
    pub(crate) fn rtc_clock(&self, now: Time) -> Option<RtcClock> {
        if !self.gates.reaches(To::Rtc) {
            return None;
        }
        let source = self.aux(CLK_RTC).ok()?;
        let rate = (self.ctrl[CLK_RTC] & ENABLE != 0).then(|| self.rate(source, now).ok())??;
        let div = self.divisor(CLK_RTC);
        Some(RtcClock { src_hz: rate.hz(), div, on_pin: rate.on_pin })
    }

    /// Whether every generator that is enabled has a source that gives a
    /// clock at `now`, or what about one has no model.
    ///
    /// `clk_rtc` may be without one, as an RTC that needs it has a check of its
    /// own, and so may the RP2350's `clk_hstx`, as the HSTX has no model. The
    /// Pico SDK stops the PLL under `clk_rtc` before it goes dormant.
    fn generators_check(&self, now: Time) -> Result<(), &'static str> {
        for index in 0..self.ctrl.len() {
            if self.ctrl[index] & ENABLE == 0 {
                continue;
            }
            match self.rate(self.aux(index)?, now) {
                Err(NO_OUTPUT | UNLOCKED) if index == CLK_RTC => {}
                rate => _ = rate?,
            }
            if index < OUTPUTS && self.div[index] & self.variant.frac() != 0 {
                return Err("a fractional divisor of clk_rtc");
            }
        }
        Ok(())
    }

    /// Whether a `clk_sys` of `hz` and `clk_ref` at `now` are within the limits
    /// of the chip.
    fn limits_check(&self, hz: u64, now: Time) -> Result<(), &'static str> {
        if hz == 0 {
            return Err("a clk_sys of less than 1 Hz");
        }
        let (max_hz, too_fast) = self.variant.sys_max;
        if hz > max_hz {
            return Err(too_fast);
        }
        if let (Some(max_hz), Ok(ref_hz)) = (self.variant.ref_max_hz, self.ref_hz(now))
            && ref_hz > max_hz
        {
            return Err("a clk_ref of more than 25 MHz");
        }
        Ok(())
    }

    /// Make this the chip's clocks, if the model has what it asks for,
    /// and change the chip's clock if `clk_sys` is another now. For the
    /// register write that changed an oscillator or a generator.
    pub(crate) fn set(mut self, cx: &mut BusCx) -> Result<(), Refused> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let stands_still = self.resuscitate(now).map_err(Refused::Unmodelled)?;
        let shared = cx.shared::<Shared>();
        let old = shared.clocks.settled();
        self = self.settled();
        let waits = shared.timers.iter().filter(|timer| timer.needs_clocks(&self));
        let armed = waits.fold(0, |armed, timer| armed | 1_u32 << timer.generator);
        let at_work = AtWork::of(shared);
        let rtc = shared.rtc_free_from.is_none_or(|free| now < free);
        let mut tick_changes = 0;
        for which in 0..TICKERS {
            if old.ticking(which, now) != self.ticking(which, now) {
                let ticker = &mut self.tickers[which];
                (ticker.ticks, ticker.at) = (old.tick_count(which, now), now);
                tick_changes |= 1 << which;
            }
        }
        self.pins_find(cx).map_err(Refused::Unmodelled)?;
        let shared = cx.shared::<Shared>();
        let same_ref = match (old.ref_rate(now), self.ref_rate(now)) {
            (Ok(old), Ok(new)) => new.is(old),
            _ => false,
        };
        if !same_ref {
            self.resus = self.resus.begun(now);
        }
        let sys = self.sys_rate(now).map_err(Refused::Unmodelled)?;
        let hz = sys.hz();
        // A clock on a pin gives clk_sys its edges too.
        let edges =
            sys.on_pin.filter(|_| old.sys_rate(now).ok().and_then(|old| old.on_pin) != sys.on_pin);
        let starts = now + stands_still.unwrap_or(Time::ZERO);
        let sys_changes = edges.is_some() || hz != cx.clock.hz() || stands_still.is_some();
        self.generators_check(now).map_err(Refused::Unmodelled)?;
        self.gates.check(&at_work).map_err(Refused::Unmodelled)?;
        self.pins_check(shared, now).map_err(Refused::Unmodelled)?;
        self.limits_check(hz, now).map_err(Refused::Unmodelled)?;
        // The timer's wait for its next alarm is for a cycle of the
        // system clock, worked out from both.
        if armed & tick_changes != 0 || armed != 0 && sys_changes {
            return Err(Refused::Unmodelled(
                "a change of the system clock or the tick while an alarm of the timer is armed",
            ));
        }
        if at_work.uarts != 0 && self.peri_hz(now).is_some_and(|peri| uart::too_fast(peri, hz)) {
            return Err(Refused::Unmodelled(uart::TOO_FAST));
        }
        if at_work.spis != 0 && self.peri_hz(now).is_some_and(|peri| spi::too_fast(peri, hz)) {
            return Err(Refused::Unmodelled(spi::TOO_FAST));
        }
        let usb = |tree: &Tree| tree.hz(CLK_USB, now).filter(|_| tree.gates.reaches(To::Usb));
        if at_work.usb && usb(&self) != usb(&old) {
            return Err(Refused::Unmodelled(
                "a change of clk_usb while the USB controller is on the bus",
            ));
        }
        if at_work.adc && self.hz(CLK_ADC, now) != old.hz(CLK_ADC, now) {
            return Err(Refused::Unmodelled("a change of clk_adc while the ADC is enabled"));
        }
        // The RTC counts the periods of clk_rtc it took when it came to
        // need it.
        if rtc && self.rtc_clock(now) != old.rtc_clock(now) {
            return Err(Refused::Unmodelled(
                "a change of clk_rtc while the RTC is enabled or a write is on its way to it",
            ));
        }
        self.gates = self.gates.with_running(|to| self.runs_to(to, now));
        cx.shared_mut::<Shared>().clocks = self;
        match edges.and_then(|clock| clock.rise_at_or_after(starts)) {
            Some(edge) => cx.clock_switch(cx.cycle, hz, edge),
            None if stands_still.is_some() => cx.clock_switch(cx.cycle, hz, starts),
            None if sys_changes => cx.frequency_set(cx.cycle, hz),
            None => {}
        }
        for to in PERI {
            self.peri_run(to, &old, now, cx);
        }
        if self.gates != old.gates {
            self.gates_follow(&old, now, cx);
        }
        let shared = cx.shared::<Shared>();
        for (generator, domain) in [(CLK_USB, shared.clk_usb), (CLK_ADC, shared.clk_adc)] {
            self.run_at_48_mhz(generator, domain, &old, now, cx);
        }
        Ok(())
    }
}

impl Tree {
    /// Whether the generator of the clock that goes to `to` gives one at `now`.
    fn runs_to(&self, to: To, now: Time) -> bool {
        let generator = match to {
            To::Uart(_) | To::Spi(_) => CLK_PERI,
            To::Usb => CLK_USB,
            To::Adc => CLK_ADC,
            To::Rtc => CLK_RTC,
        };
        self.hz(generator, now).is_some()
    }

    /// Have the gates of `clk_sys` as these clocks say, where the clocks were
    /// `old` before.
    fn gates_follow(&self, old: &Tree, now: Time, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        for timer in &mut shared.timers {
            timer.gate_follow(self, now);
        }
        for Gated { gate, domain, base } in shared.gated.clone() {
            let open = self.gates.has_any(gate);
            if open != old.gates.has_any(gate) {
                cx.gate(domain, open);
                if open {
                    cx.peripheral_signal(base, gates::CLOCK_RUNS);
                }
            }
        }
    }
}

/// Report that `by`, which has work for `clk_peri` at `to`, is without it, if
/// it is stopped.
pub(crate) fn needs_peri(cx: &mut BusCx, to: To, by: &'static str) {
    let now = cx.time();
    if cx.shared::<Shared>().clocks.peri_hz_at(to, now).is_none() {
        cx.report(Finding::clock_stopped(now, by));
    }
}

/// Report each change of `clk_peri` while a peripheral that it clocks is at
/// work, and each time it stops then.
///
/// `to` says which that is, and `at_work` gives the peripheral's name if it has
/// a character or a frame on the line.
pub(crate) async fn peri_watch<B: Block>(
    cx: &Cx<Bus<B>>,
    to: impl Fn(&B) -> To,
    at_work: impl Fn(&B) -> Option<&'static str>,
) {
    // The frequency that clk_peri runs at, and that it last ran at.
    let (mut hz, mut last) = (None, None);
    loop {
        cx.access(|bus, cx| {
            let now = cx.time();
            let new = cx.shared::<Shared>().clocks.peri_hz_at(to(&bus.block), now);
            if let Some(by) = at_work(&bus.block) {
                if new.is_none() && hz.is_some() {
                    cx.report(Finding::clock_stopped(now, by));
                } else if new.is_some() && last.is_some() && new != last {
                    cx.report(Finding::clock_changed(now, by));
                }
            }
            (hz, last) = (new, new.or(last));
        });
        cx.clock_changed().await;
    }
}

/// The registers of CLOCKS that are not in the [`Tree`], and the clock
/// outputs.
pub(crate) struct Clocks {
    variant: &'static Variant,
    /// INTE and INTF, whose one interrupt is CLK_SYS_RESUS.
    inte: u32,
    intf: u32,
    /// The number of the block's interrupt, and whether it requests that.
    interrupt: u32,
    requests: Requests,
    counter: Counter,
    /// The cores that are asleep, with how often the power-on state
    /// machine had reset core 1 as it went there.
    asleep: [Option<u32>; 2],
    /// Those of them that keep the power request of a Hazard3.
    stalled: [bool; 2],
    outputs: [Output; 4],
    /// The chip's waker, for an output that waits for the end of a high half,
    /// and for a clock on a pin that changes.
    waker: Option<Waker>,
}

/// The source that `auxsrc` selects among `sources`.
fn selected(sources: &[Source], auxsrc: u32) -> Result<Source, &'static str> {
    let source = sources.get(auxsrc as usize).copied();
    source.ok_or("an AUXSRC that the generator does not have")
}

/// Whether a core that sleeps in `mode` only stalls: RP2350 table 433 has the
/// effect of msleep.POWERDOWN on the chip as "platform-defined", and the Pico
/// SDK sets it for the SLEEP state.
fn is_stall(mode: u32) -> bool {
    #[cfg(feature = "rp2350")]
    return mode == STALL;
    #[cfg(not(feature = "rp2350"))]
    return mode > 1;
}

impl Clocks {
    /// The clocks block of the chip that has `variant`, as after reset, with
    /// its interrupt of the number `interrupt` and its outputs on `wires`.
    pub(crate) fn new(variant: &'static Variant, interrupt: u32, wires: [Wire; 4]) -> Clocks {
        let outputs = std::array::from_fn(|index| Output::new(index, wires[index]));
        Clocks {
            variant,
            inte: 0,
            intf: 0,
            interrupt,
            requests: Requests::default(),
            counter: Counter::new(),
            asleep: [None; 2],
            stalled: [false; 2],
            outputs,
            waker: None,
        }
    }

    /// INTS: "Interrupt status after masking & forcing" (table 257).
    fn ints(&self, tree: &Tree) -> u32 {
        u32::from(tree.resus.resussed) & self.inte | self.intf
    }

    /// Which of WAKE_EN0, WAKE_EN1, SLEEP_EN0, SLEEP_EN1, ENABLED0 and ENABLED1
    /// is at `offset`.
    fn gate_register(&self, offset: u32) -> Option<u32> {
        let register = offset.checked_sub(self.variant.wake_en0)? / 4;
        (register < 6).then_some(register)
    }

    /// Have the system in the SLEEP state while both cores are asleep
    /// and no channel of the DMA is busy. See [`gates`].
    fn sleep_follow(&mut self, cx: &mut BusCx) -> Result<(), Refused> {
        let shared = cx.shared::<Shared>();
        let tree = shared.clocks;
        // A reset wakes core 1.
        self.asleep[1] = self.asleep[1].filter(|&resets| resets == shared.core_1_resets);
        let [core_0, core_1] = self.asleep.map(|core| core.is_some());
        if core_0 && shared.core_1_held && tree.gates.sleep_differs() {
            return Err(Refused::Unmodelled("sleep while processor 1 is held in reset"));
        }
        let asleep = core_0 && core_1 && !shared.dma_busy;
        if asleep && self.stalled.contains(&true) && tree.gates.sleep_differs() {
            return Err(Refused::Unmodelled(
                "the SLEEP state with a Hazard3 that sleeps without msleep.POWERDOWN",
            ));
        }
        let gates = tree.gates.with_asleep(asleep);
        // Without gates of its own, the SLEEP state "will do nothing" (section
        // 2.15.3.5.2).
        if gates == tree.gates || !gates.sleep_differs() {
            return Ok(());
        }
        if self.counter.is_counting(cx.clock.time_of_edge(cx.cycle)) && !gates.keeps_clocks_asleep()
        {
            let what = "the frequency counter in the SLEEP state without the clock of CLOCKS";
            return Err(Refused::Unmodelled(what));
        }
        Tree { gates, ..tree }.set(cx)
    }

    /// Write a register of the generator `index`.
    fn generator_write(
        index: usize,
        register: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let mut tree = cx.shared::<Shared>().clocks;
        let generator = &tree.variant.generators[index];
        match register {
            0 => {
                let (old, new) = (tree.ctrl[index], value & generator.ctrl_bits);
                if new & KILL != 0 {
                    return unmodelled("killing a clock generator");
                }
                if new & NUDGE != 0 {
                    return unmodelled("a nudge of a clock generator's phase");
                }
                if new & PHASE != 0 {
                    return unmodelled("a delayed enable of a clock generator (PHASE)");
                }
                if old & new & ENABLE != 0 && (old ^ new) & AUXSRC != 0 {
                    return unmodelled("a change of a generator's source while it is enabled");
                }
                tree.ctrl[index] = new;
            }
            4 => tree.div[index] = value & generator.div_bits,
            // "hardwired to 0x1" (table 228), and read-only.
            _ => return unmodelled("a write to a read-only register"),
        }
        tree.set(cx)
    }
}

impl Block for Clocks {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let tree = cx.shared::<Shared>().clocks;
        if let Some((index, register)) = self.variant.generator(offset) {
            return Ok(match register {
                0 if tree.ctrl[index] & ENABLE != 0 => tree.ctrl[index] | self.variant.enabled,
                0 => tree.ctrl[index],
                4 => tree.div[index],
                _ => 1,
            });
        }
        if let Some(register) = offset.checked_sub(self.variant.counter)
            && let Some(value) = self.counter.read(register, cx.clock.time_of_edge(cx.cycle))
        {
            return value;
        }
        match offset {
            CLK_REF_CTRL => Ok(tree.ref_ctrl),
            CLK_REF_DIV => Ok(tree.ref_div),
            // "one decoded bit for each of the clock sources enumerated
            // in the CTRL SRC field" (tables 223 and 226).
            CLK_REF_SELECTED => Ok(1 << (tree.ref_ctrl & REF_SRC)),
            CLK_SYS_CTRL => Ok(tree.sys_ctrl),
            CLK_SYS_DIV => Ok(tree.sys_div),
            // The resus circuit switches the same multiplexer: an RP2040 B1
            // read 1 after a resuscitation.
            CLK_SYS_SELECTED if tree.resus.resussed => Ok(1),
            CLK_SYS_SELECTED => Ok(1 << (tree.sys_ctrl & SYS_SRC)),
            _ if offset == self.variant.resus_ctrl => Ok(tree.resus.ctrl),
            _ if offset == self.variant.resus_ctrl + 4 => Ok(tree.resus.resussed.into()),
            _ if offset == self.variant.intr => Ok(tree.resus.resussed.into()),
            _ if offset == self.variant.intr + 4 => Ok(self.inte),
            _ if offset == self.variant.intr + 8 => Ok(self.intf),
            _ if offset == self.variant.intr + 12 => Ok(self.ints(&tree)),
            CLK_PERI_NO_DIV => Ok(0),
            _ if let Some(register) = self.gate_register(offset) => match register {
                0..4 => Ok(tree.gates.register(register)),
                _ => Ok(tree.gates.enabled(register - 4)),
            },
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let read_only = Err(Refused::Unmodelled("a write to a read-only register"));
        if let Some((index, register)) = self.variant.generator(offset) {
            return Clocks::generator_write(index, register, value, cx);
        }
        if let Some(register) = offset.checked_sub(self.variant.counter) {
            let (sources, waker) = (self.variant.counted, self.waker.as_ref());
            if let Some(written) = self.counter.write(register, value, sources, waker, cx) {
                return written;
            }
        }
        let tree = cx.shared::<Shared>().clocks;
        match offset {
            CLK_REF_CTRL => {
                let new = value & (REF_AUXSRC | REF_SRC);
                let aux_selected =
                    [tree.ref_ctrl, new].map(|ctrl| ctrl & REF_SRC) == [REF_SRC_AUX; 2];
                if aux_selected && (tree.ref_ctrl ^ new) & REF_AUXSRC != 0 {
                    return Err(Refused::Unmodelled(
                        "a change of the auxiliary source of clk_ref while it is selected",
                    ));
                }
                Tree { ref_ctrl: new, ..tree }.set(cx)
            }
            CLK_REF_DIV => Tree { ref_div: value & self.variant.ref_int, ..tree }.set(cx),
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
            _ if offset == self.variant.resus_ctrl => {
                let resus = tree.resus.with_ctrl(value, cx.time());
                let resus = resus.map_err(Refused::Unmodelled)?;
                Tree { resus, ..tree }.set(cx)
            }
            _ if offset == self.variant.resus_ctrl + 4 => read_only,
            _ if [0, 12].contains(&offset.wrapping_sub(self.variant.intr)) => read_only,
            _ if offset == self.variant.intr + 4 || offset == self.variant.intr + 8 => {
                let register =
                    if offset == self.variant.intr + 4 { &mut self.inte } else { &mut self.intf };
                *register = value & 1;
                self.requests.set(cx.cycle, self.ints(&tree));
                Ok(())
            }
            CLK_PERI_NO_DIV if value == DIV_1 => Ok(()),
            CLK_PERI_NO_DIV => Err(Refused::Unmodelled("a divisor for clk_peri, which has none")),
            _ if let Some(register) = self.gate_register(offset) => match register {
                0..4 => {
                    let gates = tree.gates.with_register(register, value);
                    Tree { gates: gates.map_err(Refused::Unmodelled)?, ..tree }.set(cx)
                }
                _ => read_only,
            },
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the clocks.
    fn reset(&mut self) {}

    /// The chip's clock and the tree return to what they are after reset
    /// with the chip.
    fn chip_reset(&mut self, _: Reset, cx: &mut BusCx) {
        (self.inte, self.intf, self.requests) = (0, 0, Requests::default());
        self.counter = Counter::new();
        self.asleep = [None; 2];
        for output in &mut self.outputs {
            output.reset(cx);
        }
    }

    /// The chip polls the block after each change of the [`Tree`] or a pad, as
    /// a clock on a pin that something runs from changes, and as an output that
    /// waits is low.
    fn poll(&mut self, cx: &mut BusCx) {
        dormant::follow(self.waker.as_ref(), cx);
        let now = cx.moment();
        if cx.shared::<Shared>().clocks.is_dormant(now) && self.counter.is_counting(now) {
            let what = "the DORMANT state while the frequency counter counts";
            return cx.fault(PeripheralFault::Unmodelled { what });
        }
        if let Err(Refused::Unmodelled(what)) = self.sleep_follow(cx) {
            return cx.fault(PeripheralFault::Unmodelled { what });
        }
        inputs::follow(self.waker.as_ref(), cx);
        self.counter.follow(self.waker.as_ref(), cx);
        let tree = &cx.shared::<Shared>().clocks;
        self.requests.set(cx.cycle, self.ints(tree));
        if !tree.has_outputs() && self.outputs.iter().all(Output::is_off) {
            return;
        }
        let tree = *tree;
        for output in &mut self.outputs {
            output.follow(&tree, self.waker.as_ref(), cx);
        }
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), Refused> {
        let shared = cx.shared::<Shared>();
        let resets = shared.core_1_resets;
        if cx.wakes_at().is_some_and(|address| shared.clocks.gates.sleeps_without_sram(address)) {
            let by = "the first fetch from the SRAM after the SLEEP state, without the clock of \
                      the SRAM or the bus fabric there (SLEEP_EN0, SLEEP_EN1)";
            let kind = FindingKind::ClockStopped;
            cx.report(Finding { kind, net: None, time: cx.time(), by, component: () });
        }
        self.asleep[cx.core()] = mode.map(|_| resets);
        self.stalled[cx.core()] = mode.is_some_and(is_stall);
        self.sleep_follow(cx)
    }

    /// An interrupt raised at one clock edge is requested from the next.
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle)) << self.interrupt
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::Size;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::in_u1;

    const CLOCKS: u32 = 0x4000_8000;
    const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
    const CLK_REF_DIV: u32 = CLOCKS + 0x34;
    const CLK_REF_SELECTED: u32 = CLOCKS + 0x38;
    const CLK_SYS_CTRL: u32 = CLOCKS + 0x3C;
    const CLK_SYS_DIV: u32 = CLOCKS + 0x40;
    const CLK_SYS_SELECTED: u32 = CLOCKS + 0x44;
    const CLK_PERI_CTRL: u32 = CLOCKS + 0x48;
    const CLK_USB_CTRL: u32 = CLOCKS + 0x54;
    const CLK_ADC_CTRL: u32 = CLOCKS + 0x60;
    const CLK_RTC_CTRL: u32 = CLOCKS + 0x6C;
    const CLK_SYS_RESUS_CTRL: u32 = CLOCKS + 0x78;
    const PLL_SYS: u32 = 0x4002_8000;
    const PLL_USB: u32 = 0x4002_C000;
    const WAKE_EN0: u32 = 0x4000_80A0;
    const WAKE_EN1: u32 = 0x4000_80A4;

    /// The ring oscillator's frequency in the chip's description.
    const ROSC_HZ: u64 = 6_500_000;

    fn unmodelled(what: &'static str) -> Result<(), Fault> {
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "CLOCKS".into(),
            fault: PeripheralFault::Unmodelled { what },
        }))
    }

    fn chip() -> Standalone {
        crate::tests::chip()
    }

    /// Every clock is enabled in wake mode after reset.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 248 and 249: every bit of
    /// WAKE_EN0, at offset 0x0a0, and bits 14 to 0 of WAKE_EN1, at 0x0a4, reset
    /// to 1. Section 2.15.3.5: "by default all clocks are enabled".
    #[test]
    fn every_clock_is_enabled_in_wake_mode_after_reset() {
        let mut chip = chip();
        assert_eq!(chip.read(WAKE_EN0, Size::Word), Ok(0xFFFF_FFFF));
        assert_eq!(chip.read(WAKE_EN1, Size::Word), Ok(0x0000_7FFF));
    }

    /// Writing all ones to the wake enable registers, as the boot ROM does,
    /// changes nothing.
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

    /// After reset the system clock is the ring oscillator's, through clk_ref.
    ///
    /// Section 2.13.2: "In the initial configuration clk_ref is running from
    /// the ring oscillator with no divider. clk_sys is running from clk_ref."
    /// Tables 221 to 226 give the registers after reset, with both SELECTED
    /// registers at 1: the first source of each. Table 221 has the reset value
    /// of SRC of CLK_REF_CTRL as undef. The model reads 0, the ring oscillator,
    /// which section 2.13.2 and CLK_REF_SELECTED agree on.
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

    /// The dividers of clk_ref and clk_sys both divide the system clock, and 0
    /// divides by 2^16.
    ///
    /// Table 222: INT, bits 9 and 8 of CLK_REF_DIV, is the "Integer component
    /// of the divisor, 0 -> divide by 2^16". Table 225: INT of CLK_SYS_DIV is
    /// bits 31 to 8. Section 2.15.3.3: "All dividers support on-the-fly divisor
    /// changes".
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

    /// A change of the system clock's divider changes the length of the cycles
    /// after the write only.
    ///
    /// Section 2.15.3.3: the divider does this "by synchronising the divisor
    /// change to the end of the clock cycle". A cycle before the write keeps
    /// its time, and those after it have the new length: 6.5 MHz divided by 13
    /// is 500 kHz.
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

    /// The system clock runs from clk_ref or from its auxiliary source, as SRC
    /// of CLK_SYS_CTRL selects.
    ///
    /// Table 224: SRC of CLK_SYS_CTRL, bit 0, is 0 for clk_ref and 1 for
    /// clksrc_clk_sys_aux, and AUXSRC, bits 7 to 5, is 2 for rosc_clksrc. Table
    /// 226: CLK_SYS_SELECTED has "one decoded bit for each of the clock sources
    /// enumerated in the CTRL SRC field". The auxiliary source does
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

    /// The reference clock runs from the crystal oscillator once that is
    /// stable.
    ///
    /// Table 221: SRC of CLK_REF_CTRL, bits 1 and 0, is 2 for xosc_clksrc.
    /// Table 223: CLK_REF_SELECTED has "one decoded bit for each of the clock
    /// sources". Section 2.15.2.2: "software must wait for the XOSC_STABLE flag
    /// to be set" before "changing any clock generators to use it".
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

    /// The system clock runs from either PLL or from the crystal oscillator as
    /// its auxiliary source.
    ///
    /// Table 224: AUXSRC of CLK_SYS_CTRL is 0 for clksrc_pll_sys, 1 for
    /// clksrc_pll_usb and 3 for xosc_clksrc. Section 2.18.3: the system PLL
    /// gives 125 MHz as "12MHz * 125 = 1500MHz / 6 / 2", and the USB PLL 48 MHz
    /// as "12MHz * 100 = 1200MHz / 5 / 5". The source is changed with
    /// the glitchless multiplexer on clk_ref, as AUXSRC "will glitch when
    /// switching".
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
        crate::tests::pll_lock(&mut chip);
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
    /// Section 2.15.2.5: "When a PLL is started, its output cannot be used
    /// until the PLL locks". A PLL that is powered down, as after reset, or
    /// whose post dividers are, gives no clock.
    #[test]
    fn a_system_clock_from_a_pll_without_an_output_is_not_modelled() {
        let none = "a clock from a PLL that has no output";
        let mut chip = crate::tests::chip_with_xosc();
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 1), unmodelled(none));
        // Locked, with the post dividers powered down.
        chip.write(PLL_USB + 0x8, Size::Word, 100).unwrap();
        chip.write(PLL_USB + 0x4, Size::Word, 0x0C).unwrap();
        crate::tests::pll_lock(&mut chip);
        chip.write(CLK_SYS_CTRL, Size::Word, 1 << 5).unwrap();
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 1 << 5 | 1), unmodelled(none));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
    }

    /// A system clock above 133 MHz is a fault.
    ///
    /// Section 2.18.2: "the maximum frequencies of the chip's clock generators
    /// (attached to FOUTPOSTDIV) must be respected. For the system PLL this is
    /// 133 MHz". Here it gives 12 MHz * 125 / 6, which is 250 MHz, and half of
    /// that is allowed.
    #[test]
    fn a_system_clock_above_133_megahertz_is_not_modelled() {
        let mut chip = crate::tests::chip_with_xosc();
        chip.write(PLL_SYS + 0x8, Size::Word, 125).unwrap();
        chip.write(PLL_SYS + 0xC, Size::Word, 6 << 16 | 1 << 12).unwrap();
        chip.write(PLL_SYS + 0x4, Size::Word, 0x04).unwrap();
        crate::tests::pll_lock(&mut chip);
        let fast = "a clk_sys of more than 133 MHz";
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 1), unmodelled(fast));
        chip.write(CLK_SYS_DIV, Size::Word, 2 << 8).unwrap();
        chip.write(CLK_SYS_CTRL, Size::Word, 1).unwrap();
        assert_eq!(chip.chip.clock().hz(), 125_000_000);
    }

    /// The generators of the peripherals' clocks are disabled after reset,
    /// without a divider.
    ///
    /// Tables 227, 229, 232 and 235: CLK_PERI_CTRL at offset 0x48, CLK_USB_CTRL
    /// at 0x54, CLK_ADC_CTRL at 0x60 and CLK_RTC_CTRL at 0x6c reset to 0 in
    /// every field. Tables 230, 233 and 236: INT of CLK_USB_DIV at 0x58,
    /// CLK_ADC_DIV at 0x64 and CLK_RTC_DIV at 0x70 resets to
    /// 1. Tables 228, 231, 234 and 237: SELECTED "is hardwired to 0x1".
    #[test]
    fn the_peripheral_clock_generators_are_disabled_after_reset() {
        let mut chip = chip();
        for ctrl in [0x48, 0x54, 0x60, 0x6C] {
            assert_eq!(chip.read(CLOCKS + ctrl, Size::Word), Ok(0));
            assert_eq!(chip.read(CLOCKS + ctrl + 8, Size::Word), Ok(1));
        }
        for div in [0x58, 0x64, 0x70] {
            assert_eq!(chip.read(CLOCKS + div, Size::Word), Ok(1 << 8));
        }
    }

    /// A generator is enabled on a source that gives a clock, and holds its
    /// divider.
    ///
    /// Table 227: ENABLE is bit 11 of CLK_PERI_CTRL, and 0 in AUXSRC, bits 7 to
    /// 5, is clk_sys. Table 229, and the same in tables 232 and 235: 0 in
    /// AUXSRC is clksrc_pll_usb, 2 the ring oscillator and 3 xosc_clksrc.
    /// Tables 230 and 233: INT is bits 9 and 8. Table 236: INT of CLK_RTC_DIV
    /// is bits 31 to 8. Section 4.8.4: "XOSC @ 12 MHz / 256 = 46875 Hz".
    #[test]
    fn a_peripheral_clock_generator_is_enabled_on_a_source_that_gives_a_clock() {
        let mut chip = crate::tests::chip_with_xosc();
        chip.write(PLL_USB + 0x8, Size::Word, 100).unwrap();
        chip.write(PLL_USB + 0xC, Size::Word, 5 << 16 | 5 << 12).unwrap();
        chip.write(PLL_USB + 0x4, Size::Word, 0x04).unwrap();
        crate::tests::pll_lock(&mut chip);
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11).unwrap();
        assert_eq!(chip.read(CLK_PERI_CTRL, Size::Word), Ok(1 << 11));
        for ctrl in [CLK_USB_CTRL, CLK_ADC_CTRL] {
            chip.write(ctrl + 4, Size::Word, 2 << 8 | 0xFF).unwrap();
            assert_eq!(chip.read(ctrl + 4, Size::Word), Ok(2 << 8));
            chip.write(ctrl, Size::Word, 1 << 11).unwrap();
            assert_eq!(chip.read(ctrl, Size::Word), Ok(1 << 11));
        }
        chip.write(CLK_RTC_CTRL + 4, Size::Word, 256 << 8).unwrap();
        chip.write(CLK_RTC_CTRL, Size::Word, 1 << 11 | 3 << 5).unwrap();
        assert_eq!(chip.read(CLK_RTC_CTRL, Size::Word), Ok(1 << 11 | 3 << 5));
        // The system clock is its own.
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
    }

    /// A divisor of 1 can be written for `clk_peri`, and no other.
    ///
    /// Section 2.15.7 has no register at offset 0x4C, and `clock_configure` of
    /// the Pico SDK, in section 2.15.6, writes the divisor of every clock.
    #[test]
    fn the_peripheral_clock_takes_a_divisor_of_1_alone() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(CLK_PERI_CTRL + 4, Size::Word), Ok(0));
        assert_eq!(chip.write(CLK_PERI_CTRL + 4, Size::Word, 1 << 8), Ok(()));
        assert_eq!(chip.read(CLK_PERI_CTRL + 4, Size::Word), Ok(0));
        assert_eq!(
            chip.write(CLK_PERI_CTRL + 4, Size::Word, 2 << 8),
            unmodelled("a divisor for clk_peri, which has none")
        );
    }

    /// Enabling a generator on a source that gives no clock is a fault, and so
    /// is taking the source from under one.
    ///
    /// Tables 227 and 229: 1 in AUXSRC of CLK_PERI_CTRL is the system PLL, 4
    /// the crystal oscillator and 5 a clock input, and 0 in AUXSRC of
    /// CLK_USB_CTRL is the USB PLL. Section 2.15.2.5: "When a PLL is started,
    /// its output cannot be used until the PLL locks".
    #[test]
    fn a_peripheral_clock_generator_without_a_clock_at_its_source_is_not_modelled() {
        let mut chip = chip();
        let none = "a clock from a PLL that has no output";
        assert_eq!(chip.write(CLK_USB_CTRL, Size::Word, 1 << 11), unmodelled(none));
        assert_eq!(chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11 | 1 << 5), unmodelled(none));
        let unstable = "a clock from a crystal oscillator that is not stable";
        assert_eq!(chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11 | 4 << 5), unmodelled(unstable));
        let pin = "a clock from GPIN0 or GPIN1 while its pin has another function";
        assert_eq!(chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11 | 5 << 5), unmodelled(pin));
        let invalid = "an AUXSRC that the generator does not have";
        assert_eq!(chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11 | 7 << 5), unmodelled(invalid));
        // A source can be chosen while the generator is disabled.
        assert_eq!(chip.write(CLK_PERI_CTRL, Size::Word, 5 << 5), Ok(()));
        // The crystal oscillator cannot be disabled under the generator.
        let under = "disabling the crystal oscillator while a clock generator runs from it";
        let mut chip = crate::tests::chip_with_xosc();
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11 | 4 << 5).unwrap();
        assert_eq!(
            chip.write(0x4002_4000, Size::Word, 0xD1E_AA0),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "XOSC".into(),
                fault: PeripheralFault::Unmodelled { what: under }
            }))
        );
    }

    /// A PLL that stops under `clk_rtc` stops it, which only an RTC that needs
    /// it minds.
    ///
    /// Table 235: 0 in AUXSRC of CLK_RTC_CTRL is the USB PLL. The Pico SDK
    /// 2.3.1 does this in `low_power_setup_clocks_for_dormant`.
    #[test]
    fn a_pll_may_stop_under_clk_rtc_while_the_rtc_does_not_need_it() {
        const PLL_USB: u32 = 0x4002_C000;
        const RTC: u32 = 0x4005_C000;
        let pll_stopped = |rtc: bool| {
            let mut chip = crate::tests::chip_with_xosc();
            crate::tests::release(&mut chip, "RTC");
            chip.write(PLL_USB + 0x8, Size::Word, 100).unwrap();
            chip.write(PLL_USB + 0xC, Size::Word, 5 << 16 | 5 << 12).unwrap();
            chip.write(PLL_USB + 0x4, Size::Word, 0x04).unwrap();
            crate::tests::pll_lock(&mut chip);
            // To 46875 Hz.
            chip.write(CLK_RTC_CTRL + 4, Size::Word, 1024 << 8).unwrap();
            chip.write(CLK_RTC_CTRL, Size::Word, 1 << 11).unwrap();
            if rtc {
                chip.write(RTC, Size::Word, 46_874).unwrap();
                chip.write(RTC + 0xC, Size::Word, 1).unwrap();
            }
            let stopped = chip.write(PLL_USB + 0x4, Size::Word, 0x2D);
            stopped.and_then(|()| chip.write(RTC + 0xC, Size::Word, 1))
        };
        for (rtc, text) in [(false, "clk_rtc"), (true, "a change of clk_rtc while the RTC")] {
            let fault = pll_stopped(rtc).unwrap_err().to_string();
            assert!(fault.contains(text), "{fault}");
        }
    }

    /// What a generator does besides running from a source is a fault.
    ///
    /// Table 229: AUXSRC "will glitch when switching", KILL, bit 10,
    /// "Asynchronously kills the clock generator", NUDGE, bit 20, "shifts the
    /// phase of the output by 1 cycle of the input clock", and PHASE, bits 17
    /// and 16, "delays the enable signal by up to 3 cycles of the input clock".
    /// Table 236: FRAC of CLK_RTC_DIV is bits 7 to 0. Tables 228 and 231:
    /// SELECTED is read-only.
    #[test]
    fn the_glitches_kill_nudge_and_phase_of_a_generator_are_not_modelled() {
        let mut chip = chip();
        chip.write(CLK_ADC_CTRL, Size::Word, 1 << 11 | 2 << 5).unwrap();
        let glitch = "a change of a generator's source while it is enabled";
        assert_eq!(chip.write(CLK_ADC_CTRL, Size::Word, 1 << 11 | 3 << 5), unmodelled(glitch));
        // Disabled, the generator takes another source.
        assert_eq!(chip.write(CLK_ADC_CTRL, Size::Word, 3 << 5), Ok(()));
        let cases = [
            (1 << 10, "killing a clock generator"),
            (1 << 20, "a nudge of a clock generator's phase"),
            (1 << 16, "a delayed enable of a clock generator (PHASE)"),
        ];
        for (bit, what) in cases {
            assert_eq!(chip.write(CLK_USB_CTRL, Size::Word, bit), unmodelled(what));
        }
        // clk_peri has neither a NUDGE nor a PHASE (table 227).
        assert_eq!(chip.write(CLK_PERI_CTRL, Size::Word, 1 << 20 | 1 << 16), Ok(()));
        assert_eq!(chip.read(CLK_PERI_CTRL, Size::Word), Ok(0));
        chip.write(CLK_RTC_CTRL, Size::Word, 1 << 11 | 2 << 5).unwrap();
        let fraction = "a fractional divisor of clk_rtc";
        assert_eq!(chip.write(CLK_RTC_CTRL + 4, Size::Word, 1 << 8 | 1), unmodelled(fraction));
        let read_only = "a write to a read-only register";
        assert_eq!(chip.write(CLK_PERI_CTRL + 8, Size::Word, 0), unmodelled(read_only));
    }

    /// A source that gives no clock, a change of a selected auxiliary source
    /// and a fractional divisor are faults.
    ///
    /// Table 221: SRC of CLK_REF_CTRL is 0 to 2. Table 224: the clock inputs
    /// are 4 and 5 in AUXSRC of CLK_SYS_CTRL. Table 224: AUXSRC "will glitch
    /// when switching". Section 2.15.3.3: a fractional divisor "yields a
    /// jittery clock".
    #[test]
    fn a_source_without_a_clock_and_a_fractional_divisor_are_not_modelled() {
        let mut chip = chip();
        let none = "an SRC of clk_ref that it does not have";
        assert_eq!(chip.write(CLK_REF_CTRL, Size::Word, 3), unmodelled(none));
        // The auxiliary source can be chosen while it is not selected.
        chip.write(CLK_REF_CTRL, Size::Word, 1 << 5).unwrap();
        assert_eq!(chip.read(CLK_REF_CTRL, Size::Word), Ok(1 << 5));
        assert_eq!(chip.read(CLK_REF_SELECTED, Size::Word), Ok(1));
        chip.write(CLK_SYS_CTRL, Size::Word, 4 << 5).unwrap();
        let pin = "a clock from GPIN0 or GPIN1 while its pin has another function";
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 4 << 5 | 1), unmodelled(pin));
        chip.write(CLK_SYS_CTRL, Size::Word, 2 << 5 | 1).unwrap();
        let glitch = "a change of the auxiliary source of clk_sys while it is selected";
        assert_eq!(chip.write(CLK_SYS_CTRL, Size::Word, 3 << 5 | 1), unmodelled(glitch));
        let fraction = "a fractional divisor of clk_sys";
        assert_eq!(chip.write(CLK_SYS_DIV, Size::Word, 1 << 8 | 0x80), unmodelled(fraction));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
    }

    /// The resus timeout holds what is written to it, and enabling, forcing or
    /// clearing a resus is a fault.
    ///
    /// Table 238: TIMEOUT is bits 7 to 0 of CLK_SYS_RESUS_CTRL and resets to
    /// 0xff.
    #[test]
    fn the_resus_timeout_holds_its_value() {
        let mut chip = chip();
        assert_eq!(chip.read(CLK_SYS_RESUS_CTRL, Size::Word), Ok(0xFF));
        chip.write(CLK_SYS_RESUS_CTRL, Size::Word, 0).unwrap();
        assert_eq!(chip.read(CLK_SYS_RESUS_CTRL, Size::Word), Ok(0));
    }

    /// A write to CLK_REF_SELECTED or CLK_SYS_SELECTED is a fault.
    ///
    /// Tables 223 and 226 have the SELECTED registers as read-only and do not
    /// say what a write does.
    #[test]
    fn a_write_to_a_selected_register_is_not_modelled() {
        let mut chip = chip();
        for register in [CLK_REF_SELECTED, CLK_SYS_SELECTED] {
            let read_only = unmodelled("a write to a read-only register");
            assert_eq!(chip.write(register, Size::Word, 1), read_only);
        }
    }

    /// A reset of the chip returns the system clock to the ring oscillator,
    /// undivided.
    ///
    /// Section 2.12.5: a reset of the chip. Section 2.13.2 has the clocks as
    /// they are after it.
    #[test]
    fn a_reset_of_the_chip_returns_the_system_clock_to_the_ring_oscillator() {
        let mut chip = chip();
        chip.write(CLK_SYS_DIV, Size::Word, 4 << 8).unwrap();
        chip.reset(microsim_core::peripheral::Reset::External).unwrap();
        assert_eq!(chip.read(CLK_SYS_DIV, Size::Word), Ok(1 << 8));
        assert_eq!(chip.chip.clock().hz(), ROSC_HZ);
    }
}
