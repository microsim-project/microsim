//! PLL0 and PLL1: UM11126 rev 2.8 sections 4.5.69 and 4.6.6.
//!
//! A PLL divides its input by N, multiplies that reference by M in an
//! oscillator of 275 to 550 MHz, and divides the result by 2P. PLL0 can also
//! multiply by a fraction, for which its spread spectrum block encodes M.
//!
//! It takes its settings when PDRUNCFG0 of the PMC powers it up. It gives its
//! clock, and LOCK reads as 1, once the longest time that erratum PLL.1
//! (ES_LPC55S6x rev 2.9 section 3.29) has the firmware wait is over: 500 µs and
//! 400 periods of the reference. LOCK stays 0 where the manual calls it
//! unreliable, which is with a reference outside 100 kHz to 20 MHz and with a
//! fraction. There the firmware can only wait.
//!
//! By the erratum LOCK can stay 0 elsewhere too. That is a choice of the chip's
//! configuration, so that a test can see the firmware cope with it.
//!
//! Not modelled, and faults: the bypass of a whole PLL, the free running and
//! skew modes, a bandwidth other than by the rules of section 4.6.6.3.2, spread
//! spectrum, and changing anything but CLKEN while a PLL is powered up. The
//! acknowledge bits of the status register, which are for such changes, stay 0.
// TODO: measure how long a PLL takes to lock. The manual's own bound, 500 µs
// and 300 periods, is shorter than the one of the erratum.

use microsim_core::sim::{Rate, Time};

use crate::clocks::RESERVED;

/// The control register (tables 121 and 130).
const SELI_AT: u32 = 4;
const SELP_AT: u32 = 10;
const BANDWIDTH: u32 = 0x7FFF;
const BYPASSPLL: u32 = 1 << 15;
const BYPASSPOSTDIV2: u32 = 1 << 16;
const LIMUPOFF: u32 = 1 << 17;
const BWDIRECT: u32 = 1 << 18;
const BYPASSPREDIV: u32 = 1 << 19;
const BYPASSPOSTDIV: u32 = 1 << 20;
const CLKEN: u32 = 1 << 21;
const FRMEN: u32 = 1 << 22;
const FRMCLKSTABLE: u32 = 1 << 23;
const SKEWEN: u32 = 1 << 24;
const CTRL_BITS: u32 = 0x01FF_FFFF;

/// The dividers, each with a bit above it that requests a change, which has no
/// effect while the PLL is powered down (tables 123, 124 and 133).
const NDIV: u32 = 0xFF;
const PDIV: u32 = 0x1F;
const MDIV: u32 = 0xFFFF;

/// PLL0SSCG1 (table 126). MF is the frequency of a modulation that MR turns
/// off.
const MD_MBS: u32 = 1;
const MR: u32 = 7 << 5;
const MC: u32 = 3 << 8;
const MDIV_EXT_AT: u32 = 10;
const DITHER: u32 = 1 << 27;
const SEL_EXT: u32 = 1 << 28;
const SSCG1_BITS: u32 = 0x1FFF_FFFF;
/// MD counts in parts of this.
const MD_ONE: u64 = 1 << 25;

const LOCK: u32 = 1;

/// The value of a source select register that selects nothing.
const NO_SOURCE: u32 = 7;

/// The registers of a PLL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Register {
    /// PLL0CLKSEL or PLL1CLKSEL.
    Source,
    Ctrl,
    Stat,
    Ndec,
    /// PLL1MDEC, or PLL0SSCG0, which has the lower half of MD.
    M,
    /// PLL0SSCG1.
    Sscg1,
    Pdec,
}

/// What the firmware has written to a PLL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Settings {
    source: u32,
    ctrl: u32,
    ndec: u32,
    m: u32,
    sscg1: u32,
    pdec: u32,
}

/// One of the PLLs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Pll {
    /// M comes from the spread spectrum block, as in PLL0.
    sscg: bool,
    /// LOCK stays 0, by erratum PLL.1.
    pub lock_fails: bool,
    settings: Settings,
    running: Option<Running>,
}

/// What a PLL took up when it was powered up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Running {
    /// The settings, with CLKEN clear.
    settings: Settings,
    input: Rate,
    output: Rate,
    ready_at: Time,
    /// LOCK shows when it is ready.
    lock: bool,
}

impl Pll {
    /// One as after reset: PLL0, if it has the spread spectrum block `sscg`, or
    /// PLL1.
    pub fn new(sscg: bool) -> Pll {
        let settings = Settings { source: NO_SOURCE, ctrl: 0, ndec: 0, m: 0, sscg1: 0, pdec: 0 };
        Pll { sscg, lock_fails: false, settings, running: None }
    }

    /// The number of the clock that the PLL selects as its input.
    pub fn source(&self) -> u32 {
        self.settings.source
    }

    /// What `register` reads as at `now`.
    pub fn read(&self, register: Register, now: Time) -> u32 {
        match register {
            Register::Source => self.settings.source,
            Register::Ctrl => self.settings.ctrl,
            Register::Stat => {
                let locked = self.running.is_some_and(|run| run.lock && now >= run.ready_at);
                if locked && !self.lock_fails { LOCK } else { 0 }
            }
            Register::Ndec => self.settings.ndec,
            Register::M => self.settings.m,
            Register::Sscg1 => self.settings.sscg1,
            Register::Pdec => self.settings.pdec,
        }
    }

    /// Write `value` to `register`, if the PLL has all the bits it sets.
    pub fn write(&mut self, register: Register, value: u32) -> Result<(), &'static str> {
        let settings = &mut self.settings;
        let (field, bits) = match register {
            Register::Source => (&mut settings.source, 7),
            Register::Ctrl => (&mut settings.ctrl, CTRL_BITS),
            Register::Stat => return Err("a write to a register that is only read"),
            Register::Ndec => (&mut settings.ndec, NDIV << 1 | 1),
            Register::M if self.sscg => (&mut settings.m, u32::MAX),
            Register::M => (&mut settings.m, MDIV << 1 | 1),
            Register::Sscg1 => (&mut settings.sscg1, SSCG1_BITS),
            Register::Pdec => (&mut settings.pdec, PDIV << 1 | 1),
        };
        *field = value;
        if value & !bits == 0 { Ok(()) } else { Err(RESERVED) }
    }

    /// Power the PLL up or down at `now`, or have it go on, on an `input` that
    /// may give no clock.
    pub fn power(
        &mut self,
        up: bool,
        input: Result<Rate, &'static str>,
        now: Time,
    ) -> Result<(), &'static str> {
        if !up {
            self.running = None;
            return Ok(());
        }
        let input = input?;
        let mut settings = self.settings;
        settings.ctrl &= !CLKEN;
        match self.running {
            None => self.running = Some(self.start(settings, input, now)?),
            Some(run) if (run.settings, run.input) != (settings, input) => {
                return Err("a change of a PLL or of its input while PDRUNCFG0 powers it up");
            }
            Some(_) => {}
        }
        Ok(())
    }

    /// The clock that the PLL gives at `now`.
    pub fn rate(&self, now: Time) -> Result<Rate, &'static str> {
        let run = self.running.ok_or("a clock from a PLL that is powered down (PDRUNCFG0)")?;
        if self.settings.ctrl & CLKEN == 0 {
            return Err("a clock from a PLL without CLKEN");
        }
        if now < run.ready_at {
            return Err("a clock from a PLL that is not stable yet");
        }
        Ok(run.output)
    }

    /// When it is stable, if it is powered up.
    pub fn ready_at(&self) -> Option<Time> {
        self.running.map(|run| run.ready_at)
    }

    /// Whether M is a fraction, and M in parts of [`MD_ONE`].
    fn multiplier(&self) -> Result<(bool, u64), &'static str> {
        let Settings { m, sscg1, .. } = self.settings;
        let whole = |m: u32| Ok((false, u64::from(m) * MD_ONE));
        if !self.sscg {
            return whole(m & MDIV);
        }
        if sscg1 & SEL_EXT != 0 {
            return whole(sscg1 >> MDIV_EXT_AT & MDIV);
        }
        if sscg1 & (MR | MC | DITHER) != 0 {
            return Err("the spread spectrum of PLL0 (MR, MC and DITHER of PLL0SSCG1)");
        }
        let md = u64::from(sscg1 & MD_MBS) << 32 | u64::from(m);
        // Table 128 has these limits.
        if !(4 * MD_ONE..=251 * MD_ONE).contains(&md) {
            return Err("a fractional M of PLL0 outside 4 to 251");
        }
        Ok((true, md))
    }

    /// Start with `settings` on `input`.
    fn start(&self, settings: Settings, input: Rate, now: Time) -> Result<Running, &'static str> {
        let ctrl = settings.ctrl;
        if ctrl & (BYPASSPLL | FRMEN | FRMCLKSTABLE | SKEWEN) != 0 {
            return Err("the bypass, the free running mode or the skew mode of a PLL");
        }
        let n = if ctrl & BYPASSPREDIV != 0 { 1 } else { settings.ndec & NDIV };
        let p = match settings.pdec & PDIV {
            _ if ctrl & BYPASSPOSTDIV != 0 => 1,
            p if ctrl & BYPASSPOSTDIV2 != 0 => p,
            p => 2 * p,
        };
        let (fraction, md) = self.multiplier()?;
        let m = md / MD_ONE;
        if n == 0 || p == 0 || m == 0 {
            return Err("a divider of a PLL that is 0");
        }
        if (ctrl & LIMUPOFF != 0) != fraction {
            return Err("a PLL with LIMUPOFF and no fraction, or a fraction without LIMUPOFF");
        }
        if ctrl & BWDIRECT != 0 || ctrl & BANDWIDTH != bandwidth(m) {
            return Err("a bandwidth of a PLL (SELR, SELI and SELP) other than for its M");
        }
        let nominal = input.nominal_hz;
        let n = u64::from(n);
        if !(2_000..=150_000_000).contains(&nominal) {
            return Err("an input of a PLL outside 2 kHz to 150 MHz");
        }
        // "For frequencies at the phase detector smaller than 50 kHz ...
        // please consult NXP."
        if nominal < 50_000 * n {
            return Err("a reference of a PLL (its input divided by N) below 50 kHz");
        }
        if fraction && !(3_000_000 * n + 1..5_000_000 * n).contains(&nominal) {
            return Err("a reference of PLL0 with a fractional M outside 3 to 5 MHz");
        }
        let multiplied = u128::from(nominal) * u128::from(md);
        let cco = |hz: u128| hz * u128::from(MD_ONE) * u128::from(n);
        if !(cco(275_000_000)..=cco(550_000_000)).contains(&multiplied) {
            return Err("an oscillator of a PLL (its input times M by N) outside 275 to 550 MHz");
        }
        let divider = cco(u128::from(p));
        let output = ((multiplied + divider / 2) / divider) as u64;
        // Section 4.6.6.1: "max limited to 150 MHz".
        if output > 150_000_000 {
            return Err("an output of a PLL above 150 MHz");
        }
        let periods = Time::from_ps(400 * n * 1_000_000_000_000 / nominal);
        // A fraction does not lock, and the manual gives it 6 ms.
        let time = if fraction { Time::from_us(6_000) } else { Time::from_us(500) + periods };
        let reliable = (100_000 * n..=20_000_000 * n).contains(&nominal);
        Ok(Running {
            settings,
            input,
            output: input.derived(output),
            ready_at: now + time,
            lock: reliable && !fraction,
        })
    }
}

/// SELI and SELP of a control register for the multiplier `m`, with which "the
/// PLL will be automatically stable" (section 4.6.6.3.2). SELR is 0.
fn bandwidth(m: u64) -> u32 {
    let selp = (m / 4 + 1).min(31);
    let seli = match m {
        8000.. => 1,
        122.. => 8000 / m,
        _ => 2 * (m / 4) + 3,
    };
    (seli.min(63) as u32) << SELI_AT | (selp as u32) << SELP_AT
}
