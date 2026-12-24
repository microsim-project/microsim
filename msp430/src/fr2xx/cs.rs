//! The clock system, CS. SLAU445I chapter 3, and SLASE59F section 6.10.2.
//!
//! It makes three clocks: MCLK, which the CPU runs on and which is the chip's
//! clock, SMCLK, which derives from MCLK, and ACLK. Its oscillators are the
//! REFO, the VLO, MODOSC, XT1 and the DCO with its FLL. Each internal
//! oscillator runs at its parameter of the chip's description: fREFO, fVLO and
//! fMODOSC.
//!
//! The MSP430FR2433's clock system is not the enhanced one: its XT1 takes only
//! a 32 kHz crystal (SLASE59F table 5-4), and its ACLK comes from XT1 or the
//! REFO, section 6.10.2. So the settings that SLAU445I gives to enhanced clock
//! systems, or to XT1's HF mode, are undefined: DCORSEL above 101b, REFOLP,
//! FLLREFDIV other than 0, and SELA = 10b. XTS reads as 0.
//!
//! # XT1
//!
//! XT1's oscillator has no model, so it takes no crystal on XIN and XOUT, and
//! never runs. Selected, it has a fault: XT1OFFG is set, and stays set however
//! often firmware clears it. A clock that XT1 sources falls back to the REFO,
//! as SLAU445I section 3.2.13 says for LF mode. That includes the FLL's
//! reference, which XT1 is after a PUC: "a crystal fault automatically causes
//! the FLL reference source, FLLREFCLK, to be sourced by the REFO".
//!
//! # The DCO and its FLL
//!
//! The FLL locks DCOCLK to 2^FLLD × (FLLN + 1) times its reference, section
//! 3.2.6. DCOCLKDIV is DCOCLK divided by 2^FLLD.
//!
//! The DCO's taps, CSCTL0, and their frequencies differ from chip to chip.
//! SLASE59F table 5-6 gives them, as typical only, at the lowest and highest
//! taps with the software trim, DCOFTRIMEN, at DCOFTRIM 0 and 7: these are
//! parameters of the chip's description. `Config::dco_trim` gives a unit's
//! at any DCOFTRIM. Between the two ends each tap is the same factor above
//! the last, "approximately 0.1%", section 3.2.6, and MOD mixes a tap with the
//! next as "t = (32 – MOD) × tDCO + MOD × tDCO+1", section 3.2.7. With those
//! frequencies known, CSCTL0 reads the tap and MOD that the FLL locks the
//! target at, and the FLL starts from a tap written to it. A target at the
//! lowest tap or the highest faults, as the tap then stays at its end and
//! sets DCOFFG, section 3.2.11.2. So does the software trim at a DCOFTRIM
//! whose frequencies are not known.
//!
//! At the factory trim, DCOFTRIMEN clear, the frequencies are not known, so
//! reading CSCTL0 faults, as does writing it anything but 0. SLAU445I section
//! 3.2.11.1 recommends the factory trim "when the DCO range is selected on
//! maximum valid values" and the software trim "For other target
//! frequencies". The model locks a target within 5 % of the nominal frequency
//! of DCORSEL, 1, 2, 4, 8, 12 or 16 MHz, reckoned with the REFO at its nominal
//! 32768 Hz, and faults for any other: the DCO may not reach it, which sets
//! DCOFFG. The 5 % covers the 2^21 Hz DCOCLK after a PUC, 4.9 % above 2 MHz.
//!
//! The FLL locks tFLL,lock, the parameter of that name, after it starts:
//! after a reset, after a change of FLLN, FLLD, DCORSEL, DISMOD or the trim,
//! after CSCTL0 is written, and as SCG0 and SCG1 clear and enable it, section
//! 3.2.8, if it had not locked. SLASE59F table 5-5 does not say where the DCO
//! starts from, so the time is the same from below the target and from above
//! it. Until it locks the DCO runs at its target in the model, which SLASE59F
//! does not say it does, so a peripheral whose timing depends on the DCO's
//! frequency reports a finding: see [`Clocks::dco_known_at`]. A DCO that
//! starts above fSYSTEM is a finding too.
//!
//! FLLUNLOCK reads 01b, "too slow", while the FLL locks from below its target,
//! and 10b, "too fast", from above, which sets FLLULIFG, table 3-11. The DCO
//! starts from its lowest tap after a reset or once CSCTL0 is cleared, "to
//! avoid a frequency above specification", section 3.2.11.1, from a tap
//! written to CSCTL0, or from where it was. A change of DCORSEL or the trim
//! keeps the tap and so moves its frequency, which at the factory trim is not
//! known: the FLL that starts from there faults. FLLUNLOCKHIS logs 01b or 10b
//! as the FLL locks, figure 3-4. Disabled, the FLL keeps the DCO at its tap:
//! one that had locked stays at its frequency.
//!
//! # The clocks
//!
//! MCLK is DCOCLKDIV, the REFO, XT1 or the VLO, by SELMS, divided by DIVM.
//! SMCLK is MCLK's source divided by DIVM and DIVS. ACLK is the REFO. An MCLK
//! above fSYSTEM's 16 MHz, SLASE59F section 5.3, is a finding. SMCLK, ACLK and
//! the VLO are in what the peripherals share, as [`Clocks`], with what decides
//! whether they run in a low-power mode: SMCLKOFF and the clock request enables
//! of CSCTL8, section 3.2.12. The peripherals that count them hear of the
//! low-power modes themselves.
//!
//! A switch of MCLK's source by SELMS, and with it of SMCLK's, is
//! "synchronized as shown in Figure 3-7 to avoid critical race conditions",
//! section 3.2.14: "The current clock cycle continues until the next rising
//! edge. The clock remains high until the next rising edge of the new clock.
//! The new clock source is selected and continues with a full high period."
//! So each has the old clock's next edge, and then the new one's after the
//! one it stays high through, as in the basic clock module+ of the
//! MSP430G2xx (see [`crate::bcs`]), at the clocks, after their dividers. A
//! change of a divider or of the DCO's frequency takes effect at the write.
//!
//! A peripheral may count on across a change of SMCLK. One that follows a
//! change of SMCLK, SMCLKOFF or the request enables, as the watchdog and
//! Timer_A do, hears of it as [`CLOCK_CHANGED`]: it counts the cycles before
//! at the old rate and the rest at the new.
//!
//! # Not modelled
//!
//! A fault: FLLWARNEN as the FLL unlocks, which sets OFIFG as it locks again
//! by figure 3-4 and as FLLUNLOCKHIS is set by table 3-11, and FLLWARNEN set
//! while FLLUNLOCKHIS is not 00b, which sets OFIFG at once by the table only.
//! FLLULPUC as the FLL starts too fast, which would reset the chip. A tap
//! written to CSCTL0 while the FLL is disabled, as the DCO would run at it
//! rather than at the target. MODOSCREQEN, whose conditional requests no
//! peripheral with a model makes.
//! A change of SMCLK while a peripheral that does not follow one counts it,
//! and a change of SMCLKOFF or CSCTL8's request enables while such a
//! peripheral counts a clock. So is such a change that no register access
//! makes, as the clock system cannot tell the peripherals of it then.
//! REFOREADY reads as 0: table 3-11 has bits 3-2 as "Reserved" and bit 2 as
//! REFOREADY, whose bit REFOLP belongs to the enhanced clock system.

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_desc::Peripheral as Description;

use super::sfr::{IFG1, ifg1};
use super::sys::{Depth, Shared, depth};
use super::{read_lane, write_lane};
use crate::bcs::{CLOCK_CHANGED, Tick};

/// The bits of CSCTL0. SLAU445I section 3.3.1.
pub mod csctl0 {
    pub const MOD: u16 = 0x3E00;
    pub const DCO: u16 = 0x01FF;
}

/// The bits of CSCTL1. SLAU445I section 3.3.2.
pub mod csctl1 {
    pub const DCOFTRIMEN: u16 = 0x0080;
    pub const DCOFTRIM: u16 = 0x0070;
    pub const DCORSEL: u16 = 0x000E;
    pub const DISMOD: u16 = 0x0001;
}

/// The bits of CSCTL2. SLAU445I section 3.3.3.
pub mod csctl2 {
    pub const FLLD: u16 = 0x7000;
    pub const FLLN: u16 = 0x03FF;
}

/// The bits of CSCTL3. SLAU445I section 3.3.4.
pub mod csctl3 {
    pub const REFOLP: u16 = 0x0080;
    pub const SELREF: u16 = 0x0030;
    pub const FLLREFDIV: u16 = 0x0007;
}

/// The bits of CSCTL4. SLAU445I section 3.3.5.
pub mod csctl4 {
    pub const SELA: u16 = 0x0300;
    pub const SELMS: u16 = 0x0007;
}

/// The bits of CSCTL5. SLAU445I section 3.3.6.
pub mod csctl5 {
    pub const VLOAUTOOFF: u16 = 0x1000;
    pub const SMCLKOFF: u16 = 0x0100;
    pub const DIVS: u16 = 0x0030;
    pub const DIVM: u16 = 0x0007;
}

/// The bits of CSCTL6. SLAU445I section 3.3.7.
pub mod csctl6 {
    pub const XTS: u16 = 0x0020;
}

/// The bits of CSCTL7. SLAU445I section 3.3.8.
pub mod csctl7 {
    pub const FLLWARNEN: u16 = 0x2000;
    pub const FLLULPUC: u16 = 0x1000;
    pub const FLLUNLOCKHIS: u16 = 0x0C00;
    /// FLLUNLOCKHIS = 01b, the DCO has been too slow.
    pub const HIS_SLOW: u16 = 0x0400;
    /// FLLUNLOCKHIS = 10b, the DCO has been too fast.
    pub const HIS_FAST: u16 = 0x0800;
    pub const FLLUNLOCK: u16 = 0x0300;
    /// FLLUNLOCK = 01b, the DCO is too slow.
    pub const SLOW: u16 = 0x0100;
    /// FLLUNLOCK = 10b, the DCO is too fast.
    pub const FAST: u16 = 0x0200;
    pub const ENSTFCNT1: u16 = 0x0040;
    pub const FLLULIFG: u16 = 0x0010;
    pub const XT1OFFG: u16 = 0x0002;
    pub const DCOFFG: u16 = 0x0001;
}

/// The bits of CSCTL8. SLAU445I section 3.3.9.
pub mod csctl8 {
    pub const MODOSCREQEN: u16 = 0x0008;
    pub const SMCLKREQEN: u16 = 0x0004;
    pub const MCLKREQEN: u16 = 0x0002;
    pub const ACLKREQEN: u16 = 0x0001;
}

/// The bits of the low-power mode, SR's bits 7:4 shifted down, see
/// [`crate::fr2xx::chip`].
pub(crate) mod mode {
    pub const SCG0: u32 = 0b0100;
    pub const SCG1: u32 = 0b1000;
}

/// The registers CSCTL0 to CSCTL8, by their offsets halved.
const REGISTERS: [&str; 9] =
    ["CSCTL0", "CSCTL1", "CSCTL2", "CSCTL3", "CSCTL4", "CSCTL5", "CSCTL6", "CSCTL7", "CSCTL8"];

/// The bits that hold anything, by register: those that "Always read as 0"
/// do not, nor XTS, nor CSCTL7's FLLUNLOCK and REFOREADY, which are worked
/// out. SLAU445I section 3.3.
const BITS: [u16; 9] = [0x3FFF, 0x00FF, 0x73FF, 0x00B7, 0x0307, 0x1137, 0x2FDF, 0x3C53, 0x000F];

/// The bits that a PUC leaves alone, by register: those marked `-(0)` or
/// `-(1)`, which a POR resets, and `-[0]`, which a BOR does. SLAU445I
/// figures 3-9, 3-15 and 3-16.
const KEPT_BY_PUC: [u16; 9] = [0, 0x0080, 0, 0, 0, 0, 0, 0x1C53, 0x000F];

/// The bits that a POR leaves alone: DCOFTRIMEN, `-[0]`.
const KEPT_BY_POR: [u16; 9] = [0, 0x0080, 0, 0, 0, 0, 0, 0, 0];

/// The nominal frequency of each DCORSEL, in Hz. SLAU445I table 3-5.
const NOMINAL: [u64; 6] = [1_000_000, 2_000_000, 4_000_000, 8_000_000, 12_000_000, 16_000_000];

/// The REFO's nominal frequency, in Hz, against which a target of the FLL is
/// checked. SLASE59F table 5-7.
const REFO_NOMINAL: u64 = 32_768;

/// fSYSTEM, the fastest MCLK, with FRAM wait states. SLASE59F section 5.3.
const SYSTEM_HZ: u64 = 16_000_000;

/// What findings of the clock system name as having noticed them.
const BY: &str = "the clock system";

/// A clock that the CS gives the peripherals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Line {
    Smclk,
    Aclk,
    Vlo,
}

/// Whether the DCO's frequency is known: once the FLL has locked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lock {
    Locked,
    /// The FLL locks at this time.
    At(Time),
    /// The FLL is disabled and has not locked.
    Off,
}

/// SMCLK, ACLK and the VLO, in what the peripherals share.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Clocks {
    pub smclk: Tick,
    pub aclk: Tick,
    pub vlo: Tick,
    /// MODCLK, MODOSC's clock.
    pub modclk: Tick,
    /// SMCLK comes from the DCO.
    pub smclk_dco: bool,
    /// Whether the FLL has locked the DCO.
    pub lock: Lock,
    /// CSCTL5's SMCLKOFF.
    pub smclk_off: bool,
    /// CSCTL8's request enables, see [`csctl8`].
    pub requests: u16,
    /// The nominal frequency of the DCO's range, DCORSEL, in Hz.
    pub dco_nominal: u64,
    /// The peripherals that count a clock, each with the register to signal
    /// a change of it at, [`CLOCK_CHANGED`], if it follows one. A clock
    /// that one without counts may not change.
    counted: Vec<(Line, String, Option<u32>)>,
}

impl Clocks {
    /// As after power-on: SMCLK from the DCO at `dco` Hz, ACLK from the REFO
    /// at `refo` Hz, the VLO at `vlo` Hz and MODCLK at `modclk` Hz, all from
    /// power-on.
    pub fn new(dco: u64, refo: u64, vlo: u64, modclk: u64) -> Clocks {
        let tick = |hz| Tick::new(hz, Time::ZERO);
        Clocks {
            smclk: tick(dco),
            aclk: tick(refo),
            vlo: tick(vlo),
            modclk: tick(modclk),
            smclk_dco: true,
            lock: Lock::Off,
            smclk_off: false,
            requests: csctl8::SMCLKREQEN | csctl8::MCLKREQEN | csctl8::ACLKREQEN,
            // DCORSEL is 001b after a PUC, SLAU445I table 3-5.
            dco_nominal: NOMINAL[1],
            counted: Vec::new(),
        }
    }

    pub fn get(&self, line: Line) -> Tick {
        match line {
            Line::Smclk => self.smclk,
            Line::Aclk => self.aclk,
            Line::Vlo => self.vlo,
        }
    }

    /// Whether the frequency of `line` is known at `time`: it does not come
    /// from the DCO, or the FLL has locked by then.
    pub fn known_at(&self, line: Line, time: Time) -> bool {
        line != Line::Smclk || !self.smclk_dco || self.dco_known_at(time)
    }

    /// Whether the DCO's frequency is known at `time`.
    pub fn dco_known_at(&self, time: Time) -> bool {
        match self.lock {
            Lock::Locked => true,
            Lock::At(at) => at <= time,
            Lock::Off => false,
        }
    }

    /// The clock that `who` counts, if any.
    pub fn counted_by(&self, who: &str) -> Option<Line> {
        self.counted.iter().find(|(_, by, _)| by == who).map(|&(line, _, _)| line)
    }

    /// Have `who` count `line`, or nothing, which may not change while it
    /// does.
    pub fn count(&mut self, who: &str, line: Option<Line>) {
        self.counted.retain(|(_, by, _)| by != who);
        if let Some(line) = line {
            self.counted.push((line, who.to_owned(), None));
        }
    }

    /// Have `who` count `line`, or nothing, and follow a change of it, or of
    /// what decides whether it runs, which the clock system signals at its
    /// register `addr`.
    pub fn follow(&mut self, who: &str, line: Option<Line>, addr: u32) {
        self.count(who, line);
        if let Some(counter) = self.counted.iter_mut().find(|(_, by, _)| by == who) {
            counter.2 = Some(addr);
        }
    }

    /// Whether SMCLK runs in LPM3 and LPM4: a peripheral counts it, which
    /// requests it, and SMCLKREQEN lets the request through, with SMCLKOFF
    /// clear. SLAU445I section 3.2.12.
    pub fn smclk_requested(&self) -> bool {
        self.counted(Line::Smclk) && self.requests & csctl8::SMCLKREQEN != 0 && !self.smclk_off
    }

    fn counted(&self, line: Line) -> bool {
        self.counted.iter().any(|&(counted, ..)| counted == line)
    }

    /// Whether a peripheral counts `line`, or any clock without it, that does
    /// not follow a change, or any does if `followed` is false.
    fn rigid(&self, line: Option<Line>, followed: bool) -> bool {
        let counts = |counted| line.is_none_or(|line| line == counted);
        self.counted
            .iter()
            .any(|&(counted, _, addr)| counts(counted) && (addr.is_none() || !followed))
    }

    /// The registers to signal a change of `line`, or of any clock, at.
    fn followers(&self, line: Option<Line>) -> impl Iterator<Item = u32> + '_ {
        let counts = move |counted| line.is_none_or(|line| line == counted);
        self.counted.iter().filter(move |&&(counted, ..)| counts(counted)).filter_map(|c| c.2)
    }
}

/// The DCO's frequencies at its lowest tap and its highest, DCO = 0 and
/// DCO = 511, at one DCORSEL and DCOFTRIM, in Hz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Taps {
    pub lowest: u64,
    pub highest: u64,
}

/// The [`Taps`] of a chip, by DCORSEL and DCOFTRIM, where they are known.
pub type Curves = [[Option<Taps>; 8]; 6];

impl Taps {
    /// The frequency at the tap `tap`, each tap the same factor above the
    /// last: "512 taps are implemented for the DCO, and each is approximately
    /// 0.1% higher than the previous", SLAU445I section 3.2.6.
    fn at(self, tap: u16) -> f64 {
        let (lowest, highest) = (self.lowest as f64, self.highest as f64);
        lowest * (highest / lowest).powf(f64::from(tap) / 511.0)
    }

    /// The frequency at `fine`, see [`Start::Tap`]: "t = (32 – MOD) × tDCO +
    /// MOD × tDCO+1" over 32 cycles, SLAU445I section 3.2.7. A MOD above 0 at
    /// DCO = 511 is refused where CSCTL0 is written.
    fn hz(self, fine: u16) -> f64 {
        let (tap, modulation) = (fine >> 5, f64::from(fine & 31));
        if modulation == 0.0 {
            return self.at(tap);
        }
        let period = (32.0 - modulation) / self.at(tap) + modulation / self.at(tap + 1);
        32.0 / period
    }

    /// Where the FLL locks `target` Hz, see [`Start::Tap`], or nothing if
    /// that is at the lowest or the highest tap, where DCOFFG is set.
    fn position(self, target: u64) -> Option<u16> {
        let target = target as f64;
        let (lowest, highest) = (self.lowest as f64, self.highest as f64);
        let place = 511.0 * (target / lowest).ln() / (highest / lowest).ln();
        if !(1.0..511.0).contains(&place) {
            return None;
        }
        let tap = place.floor() as u16;
        let (here, next) = (1.0 / self.at(tap), 1.0 / self.at(tap + 1));
        let modulation = (32.0 * (here - 1.0 / target) / (here - next)).round() as u16;
        let fine = tap * 32 + modulation;
        (fine >> 5 < 511).then_some(fine)
    }
}

/// Where the DCO is, as the FLL starts from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Start {
    /// At a tap and modulation, DCO × 32 + MOD, as CSCTL0 has them.
    Tap(u16),
    /// At this frequency of DCOCLK, at a tap that is not known: the factory
    /// trim's.
    Hz(u64),
    /// At a frequency that is not known: the factory trim's tap after a
    /// change of DCORSEL or the trim.
    Unknown,
}

/// The FLL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fll {
    /// Locked, with the DCO there.
    Locked(Start),
    /// Enabled, locking at `at` from `from`, which is above the target if
    /// `fast`.
    Locking { at: Time, from: Start, fast: bool },
    /// Disabled before it locked, with the DCO at `from` if `stopped`, or
    /// on its way from there if it had been locking.
    Off { from: Start, stopped: bool },
}

/// What MCLK runs from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    /// DCOCLKDIV at this frequency.
    Dco(u64),
    /// The REFO or the VLO.
    Low(Tick),
}

impl Source {
    fn divided(self, divider: u64) -> Source {
        match self {
            Source::Dco(hz) => Source::Dco(hz / divider),
            Source::Low(tick) => Source::Low(tick.divided(divider)),
        }
    }

    fn hz(self) -> u64 {
        match self {
            Source::Dco(hz) => hz,
            Source::Low(tick) => tick.hz,
        }
    }

    /// The clock's edges, those of the DCO from `now`, as SMCLK has them.
    fn tick(self, now: Time) -> Tick {
        match self {
            Source::Dco(hz) => Tick::new(hz, now),
            Source::Low(tick) => tick,
        }
    }
}

/// The clock system.
#[derive(Clone, Debug)]
pub struct Cs {
    base: u32,
    /// CSCTL0 to CSCTL8, by their offsets halved, with only [`BITS`].
    ctl: [u16; 9],
    /// The registers after power-on, from the description.
    reset: [u16; 9],
    refo: u64,
    vlo: u64,
    modclk: u64,
    /// tFLL,lock.
    lock_time: Time,
    /// The DCO's frequencies, where they are known.
    curves: Curves,
    /// The low-power mode, see [`mode`].
    mode: u32,
    fll: Fll,
    /// The DCO started above fSYSTEM, a finding to report.
    overshoot: bool,
    /// MCLK as the chip last heard of it.
    mclk: Source,
    /// The SELMS that selected it.
    selms: u16,
    /// SMCLK's source as the peripherals last heard of it.
    smclk: Option<Source>,
}

impl Cs {
    /// The CS of the description, as at power-on, with the REFO at `refo`
    /// Hz, the VLO at `vlo` Hz, MODOSC at `modclk` Hz, the FLL locking in
    /// `lock_time` and the DCO's frequencies `curves`.
    pub fn new(
        description: &Description,
        (refo, vlo, modclk): (u64, u64, u64),
        lock_time: Time,
        curves: Curves,
    ) -> Result<Cs, String> {
        let Some(base) = description.base else { return Err("its CS has no base".to_owned()) };
        let mut reset = [0; 9];
        for (index, name) in REGISTERS.iter().enumerate() {
            let register = description.registers.iter().find(|r| r.name == *name);
            let Some(register) = register else { return Err(format!("its CS has no {name}")) };
            reset[index] = register.reset.value as u16 & BITS[index];
        }
        let mut cs = Cs {
            base,
            ctl: reset,
            reset,
            refo,
            vlo,
            modclk,
            lock_time,
            curves,
            mode: 0,
            fll: Fll::Locking { at: lock_time, from: Start::Tap(0), fast: false },
            overshoot: false,
            mclk: Source::Dco(0),
            selms: 0,
            smclk: None,
        };
        cs.mclk = Source::Dco(cs.dcoclkdiv());
        Ok(cs)
    }

    /// MCLK's frequency after a reset, which the chip starts with.
    pub fn reset_hz(&self) -> u64 {
        let mut cs = self.clone();
        cs.ctl = self.reset;
        cs.dcoclkdiv()
    }

    /// The clocks that the peripherals share after power-on, with the FLL
    /// locking since.
    pub fn clocks(&self) -> Clocks {
        let clocks = Clocks::new(self.reset_hz(), self.refo, self.vlo, self.modclk);
        Clocks { lock: Lock::At(self.lock_time), ..clocks }
    }

    /// FLLN + 1 and FLLD, the FLL's multiplier and divider.
    fn multiplier(&self) -> (u64, u32) {
        let n = u64::from(self.ctl[2] & csctl2::FLLN) + 1;
        (n, u32::from((self.ctl[2] & csctl2::FLLD) >> 12))
    }

    /// DCOCLKDIV's target: (FLLN + 1) × fREFO, as the REFO is the FLL's
    /// reference whatever SELREF selects.
    fn dcoclkdiv(&self) -> u64 {
        self.multiplier().0 * self.refo
    }

    /// DCOCLK's target.
    fn dcoclk(&self) -> u64 {
        let (n, d) = self.multiplier();
        (n * self.refo) << d
    }

    /// The settings that a change of moves the DCO: CSCTL1 and CSCTL2, but
    /// DCOFTRIM, which is "bypassed" without DCOFTRIMEN, SLAU445I table 3-5.
    fn settings(&self) -> (u16, u16) {
        let csctl1 = self.ctl[1];
        let trim = if csctl1 & csctl1::DCOFTRIMEN != 0 { csctl1::DCOFTRIM } else { 0 };
        (csctl1 & !csctl1::DCOFTRIM | csctl1 & trim, self.ctl[2])
    }

    fn fll_enabled(&self) -> bool {
        self.mode & (mode::SCG0 | mode::SCG1) == 0
    }

    /// The DCO's frequencies at its DCORSEL and DCOFTRIM, if the software
    /// trim selects DCOFTRIM and they are known.
    fn curve(&self) -> Option<Taps> {
        let csctl1 = self.ctl[1];
        let range = usize::from((csctl1 & csctl1::DCORSEL) >> 1);
        let trim = usize::from((csctl1 & csctl1::DCOFTRIM) >> 4);
        self.curves[range][trim].filter(|_| csctl1 & csctl1::DCOFTRIMEN != 0)
    }

    /// Whether the FLL starts from above its target from `from`, or why it
    /// cannot lock the DCO to its target, if it cannot.
    fn lockable(&self, from: Start) -> Result<bool, PeripheralFault> {
        let target = self.dcoclk();
        if self.ctl[1] & csctl1::DCOFTRIMEN != 0 {
            let Some(curve) = self.curve() else {
                return Err(PeripheralFault::Unmodelled {
                    what: "the DCO's software trim at a DCOFTRIM whose frequencies SLASE59F table \
                           5-6 does not give, 1 to 6, without Config::dco_trim to give them",
                });
            };
            if curve.position(target).is_none() {
                return Err(PeripheralFault::Unmodelled {
                    what: "an FLL target at the lowest or highest of the DCO's taps at its \
                           DCOFTRIM, which sets DCOFFG (SLAU445I section 3.2.11.2)",
                });
            }
        } else {
            let nominal = NOMINAL[usize::from((self.ctl[1] & csctl1::DCORSEL) >> 1)];
            let (n, d) = self.multiplier();
            let target = (n * REFO_NOMINAL) << d;
            if target.abs_diff(nominal) * 20 > nominal {
                return Err(PeripheralFault::Unmodelled {
                    what: "an FLL target more than 5 % from the nominal frequency of DCORSEL, which \
                           the DCO may not reach with its factory trim (SLAU445I section 3.2.11.1)",
                });
            }
        }
        match (from, self.curve()) {
            (Start::Tap(fine), Some(curve)) => Ok(curve.hz(fine) > target as f64),
            // The lowest tap, "to avoid a frequency above specification",
            // SLAU445I section 3.2.11.1.
            (Start::Tap(0), None) => Ok(false),
            (Start::Hz(hz), _) => Ok(hz > target),
            (Start::Tap(_), None) | (Start::Unknown, _) => Err(PeripheralFault::Unmodelled {
                what: "the FLL locking from a DCO whose frequency the factory trim does not give, \
                       after a change of DCORSEL or the trim, or at a tap written to CSCTL0: \
                       clear CSCTL0 first, as SLAU445I section 3.2.11.1 says",
            }),
        }
    }

    /// The frequency of DCOCLK at `from`, if it is known.
    fn start_hz(&self, from: Start) -> Option<u64> {
        match (from, self.curve()) {
            (Start::Tap(fine), Some(curve)) => Some(curve.hz(fine) as u64),
            (Start::Hz(hz), _) => Some(hz),
            _ => None,
        }
    }

    /// Start the FLL locking at `now`, from `from`. From above its target it
    /// reads too fast, which sets FLLULIFG, SLAU445I table 3-11.
    fn start_locking(&mut self, now: Time, from: Start) -> Result<(), PeripheralFault> {
        let fast = self.lockable(from)?;
        if self.ctl[7] & csctl7::FLLWARNEN != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "FLLWARNEN as the FLL unlocks, which sets OFIFG as it locks again by \
                       SLAU445I figure 3-4, and as FLLUNLOCKHIS is set by table 3-11",
            });
        }
        if fast {
            if self.ctl[7] & csctl7::FLLULPUC != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "FLLULPUC as the FLL starts from above its target, which sets FLLULIFG",
                });
            }
            self.ctl[7] |= csctl7::FLLULIFG;
        }
        let divm = 1 << (self.ctl[5] & csctl5::DIVM);
        let d = self.multiplier().1;
        let mclk = self.start_hz(from).filter(|_| self.ctl[4] & csctl4::SELMS == 0);
        self.overshoot |= mclk.is_some_and(|hz| (hz >> d) / divm > SYSTEM_HZ);
        self.fll = Fll::Locking { at: now + self.lock_time, from, fast };
        Ok(())
    }

    /// The FLL as it is at `now`: one that locks by then has, and logs in
    /// FLLUNLOCKHIS how it was unlocked, SLAU445I figure 3-4.
    fn settle(&mut self, now: Time) {
        if let Fll::Locking { at, fast, .. } = self.fll
            && at <= now
        {
            let target = self.dcoclk();
            let at = self.curve().and_then(|curve| curve.position(target));
            self.fll = Fll::Locked(at.map_or(Start::Hz(target), Start::Tap));
            self.ctl[7] |= if fast { csctl7::HIS_FAST } else { csctl7::HIS_SLOW };
        }
    }

    /// The DCO's settings changed at `now` from CSCTL1's being `csctl1`, as
    /// [`Cs::settings`] gives it, or
    /// CSCTL0 was written with `tap`: the FLL locks again, from where the
    /// DCO is. A change of DCORSEL or the trim keeps the tap but moves its
    /// frequency.
    fn moved(&mut self, now: Time, csctl1: u16, tap: Option<u16>) -> Result<(), PeripheralFault> {
        let from = match self.fll {
            Fll::Locked(from) | Fll::Locking { from, .. } | Fll::Off { from, .. } => from,
        };
        let trimmed = (csctl1 ^ self.settings().0) & !csctl1::DISMOD != 0;
        let from = match (tap, from) {
            (Some(tap), _) => Start::Tap(tap),
            (None, Start::Hz(_)) if trimmed => Start::Unknown,
            (None, from) => from,
        };
        match self.fll_enabled() {
            true => self.start_locking(now, from),
            false => {
                self.fll = Fll::Off { from, stopped: true };
                Ok(())
            }
        }
    }

    /// FLLUNLOCK: 00b once locked, else too slow or too fast, see the
    /// module's documentation.
    fn unlock(&self) -> Result<u16, PeripheralFault> {
        let reading = |fast| if fast { csctl7::FAST } else { csctl7::SLOW };
        match self.fll {
            Fll::Locked(_) => Ok(0),
            Fll::Locking { fast, .. } => Ok(reading(fast)),
            Fll::Off { from, .. } => self.lockable(from).map(reading),
        }
    }

    /// CSCTL0: where the DCO is, if that is known.
    fn csctl0(&self) -> Result<u16, PeripheralFault> {
        match self.fll {
            Fll::Locked(Start::Tap(fine)) | Fll::Off { from: Start::Tap(fine), stopped: true } => {
                Ok((fine & 31) << 9 | fine >> 5)
            }
            Fll::Locking { .. } | Fll::Off { stopped: false, .. } => {
                Err(PeripheralFault::Unmodelled {
                    what: "the DCO's tap in CSCTL0 while the FLL locks, whose way to its target \
                           the documents do not give",
                })
            }
            _ => Err(PeripheralFault::Unmodelled {
                what: "the DCO's tap and modulation in CSCTL0 at the factory trim, which differ \
                       from chip to chip",
            }),
        }
    }

    /// What the peripherals hear of the lock.
    fn lock(&self) -> Lock {
        match self.fll {
            Fll::Locked(_) => Lock::Locked,
            Fll::Locking { at, .. } => Lock::At(at),
            Fll::Off { .. } => Lock::Off,
        }
    }

    /// Set XT1OFFG while anything selects XT1, which never runs, and OFIFG
    /// while a fault flag is set. SLAU445I section 3.2.13 and figure 3-6.
    fn faults(&mut self, cx: &mut BusCx) {
        let xt1 = self.ctl[3] & csctl3::SELREF == 0
            || self.ctl[4] & csctl4::SELA == 0
            || self.ctl[4] & csctl4::SELMS == 2;
        if xt1 {
            self.ctl[7] |= csctl7::XT1OFFG;
        }
        let fault = self.ctl[7] & (csctl7::XT1OFFG | csctl7::DCOFFG) != 0;
        if fault && cx.shared::<Shared>().sfr[IFG1] & ifg1::OFIFG == 0 {
            cx.shared_mut::<Shared>().sfr[IFG1] |= ifg1::OFIFG;
        }
    }

    /// MCLK's source, undivided: DCOCLKDIV, or the REFO for itself or for XT1,
    /// or the VLO.
    fn source(&self) -> Source {
        let tick = |hz| Tick::new(hz, Time::ZERO);
        match self.ctl[4] & csctl4::SELMS {
            0 => Source::Dco(self.dcoclkdiv()),
            3 => Source::Low(tick(self.vlo)),
            _ => Source::Low(tick(self.refo)),
        }
    }

    /// Set the fault flags, and give the clocks as the registers select them.
    /// `fresh` gives the peripherals SMCLK even if it has not changed, as
    /// after a reset. A peripheral that counts a clock that changes and
    /// follows a change is signalled, unless this is a poll, `polled`, which
    /// cannot signal: then the change faults, as for one that does not follow.
    fn update(&mut self, cx: &mut BusCx, fresh: bool, polled: bool) -> Result<(), PeripheralFault> {
        let now = cx.time();
        self.settle(now);
        self.faults(cx);
        let source = self.source();
        let divm = 1u64 << (self.ctl[5] & csctl5::DIVM);
        let divs = 1u64 << ((self.ctl[5] & csctl5::DIVS) >> 4);
        let mclk = source.divided(divm);
        if std::mem::take(&mut self.overshoot) {
            let kind = FindingKind::SpeedGrade;
            cx.report(Finding { kind, net: None, time: now, by: BY, component: () });
        }
        // SLAU445I section 3.2.14: a switch of source keeps the old clock to
        // its next edge, and then holds it to an edge of the new one.
        let selms = self.ctl[4] & csctl4::SELMS;
        let switched = !fresh && selms != self.selms;
        self.selms = selms;
        if mclk != self.mclk {
            self.mclk = mclk;
            match mclk {
                // The cycle that ends at the old clock's next edge is the last,
                // and the next ends at the edge after the one of the new clock
                // that MCLK stays high through.
                _ if switched => {
                    let new = mclk.tick(now);
                    let hold = new.nth_after(cx.clock.time_of_edge(cx.cycle + 1), 1);
                    cx.synchronise_clock(cx.cycle + 2, new.hz, new.phase, new.nth_after(hold, 1));
                }
                Source::Dco(hz) => cx.set_frequency(cx.cycle, hz),
                Source::Low(tick) => cx.switch_clock(cx.cycle, tick.hz, tick.phase),
            }
            if mclk.hz() > SYSTEM_HZ {
                let kind = FindingKind::SpeedGrade;
                cx.report(Finding { kind, net: None, time: now, by: BY, component: () });
            }
        }
        let smclk_from = source.divided(divm * divs);
        let clocks = &cx.shared::<Shared>().clocks;
        let smclk = match smclk_from {
            _ if !fresh && self.smclk == Some(smclk_from) => clocks.smclk,
            Source::Dco(hz) => Tick::new(hz, now),
            Source::Low(tick) => tick,
        };
        let smclk = if switched { smclk.synchronised(clocks.smclk, now) } else { smclk };
        let followed = !polled;
        let smclk_changed = smclk != clocks.smclk;
        if smclk_changed && clocks.rigid(Some(Line::Smclk), followed) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of SMCLK while a peripheral counts it",
            });
        }
        let (smclk_off, requests) = (self.ctl[5] & csctl5::SMCLKOFF != 0, self.ctl[8]);
        let gates_changed = (clocks.smclk_off, clocks.requests) != (smclk_off, requests);
        if gates_changed && clocks.rigid(None, followed) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of SMCLKOFF or of the clock requests while a peripheral counts a \
                       clock",
            });
        }
        // A change of the gates may start or stop any clock.
        let changed = if gates_changed { None } else { Some(Line::Smclk) };
        let mut followers: Vec<u32> = match smclk_changed || gates_changed {
            true => clocks.followers(changed).collect(),
            false => Vec::new(),
        };
        followers.sort_unstable();
        followers.dedup();
        self.smclk = Some(smclk_from);
        let smclk_dco = matches!(smclk_from, Source::Dco(_));
        let lock = self.lock();
        let dco_nominal = NOMINAL[usize::from((self.ctl[1] & csctl1::DCORSEL) >> 1)];
        let same = (clocks.smclk, clocks.smclk_dco, clocks.lock, clocks.smclk_off, clocks.requests)
            == (smclk, smclk_dco, lock, smclk_off, requests)
            && clocks.dco_nominal == dco_nominal;
        if !same {
            let clocks = &mut cx.shared_mut::<Shared>().clocks;
            clocks.smclk = smclk;
            clocks.smclk_dco = smclk_dco;
            clocks.lock = lock;
            clocks.smclk_off = smclk_off;
            clocks.requests = requests;
            clocks.dco_nominal = dco_nominal;
        }
        for addr in followers {
            cx.signal_peripheral(addr, CLOCK_CHANGED);
        }
        Ok(())
    }

    /// The index of the register at `addr` among CSCTL0 to CSCTL8.
    fn register(&self, addr: u32) -> Result<usize, PeripheralFault> {
        let offset = addr - self.base;
        match offset / 2 {
            index @ 0..9 => Ok(index as usize),
            _ => Err(PeripheralFault::NoModel { register: None, offset }),
        }
    }

    /// Check a value for a register of CSCTL1 to CSCTL6 and CSCTL8 against
    /// what the chip has, and store it.
    fn store(&mut self, index: usize, value: u16, now: Time) -> Result<(), PeripheralFault> {
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        match index {
            1 if (value & csctl1::DCORSEL) >> 1 > 5 => {
                return undefined("DCORSEL above 101b, which only the enhanced clock system has");
            }
            2 if (value & csctl2::FLLD) >> 12 > 5 => {
                return undefined("FLLD 110b or 111b, which SLAU445I table 3-6 reserves");
            }
            3 if value & csctl3::REFOLP != 0 => {
                return undefined("REFOLP, which only the enhanced clock system has");
            }
            3 if value & csctl3::SELREF > 0x0010 => {
                return undefined("SELREF 10b or 11b, which SLAU445I table 3-7 reserves");
            }
            3 if value & csctl3::FLLREFDIV != 0 => {
                return undefined(
                    "FLLREFDIV other than 0, which is written as 0 where XT1 takes only 32 kHz",
                );
            }
            4 if value & csctl4::SELA > 0x0100 => {
                return undefined("SELA 10b or 11b, which the MSP430FR2433's ACLK does not have");
            }
            4 if value & csctl4::SELMS > 3 => {
                return undefined("SELMS 1xxb, which SLAU445I table 3-8 reserves");
            }
            8 if value & csctl8::MODOSCREQEN != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "MODOSCREQEN, MODOSC's conditional requests",
                });
            }
            _ => {}
        }
        let before = self.settings();
        let mut value = value & BITS[index];
        // "Writing zero to FLLN causes N to be set to 1", table 3-6.
        if index == 2 && value & csctl2::FLLN == 0 {
            value |= 1;
        }
        self.ctl[index] = value;
        match self.settings() == before {
            true => Ok(()),
            false => self.moved(now, before.0, None),
        }
    }

    /// Write CSCTL7: the fault flags and the unlock history can only be
    /// cleared.
    fn write_csctl7(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let flags = csctl7::FLLUNLOCKHIS | csctl7::FLLULIFG | csctl7::XT1OFFG | csctl7::DCOFFG;
        if value & flags & !self.ctl[7] != 0 {
            return Err(PeripheralFault::Undefined {
                what: "setting a flag of CSCTL7 that the clock system sets",
            });
        }
        let history = (self.ctl[7] & !value) | value;
        if value & csctl7::FLLWARNEN != 0 && history & csctl7::FLLUNLOCKHIS != 0 {
            return Err(PeripheralFault::Undefined {
                what: "FLLWARNEN with FLLUNLOCKHIS other than 00b, which sets OFIFG by SLAU445I \
                       table 3-11, and not until the FLL unlocks again by figure 3-4",
            });
        }
        self.ctl[7] = value & BITS[7];
        Ok(())
    }
}

impl MemoryMapped for Cs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let index = self.register(addr)?;
        self.settle(cx.time());
        let value = match index {
            0 => self.csctl0()?,
            7 => self.ctl[7] | self.unlock()?,
            _ => self.ctl[index],
        };
        Ok(read_lane(value, addr - self.base, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let index = self.register(addr)?;
        let now = cx.time();
        self.settle(now);
        match index {
            0 => {
                let old = self.csctl0().unwrap_or(0);
                let value = write_lane(old, addr - self.base, size, value) & BITS[0];
                if size == Size::Byte && self.csctl0().is_err() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a byte of CSCTL0 written while the other is not known",
                    });
                }
                let (tap, modulation) = (value & csctl0::DCO, (value & csctl0::MOD) >> 9);
                if value != 0 && !self.fll_enabled() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a tap written to CSCTL0 while the FLL is disabled, at which the DCO \
                               runs without it",
                    });
                }
                if tap == 511 && modulation != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a MOD above 0 at the DCO's highest tap, which has no tap above it \
                               to mix with",
                    });
                }
                self.moved(now, self.settings().0, Some(tap * 32 + modulation))?;
            }
            7 => {
                let old = self.ctl[7] | self.unlock()?;
                self.write_csctl7(write_lane(old, addr - self.base, size, value))?;
            }
            _ => {
                let value = write_lane(self.ctl[index], addr - self.base, size, value);
                self.store(index, value, now)?;
            }
        }
        self.update(cx, false, false)
    }
}

impl Peripheral for Cs {
    /// Follow OFIFG, which firmware clears in SFRIFG1.
    fn poll(&mut self, cx: &mut BusCx) {
        if let Err(fault) = self.update(cx, false, true) {
            cx.fault(fault);
        }
    }

    /// SCG0 and SCG1 disable the FLL, SLAU445I section 3.2.8.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        self.settle(now);
        let was = self.fll_enabled();
        self.mode = mode.unwrap_or(0);
        match (was, self.fll_enabled(), self.fll) {
            (false, true, Fll::Off { from, .. }) => self.start_locking(now, from)?,
            (true, false, Fll::Locking { from, .. }) => {
                self.fll = Fll::Off { from, stopped: false };
            }
            _ => {}
        }
        self.update(cx, false, false)
    }

    /// The chip has put its clock back to MCLK's frequency after a reset. The
    /// FLL starts locking from the DCO's lowest tap, as a reset clears
    /// CSCTL0.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let kept = match depth(cause)? {
            Depth::Puc => KEPT_BY_PUC,
            Depth::Por => KEPT_BY_POR,
            Depth::Bor | Depth::Brownout => [0; 9],
        };
        for (index, value) in self.ctl.iter_mut().enumerate() {
            *value = self.reset[index] & !kept[index] | *value & kept[index];
        }
        self.mode = 0;
        self.mclk = Source::Dco(self.dcoclkdiv());
        self.selms = 0;
        self.smclk = None;
        self.start_locking(cx.time(), Start::Tap(0))?;
        self.update(cx, true, false)
    }
}

#[cfg(test)]
mod tests;
