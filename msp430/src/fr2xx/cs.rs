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
//! 3.2.6. DCOCLKDIV is DCOCLK divided by 2^FLLD. The DCO's taps, CSCTL0, and
//! their frequencies differ from chip to chip: SLASE59F table 5-6 gives them
//! as typical only. So the model has no taps. Reading CSCTL0 faults, as does
//! writing it anything but 0, and so does the software trim, DCOFTRIMEN, which
//! table 5-6 gives frequencies for only at DCOFTRIM 0 and 7.
//!
//! SLAU445I section 3.2.11.1 recommends the factory trim "when the DCO range is
//! selected on maximum valid values" and the software trim "For other target
//! frequencies". The model locks a target within 5 % of the nominal frequency
//! of DCORSEL, 1, 2, 4, 8, 12 or 16 MHz, reckoned with the REFO at its nominal
//! 32768 Hz, and faults for any other: the DCO may not reach it, which sets
//! DCOFFG. The 5 % covers the 2^21 Hz DCOCLK after a PUC, 4.9 % above 2 MHz.
//!
//! The FLL locks tFLL,lock, the parameter of that name, after it starts:
//! after a reset, after a change of FLLN, FLLD, DCORSEL, DISMOD or the trim,
//! after CSCTL0 is cleared, and as SCG0 and SCG1 clear and enable it, section
//! 3.2.8, if it had not locked. Until it locks the DCO runs at its target in
//! the model, which SLASE59F does not say it does, so a peripheral whose
//! timing depends on the DCO's frequency reports a finding: see
//! [`Clocks::dco_known_at`]. FLLUNLOCK reads 01b, "too slow", while it locks,
//! as the DCO starts from below its target: from its lowest tap after a reset
//! or once CSCTL0 is cleared, "to avoid a frequency above specification",
//! section 3.2.11.1, or from a lower target. FLLUNLOCKHIS logs 01b as the FLL
//! locks, figure 3-4. One that would start from above its target faults, as
//! the documents do not say how long it takes then. Disabled, the FLL keeps
//! the DCO at its tap: one that had locked stays at its frequency.
//!
//! # The clocks
//!
//! MCLK is DCOCLKDIV, the REFO, XT1 or the VLO, by SELMS, divided by DIVM.
//! SMCLK is MCLK's source divided by DIVM and DIVS. ACLK is the REFO. A change
//! of MCLK takes effect at once. One above fSYSTEM's 16 MHz, SLASE59F section
//! 5.3, is a finding. SMCLK, ACLK and the VLO are in what the peripherals
//! share, as [`Clocks`], with what decides whether they run in a low-power
//! mode: SMCLKOFF and the clock request enables of CSCTL8, section 3.2.12. The
//! peripherals that count them hear of the low-power modes themselves.
//!
//! # Not modelled
//!
//! A fault: FLLWARNEN, which sets OFIFG once as the FLL locks again, and
//! MODOSCREQEN, whose conditional requests no peripheral with a model makes.
//! Changing SMCLK while a peripheral counts it faults too, and so does
//! changing SMCLKOFF or CSCTL8's request enables while a peripheral counts a
//! clock.
//! REFOREADY reads as 0: table 3-11 has bits 3-2 as "Reserved" and bit 2 as
//! REFOREADY, whose bit REFOLP belongs to the enhanced clock system.

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_desc::Peripheral as Description;

use super::sfr::{IFG1, ifg1};
use super::sys::{Depth, Shared, depth};
use super::{read_lane, write_lane};
use crate::bcs::Tick;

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
    pub const FLLUNLOCK: u16 = 0x0300;
    /// FLLUNLOCK = 01b, the DCO is too slow.
    pub const SLOW: u16 = 0x0100;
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
    /// The peripherals that count a clock, which may not change then.
    counted: Vec<(Line, String)>,
}

impl Clocks {
    /// As after power-on: SMCLK from the DCO at `dco` Hz, ACLK from the REFO
    /// at `refo` Hz, the VLO at `vlo` Hz and MODCLK at `modclk` Hz, all from
    /// power-on.
    pub fn new(dco: u64, refo: u64, vlo: u64, modclk: u64) -> Clocks {
        let tick = |hz| Tick { hz, phase: Time::ZERO };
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
        self.counted.iter().find(|(_, by)| by == who).map(|&(line, _)| line)
    }

    /// Have `who` count `line`, or nothing.
    pub fn count(&mut self, who: &str, line: Option<Line>) {
        self.counted.retain(|(_, by)| by != who);
        if let Some(line) = line {
            self.counted.push((line, who.to_owned()));
        }
    }

    /// Whether SMCLK runs in LPM3 and LPM4: a peripheral counts it, which
    /// requests it, and SMCLKREQEN lets the request through, with SMCLKOFF
    /// clear. SLAU445I section 3.2.12.
    pub fn smclk_requested(&self) -> bool {
        self.counted(Line::Smclk) && self.requests & csctl8::SMCLKREQEN != 0 && !self.smclk_off
    }

    fn counted(&self, line: Line) -> bool {
        self.counted.iter().any(|&(counted, _)| counted == line)
    }

    /// Whether any peripheral counts a clock.
    fn counting(&self) -> bool {
        !self.counted.is_empty()
    }
}

/// The FLL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fll {
    /// Locked, with DCOCLK at this frequency.
    Locked(u64),
    /// Enabled, locking at `at` from a DCO at `from` Hz, or from its lowest
    /// tap.
    Locking { at: Time, from: Option<u64> },
    /// Disabled before it locked.
    Off { from: Option<u64> },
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
    /// The low-power mode, see [`mode`].
    mode: u32,
    fll: Fll,
    /// MCLK as the chip last heard of it.
    mclk: Source,
    /// SMCLK's source as the peripherals last heard of it.
    smclk: Option<Source>,
}

impl Cs {
    /// The CS of the description, as at power-on, with the REFO at `refo`
    /// Hz, the VLO at `vlo` Hz, MODOSC at `modclk` Hz and the FLL locking in
    /// `lock_time`.
    pub fn new(
        description: &Description,
        (refo, vlo, modclk): (u64, u64, u64),
        lock_time: Time,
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
            mode: 0,
            fll: Fll::Locking { at: lock_time, from: None },
            mclk: Source::Dco(0),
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

    /// The settings that a change of moves the DCO.
    fn settings(&self) -> (u16, u16) {
        (self.ctl[1], self.ctl[2])
    }

    fn fll_enabled(&self) -> bool {
        self.mode & (mode::SCG0 | mode::SCG1) == 0
    }

    /// Why the FLL cannot lock the DCO to its target from `from`, if it
    /// cannot.
    fn lockable(&self, from: Option<u64>) -> Result<(), PeripheralFault> {
        if self.ctl[1] & csctl1::DCOFTRIMEN != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the DCO's software trim, DCOFTRIMEN, whose frequencies SLASE59F table 5-6 \
                       gives only for DCOFTRIM 0 and 7",
            });
        }
        let nominal = NOMINAL[usize::from((self.ctl[1] & csctl1::DCORSEL) >> 1)];
        let (n, d) = self.multiplier();
        let target = (n * REFO_NOMINAL) << d;
        if target.abs_diff(nominal) * 20 > nominal {
            return Err(PeripheralFault::Unmodelled {
                what: "an FLL target more than 5 % from the nominal frequency of DCORSEL, which \
                       the DCO may not reach with its factory trim (SLAU445I section 3.2.11.1)",
            });
        }
        if from.is_some_and(|from| from >= self.dcoclk()) {
            return Err(PeripheralFault::Unmodelled {
                what: "the FLL locking from a DCO at or above its target, which the documents do \
                       not give the time of: clear CSCTL0 first, as SLAU445I section 3.2.11.1 \
                       says",
            });
        }
        Ok(())
    }

    /// Start the FLL locking at `now`, from `from`.
    fn start_locking(&mut self, now: Time, from: Option<u64>) -> Result<(), PeripheralFault> {
        self.lockable(from)?;
        self.fll = Fll::Locking { at: now + self.lock_time, from };
        Ok(())
    }

    /// The FLL as it is at `now`: one that locks by then has.
    fn settle(&mut self, now: Time) {
        if let Fll::Locking { at, .. } = self.fll
            && at <= now
        {
            self.fll = Fll::Locked(self.dcoclk());
            self.ctl[7] |= csctl7::HIS_SLOW;
        }
    }

    /// The DCO's settings changed at `now`, and its tap was cleared if
    /// `cleared`: the FLL locks again.
    fn moved(&mut self, now: Time, cleared: bool) -> Result<(), PeripheralFault> {
        let from = match self.fll {
            Fll::Locked(hz) => Some(hz),
            Fll::Locking { from, .. } | Fll::Off { from } => from,
        };
        let from = from.filter(|_| !cleared);
        match self.fll_enabled() {
            true => self.start_locking(now, from),
            false => {
                self.fll = Fll::Off { from };
                Ok(())
            }
        }
    }

    /// FLLUNLOCK: 00b once locked, else 01b, see the module's documentation.
    fn unlock(&self) -> Result<u16, PeripheralFault> {
        match self.fll {
            Fll::Locked(_) => Ok(0),
            Fll::Locking { .. } => Ok(csctl7::SLOW),
            Fll::Off { from } => self.lockable(from).map(|()| csctl7::SLOW),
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
        let tick = |hz| Tick { hz, phase: Time::ZERO };
        match self.ctl[4] & csctl4::SELMS {
            0 => Source::Dco(self.dcoclkdiv()),
            3 => Source::Low(tick(self.vlo)),
            _ => Source::Low(tick(self.refo)),
        }
    }

    /// Set the fault flags, and give the clocks as the registers select them.
    /// `fresh` gives the peripherals SMCLK even if it has not changed, as
    /// after a reset.
    fn update(&mut self, cx: &mut BusCx, fresh: bool) -> Result<(), PeripheralFault> {
        let now = cx.time();
        self.settle(now);
        self.faults(cx);
        let source = self.source();
        let divm = 1u64 << (self.ctl[5] & csctl5::DIVM);
        let divs = 1u64 << ((self.ctl[5] & csctl5::DIVS) >> 4);
        let mclk = source.divided(divm);
        if mclk != self.mclk {
            self.mclk = mclk;
            match mclk {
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
            Source::Dco(hz) => Tick { hz, phase: now },
            Source::Low(tick) => tick,
        };
        if smclk != clocks.smclk && clocks.counted(Line::Smclk) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of SMCLK while a peripheral counts it",
            });
        }
        let (smclk_off, requests) = (self.ctl[5] & csctl5::SMCLKOFF != 0, self.ctl[8]);
        if (clocks.smclk_off, clocks.requests) != (smclk_off, requests) && clocks.counting() {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of SMCLKOFF or of the clock requests while a peripheral counts a \
                       clock",
            });
        }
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
            false => self.moved(now, false),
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
        if value & csctl7::FLLWARNEN != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "FLLWARNEN, which sets OFIFG as the FLL locks again",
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
            0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the DCO's tap and modulation in CSCTL0, which differ from chip to chip",
                });
            }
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
            0 if size == Size::Byte || value & 0xFFFF != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "writing the DCO's tap or modulation in CSCTL0 other than clearing it",
                });
            }
            0 => self.moved(now, true)?,
            7 => {
                let old = self.ctl[7] | self.unlock()?;
                self.write_csctl7(write_lane(old, addr - self.base, size, value))?;
            }
            _ => {
                let value = write_lane(self.ctl[index], addr - self.base, size, value);
                self.store(index, value, now)?;
            }
        }
        self.update(cx, false)
    }
}

impl Peripheral for Cs {
    /// Follow OFIFG, which firmware clears in SFRIFG1.
    fn poll(&mut self, cx: &mut BusCx) {
        if let Err(fault) = self.update(cx, false) {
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
            (false, true, Fll::Off { from }) => self.start_locking(now, from)?,
            (true, false, Fll::Locking { from, .. }) => self.fll = Fll::Off { from },
            _ => {}
        }
        self.update(cx, false)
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
        self.smclk = None;
        self.start_locking(cx.time(), None)?;
        self.update(cx, true)
    }
}

#[cfg(test)]
mod tests;
