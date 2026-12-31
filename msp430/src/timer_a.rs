//! Timer_A, such as the MSP430G2553's Timer0_A3 and Timer1_A3: SLAU144K
//! chapter 12 for the MSP430G2xx, and SLAU445I chapter 13 for the
//! MSP430FR2xx, whose differences follow below.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out the counter and what it does from
//! the edges of its clock since they last looked, at each access and when
//! the function wakes for the next count that does something.
//!
//! # Counter
//!
//! TAR counts the rising edges of the clock that TASSELx selects, ACLK or
//! SMCLK as the basic clock module gives them (see [`crate::bcs`]), or TACLK
//! or INCLK at a pin that its port gives to the timer, divided
//! by 1, 2, 4 or 8 as IDx selects (section 12.2.1). MCx selects the mode
//! (section 12.2.3): up counts from 0 to TACCR0, continuous to 0FFFFh, and
//! up/down to TACCR0 and back to 0. In up and up/down mode, TACCR0 = 0
//! stops the timer, and a write of another value then starts it from 0
//! counting up (section 12.2.2). TACLR clears TAR, the divider and the
//! direction, and reads as 0. TAIFG is set as the timer counts to 0: from
//! TACCR0 in up mode, from 0FFFFh in continuous mode and from 1 in up/down
//! mode. SCG1 turns SMCLK off, SLAU144K section 2.3, which stops a timer
//! that counts it, and a clock with no oscillator has no edges. The timer
//! counts in a clock domain of its own, so it acts at its clock's edges,
//! whatever MCLK (see [`crate::bcs::Counting`]). It counts on across a
//! change of its clock, which the clock module signals: see
//! [`crate::bcs::CLOCK_CHANGED`]. Only TASSELx and IDx have to be left alone
//! while it counts, SLAU144K section 12.2.1 and SLAU445I section 13.2.7.
//!
//! At TACLK or INCLK, the timer counts the rises of what the pin reads,
//! whatever the board drives there: a clock, or pulses at any time, as from
//! a flow meter (see [`crate::pin_clock::Rises`]). It counts on across a
//! change from one to the other, which SLAU144K and SLAU445I say nothing
//! against. No low-power mode stops them. While the pin reads levels, the
//! timer's clock domain is the chip's clock, and it acts at the moment of
//! each rise, between the chip's edges.
//!
//! A clock faster than the datasheet allows is a finding: on the
//! MSP430FR2433 fTA, 16 MHz, SLASE59F table 5-13. SLAS735J gives fTA only
//! with SMCLK as the condition, as fSYSTEM at most, so on the MSP430G2553 the
//! limit is the fSYSTEM that the speed grade allows at VCC. Neither datasheet
//! gives the shortest pulse, only fTA with a duty cycle of 50 % ± 10 %: a high
//! or low pulse shorter than 40 % of a period at the fastest fTA is a finding,
//! as is a pin that floats or whose level is not known.
//!
//! # Capture/compare blocks
//!
//! In compare mode, CAP = 0, the timer counting to TACCRx sets CCIFG and
//! latches the input CCI in SCCI, and EQUx acts on OUTx as OUTMODx says,
//! with EQU0 for the modes that reset or set it at TACCR0 (sections 12.2.4.2
//! and 12.2.5). In up/down mode it does in either direction. OUTx follows
//! the OUT bit at once in mode 0. Each OUTx is driven on a net of its own,
//! named like `TA0.OUT1`, which the port of its pin drives the pin from
//! (see [`crate::port`]).
//!
//! In capture mode, CAP = 1, an edge of the input that CCISx selects, as
//! CMx selects them, copies TAR to TACCRx and sets CCIFG. A second capture
//! before TACCRx is read sets COV (section 12.2.4). CCIxA and CCIxB are the
//! pins that carry them, while their port gives the pins to the timer, and
//! GND and VCC let software capture by switching between them (section
//! 12.2.4.1). Timer0_A3's CCI1B is Comparator_A+'s CAOUT instead (SLAS735J
//! table 12, see [`crate::comp_a`]). An edge at the same time as a count
//! captures the count after it.
//!
//! Timer0_A3's CCI0B is ACLK, which rises at its edges and falls as its duty
//! cycle says, while the basic clock module gives it one (see
//! [`crate::bcs`]). Without one, as from the VLO, CCI reads 0, with no
//! finding, as firmware that waits for CCIFG reads CCI along with it. While a
//! block captures ACLK, the basic clock module keeps it, as it does for a
//! peripheral that counts it.
//!
//! # Interrupts
//!
//! TACCR0's CCIFG requests the timer's first interrupt, `ccr0`, with CCIE
//! set, and is cleared as the core enters its handler (section 12.2.6.1).
//! The other CCIFG and TAIFG request the second, `taiv`, with their enables
//! set, and TAIV gives the one of them first in priority. An access to
//! TAIV clears that flag (section 12.2.6.2).
//!
//! The registers are of a 16-bit peripheral module, which word instructions
//! access. A byte read of an even address gives the lower byte, "and the
//! high byte of the result is always 0", SLAU144K section 1.4.3, which
//! leaves a byte write unsettled: it faults. They reset with a power-on
//! reset only, table 12-3, and keep their values through a PUC.
//!
//! Timer0_A3's INCLK and CCI2B are the pin oscillators', a net that the
//! ports drive with the clock of the one that runs (see [`crate::pin_osc`]),
//! and that floats while none does.
//!
//! Not modelled, and a fault: a pin at TACLK or INCLK that its port does not
//! give to the timer, an INCLK that neither a pin nor a signal of the chip
//! carries, another internal signal as a capture input, a capture of the
//! falls of ACLK without a duty cycle, a switch of a capturing block to or
//! from such an ACLK, a capture input whose pin its port does not give to the
//! timer, captures that SCS synchronises to the clock, TACCR0 capturing while
//! it sets the period, a timer that counts through a PUC, and counting a clock
//! whose crystal is starting. A change of ACLK while a block captures it faults
//! in the clock module.
//!
//! What SLAU144K leaves unsettled faults too: a change of TASSELx or IDx
//! while the timer counts, which section 12.2.1 says to stop it for, a
//! TACCR0 below TAR in up mode, where "one additional count may occur", and
//! a change of TACCR0 while counting down in up/down mode, which takes effect
//! later. So do up and up/down mode with TAR above TACCR0, where SLAU144K
//! does not say whether the restart from 0 sets TAIFG, an output mode that
//! both EQUx and EQU0 act on at the same count, and a switch between output
//! modes that "can" glitch, with no OUTMODx bit set throughout (section
//! 12.2.5.4).
//!
//! # Errata
//!
//! SLAZ440K TA16: the first count after a POR or TACLR comes at the clock's
//! first edge, whatever IDx. TA21: TACLR while the timer is stopped at
//! TAR = TACCR0 has its first count in up mode set TAIFG. TA12: a write of
//! TAR + 1 to TACCRx in compare mode while TAR = TACCRx loses the compare,
//! and is undefined, as SLAZ440K says nothing of OUTx. TAB22: after a
//! watchdog PUC, TACTL and TAIV may change, so an access to TAIV and a read
//! of TACTL, as BIS and BIC make, are undefined until a write of TACTL.
//!
//! A read of TAR while the timer counts ACLK, which is not MCLK's clock, is
//! a finding, as "the results may be unpredictable" (section 12.2.1), as is
//! a read of CCI in capture mode while the input has no level the timer
//! knows.
//!
//! # MSP430FR2xx
//!
//! A timer whose description has TAxEX0 is the MSP430FR2xx's. TAxEX0's
//! TAIDEX divides the clock again after IDx, by 1 to 8, SLAU445I section
//! 13.2.1.1, and TAxIV reads 0Eh for TAIFG, table 13-8. SLAZ664S has no
//! erratum of its Timer_A, so those of SLAZ440K above do not apply, but that
//! the first count after a POR or TACLR comes at the clock's first edge,
//! which section 13.2.1.1 gives. The registers are words, table 13-3, so a
//! byte access faults. The low-power mode stops a clock that the timer
//! counts only where CSCTL8 does not let the timer request it, section
//! 3.2.12, see [`crate::fr2xx::cs`]. A count that does something on SMCLK
//! from the DCO before the FLL locks is a finding, as its time is not known.
//!
//! What SLAU445I leaves unsettled faults: a change of TAIDEX while the timer
//! counts, section 13.2.1.1, a switch between modes that count, section
//! 13.2.3, TACLR while it counts, section 13.2.7, a change of TAxCCR0 while
//! it counts to it, and a start in up or up/down mode with TAxCCR0 at or
//! below TAxR, sections 13.2.3.1.1 and 13.2.3.4.1. Section 13.2.4.2 says a
//! write of TAxCCRn while the timer counts "could result in unexpected
//! behaviors", but section 13.2.3.3 shows how to add intervals to them as it
//! does, and section 13.2.7 lists OUTMODx among what not to change, but
//! section 13.2.5.1.3 shows how. The model follows the examples, as for the
//! MSP430G2xx.

// TODO: measure on an MSP430G2553 how many cycles of MCLK after the count
// the flags are set and OUTx changes, what a capture with SCS set takes,
// what CCI and SCCI read of a pin that its port has not given to the timer,
// what OUTx is with CCRx equal to TACCR0 in modes 2, 3, 6 and 7, and what
// TAR reads after a write of 0 to TACCR0 has stopped it. Measure on an
// MSP430FR2433 whether a timer that starts on ACLK at once after a write
// selects it counts as SLAU445I's note "Changing Timer Clock source", in
// section 13.2.6.2.1, fears, which asks for 1.5 cycles of the clock between,
// and whether writes of TAxCCRn while the timer counts work as on the
// MSP430G2553.

use std::collections::BTreeMap;
use std::marker::PhantomData;
use std::ops::Bound;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal as Told, Size};
use microsim_core::sim::net::{Change, Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Time, first};
use microsim_core::units::Ratio;
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::{Chip, Pad, Peripheral as Description, Register as RegisterDescription};

use crate::bcs::{CLOCK_CHANGED, Counting, Line, Tick};
use crate::fr2xx::cs::{self, csctl8};
use crate::fr2xx::sys::{self, Depth, depth};
use crate::pin_clock::{self, Limit, Rises};
use crate::port::{self, Pin, Pins};
use crate::{reset, sfr};

/// What a timer needs of what the peripherals of its chip share: the inputs
/// that the ports give it, and the clocks it counts.
pub trait Shared: port::Shared {
    /// ACLK or SMCLK, unless it has no oscillator.
    fn clock(&self, line: Line) -> Option<Tick>;
    /// Whether `line` stops for a peripheral that counts it in the low-power
    /// mode `mode`, SR's bits 7:4 shifted down.
    fn stops(&self, line: Line, mode: u32) -> bool;
    /// Whether the frequency of `line` is known at `time`.
    fn known_at(&self, _: Line, _: Time) -> bool {
        true
    }
    /// The clock that `who` counts, if any.
    fn counted_by(&self, who: &str) -> Option<Line>;
    /// Have `who` count `line`, or nothing, and follow a change of it, which
    /// the clock module signals at the register `addr`.
    fn follow(&mut self, who: &str, line: Option<Line>, addr: u32);
    /// ACLK's duty cycle, if the chip gives it one.
    fn aclk_duty(&self) -> Option<Ratio> {
        None
    }
    /// Whether a reset after `cause` is a POR, which resets the timer.
    fn por(cause: Reset) -> bool;
}

/// The MSP430G2xx's: see [`crate::bcs`].
impl Shared for sfr::Shared {
    fn clock(&self, line: Line) -> Option<Tick> {
        self.clocks.get(line)
    }

    /// SCG1 turns SMCLK off, SLAU144K section 2.3.
    fn stops(&self, line: Line, mode: u32) -> bool {
        line == Line::Smclk && mode & 0b1000 != 0
    }

    fn counted_by(&self, who: &str) -> Option<Line> {
        self.clocks.counted_by(who)
    }

    fn follow(&mut self, who: &str, line: Option<Line>, addr: u32) {
        self.clocks.follow(who, line, addr);
    }

    fn aclk_duty(&self) -> Option<Ratio> {
        self.clocks.aclk_duty
    }

    fn por(cause: Reset) -> bool {
        reset::por(cause)
    }
}

/// The MSP430FR2xx's: see [`crate::fr2xx::cs`].
impl Shared for sys::Shared {
    fn clock(&self, line: Line) -> Option<Tick> {
        Some(self.clocks.get(fr_line(line)))
    }

    /// A peripheral requests its clock, SLAU445I section 3.2.12: SMCLK runs
    /// unless SCG1 or SMCLKOFF stops it and SMCLKREQEN is clear, and ACLK
    /// unless OSCOFF stops it and ACLKREQEN is clear.
    fn stops(&self, line: Line, mode: u32) -> bool {
        let requested = |enable| self.clocks.requests & enable != 0;
        match line {
            Line::Smclk => {
                !requested(csctl8::SMCLKREQEN) && (mode & 0b1000 != 0 || self.clocks.smclk_off)
            }
            Line::Aclk => !requested(csctl8::ACLKREQEN) && mode & 0b0010 != 0,
        }
    }

    fn known_at(&self, line: Line, time: Time) -> bool {
        self.clocks.known_at(fr_line(line), time)
    }

    fn counted_by(&self, who: &str) -> Option<Line> {
        let line = self.clocks.counted_by(who)?;
        Some(if line == cs::Line::Aclk { Line::Aclk } else { Line::Smclk })
    }

    fn follow(&mut self, who: &str, line: Option<Line>, addr: u32) {
        self.clocks.follow(who, line.map(fr_line), addr);
    }

    /// "Timer_A ... registers are initialized" after a BOR or a POR, SLAU445I
    /// section 13.2.2, and its bits are reset by a POR, `-(0)`, section 13.3.
    fn por(cause: Reset) -> bool {
        depth(cause).is_ok_and(|depth| depth >= Depth::Por)
    }
}

/// The MSP430FR2xx's clock that is `line`.
fn fr_line(line: Line) -> cs::Line {
    match line {
        Line::Smclk => cs::Line::Smclk,
        Line::Aclk => cs::Line::Aclk,
    }
}

/// Which family's Timer_A the timer is, which its description tells by
/// TAxEX0, which only the MSP430FR2xx's has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Family {
    /// The MSP430G2xx's, SLAU144K chapter 12, with the errata of SLAZ440K.
    X2xx,
    /// The MSP430FR2xx's, SLAU445I chapter 13. SLAZ664S has no erratum of
    /// it.
    Fr2xx,
}

/// TACTL's bits. SLAU144K section 12.3.1, table 12-4.
pub mod ctl {
    pub const TASSEL: u16 = 0x0300;
    pub const TASSEL_ACLK: u16 = 0x0100;
    pub const TASSEL_SMCLK: u16 = 0x0200;
    pub const ID: u16 = 0x00C0;
    pub const MC: u16 = 0x0030;
    pub const MC_UP: u16 = 0x0010;
    pub const MC_CONTINUOUS: u16 = 0x0020;
    pub const MC_UP_DOWN: u16 = 0x0030;
    pub const TACLR: u16 = 0x0004;
    pub const TAIE: u16 = 0x0002;
    pub const TAIFG: u16 = 0x0001;
}

/// TACCTLx's bits. SLAU144K section 12.3.3, table 12-6.
pub mod cctl {
    pub const CM: u16 = 0xC000;
    pub const CM_RISING: u16 = 0x4000;
    pub const CM_FALLING: u16 = 0x8000;
    pub const CCIS: u16 = 0x3000;
    pub const SCS: u16 = 0x0800;
    pub const SCCI: u16 = 0x0400;
    pub const CAP: u16 = 0x0100;
    pub const OUTMOD: u16 = 0x00E0;
    pub const CCIE: u16 = 0x0010;
    pub const CCI: u16 = 0x0008;
    pub const OUT: u16 = 0x0004;
    pub const COV: u16 = 0x0002;
    pub const CCIFG: u16 = 0x0001;
    /// The bits that hold what is written.
    pub const WRITTEN: u16 = CM | CCIS | SCS | CAP | OUTMOD | CCIE | OUT | COV | CCIFG;
}

impl Family {
    /// What TAIV reads for TAIFG. SLAU144K table 12-9, SLAU445I table 13-8.
    fn taiv_taifg(self) -> u16 {
        match self {
            Family::X2xx => 0x0A,
            Family::Fr2xx => 0x0E,
        }
    }
}

/// What reads of the timer's inputs are reported as.
const BY: &str = "a Timer_A capture input";

/// What a finding of the clock at TACLK or INCLK names as having noticed it.
const BY_CLOCK: &str = "Timer_A's TACLK or INCLK";

/// ACLK's level at `cx`'s time, while it has a duty cycle: see
/// [`crate::bcs`]. Low while it has no oscillator, or before its first edge.
fn aclk_level<S: Shared>(cx: &BusCx) -> Option<bool> {
    let shared = cx.shared::<S>();
    match (shared.clock(Line::Aclk), shared.aclk_duty()) {
        (None, _) => Some(false),
        (Some(tick), Some(duty)) => Some(tick.high_at(cx.time(), duty)),
        (Some(_), None) => None,
    }
}

/// A register of the timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Ctl,
    R,
    Cctl(usize),
    Ccr(usize),
    Iv,
    /// TAxEX0, of the MSP430FR2xx.
    Ex0,
}

impl Register {
    /// The register that the description names `name`, of timer `timer`,
    /// such as TA0CCR1 of TA0.
    fn named(timer: &str, name: &str) -> Option<Register> {
        let rest = name.strip_prefix(timer)?;
        let index = |prefix: &str| rest.strip_prefix(prefix)?.parse().ok();
        Some(match rest {
            "CTL" => Register::Ctl,
            "R" => Register::R,
            "IV" => Register::Iv,
            "EX0" => Register::Ex0,
            _ => match (index("CCTL"), index("CCR")) {
                (Some(x), _) => Register::Cctl(x),
                (_, Some(x)) => Register::Ccr(x),
                _ => return None,
            },
        })
    }
}

/// The mode that MCx selects. SLAU144K table 12-1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Stop,
    Up,
    Continuous,
    UpDown,
}

/// A capture/compare block.
#[derive(Clone, Debug, Default)]
struct Channel {
    /// TACCTLx, without SCCI and CCI.
    cctl: u16,
    ccr: u16,
    scci: bool,
    /// The output unit's OUTx.
    out: bool,
    /// A capture that has not been read from TACCRx.
    captured: bool,
}

impl Channel {
    fn capture(&self) -> bool {
        self.cctl & cctl::CAP != 0
    }

    /// Whether it captures edges of its input.
    fn capturing(&self) -> bool {
        self.capture() && self.cctl & cctl::CM != 0
    }

    fn outmod(&self) -> u16 {
        (self.cctl & cctl::OUTMOD) >> 5
    }

    /// The input that CCISx selects: CCIxA, CCIxB, GND or VCC.
    fn ccis(&self) -> u16 {
        (self.cctl & cctl::CCIS) >> 12
    }

    /// Whether CMx captures at the edge to `level`.
    fn captures(&self, level: bool) -> bool {
        let wanted = if level { cctl::CM_RISING } else { cctl::CM_FALLING };
        self.cctl & wanted != 0
    }
}

/// A capture input that is no pin's, which no port gives to the timer.
#[derive(Clone, Copy, Debug)]
pub enum Signal {
    /// Another peripheral's output, on the net of this input.
    Output(Pin),
    /// ACLK, as the basic clock module gives it.
    Aclk,
}

/// A capture input that a pin may carry, or another signal of the chip.
#[derive(Clone, Debug)]
struct Input {
    /// Its name, like `TA0.CCI1A`.
    name: String,
    /// The pin that carries it, if the package bonds one, or the signal.
    source: Source,
}

/// What a capture input is.
#[derive(Clone, Copy, Debug)]
enum Source {
    Pin(Option<Pin>),
    Signal(Signal),
}

impl Input {
    /// Whether the timer has it: a pin's while its port gives it to the
    /// timer.
    fn given<S: Shared>(&self, cx: &BusCx) -> bool {
        matches!(self.source, Source::Signal(_)) || cx.shared::<S>().inputs().contains(&self.name)
    }

    /// The net it is read from, if it has one.
    fn pin(&self) -> Option<Pin> {
        match self.source {
            Source::Pin(pin) => pin,
            Source::Signal(Signal::Output(pin)) => Some(pin),
            Source::Signal(Signal::Aclk) => None,
        }
    }

    fn aclk(&self) -> bool {
        matches!(self.source, Source::Signal(Signal::Aclk))
    }
}

/// What the timer counts the rising edges of.
#[derive(Clone, Copy, Debug)]
enum Counted {
    /// ACLK or SMCLK, as the basic clock module gives it.
    Line(Tick),
    /// TACLK or INCLK, at a pin.
    Pin(Rises),
}

impl Counted {
    /// How many edges there are after `from` and up to `to`.
    fn edges_between(self, nets: &Nets, from: Time, to: Time) -> u64 {
        match self {
            Counted::Line(tick) => tick.edges_between(from, to),
            Counted::Pin(rises) => rises.between(nets, from, to),
        }
    }

    /// The time of the `n`th edge after `from`, counting from 1, if it is
    /// known by now.
    fn nth_after(self, nets: &Nets, from: Time, n: u64) -> Option<Time> {
        match self {
            Counted::Line(tick) => Some(tick.nth_after(from, n)),
            Counted::Pin(rises) => rises.nth_after(nets, from, n),
        }
    }

    /// The clock that the timer's clock domain follows: the line, or the
    /// clock that the pin reads now. A pin that reads levels leaves the
    /// domain on the chip's clock, between whose edges the function runs at
    /// each change of the pin.
    fn tick(self, nets: &Nets) -> Option<Tick> {
        match self {
            Counted::Line(tick) => Some(tick),
            Counted::Pin(Rises(pin)) => pin_clock::carried(nets, pin),
        }
    }
}

/// The timer's registers, on a chip whose peripherals share `S`.
#[derive(Clone, Debug)]
pub struct Regs<S> {
    /// The timer's name, like TA0, as it counts a clock.
    name: String,
    /// Its first register's address, at which the clock module signals a
    /// change of the clock.
    base: u32,
    family: Family,
    /// Each register's address.
    registers: Vec<(u32, Register)>,
    /// TACTL, without TACLR.
    ctl: u16,
    /// TAxEX0's TAIDEX.
    taidex: u16,
    tar: u16,
    /// The latched direction of up/down mode.
    down: bool,
    /// The clock's edges since the divider last let one through.
    prescale: u64,
    /// No count since a POR or TACLR cleared the timer: the next edge counts,
    /// whatever IDx (SLAZ440K TA16).
    cleared: bool,
    /// TACLR cleared the timer while it was stopped at TACCR0: its first
    /// count in up mode sets TAIFG (SLAZ440K TA21).
    taifg_on_restart: bool,
    /// A watchdog PUC has left TACTL and TAIV unsettled, until a write of
    /// TACTL (SLAZ440K TAB22).
    unsettled: bool,
    /// The time up to which the registers are worked out, from when the
    /// chip runs.
    at: Option<Time>,
    /// The clock that TASSELx selects, unless it has no oscillator.
    clock: Option<Counted>,
    /// ACLK, and its duty cycle, as the blocks that capture it work its
    /// edges out from, unless it has no oscillator.
    aclk: (Option<Tick>, Option<Ratio>),
    /// The low-power mode, SR's bits 7:4 shifted down.
    mode: u32,
    /// The low-power mode stops the clock that TASSELx selects.
    stopped: bool,
    /// A write of 0 to TACCR0 has stopped the timer in up or up/down mode,
    /// and a write of another value starts it from 0.
    stopped_by_ccr0: bool,
    channels: Vec<Channel>,
    /// CCIxA and CCIxB of each block.
    inputs: Arc<Vec<[Input; 2]>>,
    /// TACLK and INCLK, the clocks at pins that TASSELx selects with 00b and
    /// 11b.
    clock_inputs: Arc<[Input; 2]>,
    /// The fastest clock that TACLK and INCLK may carry.
    limit: Limit,
    /// The vectors of the interrupts `ccr0` and `taiv`.
    vectors: [u32; 2],
    /// The timer counted as a PUC came.
    through_puc: bool,
    /// The timer's clock domain.
    counting: Counting,
    shared: PhantomData<fn() -> S>,
}

pub type Timer<S> = Async<Regs<S>>;

/// The number of capture/compare blocks of the timer `description`: those
/// of its TACCTLx.
pub fn blocks(description: &Description) -> usize {
    let name = &description.name;
    let cctl = |r: &&RegisterDescription| {
        matches!(Register::named(name, &r.name), Some(Register::Cctl(_)))
    };
    description.registers.iter().filter(cctl).count()
}

/// The timer `description` of `device`, with `drivers` for OUTx, one for
/// each block.
///
/// It reads its capture inputs from the pins in `pins`, or from the
/// signals in `internal`, by the input's name, such as `CCI1B`, and so TACLK
/// and INCLK, the pins' functions CLK and INCLK, which may carry a clock up to
/// `limit`.
pub fn new<S: Shared>(
    device: &Chip,
    description: &Description,
    (pins, internal): (&Pins, &BTreeMap<String, Signal>),
    (drivers, limit): (Vec<DriverId>, Limit),
) -> Result<Timer<S>, String> {
    let name = &description.name;
    let mut registers = Vec::new();
    for register in &description.registers {
        let Some(which) = Register::named(name, &register.name) else {
            return Err(format!("{name} has a register {} that Timer_A has not", register.name));
        };
        registers.push((register.address, which));
    }
    let ex0 = registers.iter().any(|&(_, register)| register == Register::Ex0);
    let family = if ex0 { Family::Fr2xx } else { Family::X2xx };
    let blocks = blocks(description);
    if drivers.len() != blocks {
        return Err(format!("{name} has {blocks} blocks, but {} outputs", drivers.len()));
    }
    let vector = |which: &str| {
        let interrupt = description.interrupts.iter().find(|i| i.name == which);
        interrupt.map(|i| i.number).ok_or(format!("{name} has no interrupt {which}"))
    };
    let vectors = [vector("ccr0")?, vector("taiv")?];
    let input = |signal: String| {
        if let Some(&internal) = internal.get(&signal) {
            return Input { name: format!("{name}.{signal}"), source: Source::Signal(internal) };
        }
        let carries = |pad: &&Pad| {
            pad.functions.iter().any(|f| f.peripheral.as_ref() == Some(name) && f.signal == signal)
        };
        let pin = device.pads.iter().find(carries).and_then(|pad| pins.get(&pad.name)).copied();
        Input { name: format!("{name}.{signal}"), source: Source::Pin(pin) }
    };
    let inputs = (0..blocks).map(|x| [input(format!("CCI{x}A")), input(format!("CCI{x}B"))]);
    let clock_inputs = Arc::new([input("CLK".to_owned()), input("INCLK".to_owned())]);
    let Some(&(base, _)) = registers.first() else {
        return Err(format!("{name} has no registers"));
    };
    let regs = Regs {
        name: name.clone(),
        base,
        family,
        registers,
        ctl: 0,
        taidex: 0,
        tar: 0,
        down: false,
        prescale: 0,
        cleared: true,
        taifg_on_restart: false,
        unsettled: false,
        at: None,
        clock: None,
        aclk: (None, None),
        mode: 0,
        stopped: false,
        stopped_by_ccr0: false,
        channels: vec![Channel::default(); blocks],
        inputs: Arc::new(inputs.collect()),
        clock_inputs,
        limit,
        vectors,
        through_puc: false,
        counting: Counting::default(),
        shared: PhantomData,
    };
    // The function runs at a change of a pin between the chip's edges, for a
    // count at a rise of TACLK or INCLK while they carry levels.
    Ok(Async::new(regs, move |cx| behaviour::<S>(cx, drivers.clone())).between_edges())
}

/// Start once the chip runs, then keep the registers worked out and drive
/// the outputs: again after a write, after the core sleeps or wakes, after
/// its clock changes, at the next count that does something, and at a change
/// of a capture input.
async fn behaviour<S: Shared>(cx: Cx<Regs<S>>, drivers: Vec<DriverId>) {
    cx.running().await;
    cx.access(Regs::<S>::start);
    let mut driven = vec![None; drivers.len()];
    loop {
        let (wake, (outputs, on_chip_clock), inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            let clock = regs.clock.filter(|_| regs.mode() != Mode::Stop);
            regs.counting.follow(clock.and_then(|clock| clock.tick(bus.nets)), bus);
            regs.aclk_hold(bus);
            let count = regs.next_count(bus.nets);
            let wake = count.into_iter().chain(regs.next_aclk_edge(bus.time())).min();
            let wake = wake.map(|time| bus.clock.edge_at_or_after(time));
            let outputs: Vec<bool> = regs.channels.iter().map(|c| c.out).collect();
            let inputs = (regs.capture_nets(), regs.clock_pin().map(|pin| pin.net));
            (wake, (outputs, regs.counting.on_chip_clock()), inputs)
        });
        let (inputs, clock_pin) = inputs;
        for ((out, driven), &driver) in outputs.into_iter().zip(&mut driven).zip(&drivers) {
            if *driven != Some(out) {
                *driven = Some(out);
                let drive = if out { Drive::High } else { Drive::Low };
                // On the chip's clock, OUTx changes at the moment of a count at
                // a rise of TACLK or INCLK, between the chip's edges.
                match on_chip_clock {
                    true => cx.pass_on(driver, drive),
                    false => cx.drive(driver, drive),
                }
            }
        }
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let waits = waits.chain(wake.map(|cycle| cx.until(cycle)));
        let waits = waits.chain(clock_pin.map(|net| cx.wave_changed(net)));
        first(waits.chain(inputs.into_iter().map(|net| cx.changed(net)))).await;
    }
}

impl<S: Shared> Regs<S> {
    fn mode(&self) -> Mode {
        match self.ctl & ctl::MC {
            0 => Mode::Stop,
            ctl::MC_UP => Mode::Up,
            ctl::MC_CONTINUOUS => Mode::Continuous,
            _ => Mode::UpDown,
        }
    }

    /// The line that TASSELx selects, if it is ACLK or SMCLK.
    fn line(&self) -> Option<Line> {
        match self.ctl & ctl::TASSEL {
            ctl::TASSEL_ACLK => Some(Line::Aclk),
            ctl::TASSEL_SMCLK => Some(Line::Smclk),
            _ => None,
        }
    }

    /// The divider that IDx selects, and TAIDEX after it.
    fn divider(&self) -> u64 {
        (1 << ((self.ctl & ctl::ID) >> 6)) * (u64::from(self.taidex) + 1)
    }

    fn ccr0(&self) -> u16 {
        self.channels[0].ccr
    }

    /// Whether TACCR0 sets the period.
    fn periodic(&self) -> bool {
        matches!(self.mode(), Mode::Up | Mode::UpDown)
    }

    /// Whether the timer counts: in a mode that counts, with a period, and
    /// with its clock running.
    fn counting(&self) -> bool {
        let period = !self.periodic() || self.ccr0() != 0;
        self.mode() != Mode::Stop && period && self.clock.is_some() && !self.stopped
    }

    /// The time up to which to work the registers out: the moment being
    /// processed while the timer's clock domain is the chip's, as the function
    /// runs between the chip's edges, and its domain's edge otherwise.
    fn now(&self, cx: &BusCx) -> Time {
        if self.counting.on_chip_clock() { cx.moment() } else { cx.time() }
    }

    /// Start working the registers out, as the chip starts to run.
    fn start(&mut self, cx: &mut BusCx) {
        self.at = Some(cx.time());
        let result = match self.through_puc {
            true => Err(PeripheralFault::Unmodelled {
                what: "Timer_A counting through a PUC, which leaves its registers alone",
            }),
            false => self.follow(cx),
        };
        if let Err(fault) = result {
            cx.fault(fault);
        }
    }

    /// Take the clock that TASSELx selects, and have the basic clock module
    /// keep it while the timer counts it, and signal a change of it.
    fn follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let running = self.mode() != Mode::Stop;
        let line = self.line();
        let shared = cx.shared::<S>();
        self.stopped = line.is_some_and(|line| shared.stops(line, self.mode));
        let counted = line.filter(|_| running);
        if shared.counted_by(&self.name) != counted {
            cx.shared_mut::<S>().follow(&self.name, counted, self.base);
        }
        if running && line.is_none() {
            return self.pin_follow(cx);
        }
        let tick = line.and_then(|line| cx.shared::<S>().clock(line));
        self.clock = tick.map(Counted::Line);
        if running && tick.is_some_and(|clock| clock.phase > cx.time()) {
            return Err(PeripheralFault::Unmodelled {
                what: "Timer_A counting a clock whose crystal is starting",
            });
        }
        Ok(())
    }

    /// The pin of TACLK or INCLK that TASSELx selects, while the timer
    /// counts it.
    fn clock_pin(&self) -> Option<Pin> {
        let input = match self.ctl & ctl::TASSEL {
            0 => &self.clock_inputs[0],
            ctl::TASSEL => &self.clock_inputs[1],
            _ => return None,
        };
        input.pin().filter(|_| self.mode() != Mode::Stop)
    }

    /// Take the edges at the pin of TACLK or INCLK that TASSELx selects, which
    /// its port has to give to the timer. No low-power mode stops them.
    fn pin_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let input = &self.clock_inputs[usize::from(self.ctl & ctl::TASSEL != 0)];
        let Some(pin) = input.pin() else {
            return Err(PeripheralFault::Unmodelled {
                what: "Timer_A counting TACLK or INCLK that no pin of the package carries",
            });
        };
        if !input.given::<S>(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "Timer_A counting TACLK or INCLK at a pin that its port does not give to \
                       the timer",
            });
        }
        let rises = Rises(pin);
        if let Some(finding) = rises.check_at(cx.nets, &self.limit, (cx.time(), BY_CLOCK)) {
            cx.report(finding);
        }
        self.clock = Some(Counted::Pin(rises));
        Ok(())
    }

    /// Report what is wrong with what TACLK or INCLK read after `from` and up
    /// to `to`, while the timer counts it.
    fn pin_check(&self, (from, to): (Time, Time), cx: &mut BusCx) {
        let Some(Counted::Pin(rises)) = self.clock.filter(|_| self.counting()) else {
            return;
        };
        for finding in rises.check(cx.nets, &self.limit, (from, to), BY_CLOCK) {
            cx.report(finding);
        }
    }

    // ---- counting ----

    /// Where the timer is in a period of up/down mode, counting from 0.
    fn phase(&self) -> u64 {
        let (tar, c) = (u64::from(self.tar), u64::from(self.ccr0()));
        if self.down && tar != 0 { 2 * c - tar } else { tar }
    }

    /// Count `counts` times, past nothing that does anything.
    fn step(&mut self, counts: u64) {
        let tar = u64::from(self.tar);
        match self.mode() {
            Mode::Stop => {}
            Mode::Up => self.tar = ((tar + counts) % (u64::from(self.ccr0()) + 1)) as u16,
            Mode::Continuous => self.tar = ((tar + counts) % 0x1_0000) as u16,
            Mode::UpDown => {
                let c = u64::from(self.ccr0());
                let phase = (self.phase() + counts) % (2 * c);
                self.down = phase >= c;
                self.tar = if self.down { 2 * c - phase } else { phase } as u16;
            }
        }
    }

    /// The clock's edges since the divider last let one through, as the
    /// next count sees them: the next edge counts after a clear.
    fn prescaled(&self) -> u64 {
        if self.cleared { self.divider() - 1 } else { self.prescale }
    }

    /// The counts from now to the next that does something: one to 0, or to
    /// a block's TACCRx in compare mode, or the first after TACLR that
    /// SLAZ440K TA21 sets TAIFG at.
    fn counts_to_event(&self) -> u64 {
        if self.taifg_on_restart {
            return 1;
        }
        let compares = self.channels.iter().filter(|c| !c.capture()).map(|c| c.ccr);
        let values = std::iter::once(0).chain(compares).map(u64::from);
        let after = |from: u64, to: u64, period: u64| match (to + period - from) % period {
            0 => period,
            counts => counts,
        };
        let tar = u64::from(self.tar);
        let c = u64::from(self.ccr0());
        let counts = values.filter_map(|v| match self.mode() {
            Mode::Stop => None,
            Mode::Continuous => Some(after(tar, v, 0x1_0000)),
            Mode::Up => (v <= c).then(|| after(tar, v, c + 1)),
            Mode::UpDown => (v <= c).then(|| {
                let phase = self.phase();
                after(phase, v, 2 * c).min(after(phase, (2 * c - v) % (2 * c), 2 * c))
            }),
        });
        counts.min().expect("0 is always among the values")
    }

    /// The time of the timer's `n`th count after `self.at`, counting from 1,
    /// if it is known by now.
    fn time_of_count(&self, clock: Counted, n: u64, nets: &Nets) -> Option<Time> {
        let at = self.at.expect("the timer runs");
        let divider = self.divider();
        clock.nth_after(nets, at, divider - self.prescaled() + (n - 1) * divider)
    }

    /// The time of the next count that does something, if the timer counts
    /// and it is known by now.
    fn next_count(&self, nets: &Nets) -> Option<Time> {
        let clock = self.clock.filter(|_| self.counting() && self.at.is_some())?;
        self.time_of_count(clock, self.counts_to_event(), nets)
    }

    /// Count the clock's edges up to `time`, which pass nothing that does
    /// anything but the last.
    fn advance(&mut self, time: Time, nets: &Nets) {
        let Some(at) = self.at else { return };
        if let Some(clock) = self.clock.filter(|_| self.counting()) {
            let edges = self.prescaled() + clock.edges_between(nets, at, time);
            if edges >= self.divider() {
                self.cleared = false;
            }
            self.prescale = edges % self.divider();
            self.step(edges / self.divider());
        }
        self.at = Some(at.max(time));
    }

    /// Work the registers out up to `cx`'s time: each count that does
    /// something, and each edge of a capture input, in turn.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(mut at) = self.at else { return Ok(()) };
        let to = self.now(cx);
        self.pin_check((at, to), cx);
        loop {
            let count = self.next_count(cx.nets).filter(|&time| time <= to);
            let edges = self.next_edges(at, to, cx)?;
            // A count and an edge at one time: the edge captures the count.
            let (time, count, edges) = match (count, edges) {
                (Some(count), Some((time, edges))) if time < count => (time, false, edges),
                (Some(count), Some((time, edges))) if time == count => (time, true, edges),
                (Some(count), _) => (count, true, Vec::new()),
                (None, Some((time, edges))) => (time, false, edges),
                (None, None) => break,
            };
            self.advance(time, cx.nets);
            if count {
                self.counted(cx)?;
            }
            for x in edges {
                self.capture(x);
            }
            at = time;
        }
        self.advance(to, cx.nets);
        Ok(())
    }

    /// See to a count that does something, which has just been counted.
    /// Sections 12.2.3 to 12.2.5.
    /// A count that does something on SMCLK from the DCO before the FLL has
    /// locked is a finding, as its time is not known: see
    /// [`crate::fr2xx::cs`].
    fn counted(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let unknown = self.line().is_some_and(|line| !cx.shared::<S>().known_at(line, cx.time()));
        if unknown {
            cx.report(Finding::unknown_frequency(cx.time(), "Timer_A"));
        }
        if std::mem::take(&mut self.taifg_on_restart) && self.mode() == Mode::Up {
            self.ctl |= ctl::TAIFG;
        }
        if self.tar == 0 {
            self.ctl |= ctl::TAIFG;
        }
        let tar = self.tar;
        let equ: Vec<bool> = self.channels.iter().map(|c| !c.capture() && c.ccr == tar).collect();
        for x in 0..self.channels.len() {
            if !equ[x] && !equ[0] {
                continue;
            }
            if equ[x] {
                let scci = self.cci(x, cx).unwrap_or(false);
                let channel = &mut self.channels[x];
                channel.cctl |= cctl::CCIFG;
                channel.scci = scci;
            }
            let channel = &mut self.channels[x];
            let (equx, equ0) = (equ[x], equ[0]);
            let toggled = !channel.out;
            channel.out = match channel.outmod() {
                2 | 3 | 6 | 7 if equx && equ0 => {
                    return Err(PeripheralFault::Undefined {
                        what: "an output mode that resets or sets OUTx at both TACCRx and \
                               TACCR0, at a count that is both",
                    });
                }
                1 | 3 if equx => true,
                5 | 7 if equx => false,
                2 | 4 | 6 if equx => toggled,
                2 | 3 if equ0 => false,
                6 | 7 if equ0 => true,
                _ => channel.out,
            };
        }
        Ok(())
    }

    // ---- capture ----

    /// The level of block `x`'s input CCI, if the timer knows it.
    fn cci(&self, x: usize, cx: &mut BusCx) -> Option<bool> {
        let channel = &self.channels[x];
        let input = match channel.ccis() {
            0 => &self.inputs[x][0],
            1 => &self.inputs[x][1],
            ccis => return Some(ccis == 3),
        };
        if input.aclk() {
            return aclk_level::<S>(cx);
        }
        let pin = input.pin().filter(|_| input.given::<S>(cx))?;
        let (Pin { net, input }, time) = (pin, cx.time());
        match cx.nets.reading_at(input, time) {
            Level::High => Some(true),
            Level::Low => Some(false),
            Level::Floating => {
                cx.report(Finding::floating_input(net, time, BY));
                None
            }
            _ => {
                cx.report(Finding::unknown_input(net, time, BY));
                None
            }
        }
    }

    /// The input that block `x` captures from, if it does from a pin.
    fn capture_input(&self, x: usize) -> Option<&Input> {
        let channel = &self.channels[x];
        match channel.ccis() {
            ccis @ (0 | 1) if channel.capturing() => Some(&self.inputs[x][usize::from(ccis)]),
            _ => None,
        }
    }

    /// The nets of the pins that the blocks capture from.
    fn capture_nets(&self) -> Vec<NetId> {
        (0..self.channels.len()).filter_map(|x| Some(self.capture_input(x)?.pin()?.net)).collect()
    }

    /// The first time after `from`, up to `to`, at which a capture input has
    /// an edge that its block captures, with the blocks that do.
    fn next_edges(
        &self,
        from: Time,
        to: Time,
        cx: &mut BusCx,
    ) -> Result<Option<(Time, Vec<usize>)>, PeripheralFault> {
        let mut first: Option<(Time, Vec<usize>)> = None;
        for x in 0..self.channels.len() {
            let Some(input) = self.capture_input(x) else { continue };
            if input.aclk() {
                let edge = self.aclk_edge(x, from)?.filter(|&time| time <= to);
                match (&mut first, edge) {
                    (_, None) => {}
                    (Some((at, edges)), Some(time)) if *at == time => edges.push(x),
                    (Some((at, _)), Some(time)) if *at < time => {}
                    (_, Some(time)) => first = Some((time, vec![x])),
                }
                continue;
            }
            let Some(Pin { net, input: reads }) = input.pin() else {
                return Err(PeripheralFault::Unmodelled {
                    what: "a Timer_A capture input that no pin of the package carries, or an \
                           internal signal",
                });
            };
            let window = (Bound::Excluded(from), Bound::Included(to));
            let changes = cx.nets.reading_changes_in(reads, window);
            for Change { time, from: before, to: level } in changes {
                let level = match level {
                    Level::High => true,
                    Level::Low => false,
                    Level::Floating => {
                        cx.report(Finding::floating_input(net, time, BY));
                        continue;
                    }
                    _ => {
                        cx.report(Finding::unknown_input(net, time, BY));
                        continue;
                    }
                };
                let edge = matches!((before, level), (Level::Low, true) | (Level::High, false));
                if !edge || !self.channels[x].captures(level) {
                    continue;
                }
                if !input.given::<S>(cx) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "an edge at a Timer_A capture input whose pin its port has not \
                               given to the timer",
                    });
                }
                match &mut first {
                    Some((at, edges)) if *at == time => edges.push(x),
                    Some((at, _)) if *at < time => {}
                    _ => first = Some((time, vec![x])),
                }
                break;
            }
        }
        Ok(first)
    }

    /// The first edge of ACLK after `from` that block `x`, which captures
    /// ACLK, captures, if ACLK runs. A fall faults unless ACLK has a duty
    /// cycle.
    fn aclk_edge(&self, x: usize, from: Time) -> Result<Option<Time>, PeripheralFault> {
        let (Some(tick), duty) = self.aclk else { return Ok(None) };
        let channel = &self.channels[x];
        let rise = channel.captures(true).then(|| tick.nth_after(from, 1));
        let fall = match (channel.captures(false), duty) {
            (false, _) => None,
            (true, Some(duty)) => Some(tick.fall_after(from, duty)),
            (true, None) => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a Timer_A capture of the falls of ACLK from the VLO or divided, whose \
                           duty cycle SLAS735J does not give",
                });
            }
        };
        Ok(rise.into_iter().chain(fall).min())
    }

    /// The next edge of ACLK that a block captures, after `now`.
    fn next_aclk_edge(&self, now: Time) -> Option<Time> {
        let capturing =
            (0..self.channels.len()).filter(|&x| self.capture_input(x).is_some_and(Input::aclk));
        capturing.filter_map(|x| self.aclk_edge(x, now).ok().flatten()).min()
    }

    /// Take ACLK as the clock module gives it, and have the clock module
    /// signal a change of it while a block captures it, as the timer works
    /// its edges out from it.
    fn aclk_hold(&mut self, cx: &mut BusCx) {
        let who = format!("{}.CCI", self.name);
        let capturing =
            (0..self.channels.len()).any(|x| self.capture_input(x).is_some_and(Input::aclk));
        let line = capturing.then_some(Line::Aclk);
        let shared = cx.shared::<S>();
        self.aclk = (shared.clock(Line::Aclk), shared.aclk_duty());
        if shared.counted_by(&who) != line {
            cx.shared_mut::<S>().follow(&who, line, self.base);
        }
    }

    /// Capture TAR in block `x`'s TACCRx. Section 12.2.4.
    fn capture(&mut self, x: usize) {
        let tar = self.tar;
        let channel = &mut self.channels[x];
        if channel.captured {
            channel.cctl |= cctl::COV;
        }
        channel.ccr = tar;
        channel.captured = true;
        channel.cctl |= cctl::CCIFG;
    }

    // ---- interrupts ----

    /// What TAIV reads: the flag first in priority whose interrupt is
    /// enabled. SLAU144K table 12-9.
    fn taiv(&self) -> u16 {
        let enabled = |c: &Channel| c.cctl & cctl::CCIE != 0 && c.cctl & cctl::CCIFG != 0;
        let block = self.channels.iter().enumerate().skip(1).find(|(_, c)| enabled(c));
        match block {
            Some((x, _)) => 2 * x as u16,
            None if self.ctl & ctl::TAIE != 0 && self.ctl & ctl::TAIFG != 0 => {
                self.family.taiv_taifg()
            }
            None => 0,
        }
    }

    /// Clear the flag that TAIV reads, on an access to it.
    fn taiv_clear(&mut self) -> u16 {
        let taiv = self.taiv();
        match taiv {
            0 => {}
            _ if taiv == self.family.taiv_taifg() => self.ctl &= !ctl::TAIFG,
            _ => self.channels[usize::from(taiv / 2)].cctl &= !cctl::CCIFG,
        }
        taiv
    }

    // ---- access ----

    /// The register at `addr`, and whether the access is a byte's.
    /// The MSP430FR2xx's registers are words, SLAU445I table 13-3.
    fn register(&self, addr: u32, size: Size) -> Result<(Register, bool), PeripheralFault> {
        let byte = match size {
            Size::Half => false,
            Size::Byte if self.family == Family::Fr2xx => {
                return Err(PeripheralFault::Undefined {
                    what: "a byte access to Timer_A, whose registers SLAU445I table 13-3 gives \
                           word access",
                });
            }
            Size::Byte if addr.is_multiple_of(2) => true,
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "a byte access to the odd address of a 16-bit peripheral's register",
                });
            }
        };
        let found = self.registers.iter().find(|&&(at, _)| at == addr);
        found.map(|&(_, register)| (register, byte)).ok_or(PeripheralFault::BadDataAddress { addr })
    }

    /// Check what the registers set up, as a write leaves them.
    fn check(&self) -> Result<(), PeripheralFault> {
        if self.periodic() && self.channels[0].capture() {
            return Err(PeripheralFault::Unmodelled {
                what: "TACCR0 capturing while it sets the period, in up or up/down mode",
            });
        }
        if self.channels.iter().any(|c| c.capture() && c.cctl & cctl::SCS != 0) {
            return Err(PeripheralFault::Unmodelled {
                what: "a Timer_A capture that SCS synchronises to the timer's clock",
            });
        }
        if self.periodic() && self.ccr0() != 0 && self.tar > self.ccr0() {
            return Err(PeripheralFault::Unmodelled {
                what: "Timer_A in up or up/down mode with TAR above TACCR0, which SLAU144K \
                       section 12.2.3.1 restarts from 0 without saying whether that sets TAIFG",
            });
        }
        Ok(())
    }

    /// Write TACTL.
    fn ctl_write(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let changed = (value ^ self.ctl) & (ctl::TASSEL | ctl::ID);
        if self.mode() != Mode::Stop && value & ctl::MC != 0 && changed != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of Timer_A's clock or divider while it counts, which SLAU144K \
                       section 12.2.1 and SLAU445I section 13.2.1.1 say to stop the timer for",
            });
        }
        if self.family == Family::Fr2xx {
            self.fr_ctl_check(value)?;
        }
        if value & ctl::TACLR != 0 {
            self.taifg_on_restart =
                self.family == Family::X2xx && self.mode() == Mode::Stop && self.tar == self.ccr0();
            (self.tar, self.prescale, self.down, self.cleared) = (0, 0, false, true);
        }
        self.ctl = value & !ctl::TACLR;
        self.unsettled = false;
        Ok(())
    }

    /// What SLAU445I leaves unsettled in a write of `value` to TAxCTL: a
    /// switch between modes that count, "first stop the timer", section
    /// 13.2.3, TACLR while the timer counts, section 13.2.7, and a start in
    /// up or up/down mode with TAxCCR0 at or below TAxR, where "one additional
    /// count may occur", sections 13.2.3.1.1 and 13.2.3.4.1.
    fn fr_ctl_check(&self, value: u16) -> Result<(), PeripheralFault> {
        let (old, new) = (self.ctl & ctl::MC, value & ctl::MC);
        if old != 0 && new != 0 && old != new {
            return Err(PeripheralFault::Undefined {
                what: "a switch of Timer_A between modes that count, which SLAU445I section \
                       13.2.3 says to stop the timer for",
            });
        }
        if old != 0 && value & ctl::TACLR != 0 {
            return Err(PeripheralFault::Undefined {
                what: "TACLR while Timer_A counts, which SLAU445I section 13.2.7 says to stop \
                       the timer for",
            });
        }
        let ccr0 = self.ccr0();
        let periodic = matches!(new, ctl::MC_UP | ctl::MC_UP_DOWN);
        let tar = if value & ctl::TACLR != 0 { 0 } else { self.tar };
        if old == 0 && periodic && ccr0 != 0 && ccr0 <= tar {
            return Err(PeripheralFault::Undefined {
                what: "Timer_A started in up or up/down mode with TAxCCR0 at or below TAxR, \
                       where SLAU445I section 13.2.3.1.1 says one additional count may occur",
            });
        }
        Ok(())
    }

    /// Write TAxEX0: TAIDEX, which SLAU445I section 13.2.1.1 says not to
    /// change while the timer counts. Its other bits read 0, table 13-9.
    fn ex0_write(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let taidex = value & 0x0007;
        if self.mode() != Mode::Stop && taidex != self.taidex {
            return Err(PeripheralFault::Undefined {
                what: "a change of TAIDEX while Timer_A counts, which SLAU445I section 13.2.1.1 \
                       says to stop the timer for",
            });
        }
        self.taidex = taidex;
        Ok(())
    }

    /// Write TACCRx of block `x`. SLAU144K sections 12.2.2, 12.2.3.2 and
    /// 12.2.3.6. On the MSP430FR2xx a change of TAxCCR0 while the timer counts
    /// to it "may result in unexpected behaviors", SLAU445I sections
    /// 13.2.3.1.1 and 13.2.3.4.1.
    fn ccr_write(&mut self, x: usize, value: u16) -> Result<(), PeripheralFault> {
        let channel = &self.channels[x];
        let fr2xx = self.family == Family::Fr2xx;
        let counting_to = x == 0 && self.periodic() && self.mode() != Mode::Stop;
        if fr2xx && counting_to && value != channel.ccr {
            return Err(PeripheralFault::Undefined {
                what: "a change of TAxCCR0 while Timer_A counts to it, which SLAU445I section \
                       13.2.3.1.1 says may result in unexpected behaviors",
            });
        }
        let at_ccr = !channel.capture() && self.tar == channel.ccr;
        if !fr2xx && self.mode() != Mode::Stop && at_ccr && value == self.tar.wrapping_add(1) {
            return Err(PeripheralFault::Undefined {
                what: "a write of TAR + 1 to TACCRx in compare mode while TAR = TACCRx, whose \
                       compare SLAZ440K TA12 says is lost",
            });
        }
        if x != 0 || !self.periodic() || self.mode() == Mode::Stop {
            self.channels[x].ccr = value;
            return Ok(());
        }
        let (old, tar) = (self.ccr0(), self.tar);
        if value == old {
            return Ok(());
        }
        if value == 0 {
            self.stopped_by_ccr0 |= old != 0;
        } else if self.stopped_by_ccr0 || old == 0 {
            (self.tar, self.down, self.stopped_by_ccr0) = (0, false, false);
        } else if self.mode() == Mode::UpDown && self.down {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of TACCR0 while Timer_A counts down in up/down mode, which \
                       takes effect at 0",
            });
        } else if value <= tar && value < old {
            return Err(PeripheralFault::Undefined {
                what: "a TACCR0 at or below TAR while Timer_A counts up to it, where SLAU144K \
                       section 12.2.3.2 says one additional count may occur",
            });
        }
        self.channels[x].ccr = value;
        Ok(())
    }

    /// Write TACCTLx of block `x`: a capture if the input switches to a
    /// level that CMx captures at. Sections 12.2.4.1 and 12.2.5.4.
    fn cctl_write(&mut self, x: usize, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (old, new) = (self.channels[x].outmod(), (value & cctl::OUTMOD) >> 5);
        if old != 0 && new != 0 && old & new == 0 {
            return Err(PeripheralFault::Undefined {
                what: "a switch between output modes with no OUTMODx bit set throughout, which \
                       SLAU144K section 12.2.5.4 says can glitch",
            });
        }
        let was_capturing = self.channels[x].capturing();
        let was_aclk = self.capture_input(x).is_some_and(Input::aclk);
        let before = was_capturing.then(|| self.cci(x, cx)).flatten();
        let channel = &mut self.channels[x];
        channel.cctl = value & cctl::WRITTEN;
        if new == 0 {
            channel.out = value & cctl::OUT != 0;
        }
        if !self.channels[x].capturing() {
            return Ok(());
        }
        let after = self.cci(x, cx);
        let unsettled = before.is_some() != after.is_some();
        if was_capturing
            && unsettled
            && (was_aclk || self.capture_input(x).is_some_and(Input::aclk))
        {
            return Err(PeripheralFault::Unmodelled {
                what: "a switch of a capturing Timer_A block to or from ACLK, from the VLO or \
                       divided, whose level SLAS735J does not settle",
            });
        }
        if let (Some(before), Some(after)) = (before, after)
            && before != after
            && self.channels[x].captures(after)
        {
            self.capture(x);
        }
        Ok(())
    }
}

impl<S: Shared> MemoryMapped for Regs<S> {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (register, byte) = self.register(addr, size)?;
        if self.unsettled && matches!(register, Register::Ctl | Register::Iv) {
            return Err(PeripheralFault::Undefined {
                what: "a read of TACTL or TAIV after a watchdog PUC, before a MOV to TACTL \
                       initialises them (SLAZ440K TAB22)",
            });
        }
        self.catch_up(cx)?;
        let value = match register {
            Register::Ctl => self.ctl,
            Register::R => {
                if self.counting() && self.line() == Some(Line::Aclk) {
                    let by = "Timer_A's TAR, while it counts ACLK";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                if self.stopped_by_ccr0 && self.tar != 0 {
                    let by = "Timer_A's TAR, after a write of 0 to TACCR0 stopped it";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                self.tar
            }
            Register::Cctl(x) => {
                let cci = self.cci(x, cx);
                let channel = &self.channels[x];
                let aclk = self.inputs[x].get(usize::from(channel.ccis())).is_some_and(Input::aclk);
                if cci.is_none() && channel.capture() && !aclk {
                    cx.report(Finding::undefined_register(cx.time(), "Timer_A's CCI"));
                }
                let cci = if cci == Some(true) { cctl::CCI } else { 0 };
                let scci = if channel.scci { cctl::SCCI } else { 0 };
                channel.cctl | cci | scci
            }
            Register::Ccr(x) => {
                self.channels[x].captured = false;
                self.channels[x].ccr
            }
            Register::Iv => self.taiv_clear(),
            Register::Ex0 => self.taidex,
        };
        Ok(u32::from(if byte { value & 0xFF } else { value }))
    }

    /// A write that sets up what is not modelled faults, and changes
    /// nothing.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (register, byte) = self.register(addr, size)?;
        if byte {
            return Err(PeripheralFault::Undefined {
                what: "a byte write to a 16-bit peripheral's register, which SLAU144K section \
                       1.4.3 does not settle",
            });
        }
        self.catch_up(cx)?;
        let value = value as u16;
        let mut new = self.clone();
        match register {
            Register::Ctl => new.ctl_write(value)?,
            Register::R => new.tar = value,
            Register::Cctl(x) => new.cctl_write(x, value, cx)?,
            Register::Ccr(x) => new.ccr_write(x, value)?,
            Register::Iv if self.unsettled => {
                return Err(PeripheralFault::Undefined {
                    what: "a write of TAIV after a watchdog PUC, before a MOV to TACTL \
                           initialises it (SLAZ440K TAB22)",
                });
            }
            Register::Iv => {
                new.taiv_clear();
            }
            Register::Ex0 => new.ex0_write(value)?,
        }
        new.check()?;
        if register == Register::Ctl {
            new.follow(cx)?;
        }
        *self = new;
        Ok(())
    }
}

impl<S: Shared> Registers for Regs<S> {
    /// TACCR0's CCIFG requests `ccr0`, and TAIV's flag `taiv`.
    fn interrupts(&self, _: u64) -> u64 {
        let ccr0 = self.channels[0].cctl;
        let ccr0 = ccr0 & cctl::CCIE != 0 && ccr0 & cctl::CCIFG != 0;
        let [first, second] = self.vectors;
        u64::from(ccr0) << first | u64::from(self.taiv() != 0) << second
    }

    /// Entering `ccr0`'s handler clears TACCR0's CCIFG. Section 12.2.6.1.
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        let ccr0 = &mut self.channels[0].cctl;
        if vector != self.vectors[0] || *ccr0 & cctl::CCIFG == 0 {
            return false;
        }
        *ccr0 &= !cctl::CCIFG;
        true
    }

    /// The clock changed, [`CLOCK_CHANGED`], or what decides whether it runs:
    /// count the old one up to now, and go on with the new one. SLAU144K
    /// section 12.2.1 and SLAU445I section 13.2.7 ask for the timer to be
    /// stopped to change its own settings, such as TASSELx, and say nothing
    /// against a change of the clock it selects. So too ACLK, which a block
    /// captures: its edges up to now are captured, and the new ACLK's after.
    fn signal(&mut self, signal: Told, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == CLOCK_CHANGED && self.at.is_some() {
            self.catch_up(cx)?;
            self.follow(cx)?;
            self.aclk_hold(cx);
        }
        Ok(())
    }

    /// The low-power mode may stop the timer's clock: see [`Shared::stops`].
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let mode = mode.unwrap_or(0);
        let stopped = self.line().is_some_and(|line| cx.shared::<S>().stops(line, mode));
        self.mode = mode;
        if stopped == self.stopped {
            return Ok(false);
        }
        self.catch_up(cx)?;
        self.stopped = stopped;
        Ok(true)
    }

    /// The registers are "00h with POR", SLAU144K table 12-3: a PUC leaves
    /// them alone. So too SLAU445I section 13.3, see [`Shared::por`].
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if S::por(cause) {
            self.clone_from(initial);
            return;
        }
        self.through_puc = self.mode() != Mode::Stop;
        self.unsettled |= self.family == Family::X2xx && cause == Reset::Watchdog;
        (self.at, self.mode, self.stopped) = (None, 0, false);
        // The reset has the domain follow MCLK again.
        self.counting = Counting::default();
    }
}

#[cfg(test)]
mod tests;
