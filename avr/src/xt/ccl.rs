//! The configurable custom logic. DS40002204A chapter 28, and DS40002234B
//! chapter 28 for the tinyAVR 2-series.
//!
//! Each of its look-up tables (LUTs) has the bit of TRUTHn that its three
//! inputs select, at once. An input whose level nobody knows makes the output
//! unknown only if the output depends on it. Then it is a finding if it is a
//! pin, and the pin that has the output is driven with a level that nobody
//! knows.
//!
//! # Clocked parts
//!
//! The synchroniser delays the output of the truth table by two flip-flops. The
//! filter has a third, and a fourth that takes a level in once the second and
//! the third agree (figure 28-5). Between two edges of the clock a level comes
//! and goes unseen. The edge detector's pulse lasts one cycle (figure 28-6).
//! With CLKSRC the rising edges of IN\[2\] clock all that in place of CLK_PER.
//!
//! The sequential logic takes what the LUTs have before the edge. Its two
//! latches have no clock. The output of the RS latch is unknown after both S
//! and R were high, the "forbidden state" (table 28-6).
//!
//! # Outputs
//!
//! With OUTEN the pin is an output, whatever DIR says, as "the pin
//! configuration of the PORT I/O Controller is overridden" (section 28.5.3).
//! INVEN applies, as it does to other peripherals' outputs.
//!
//! # Inputs from peripherals
//!
//! TCA0's and the TCBs' waveforms, and the comparators' outputs, are there
//! whether or not they are on their pins: sections 20.5.2, 21.5.2 and 29.5.1
//! have CMPnEN, CCMPEN and OUTEN enable the pin. Microchip's simulator agrees
//! for the timers. A signal of the USART or the SPI that they do not output is
//! unknown.
//!
//! # Sleep
//!
//! In standby mode without RUNSTDBY, a LUT with a filter, an edge detector or
//! the sequential logic has its output "forced to '0'" (section 28.3.4). Power
//! down mode is taken to do the same. With CLKSRC the LUT goes on.
//!
//! # Silicon errata
//!
//! - On every chip, the CCL has to be disabled to change the configuration of a
//!   LUT (DS80000886C section 2.5.3). A change while it is enabled is a
//!   finding, and does nothing.
//! - [`Erratum::CclLink`]: a LUT that another has as its input by LINK needs
//!   OUTEN. Without it that faults.
//! - [`Erratum::CclLatch`]: the D latch does not work. Selecting it faults.
//!
//! # The tinyAVR 2-series
//!
//! It has four LUTs, of which each pair has sequential logic of its own, and an
//! interrupt for the edges of their outputs. LINK is the next LUT, and LUT0 for
//! the last one. A flag is set at the edge of CLK_PER after the change. While
//! the chip sleeps, a LUT whose clocked parts stand still sets none. It has
//! neither of the last two errata, and the first in DS80000902F section 2.4.1.
//! OSC20M and OSCULP32K as the clock of a LUT fault.
//!
//! Not settled, and a fault: what FEEDBACK is without the sequential logic.
// TODO: test on an ATtiny1614 what FEEDBACK is without the sequential logic,
// and whether ENABLE of a LUT can change while the CCL is enabled.

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use super::description::{ModelledRegister, Series};
use super::errata::{Errata, Erratum};
use super::events::{self, Generators, USED};
use super::pins::{Drives, Input, Output, Shared};
use super::slpctrl::Mode;

const LUTCTRLA: u32 = 0;
const LUTCTRLB: u32 = 1;
const LUTCTRLC: u32 = 2;
const LUT_REGISTERS: u32 = 4;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 28.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", 0x00),
    zeroed("SEQCTRL0", 0x01),
    zeroed("LUT0CTRLA", 0x05),
    zeroed("LUT0CTRLB", 0x06),
    zeroed("LUT0CTRLC", 0x07),
    zeroed("TRUTH0", 0x08),
    zeroed("LUT1CTRLA", 0x09),
    zeroed("LUT1CTRLB", 0x0A),
    zeroed("LUT1CTRLC", 0x0B),
    zeroed("TRUTH1", 0x0C),
];

/// Those of the 2-series. DS40002234B section 28.4.
pub const FOUR_LUTS: &[ModelledRegister] = &[
    zeroed("CTRLA", 0x00),
    zeroed("SEQCTRL0", 0x01),
    zeroed("SEQCTRL1", 0x02),
    zeroed("INTCTRL0", 0x05),
    zeroed("INTFLAGS", 0x07),
    zeroed("LUT0CTRLA", 0x08),
    zeroed("LUT0CTRLB", 0x09),
    zeroed("LUT0CTRLC", 0x0A),
    zeroed("TRUTH0", 0x0B),
    zeroed("LUT1CTRLA", 0x0C),
    zeroed("LUT1CTRLB", 0x0D),
    zeroed("LUT1CTRLC", 0x0E),
    zeroed("TRUTH1", 0x0F),
    zeroed("LUT2CTRLA", 0x10),
    zeroed("LUT2CTRLB", 0x11),
    zeroed("LUT2CTRLC", 0x12),
    zeroed("TRUTH2", 0x13),
    zeroed("LUT3CTRLA", 0x14),
    zeroed("LUT3CTRLB", 0x15),
    zeroed("LUT3CTRLC", 0x16),
    zeroed("TRUTH3", 0x17),
];

/// The most LUTs of a chip, and as many pairs of them have sequential logic.
const LUTS: usize = 4;
const PAIRS: usize = LUTS / 2;

/// What a register is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    Ctrla,
    /// SEQCTRL of a pair.
    Seqctrl(usize),
    Intctrl,
    Intflags,
    /// That register of a LUT.
    Lut(usize, u32),
}

impl Place {
    /// The register at `offset` on a chip of `series`.
    fn of(series: Series, offset: u32) -> Option<Place> {
        let lut = |from: u32| {
            let at = offset - from;
            Place::Lut((at / LUT_REGISTERS) as usize, at % LUT_REGISTERS)
        };
        Some(match (series, offset) {
            (_, 0x00) => Place::Ctrla,
            (_, 0x01) => Place::Seqctrl(0),
            (Series::ZeroAndOne, 0x05..=0x0C) => lut(0x05),
            (Series::Two, 0x02) => Place::Seqctrl(1),
            (Series::Two, 0x05) => Place::Intctrl,
            (Series::Two, 0x07) => Place::Intflags,
            (Series::Two, 0x08..=0x17) => lut(0x08),
            _ => return None,
        })
    }
}

/// The bits of CTRLA. Section 28.5.1.
const RUNSTDBY: u8 = 1 << 6;
/// The LUTs have it in the same place.
const ENABLE: u8 = 1 << 0;

/// The values of SEQCTRL0. Section 28.5.2.
const SEQSEL: u8 = 0b1111;
const DISABLE: u8 = 0;
const DFF: u8 = 1;
const JK: u8 = 2;
const LATCH: u8 = 3;
const RS: u8 = 4;

/// The bits of LUTnCTRLA. Section 28.5.3. The registers of the 2-series are
/// kept like this too.
const EDGEDET: u8 = 1 << 7;
const CLKSRC: u8 = 1 << 6;
const FILTSEL: u8 = 0b11 << 4;
const SYNCH: u8 = 1 << 4;
const FILTER: u8 = 2 << 4;
const OUTEN: u8 = 1 << 3;

/// Those of them that are elsewhere on the 2-series, where the source of the
/// clock has three bits. DS40002234B section 28.5.6.
const LATER_OUTEN: u8 = 1 << 6;
const LATER_CLKSRC: u8 = 0b111 << 1;
const LATER_CLKSRC_IN2: u8 = 1 << 1;
const LATER_CLKSRC_OSC20M: u8 = 4 << 1;
const LATER_CLKSRC_OSCULP1K: u8 = 6 << 1;

/// The values of INSELn. Section 28.5.4. Those up to IO are the same on the
/// 2-series.
const MASK: u8 = 0x0;
const FEEDBACK: u8 = 0x1;
const LINK: u8 = 0x2;
const EVENT0: u8 = 0x3;
const EVENT1: u8 = 0x4;
const IO: u8 = 0x5;
const TCD0: u8 = 0x9;
const SPI0: u8 = 0xB;

/// The edges that INTMODE of INTCTRL0 selects, one bit each. DS40002234B
/// section 28.5.4.
const RISING: u8 = 1 << 0;
const FALLING: u8 = 1 << 1;

/// The place of the CCL in [`Shared::clock_users`].
const CLOCK_USER: u8 = 1 << 4;

/// How often what the LUTs give each other may change at once, before they are
/// taken never to settle.
const ROUNDS: usize = 16;

/// What reads the pins, in findings.
const BY: &str = "the configurable custom logic";

/// A level that nobody may know.
type Bit = Option<bool>;

/// The waveform that the input `input` of a LUT of a chip of `series` has with
/// `insel`, by its place in [`events::WAVEFORMS`]. Sections 28.5.4 and 28.5.5,
/// and DS40002234B sections 28.5.7 and 28.5.8.
fn waveform(series: Series, insel: u8, input: usize) -> Option<usize> {
    let wo = ["TCA0.WO0", "TCA0.WO1", "TCA0.WO2"][input];
    let name = match (series, insel) {
        (_, 0x6) => "AC0.OUT",
        (Series::ZeroAndOne, 0x7) => "TCB0.WO",
        (Series::ZeroAndOne, 0x8) | (Series::Two, 0xA) => wo,
        (Series::ZeroAndOne, TCD0) => ["TCD0.WOA", "TCD0.WOB", "TCD0.WOA"][input],
        (Series::ZeroAndOne, 0xA) => ["USART0.XCK", "USART0.TXD", ""][input],
        (Series::ZeroAndOne, SPI0) => ["SPI0.SCK", "SPI0.MOSI", ""][input],
        (Series::ZeroAndOne, 0xC) => "AC1.OUT",
        (Series::ZeroAndOne, 0xD) => "TCB1.WO",
        (Series::ZeroAndOne, 0xE) => "AC2.OUT",
        (Series::Two, 0x8) => ["USART0.TXD", "USART1.TXD", ""][input],
        (Series::Two, 0x9) => ["SPI0.MOSI", "SPI0.MOSI", "SPI0.SCK"][input],
        (Series::Two, 0xC) => ["TCB0.WO", "TCB1.WO", ""][input],
        _ => return None,
    };
    events::waveform(name)
}

/// The bits of LUTnCTRLA of a chip of the 2-series as the others have them.
fn control_of(value: u8) -> Result<u8, PeripheralFault> {
    let clock = match value & LATER_CLKSRC {
        0 => 0,
        LATER_CLKSRC_IN2 => CLKSRC,
        LATER_CLKSRC_OSC20M..=LATER_CLKSRC_OSCULP1K => {
            return Err(PeripheralFault::Unmodelled {
                what: "a LUT with an oscillator as its clock (CCL.LUTnCTRLA.CLKSRC)",
            });
        }
        _ => {
            return Err(PeripheralFault::Undefined {
                what: "a reserved clock of a LUT (CCL.LUTnCTRLA.CLKSRC)",
            });
        }
    };
    let output = if value & LATER_OUTEN != 0 { OUTEN } else { 0 };
    Ok(value & (EDGEDET | FILTSEL | ENABLE) | clock | output)
}

/// The other way around.
fn later_control(ctrla: u8) -> u8 {
    let clock = if ctrla & CLKSRC != 0 { LATER_CLKSRC_IN2 } else { 0 };
    let output = if ctrla & OUTEN != 0 { LATER_OUTEN } else { 0 };
    ctrla & (EDGEDET | FILTSEL | ENABLE) | clock | output
}

/// What a LUT is connected to.
#[derive(Clone, Debug)]
pub struct LutWires {
    /// Its pins.
    pub pins: [Input; 3],
    /// Its two events.
    pub events: [NetId; 2],
    pub output: Output,
}

/// What the CCL is connected to.
#[derive(Clone, Debug)]
pub struct Wires {
    pub series: Series,
    /// Two or four of them.
    pub luts: Vec<LutWires>,
    /// The nets of the waveforms of the peripherals that the chip has, by their
    /// places in [`events::WAVEFORMS`].
    pub waveforms: [Option<NetId>; events::WAVEFORMS.len()],
    /// The registers of the peripherals that have those.
    pub sources: Vec<u16>,
    /// The events of the LUTs.
    pub generators: Generators,
    /// The interrupt, if it has one.
    pub irq: Option<u32>,
}

/// The flip-flops of a LUT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct FlipFlops {
    /// Those of the filter, in a row.
    filter: [Bit; 4],
    /// That of the edge detector.
    edge: Bit,
}

const CLEARED: FlipFlops = FlipFlops { filter: [Some(false); 4], edge: Some(false) };

/// A LUT.
#[derive(Clone, Copy, Debug)]
struct Lut {
    ctrla: u8,
    /// INSEL0 to INSEL2.
    inputs: [u8; 3],
    truth: u8,
    /// What the truth table gives.
    decoded: Bit,
    flip_flops: FlipFlops,
    /// What IN\[2\] was last, once it has been looked at, if it is the clock.
    clock: Option<Bit>,
    /// Which inputs have been reported as having no plain level, one bit each.
    reported: u8,
}

const LUT: Lut = Lut {
    ctrla: 0,
    inputs: [MASK; 3],
    truth: 0,
    decoded: Some(false),
    flip_flops: CLEARED,
    clock: None,
    reported: 0,
};

impl Lut {
    fn has(&self, bits: u8) -> bool {
        self.ctrla & bits != 0
    }

    /// Whether a clock does something for it.
    fn is_clocked(&self) -> bool {
        self.has(FILTSEL)
    }

    /// What it has after the filter.
    fn filtered(&self) -> Bit {
        match self.ctrla & FILTSEL {
            SYNCH => self.flip_flops.filter[1],
            FILTER => self.flip_flops.filter[3],
            _ => self.decoded,
        }
    }

    /// Its output, if it is enabled.
    fn output(&self) -> Bit {
        let level = self.filtered();
        if !self.has(EDGEDET) {
            return level;
        }
        match (level, self.flip_flops.edge) {
            (Some(false), _) | (_, Some(true)) => Some(false),
            (Some(true), Some(false)) => Some(true),
            _ => None,
        }
    }

    /// Its flip-flops after an edge of its clock.
    fn ticked(&self) -> FlipFlops {
        if !self.is_clocked() {
            return self.flip_flops;
        }
        let [first, second, third, fourth] = self.flip_flops.filter;
        let is_steady = second.zip(third).map(|(second, third)| second == third);
        let fourth = match is_steady {
            Some(true) => third,
            Some(false) => fourth,
            None => fourth.filter(|_| third == fourth),
        };
        FlipFlops { filter: [self.decoded, first, second, fourth], edge: self.filtered() }
    }
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    errata: Errata,
    wires: Wires,
    ctrla: u8,
    /// By the pair of LUTs.
    seqctrl: [u8; PAIRS],
    /// Those that the chip has not are never enabled.
    luts: [Lut; LUTS],
    /// The output of the sequential logic of each pair.
    sequential: [Bit; PAIRS],
    /// The last cycle whose edge the clocked parts had.
    clocked: u64,
    /// What each output's pin was told last.
    driven: [Drives; LUTS],
    intctrl: u8,
    /// The edge at which each interrupt flag was set.
    flags: [Option<u64>; LUTS],
    /// The output of each LUT that the interrupt compares with.
    sensed: [Bit; LUTS],
    asleep: Option<u32>,
}

pub type Ccl = Async<Regs>;

/// The CCL at `base`.
pub fn new(base: u16, wires: Wires, errata: Errata) -> Ccl {
    let regs = Regs {
        base: base.into(),
        errata,
        wires,
        ctrla: 0,
        seqctrl: [DISABLE; PAIRS],
        luts: [LUT; LUTS],
        sequential: [Some(false); PAIRS],
        clocked: 0,
        driven: [Drives::default(); LUTS],
        intctrl: 0,
        flags: [None; LUTS],
        sensed: [Some(false); LUTS],
        asleep: None,
    };
    Async::new(regs, behaviour).between_edges()
}

/// Work the outputs out again as an input or the settings change, and at the
/// edges that change a flip-flop.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let is_early = cx.early();
        let now = cx.now();
        let is_busy = cx.access(|regs, bus| regs.run(is_early, bus));
        let mut waits: Vec<Wait<_>> = vec![cx.written()];
        waits.extend(cx.regs(|regs| regs.nets()).into_iter().map(|net| cx.changed(net)));
        if is_busy {
            waits.push(if is_early { cx.edge() } else { cx.until(now + 1) });
        }
        first(waits).await;
    }
}

/// An input whose level is no plain one, and why.
enum Unclear {
    Pin(Level, NetId),
    Fault(PeripheralFault),
    /// Another part has it so, and says why.
    Passed,
}

/// The bit of `truth` that `inputs` select, if they do.
fn decode(truth: u8, inputs: [Bit; 3]) -> Bit {
    let is_possible = |index: &u8| {
        let mut inputs = inputs.iter().enumerate();
        inputs.all(|(at, input)| input.is_none_or(|high| high == (index >> at & 1 != 0)))
    };
    let mut outputs = (0..8).filter(is_possible).map(|index| truth >> index & 1 != 0);
    let output = outputs.next()?;
    outputs.all(|other| other == output).then_some(output)
}

impl Regs {
    fn is_enabled(&self, lut: usize) -> bool {
        self.ctrla & ENABLE != 0 && self.luts[lut].has(ENABLE)
    }

    /// Whether CLK_PER runs for the CCL.
    fn has_clock(&self) -> bool {
        match self.asleep {
            None => true,
            Some(mode) => mode == Mode::Standby.code() && self.ctrla & RUNSTDBY != 0,
        }
    }

    /// Whether the output of `lut` is that of the sequential logic.
    fn is_sequential(&self, lut: usize) -> bool {
        lut.is_multiple_of(2) && self.seqctrl[lut / 2] != DISABLE
    }

    /// Whether the clocked parts of `lut` have CLK_PER.
    fn uses_clock(&self, lut: usize) -> bool {
        let is_clocked = self.luts[lut].is_clocked() || self.is_sequential(lut);
        self.is_enabled(lut) && is_clocked && !self.luts[lut].has(CLKSRC)
    }

    /// Whether the clocked parts of `lut` lack the CLK_PER that they use.
    fn stands_still(&self, lut: usize) -> bool {
        self.uses_clock(lut) && !self.has_clock()
    }

    /// LUTn-OUT.
    fn output(&self, lut: usize) -> Bit {
        if !self.is_enabled(lut) || self.stands_still(lut) {
            return Some(false);
        }
        self.unforced(lut)
    }

    /// LUTn-OUT of an enabled LUT that sleep mode does not force to 0.
    fn unforced(&self, lut: usize) -> Bit {
        if self.is_sequential(lut) {
            return self.sequential[lut / 2];
        }
        self.luts[lut].output()
    }

    /// The nets that the outputs depend on.
    fn nets(&self) -> Vec<NetId> {
        let mut nets = Vec::new();
        for (at, lut) in self.luts.iter().enumerate().filter(|&(at, _)| self.is_enabled(at)) {
            let wires = &self.wires.luts[at];
            for (input, &insel) in lut.inputs.iter().enumerate() {
                match insel {
                    MASK | FEEDBACK | LINK => {}
                    EVENT0 | EVENT1 => nets.push(wires.events[usize::from(insel - EVENT0)]),
                    IO => nets.extend(wires.pins[input].nets()),
                    _ => nets.extend(self.waveform(insel, input)),
                }
            }
        }
        nets
    }

    /// The net of the waveform that `input` has with `insel`.
    fn waveform(&self, insel: u8, input: usize) -> Option<NetId> {
        self.wires.waveforms[waveform(self.wires.series, insel, input)?]
    }

    /// The level that the input `input` of `lut` has.
    fn input(&self, lut: usize, input: usize, cx: &BusCx) -> Result<bool, Unclear> {
        let wires = &self.wires.luts[lut];
        let insel = self.luts[lut].inputs[input];
        let level = match insel {
            MASK => Some(false),
            FEEDBACK if self.seqctrl[lut / 2] == DISABLE => {
                return Err(Unclear::Fault(PeripheralFault::Unmodelled {
                    what: "FEEDBACK without the sequential logic (CCL.LUTnCTRLB or LUTnCTRLC)",
                }));
            }
            FEEDBACK => self.sequential[lut / 2],
            LINK => {
                let other = (lut + 1) % self.wires.luts.len();
                let is_shown = self.luts[other].has(OUTEN) || !self.errata.has(Erratum::CclLink);
                if self.is_enabled(other) && !is_shown {
                    return Err(Unclear::Fault(PeripheralFault::Undefined {
                        what: "a LUT linked to one without OUTEN, which does not work by an \
                               erratum (CCL.LUTnCTRLB or LUTnCTRLC)",
                    }));
                }
                self.output(other)
            }
            EVENT0 | EVENT1 => cx.nets.level(wires.events[usize::from(insel - EVENT0)]).bit(),
            IO => {
                let pin = wires.pins[input].pin(cx.shared::<Shared>()).map_err(Unclear::Fault)?;
                return pin.now(cx.nets).map_err(|level| Unclear::Pin(level, pin.net));
            }
            _ => {
                let net = self.waveform(insel, input).expect("a write of another faults");
                cx.nets.level(net).bit()
            }
        };
        level.ok_or(Unclear::Passed)
    }

    /// Say why `input` of `lut` is `unclear`, once until it has a level again.
    fn unclear_report(&mut self, lut: usize, input: usize, unclear: Unclear, cx: &mut BusCx) {
        let reported = &mut self.luts[lut].reported;
        if std::mem::replace(reported, *reported | 1 << input) >> input & 1 != 0 {
            return;
        }
        match unclear {
            Unclear::Pin(level, net) => {
                let finding = Finding::unclear_input(level, net, cx.moment(), BY);
                cx.report(finding.expect("it is no plain level"));
            }
            Unclear::Fault(fault) => cx.fault(fault),
            Unclear::Passed => {}
        }
    }

    /// Have the outputs follow the inputs, up to now, before the edge that
    /// comes if `is_early`. Whether there is something to do at the next edge.
    fn run(&mut self, is_early: bool, cx: &mut BusCx) -> bool {
        if !is_early && self.clocked < cx.cycle {
            self.clocked = cx.cycle;
            self.tick(self.clocked_now());
        }
        let is_settled = (0..ROUNDS).any(|_| !self.follow(cx));
        if !is_settled {
            cx.fault(PeripheralFault::Undefined {
                what: "a loop through the LUTs that never settles (CCL.LUTnCTRLB or LUTnCTRLC)",
            });
        }
        self.show(cx);
        let (ticked, sequential) = self.ticked(self.clocked_now());
        sequential != self.sequential
            || ticked.iter().zip(&self.luts).any(|(ticked, lut)| *ticked != lut.flip_flops)
    }

    /// The LUTs whose clocked parts have an edge with each of CLK_PER.
    fn clocked_now(&self) -> [bool; LUTS] {
        let has_clock = self.has_clock();
        std::array::from_fn(|lut| has_clock && self.uses_clock(lut))
    }

    /// The flip-flops of the LUTs, and the outputs of the sequential logic,
    /// after an edge of the clocks of the LUTs that `clocked` has.
    fn ticked(&self, clocked: [bool; LUTS]) -> ([FlipFlops; LUTS], [Bit; PAIRS]) {
        let flip_flops = |lut: usize| match clocked[lut] {
            true => self.luts[lut].ticked(),
            false => self.luts[lut].flip_flops,
        };
        let sequential = |pair: usize| match clocked[2 * pair] {
            true => self.sequential_ticked(pair),
            false => self.sequential[pair],
        };
        (std::array::from_fn(flip_flops), std::array::from_fn(sequential))
    }

    /// Have an edge of the clocks of the LUTs that `clocked` has.
    fn tick(&mut self, clocked: [bool; LUTS]) {
        let (flip_flops, sequential) = self.ticked(clocked);
        self.sequential = sequential;
        for (lut, flip_flops) in self.luts.iter_mut().zip(flip_flops) {
            lut.flip_flops = flip_flops;
        }
    }

    /// The outputs of the LUTs of `pair`, for the sequential logic.
    fn pair(&self, pair: usize) -> [Bit; 2] {
        let output = |lut| match self.is_enabled(lut) {
            true => self.luts[lut].output(),
            false => Some(false),
        };
        [2 * pair, 2 * pair + 1].map(output)
    }

    /// The output of the sequential logic of `pair` after an edge of its clock.
    /// Tables 28-3 and 28-4.
    fn sequential_ticked(&self, pair: usize) -> Bit {
        let held = self.sequential[pair];
        match (self.seqctrl[pair], self.pair(pair)) {
            (DFF, [d, Some(true)]) => d,
            (DFF, [d, None]) => held.filter(|_| d == held),
            (JK, [Some(true), Some(true)]) => held.map(|high| !high),
            (JK, [Some(true), Some(false)]) => Some(true),
            (JK, [Some(false), Some(true)]) => Some(false),
            (JK, [None, _] | [_, None]) => None,
            _ => held,
        }
    }

    /// What the sequential logic of `pair` has of the outputs as they are,
    /// which only changes a latch. Tables 28-5 and 28-6.
    fn latched(&self, pair: usize) -> Bit {
        let held = self.sequential[pair];
        match (self.seqctrl[pair], self.pair(pair)) {
            (LATCH, [d, Some(true)]) => d,
            (LATCH, [d, None]) => held.filter(|_| d == held),
            (RS, [Some(true), Some(false)]) => Some(true),
            (RS, [Some(false), Some(true)]) => Some(false),
            (RS, [Some(false), None]) => held.filter(|&high| !high),
            (RS, [None, Some(false)]) => held.filter(|&high| high),
            (RS, [Some(true) | None, _]) => None,
            _ => held,
        }
    }

    /// What the truth table of `lut` gives, and whether its inputs clock it.
    fn look_up(&mut self, lut: usize, cx: &mut BusCx) -> (Bit, bool) {
        let mut inputs = [0, 1, 2].map(|input| self.input(lut, input, cx));
        let mut ticks = false;
        if self.luts[lut].has(CLKSRC) {
            let clock = std::mem::replace(&mut inputs[2], Ok(false));
            ticks = self.clock(lut, clock, cx);
        }
        let levels = std::array::from_fn(|input| inputs[input].as_ref().ok().copied());
        let decoded = decode(self.luts[lut].truth, levels);
        for (input, unclear) in inputs.into_iter().enumerate() {
            match unclear {
                Ok(_) if input == 2 && self.luts[lut].has(CLKSRC) => {}
                Ok(_) => self.luts[lut].reported &= !(1 << input),
                Err(unclear) if decoded.is_none() => self.unclear_report(lut, input, unclear, cx),
                Err(_) => {}
            }
        }
        (decoded, ticks)
    }

    /// Whether IN\[2\], which is `clock`, has a rising edge that clocks `lut`.
    fn clock(&mut self, lut: usize, clock: Result<bool, Unclear>, cx: &mut BusCx) -> bool {
        let level = clock.as_ref().ok().copied();
        match clock {
            Ok(_) => self.luts[lut].reported &= !(1 << 2),
            Err(unclear) => self.unclear_report(lut, 2, unclear, cx),
        }
        let last = self.luts[lut].clock.replace(level);
        if level.is_none() {
            // Whether that is an edge, nobody knows.
            self.luts[lut].flip_flops = FlipFlops { filter: [None; 4], edge: None };
            let pair = lut / 2;
            if lut == 2 * pair && matches!(self.seqctrl[pair], DFF | JK) {
                self.sequential[pair] = None;
            }
        }
        last == Some(Some(false)) && level == Some(true)
    }

    /// Take the inputs in once. Whether that changed anything, as an output may
    /// be an input too.
    fn follow(&mut self, cx: &mut BusCx) -> bool {
        let state =
            |regs: &Regs| (regs.luts.map(|lut| (lut.decoded, lut.flip_flops)), regs.sequential);
        let before = state(self);
        let mut decoded = [Some(false); LUTS];
        let mut ticks = [false; LUTS];
        for lut in 0..LUTS {
            if self.is_enabled(lut) {
                (decoded[lut], ticks[lut]) = self.look_up(lut, cx);
            }
        }
        // The clocks have what was there before.
        self.tick(ticks);
        for (lut, decoded) in self.luts.iter_mut().zip(decoded) {
            lut.decoded = decoded;
        }
        // The latches wait until the tables agree with their inputs.
        if before == state(self) {
            for pair in 0..PAIRS {
                if self.is_enabled(2 * pair) {
                    self.sequential[pair] = self.latched(pair);
                }
            }
        }
        before != state(self)
    }

    /// Give the outputs to their events, their pins and the interrupt.
    fn show(&mut self, cx: &mut BusCx) {
        let mut high = 0;
        for lut in 0..self.wires.luts.len() {
            let output = self.output(lut);
            if output.is_none() && self.wires.generators.used() >> lut & 1 != 0 {
                cx.fault(PeripheralFault::Undefined {
                    what: "an event of a LUT whose output nobody knows (CCL.LUTnOUT)",
                });
            }
            high |= u32::from(output == Some(true)) << lut;
            let drives = if self.is_enabled(lut) && self.luts[lut].has(OUTEN) {
                let is_unknown = output.is_none();
                Drives { value: output, is_output: true, is_unknown, ..Drives::default() }
            } else {
                Drives::default()
            };
            if std::mem::replace(&mut self.driven[lut], drives) != drives {
                self.wires.luts[lut].output.drive(drives, cx);
            }
            if !self.stands_still(lut) {
                self.sense(lut, output, cx);
            }
        }
        self.wires.generators.pass_on(high, cx);
    }

    /// Set the interrupt flag of `lut` if its output, which is `output` now,
    /// has an edge that INTMODE selects. DS40002234B sections 28.5.4 and
    /// 28.5.5.
    fn sense(&mut self, lut: usize, output: Bit, cx: &mut BusCx) {
        let last = std::mem::replace(&mut self.sensed[lut], output);
        let mode = self.intctrl >> (2 * lut) & 0b11;
        if last == output || mode == 0 {
            return;
        }
        let Some(high) = output else {
            cx.fault(PeripheralFault::Undefined {
                what: "an interrupt of a LUT whose output nobody knows (CCL.INTCTRL0)",
            });
            return;
        };
        let selected = if high { RISING } else { FALLING };
        if mode & selected != 0 {
            self.flags[lut].get_or_insert(cx.cycle);
        }
    }

    /// Clear what a disabled LUT has. "When the even LUT is disabled, the latch
    /// is asynchronously cleared" (section 28.3.2.6), and erratum 2.5.3 has the
    /// CCL's ENABLE disable both.
    fn clear(&mut self) {
        for at in 0..LUTS {
            if self.is_enabled(at) {
                continue;
            }
            let Lut { ctrla, inputs, truth, .. } = self.luts[at];
            self.luts[at] = Lut { ctrla, inputs, truth, ..LUT };
            if at.is_multiple_of(2) {
                self.sequential[at / 2] = Some(false);
            }
        }
    }

    /// Refuse a setup that has no defined effect.
    fn check(&self) -> Result<(), PeripheralFault> {
        for lut in (0..LUTS).filter(|&lut| self.is_enabled(lut)).map(|lut| &self.luts[lut]) {
            if lut.has(EDGEDET) && !lut.has(FILTSEL) {
                return Err(PeripheralFault::Undefined {
                    what: "an edge detector without a filter, whose behaviour is unpredictable \
                           (CCL.LUTnCTRLA)",
                });
            }
        }
        Ok(())
    }

    /// Whether the change of a register that ENABLE of `lut` protects does
    /// nothing. Section 28.3.1. "To reconfigure a LUT, the CCL peripheral
    /// must first be disabled" (DS80000886C section 2.5.3).
    fn is_protected(&self, lut: usize, changes: bool, cx: &mut BusCx) -> bool {
        if self.luts[lut].has(ENABLE) {
            return true;
        }
        let is_erratum = changes && self.ctrla & ENABLE != 0;
        if is_erratum {
            let by = "a change of a LUT's configuration while the CCL is enabled";
            cx.report(Finding::erratum(cx.time(), by));
        }
        is_erratum
    }

    /// Write `value` to LUTnCTRLA of `lut`. Its other bits change as ENABLE is
    /// written to 1, but not as that is written to 0.
    fn lut_control(
        &mut self,
        lut: usize,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & FILTSEL == FILTSEL {
            return Err(PeripheralFault::Undefined {
                what: "a reserved filter setting (CCL.LUTnCTRLA.FILTSEL)",
            });
        }
        let old = self.luts[lut].ctrla;
        let value = match self.wires.series {
            Series::ZeroAndOne => value & (EDGEDET | CLKSRC | FILTSEL | OUTEN | ENABLE),
            Series::Two => control_of(value)?,
        };
        let changes = (old ^ value) & !ENABLE != 0;
        let others = if self.is_protected(lut, changes, cx) { old } else { value };
        self.luts[lut].ctrla = others & !ENABLE | value & ENABLE;
        Ok(())
    }

    /// Have the inputs `inputs` of `lut` be what INSELn of `value` select.
    fn select(
        &mut self,
        lut: usize,
        inputs: &[usize],
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let mut selected = self.luts[lut].inputs;
        for (at, &input) in inputs.iter().enumerate() {
            let insel = value >> (4 * at) & 0b1111;
            if insel > IO && self.waveform(insel, input).is_none() {
                return Err(match (insel, input) {
                    (SPI0, 2) if self.wires.series == Series::ZeroAndOne => {
                        PeripheralFault::Unmodelled {
                            what: "SPI0's MISO as an input of a LUT (CCL.LUTnCTRLC)",
                        }
                    }
                    _ => PeripheralFault::Undefined {
                        what: "a reserved input of a LUT (CCL.LUTnCTRLB or LUTnCTRLC)",
                    },
                });
            }
            selected[input] = insel;
        }
        if self.is_protected(lut, selected != self.luts[lut].inputs, cx) {
            return Ok(());
        }
        self.luts[lut].inputs = selected;
        let mut used = 0;
        for lut in &self.luts {
            let waveforms = lut.inputs.iter().enumerate();
            let waveforms =
                waveforms.filter_map(|(input, &insel)| waveform(self.wires.series, insel, input));
            used |= waveforms.fold(0, |used, waveform| used | 1 << waveform);
        }
        for &source in &self.wires.sources {
            cx.peripheral_signal(source.into(), events::heard(used));
        }
        Ok(())
    }

    /// Have the sequential logic of `pair` be what `value` selects.
    fn sequence(&mut self, pair: usize, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match value & SEQSEL {
            LATCH if self.errata.has(Erratum::CclLatch) => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the D latch, which does not work by an erratum (CCL.SEQCTRL0.SEQSEL),",
                });
            }
            value if value > RS => {
                return Err(PeripheralFault::Undefined {
                    what: "a reserved sequential logic (CCL.SEQCTRLn.SEQSEL)",
                });
            }
            value => {
                if !self.is_protected(2 * pair, value != self.seqctrl[pair], cx) {
                    self.seqctrl[pair] = value;
                }
            }
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let place = Place::of(self.wires.series, addr - self.base);
        let value = match place.ok_or(PeripheralFault::BadDataAddress { addr })? {
            Place::Ctrla => self.ctrla,
            Place::Seqctrl(pair) => self.seqctrl[pair],
            Place::Intctrl => self.intctrl,
            Place::Intflags => {
                let flags = self.flags.iter().enumerate();
                flags.map(|(lut, flag)| u8::from(flag.is_some()) << lut).sum()
            }
            Place::Lut(lut, register) => {
                let Lut { ctrla, inputs, truth, .. } = self.luts[lut];
                match register {
                    LUTCTRLA if self.wires.series == Series::Two => later_control(ctrla),
                    LUTCTRLA => ctrla,
                    LUTCTRLB => inputs[0] | inputs[1] << 4,
                    LUTCTRLC => inputs[2],
                    _ => truth,
                }
            }
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        let place = Place::of(self.wires.series, addr - self.base);
        match place.ok_or(PeripheralFault::BadDataAddress { addr })? {
            Place::Ctrla => self.ctrla = value & (RUNSTDBY | ENABLE),
            Place::Seqctrl(pair) => self.sequence(pair, value, cx)?,
            Place::Intctrl => self.intctrl = value,
            Place::Intflags => {
                for (_, flag) in
                    self.flags.iter_mut().enumerate().filter(|(lut, _)| value >> lut & 1 != 0)
                {
                    *flag = None;
                }
            }
            Place::Lut(lut, LUTCTRLA) => self.lut_control(lut, value, cx)?,
            Place::Lut(lut, LUTCTRLB) => self.select(lut, &[0, 1], value, cx)?,
            Place::Lut(lut, LUTCTRLC) => self.select(lut, &[2], value & 0b1111, cx)?,
            Place::Lut(lut, _) => {
                if !self.is_protected(lut, value != self.luts[lut].truth, cx) {
                    self.luts[lut].truth = value;
                }
            }
        }
        self.clear();
        self.check()
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let is_due = self.flags.iter().enumerate().any(|(lut, flag)| {
            let is_enabled = self.intctrl >> (2 * lut) & 0b11 != 0;
            is_enabled && flag.is_some_and(|set| cycle > set)
        });
        self.wires.irq.map_or(0, |irq| u64::from(is_due) << irq)
    }

    /// Which of its events a channel has, or that a port has another setup.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal.number == USED {
            self.wires.generators.use_only(signal);
        }
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.asleep = mode;
        let is_kept = mode.is_some() && self.has_clock();
        let uses = is_kept && (0..LUTS).any(|lut| self.uses_clock(lut));
        let users = cx.shared::<Shared>().clock_users;
        let new = if uses { users | CLOCK_USER } else { users & !CLOCK_USER };
        if new != users {
            cx.shared_mut::<Shared>().clock_users = new;
        }
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.wires.generators.drive(0, cx);
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
