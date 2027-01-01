//! EXTI, the extended interrupt and event controller: PY32F030 Reference Manual
//! V1.6 sections 12.2 and 12.3.
//!
//! Lines 0 to 15 turn edges on GPIO pins into interrupts. An async peripheral
//! (see [`microsim_core::peripheral::task`]): the registers are [`Regs`], and
//! the function wakes when the pin of a line that can raise an interrupt
//! changes.
//!
//! Lines 0 to 8 select their pin's port in EXTI_EXTICRx, and lines 9 to 15 are
//! on port A (figure 12-2). A line sees its pin's input, which analog mode
//! switches off (section 9.3.12). A floating or unknown input reads as low, and
//! is a finding. An edge that EXTI_RTSR or EXTI_FTSR selects sets the line's
//! bit in EXTI_PR, one for both edges, but only while EXTI_IMR unmasks the line
//! (section 12.2.4). While EXTI_EMR unmasks it, the edge sends the core an
//! event too, which ends WFE and leaves nothing to clear. Setting a bit of
//! EXTI_SWIER is a rising edge on its line, whatever EXTI_RTSR says (section
//! 12.3.3). Writing 1 to a bit of EXTI_PR clears it.
//!
//! An edge sets the pending bit, and sends the event, at the first HCLK edge
//! after it, and a pending bit requests the interrupt from the edge after that.
//! Line 16 requests PVD, lines 17 and 18 the interrupt that the comparators
//! share with the ADC, and the others EXTI0_1, EXTI2_3 and EXTI4_15 (section
//! 12.1.3).
//!
//! Lines 17 and 18 see the outputs of the comparators (section 15.3.9, see
//! [`crate::comp`]), and line 16 that of the voltage detector (section 5.4.2,
//! see [`crate::pwr`]). Lines 19 and 29 are direct.
//! Their bits of EXTI_IMR matter only in Stop mode, which the RTC or the LPTIM
//! ends through them. Their bits of EXTI_EMR have the peripheral's interrupt
//! request send an event as it rises: "Fixed rising edge trigger" (section
//! 12.2.1). A bit set in EXTI_PR keeps the chip out of Stop mode (section
//! 12.2.4), which the model refuses.
//!
//! The PY32F002B has lines 0 to 7 on the pins of ports A to C, 17, 18 and 29
//! (PY32F002B Reference Manual V1.0 section 11.2.6).
//!
//! On the PY32F040 every line on a pin selects among the ports A, B, C and F,
//! in four registers (PY32F040 Reference Manual V0.2 sections 12.3.5 to
//! 12.3.8). Its registers have a bit for a configurable line 20, which section
//! 12.2.6 reserves. The model refuses it. On the PY32F07x the line is on COMP3
//! (PY32F07X Reference Manual V0.2 section 13.2.6).
//!
//! On the PY32F031 the lines 0 to 11 select among the ports A, B and F and the
//! others between A and B, in four registers (PY32F031 Reference Manual V0.6
//! sections 12.3.5 to 12.3.8).
//!
//! On the PY32F032 lines 9 to 15 are on port A alone, and the RTC, the I2C, the
//! LPUART and the LPTIM have the direct lines 20, 22, 24 and 27, whose events
//! are unmasked after reset too. Its registers are closer together, and
//! EXTI_IOSEL1 and EXTI_IOSEL2 have the ports of eight lines each (PY32F032
//! Reference Manual (Chinese) V0.3 sections 12.2.7 and 12.3).
//!
//! On the PY32L090 every line on a pin selects among the ports A, B, C and D,
//! of which the last has 14 pins, and the direct lines are 20 to 25 and 27 to
//! 29, for the RTC, the tamper unit, both I2Cs, both LPUARTs, both LPTIMs and
//! the IWDG (PY32L090 Reference Manual (Chinese) V0.2 sections 10.2.7 and
//! 10.3). EXTI_IMR's and EXTI_EMR's reset value has bit 26 too, which is on
//! nothing.
//!
//! Not modelled, and a fault when selected: reserved ports, and a line on a pin
//! that the option bytes or a crystal take.
// TODO: measure on hardware: how many HCLK cycles the edge detection and
// synchronisation take, whether an edge reaches EXTI when its pin leaves analog
// mode or when EXTI_EXTICRx moves a line to a pin at another level (the model:
// no), and whether a pending bit still requests the interrupt after its line is
// masked again (the model: it does), and what the reserved bit 19 of EXTI_RTSR,
// EXTI_FTSR and EXTI_PR reads and does (the model: 0, and nothing), and whether
// a direct line sends an event as EXTI_EMR unmasks it while the request is
// there already (the model: no).

use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Change, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::exti::{Seen, Source};
use microsim_stm32::rcc::lanes;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, PortInputs, Shared,
};

use crate::comp;

pub mod reg {
    pub const RTSR: u32 = 0x00;
    pub const FTSR: u32 = 0x04;
    pub const SWIER: u32 = 0x08;
    pub const PR: u32 = 0x0C;
    pub const EXTICR1: u32 = 0x60;
    pub const EXTICR2: u32 = 0x64;
    pub const EXTICR3: u32 = 0x68;
    /// The PY32F040's. Not in the PY32F030's manual, but Puya's HAL accesses it
    /// for lines 12 to 15.
    pub const EXTICR4: u32 = 0x6C;
    pub const IMR: u32 = 0x80;
    pub const EMR: u32 = 0x84;
    /// The PY32F032's.
    pub const IOSEL1: u32 = 0x10;
    pub const IOSEL2: u32 = 0x14;
    pub const F032_IMR: u32 = 0x18;
    pub const F032_EMR: u32 = 0x1C;
}

/// The configurable lines, 0 to 18, one bit each.
const LINES: u32 = 0x7_FFFF;
/// The RTC's line. It is direct, so its bit is reserved in the registers of the
/// configurable lines (sections 12.3.1 to 12.3.4), but Puya's HAL sets it in
/// EXTI_RTSR and EXTI_PR for every alarm interrupt. The model ignores it there.
const RTC_LINE: u32 = 1 << 19;
/// The lines on GPIO pins.
const PINS: usize = 16;
/// The lines on the outputs of the voltage detector and of COMP1 to COMP3, one
/// bit each.
const OUTPUTS: u32 = 0b1_0111 << PINS;
/// The configurable lines are below this one.
const CONFIGURABLE: usize = 21;
/// The line of COMP3.
const COMP3_LINE: usize = 20;
/// EXTI_IMR's reset value, with the direct lines 19 and 29 unmasked.
const IMR_RESET: u32 = 1 << 29 | 1 << 19;

/// The lines of each interrupt, in the order of the description's. The
/// PY32F002A and the PY32F002B lack the first.
const GROUPS: [u32; 5] = [1 << 16, 0b11, 0b1100, 0xFFF0, 0b1011 << 17];

/// The bits of EXTI_EXTICR1 to EXTI_EXTICR4: two for lines 0 to 4, which port F
/// has too, and one for lines 5 to 8.
const EXTICR_BITS: [u32; 4] = [0x0303_0303, 0x0101_0103, 0x1, 0];

/// What EXTI of a chip of the series has of its own.
#[derive(Clone, Copy)]
struct Traits {
    /// The configurable lines, one bit each.
    lines: u32,
    /// The bits that the registers of the configurable lines take and ignore.
    ignored: u32,
    /// The direct lines, whose interrupts are unmasked after reset.
    direct: u32,
    /// EXTI_EMR after reset.
    emr: u32,
    /// The registers are where the PY32F032 has them, with EXTI_IOSELx in place
    /// of EXTI_EXTICRx.
    has_iosel: bool,
    /// The ports by EXTI_EXTICRx's values, and the bits of the four registers.
    ports: &'static [char],
    exticr_bits: [u32; 4],
    /// The lines that the last of four ports has a pin for, one bit each.
    fourth_port: u32,
}

const F030: Traits = Traits {
    lines: LINES,
    ignored: RTC_LINE,
    direct: IMR_RESET,
    emr: 0,
    has_iosel: false,
    ports: &['A', 'B', 'F'],
    exticr_bits: EXTICR_BITS,
    fourth_port: 0,
};

/// PY32F040 Reference Manual V0.2 sections 12.2.6 and 12.3.
const F040: Traits = Traits {
    ports: &['A', 'B', 'C', 'F'],
    exticr_bits: [0x0303_0303; 4],
    fourth_port: 0x3FF,
    ..F030
};

/// PY32F031 Reference Manual V0.6 sections 12.2.6 and 12.3. Port F has pins 0
/// to 11.
const F031: Traits =
    Traits { exticr_bits: [0x0303_0303, 0x0303_0303, 0x0303_0303, 0x0101_0101], ..F030 };

/// PY32F002B Reference Manual V1.0 sections 11.2.6 and 11.3: lines 0 to 7 are
/// on pins, of which port C has two, and 17 and 18 on the comparators. The
/// LPTIM's line 29 is direct.
const F002B: Traits = Traits {
    lines: 0b11 << 17 | 0xFF,
    ignored: 0,
    direct: 1 << 29,
    ports: &['A', 'B', 'C'],
    exticr_bits: [0x0101_0303, 0x0101_0101, 0, 0],
    ..F030
};

/// PY32F032 Reference Manual (Chinese) V0.3 sections 12.2.7 and 12.3. The ports
/// of the lines on pins are the PY32F030's.
const F032: Traits = Traits {
    ignored: 0,
    direct: F032_DIRECT,
    emr: F032_DIRECT,
    has_iosel: true,
    // Line 4 has port F there, and so it does here.
    ..F030
};
const F032_DIRECT: u32 = F032_RTC_LINE | 1 << 22 | 1 << 24 | 1 << 27;
const F032_RTC_LINE: u32 = 1 << 20;

/// PY32L090 Reference Manual (Chinese) V0.2 sections 10.2.7 and 10.3.
const L090: Traits = Traits {
    direct: L090_DIRECT,
    emr: L090_DIRECT,
    ports: &['A', 'B', 'C', 'D'],
    exticr_bits: [0x0303_0303; 4],
    fourth_port: 0x3FFF,
    ..F032
};
const L090_DIRECT: u32 = 0x3FF << 20;

/// The number of the RTC's line on `chip`.
pub(crate) fn rtc_line(chip: &Description) -> u32 {
    let exti = chip.peripheral("EXTI").expect("a chip has an EXTI");
    let has_iosel = ["IOSEL1", "IOSELR1"].iter().any(|name| exti.register(name).is_some());
    let line = if has_iosel { F032_RTC_LINE } else { RTC_LINE };
    line.trailing_zeros()
}

/// Who reports an unclear input.
const BY: &str = "an EXTI line";

/// The registers of EXTI. EXTI_PR's reset value is "undefined" in the manual,
/// and each of its bits' 0.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RTSR", offset: reg::RTSR, reset: Some(0) },
    ModelledRegister { name: "FTSR", offset: reg::FTSR, reset: Some(0) },
    ModelledRegister { name: "SWIER", offset: reg::SWIER, reset: Some(0) },
    ModelledRegister { name: "PR", offset: reg::PR, reset: None },
    ModelledRegister { name: "EXTICR1", offset: reg::EXTICR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR2", offset: reg::EXTICR2, reset: Some(0) },
    ModelledRegister { name: "EXTICR3", offset: reg::EXTICR3, reset: Some(0) },
    ModelledRegister { name: "IMR", offset: reg::IMR, reset: Some(IMR_RESET) },
    ModelledRegister { name: "EMR", offset: reg::EMR, reset: Some(0) },
];

/// The registers of EXTI on the PY32F040: PY32F040 Reference Manual V0.2
/// section 12.3.
pub const F040_REGISTERS: &[ModelledRegister] = &{
    let mut registers = [REGISTERS[0]; REGISTERS.len() + 1];
    let (mut index, added) = (0, REGISTERS.len());
    while index < added {
        registers[index] = REGISTERS[index];
        index += 1;
    }
    registers[added] = ModelledRegister { name: "EXTICR4", offset: reg::EXTICR4, reset: Some(0) };
    registers
};

/// The registers of EXTI on the PY32F002B: PY32F002B Reference Manual V1.0
/// section 11.3.
pub const F002B_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RTSR", offset: reg::RTSR, reset: Some(0) },
    ModelledRegister { name: "FTSR", offset: reg::FTSR, reset: Some(0) },
    ModelledRegister { name: "SWIER", offset: reg::SWIER, reset: Some(0) },
    ModelledRegister { name: "PR", offset: reg::PR, reset: Some(0) },
    ModelledRegister { name: "EXTICR1", offset: reg::EXTICR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR2", offset: reg::EXTICR2, reset: Some(0) },
    ModelledRegister { name: "IMR", offset: reg::IMR, reset: Some(F002B.direct) },
    ModelledRegister { name: "EMR", offset: reg::EMR, reset: Some(0) },
];

/// The registers of EXTI on the PY32F032: PY32F032 Reference Manual (Chinese)
/// V0.3 section 12.3.
pub const F032_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RTSR", offset: reg::RTSR, reset: Some(0) },
    ModelledRegister { name: "FTSR", offset: reg::FTSR, reset: Some(0) },
    ModelledRegister { name: "SWIER", offset: reg::SWIER, reset: Some(0) },
    ModelledRegister { name: "PR", offset: reg::PR, reset: Some(0) },
    ModelledRegister { name: "IOSEL1", offset: reg::IOSEL1, reset: Some(0) },
    ModelledRegister { name: "IOSEL2", offset: reg::IOSEL2, reset: Some(0) },
    ModelledRegister { name: "IMR", offset: reg::F032_IMR, reset: Some(F032.direct) },
    ModelledRegister { name: "EMR", offset: reg::F032_EMR, reset: Some(F032.emr) },
];

/// The registers of EXTI on the PY32L090: PY32L090 Reference Manual (Chinese)
/// V0.2 section 10.3. EXTI_PR's reset value is "undefined", and each of its
/// bits' 0.
pub const L090_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RTSR", offset: reg::RTSR, reset: Some(0) },
    ModelledRegister { name: "FTSR", offset: reg::FTSR, reset: Some(0) },
    ModelledRegister { name: "SWIER", offset: reg::SWIER, reset: Some(0) },
    ModelledRegister { name: "PR", offset: reg::PR, reset: None },
    ModelledRegister { name: "IOSELR1", offset: reg::IOSEL1, reset: Some(0) },
    ModelledRegister { name: "IOSELR2", offset: reg::IOSEL2, reset: Some(0) },
    ModelledRegister { name: "IMR", offset: reg::F032_IMR, reset: Some(L090.direct) },
    ModelledRegister { name: "EMR", offset: reg::F032_EMR, reset: Some(L090.emr) },
];

/// Add EXTI.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(F030, description, cx);
}

/// Add the PY32F040's EXTI, or the PY32F07x's, which has a line for COMP3.
pub fn f040_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let third = u32::from(chip.peripheral("COMP3").is_some()) << COMP3_LINE;
    add_with(Traits { lines: F040.lines | third, ..F040 }, description, cx);
}

/// Add the PY32F031's EXTI.
pub fn f031_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(F031, description, cx);
}

/// The comparators of the PY32F032 have outputs of their own for EXTI.
const F032_COMPARATORS: [&str; 3] = [comp::interrupt_of(0), comp::interrupt_of(1), "COMP3_OUT"];

/// Add the PY32F032's EXTI.
pub fn f032_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_on(F032, F032_COMPARATORS, description, cx);
}

/// Add the PY32L090's EXTI.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_on(L090, F032_COMPARATORS, description, cx);
}

/// Add the PY32F002B's EXTI, with the registers that [`crate::f002b`] takes
/// away.
pub(crate) fn f002b_add(description: &PeripheralDescription, cx: &mut Context) {
    add_with(F002B, description, cx);
}

fn add_with(traits: Traits, description: &PeripheralDescription, cx: &mut Context) {
    add_on(traits, ["COMP1_OUT", "COMP2_OUT", "COMP3_OUT"], description, cx);
}

/// Add an EXTI with the outputs `comparators`.
fn add_on(
    traits: Traits,
    [first, second, third]: [&str; 3],
    description: &PeripheralDescription,
    cx: &mut Context,
) {
    let irqs = description.interrupts.as_slice();
    let groups = &GROUPS[GROUPS.len() - irqs.len()..];
    let irqs = iter::zip(groups, irqs).map(|(&group, &irq)| (group, irq)).collect();
    let last = description.base + description.size - 1;
    let outputs = ["PVD_OUT", first, second, third].map(|signal| cx.signal(signal));
    let regs = Regs::new(traits, description, irqs, outputs);
    (cx.shared.exti_lines, cx.shared.exti_events) = (traits.direct, traits.emr);
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up, and again when a watched pin changes, when a pending bit's request
/// becomes visible, and after a write.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (watched, wake) = cx.access(|regs, bus| {
            regs.catch_up(bus);
            (regs.watched(bus.shared::<Shared>()), regs.next_wake(bus.cycle))
        });
        let changes = watched.into_iter().map(|net| cx.changed(net));
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle))).chain(changes))
            .await;
    }
}

/// The numbers of the lines in `lines`, one bit each.
fn each(lines: u32) -> impl Iterator<Item = usize> {
    (0..32).filter(move |line| lines >> line & 1 != 0)
}

/// The four nibbles of `half` with a byte each, as EXTI_EXTICRx has the fields
/// of EXTI_IOSELx, and back.
fn bytes(half: u32) -> u32 {
    (0..4).fold(0, |word, lane| word | (half >> (4 * lane) & 0xF) << (8 * lane))
}
fn nibbles(word: u32) -> u32 {
    (0..4).fold(0, |half, lane| half | (word >> (8 * lane) & 0xF) << (4 * lane))
}

/// The registers and the pending edges.
#[derive(Clone)]
pub struct Regs {
    traits: Traits,
    base: u32,
    names: Names,
    /// The lines of each interrupt, one bit each, and its number.
    irqs: Vec<(u32, u32)>,
    /// What lines 16 to 18 and line 20 are on.
    outputs: [NetId; 4],
    rtsr: u32,
    ftsr: u32,
    pr: u32,
    exticr: [u32; 4],
    imr: u32,
    emr: u32,
    /// The pins' changes up to this time have been looked at.
    seen: Time,
    /// What each line that can raise an interrupt has seen by then.
    last: [Option<Seen>; CONFIGURABLE],
    /// Edges found but not yet synchronised: the cycle at which each sets its
    /// pending bit, and its line.
    arriving: Vec<(u64, usize)>,
    /// The cycle at which each configurable line last became pending.
    raised_at: [u64; CONFIGURABLE],
}

impl Regs {
    fn new(
        traits: Traits,
        description: &PeripheralDescription,
        irqs: Vec<(u32, u32)>,
        outputs: [NetId; 4],
    ) -> Self {
        Regs {
            traits,
            base: description.base,
            names: Names::new(description),
            irqs,
            outputs,
            rtsr: 0,
            ftsr: 0,
            pr: 0,
            exticr: [0; 4],
            imr: traits.direct,
            emr: traits.emr,
            seen: Time::ZERO,
            last: [None; CONFIGURABLE],
            arriving: Vec::new(),
            raised_at: [0; CONFIGURABLE],
        }
    }

    /// The lines on pins and [`OUTPUTS`] that can set a pending bit or send an
    /// event: an edge selected, and the interrupt or the event unmasked.
    fn active(&self) -> u32 {
        (self.rtsr | self.ftsr) & (self.imr | self.emr) & (((1 << PINS) - 1) | OUTPUTS)
    }

    /// What `line` is on.
    fn source(&self, line: usize, shared: &Shared) -> Source {
        if line < PINS {
            Source::Pin(self.port(line, shared).pins[line])
        } else {
            let index = if line == COMP3_LINE { 3 } else { line - PINS };
            Source::Signal(self.outputs[index])
        }
    }

    /// Whether `line` is on a pin in analog mode, which it does not see.
    fn is_analog(&self, line: usize, shared: &Shared) -> bool {
        line < PINS && self.port(line, shared).analog >> line & 1 != 0
    }

    /// The inputs of the port that `line` is on, one of the lines on pins.
    fn port<'a>(&self, line: usize, shared: &'a Shared) -> &'a PortInputs {
        // Reserved values are refused on writing.
        let port = self.exticr[line / 4] >> (8 * (line % 4)) & 0b11;
        &shared.inputs[&self.traits.ports[port as usize]]
    }

    /// The nets of the active lines.
    fn watched(&self, shared: &Shared) -> Vec<NetId> {
        each(self.active()).map(|line| self.source(line, shared).net()).collect()
    }

    /// Look at the active lines' nets up to `cx.cycle`, and set the pending
    /// bits that are due.
    fn catch_up(&mut self, cx: &mut BusCx) {
        let mut findings = Vec::new();
        let until = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        let last = std::mem::take(&mut self.last);
        for line in each(self.active()) {
            if self.is_analog(line, shared) {
                continue;
            }
            let source = self.source(line, shared);
            let net = source.net();
            let (changes, seen) = Seen::changes(last[line], cx.nets, source, self.seen, until);
            self.last[line] = Some(seen);
            for Change { time, from, to } in changes {
                findings.extend(Finding::unclear_input(to, net, time, BY));
                let [was_high, high] = [from, to].map(|level| level == Level::High);
                let selected = if high { self.rtsr } else { self.ftsr };
                if high != was_high && selected >> line & 1 != 0 {
                    let at = cx.clock.edge_at_or_after(time + Time::from_ps(1));
                    self.arriving.push((at, line));
                }
            }
        }
        self.seen = until;
        for finding in findings {
            cx.report(finding);
        }
        // The edges synchronised by now take effect.
        let (due, later) = self.arriving.drain(..).partition(|&(at, _)| at <= cx.cycle);
        self.arriving = later;
        for (at, line) in due {
            self.trigger(line, at, cx);
        }
    }

    /// Set the pending bit of `line` at `cycle`, and send the core an event, as
    /// far as the masks allow.
    fn trigger(&mut self, line: usize, cycle: u64, cx: &mut BusCx) {
        if self.emr >> line & 1 != 0 {
            cx.event_send();
        }
        if self.imr >> line & 1 == 0 {
            return;
        }
        if self.pr >> line & 1 == 0 {
            self.raised_at[line] = cycle;
        }
        self.pr |= 1 << line;
    }

    /// The next cycle after `cycle` at which an edge sets its pending bit, or
    /// at which the interrupts can change without an access.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let raised = each(self.pr).map(|line| self.raised_at[line]);
        let visible = raised.filter(|&at| at >= cycle).map(|at| at + 1);
        self.arriving.iter().map(|&(at, _)| at).chain(visible).min()
    }

    /// Check that no active line is on a pin that something else takes, and
    /// report the newly active lines whose pin is unclear now.
    fn lines_check(&self, was_active: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let mut findings = Vec::new();
        for line in each(self.active()) {
            if line < PINS
                && let Some(taken) = self.port(line, shared).reserved[line]
            {
                return Err(PeripheralFault::Unmodelled { what: taken.exti() });
            }
            if was_active >> line & 1 == 0 && !self.is_analog(line, shared) {
                let source = self.source(line, shared);
                let time = cx.clock.time_of_edge(cx.cycle);
                let level = source.level_at(cx.nets, time);
                findings.extend(Finding::unclear_input(level, source.net(), time, BY));
            }
        }
        for finding in findings {
            cx.report(finding);
        }
        Ok(())
    }

    /// Where the other chips have the register that is at `offset` on the
    /// PY32F032, or `offset` on them.
    fn place(&self, offset: u32) -> Result<u32, PeripheralFault> {
        match (offset, self.traits.has_iosel) {
            (..=reg::PR, _) | (reg::IOSEL1 | reg::IOSEL2, true) | (reg::EXTICR1.., false) => {
                Ok(offset)
            }
            (reg::F032_IMR, true) => Ok(reg::IMR),
            (reg::F032_EMR, true) => Ok(reg::EMR),
            _ => Err(self.names.no_model(offset)),
        }
    }

    /// Write the bits under `mask` of EXTI_EXTICR1, `index` 0, to EXTI_EXTICR4.
    fn exticr_write(&mut self, index: usize, value: u32, mask: u32) -> Result<(), PeripheralFault> {
        let what = "a reserved port or bit of EXTI_EXTICRx or EXTI_IOSELx";
        let Traits { exticr_bits, fourth_port, .. } = self.traits;
        let fourth = (0..4).filter(|lane| value >> (8 * lane) & 0b11 == 0b11);
        let fourth = fourth.fold(0, |lines, lane| lines | 1 << (4 * index + lane));
        if value & !exticr_bits[index] != 0 || fourth & !fourth_port != 0 {
            return Err(PeripheralFault::Unmodelled { what });
        }
        self.exticr[index] = self.exticr[index] & !mask | value;
        Ok(())
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match self.place(offset)? {
            reg::IOSEL1 | reg::IOSEL2 => {
                let first = ((offset - reg::IOSEL1) / 2) as usize;
                nibbles(self.exticr[first]) | nibbles(self.exticr[first + 1]) << 16
            }
            reg::RTSR => self.rtsr,
            reg::FTSR => self.ftsr,
            // Section 12.3.3: "a read returns 0 (after hardware clearing)".
            reg::SWIER => 0,
            reg::PR => self.pr,
            reg::EXTICR1 | reg::EXTICR2 | reg::EXTICR3 | reg::EXTICR4 => {
                self.exticr[((offset - reg::EXTICR1) / 4) as usize]
            }
            reg::IMR => self.imr,
            reg::EMR => self.emr,
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// Write the bits under `mask` of the register at `offset`.
    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        mask: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let only = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        let Traits { lines, ignored, direct, exticr_bits, .. } = self.traits;
        let was_active = self.active();
        let old = (self.rtsr, self.ftsr, self.exticr, self.imr, self.emr);
        match self.place(offset)? {
            reg::RTSR => {
                only(lines | ignored, "a reserved bit of EXTI_RTSR")?;
                self.rtsr = self.rtsr & !mask | value & lines;
            }
            reg::FTSR => {
                only(lines | ignored, "a reserved bit of EXTI_FTSR")?;
                self.ftsr = self.ftsr & !mask | value & lines;
            }
            reg::SWIER => {
                only(lines, "a reserved bit of EXTI_SWIER")?;
                for line in each(value) {
                    self.trigger(line, cx.cycle, cx);
                }
            }
            reg::PR => {
                only(lines | ignored, "a reserved bit of EXTI_PR")?;
                self.pr &= !value;
            }
            reg::EXTICR4 if exticr_bits[3] == 0 => {
                only(0, "a port other than A for EXTI lines 12 to 15")?;
            }
            reg::EXTICR1 | reg::EXTICR2 | reg::EXTICR3 | reg::EXTICR4 => {
                self.exticr_write(((offset - reg::EXTICR1) / 4) as usize, value, mask)?;
            }
            reg::IOSEL1 | reg::IOSEL2 => {
                let first = ((offset - reg::IOSEL1) / 2) as usize;
                for half in [0, 1] {
                    let [value, mask] = [value, mask].map(|word| bytes(word >> (16 * half)));
                    self.exticr_write(first + half, value, mask)?;
                }
            }
            reg::IMR => {
                only(lines | direct, "a reserved bit of EXTI_IMR")?;
                self.imr = self.imr & !mask | value;
            }
            reg::EMR => {
                only(lines | direct, "a reserved bit of EXTI_EMR")?;
                self.emr = self.emr & !mask | value;
            }
            _ => return Err(self.names.no_model(offset)),
        }
        if let Err(fault) = self.lines_check(was_active, cx) {
            (self.rtsr, self.ftsr, self.exticr, self.imr, self.emr) = old;
            return Err(fault);
        }
        // Borrowing what is shared to change it has every peripheral polled.
        if (self.imr, self.emr) != (old.3, old.4) {
            let shared = cx.shared_mut::<Shared>();
            (shared.exti_lines, shared.exti_events) = (self.imr, self.emr);
        }
        Ok(())
    }
}

/// Section 12.3: "The registers of this peripheral can be accessed with word
/// (32bit), half-word (16bit) and byte (8bit)."
impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        self.register_write(offset & !3, value << shift & mask, mask, cx)?;
        // A line that this enables sees its input from now on.
        self.catch_up(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requesting = each(self.pr)
            .filter(|&line| self.raised_at[line] < cycle)
            .fold(0, |lines, line| lines | 1 << line);
        self.irqs
            .iter()
            .filter(|&&(group, _)| requesting & group != 0)
            .fold(0, |requests, &(_, irq)| requests | 1 << irq)
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.pr != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with a bit of EXTI_PR set, which keeps the chip out of it",
            });
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
