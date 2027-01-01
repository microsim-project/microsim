//! The PWM: RP2040 datasheet section 4.5, and RP2350 datasheet section 12.5,
//! which has the same slices.
//!
//! The RP2040 has eight, and the RP2350 twelve and a second interrupt line with
//! enables and forces of its own. Without another word, sections and tables are
//! the RP2040's.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Pwm`], and [`run`] wakes at the edges where an output
//! changes or a wrap needs to be seen. Each output, A and B of each slice, is a
//! net inside the chip, which a pin with PWM as its function follows (table
//! 536).
//!
//! In the modes where the B pin is an input, the slice does not drive B,
//! and a net inside the chip carries the input, which IO_BANK0 drives from
//! the pins that have B (see [`crate::io_bank0`]).
//!
//! # What is modelled
//!
//! The counter, the wrap value and the compare values, with their double
//! buffering, trailing-edge and phase-correct modulation, the inversion of
//! either output, the fractional clock divider, the B pin's level and
//! edges as what the divider counts, phase advance and retard, CTR, the
//! global EN, the wrap interrupt through INTR, INTE, INTF and INTS, and the
//! DREQ of each slice's wraps, which paces the DMA (see [`crate::dreq`]).
//!
//! A fault: a divisor with an INT of 0 and a FRAC, a change of PH_CORRECT
//! while the slice runs, a counter above the wrap value while it runs,
//! phase advance at a divisor of 1 while free-running, phase advance or
//! retard of a slice that is not running, and a B input that no pin with
//! its input enabled drives while the slice counts it.
//!
//! # Timing model
//!
//! The counter counts on edges of the system clock. Between two accesses,
//! or two changes of a B input that a slice counts, nothing changes its
//! course, so the model works out where it is from the number of edges
//! since, and does not count them one by one. The edges of a clock on a B
//! input that a slice counts are worked out the same way. The edges are
//! followed one by one where the clock gates the divider, or is too fast for
//! the system clock.
//!
//! The divider is "a first-order delta-sigma type" (section 4.5.2.4). It
//! adds 16 to a sum at each edge at which its event is selected, and the
//! counter counts at each edge at which the sum reaches the divisor, in
//! 16ths, which the sum then loses. The event (figure 113) is every edge,
//! an edge before which the B input was high, or one before which it rose
//! or fell, from the levels the input had at the two edges before.
//!
//! Phase advance counts once more at the next edge at which the counter
//! would not count, and phase retard drops the next count (figure 114).
//! Either bit reads as 1 until then.
//! A write of 1 to EN, or a write of DIV, starts the sum at 0, so that a
//! divisor of 1 counts at the first edge after the write.
//!
//! The counter counts from 0 to TOP and wraps to 0. In phase-correct mode
//! it counts from 0 up to TOP and back down to 0, with each end twice: the
//! copies of CC and TOP are taken "on the 0 to 0 count transition"
//! (section 4.5.2.3), and the period is "(TOP + 1) × (CSR_PH_CORRECT + 1)"
//! counts (section 4.5.2.6). An output is high while the counter is below
//! its compare value, unless it is inverted, and changes at the edge at
//! which the counter does.
// TODO: measure on hardware: the phase of the divider's sum after EN and
// DIV are written (the model: 0), whether an output changes at the edge
// the counter does or a cycle later, the counter's direction after a
// write of CTR in phase-correct mode (the model: as it was), and whether
// CC and TOP written while the slice is disabled take effect at once (the
// model: they do, as the example of section 4.5.2.1 writes them and then
// enables the slice), and how many cycles the B input takes from the pin
// to the divider (the model: a level counts at the next edge).

#[cfg(all(test, feature = "rp2040"))]
mod tests;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, Edges, Electrical, Level, NetId, Wave};
use microsim_core::sim::{Clock, first};
use microsim_core::{PeripheralFault, sim};

use crate::bus::{Block, Bus, Modelled, Refused};
use crate::dreq::Pulse;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The slices, each with outputs A and B, that the RP2040 has, and the RP2350
/// (section 12.5 of its datasheet).
pub(crate) const RP2040_SLICES: usize = 8;
pub(crate) const RP2350_SLICES: usize = 12;

/// The registers of slice 0. Those of the others follow, 0x14 bytes apart
/// (table 537).
const CSR: u32 = 0x000;
const DIV: u32 = 0x004;
const CTR: u32 = 0x008;
const CC: u32 = 0x00C;
const TOP: u32 = 0x010;
const SLICE_REGISTERS: u32 = 0x014;

/// The registers of the interrupt line 0. Those of the others follow (RP2350
/// datasheet, table 1184).
const INTE: u32 = 0x0;
const INTF: u32 = 0x4;
const INTS: u32 = 0x8;
const LINE_REGISTERS: u32 = 0xC;

// CSR (table 538).
const CSR_EN: u32 = 1 << 0;
const PH_CORRECT: u32 = 1 << 1;
const A_INV: u32 = 1 << 2;
/// DIVMODE, in bits 5 and 4: free-running, gated by the B pin's level, or
/// counting its rising or falling edges.
const DIVMODE: u32 = 4;
const FREE: u32 = 0;
const LEVEL: u32 = 1;
const RISE: u32 = 2;
const FALL: u32 = 3;
const PH_RET: u32 = 1 << 6;
const PH_ADV: u32 = 1 << 7;
/// The bits of CSR that hold a value: all but PH_ADV and PH_RET, which
/// clear themselves.
const CSR_BITS: u32 = 0x3F;

/// DIV (table 539): INT in bits 11 to 4, which resets to 1, and FRAC in
/// bits 3 to 0.
const DIV_BITS: u32 = 0xFFF;
const DIV_RESET: u32 = 0x010;
/// TOP resets to 0xffff (table 542).
const TOP_RESET: u32 = 0xFFFF;
/// Where EN is with `slices` slices: after their registers (table 537, and
/// table 1184 of the RP2350).
const fn en(slices: usize) -> u32 {
    slices as u32 * SLICE_REGISTERS
}

/// The registers of the RP2040's that the model implements.
pub(crate) const RP2040_REGISTERS: &[Modelled] =
    &registers::<{ 5 * RP2040_SLICES + 5 }>(RP2040_SLICES, &["INTE", "INTF", "INTS"]);

/// Those of the RP2350's.
pub(crate) const RP2350_REGISTERS: &[Modelled] = &registers::<{ 5 * RP2350_SLICES + 8 }>(
    RP2350_SLICES,
    &["IRQ0_INTE", "IRQ0_INTF", "IRQ0_INTS", "IRQ1_INTE", "IRQ1_INTF", "IRQ1_INTS"],
);

/// The registers of `slices` slices, EN, INTR and those of the interrupt lines,
/// `lines`: `COUNT` in all.
const fn registers<const COUNT: usize>(slices: usize, lines: &[&'static str]) -> [Modelled; COUNT] {
    const NAMES: [[&str; 5]; RP2350_SLICES] = [
        ["CH0_CSR", "CH0_DIV", "CH0_CTR", "CH0_CC", "CH0_TOP"],
        ["CH1_CSR", "CH1_DIV", "CH1_CTR", "CH1_CC", "CH1_TOP"],
        ["CH2_CSR", "CH2_DIV", "CH2_CTR", "CH2_CC", "CH2_TOP"],
        ["CH3_CSR", "CH3_DIV", "CH3_CTR", "CH3_CC", "CH3_TOP"],
        ["CH4_CSR", "CH4_DIV", "CH4_CTR", "CH4_CC", "CH4_TOP"],
        ["CH5_CSR", "CH5_DIV", "CH5_CTR", "CH5_CC", "CH5_TOP"],
        ["CH6_CSR", "CH6_DIV", "CH6_CTR", "CH6_CC", "CH6_TOP"],
        ["CH7_CSR", "CH7_DIV", "CH7_CTR", "CH7_CC", "CH7_TOP"],
        ["CH8_CSR", "CH8_DIV", "CH8_CTR", "CH8_CC", "CH8_TOP"],
        ["CH9_CSR", "CH9_DIV", "CH9_CTR", "CH9_CC", "CH9_TOP"],
        ["CH10_CSR", "CH10_DIV", "CH10_CTR", "CH10_CC", "CH10_TOP"],
        ["CH11_CSR", "CH11_DIV", "CH11_CTR", "CH11_CC", "CH11_TOP"],
    ];
    const RESETS: [u32; 5] = [0, DIV_RESET, 0, 0, TOP_RESET];
    let mut registers = [Modelled { name: "", offset: 0, reset: None }; COUNT];
    let mut index = 0;
    while index < COUNT {
        let (name, reset) = match index.checked_sub(5 * slices) {
            None => (NAMES[index / 5][index % 5], RESETS[index % 5]),
            Some(0) => ("EN", 0),
            Some(1) => ("INTR", 0),
            Some(line) => (lines[line - 2], 0),
        };
        registers[index] = Modelled { name, offset: 4 * index as u32, reset: Some(reset) };
        index += 1;
    }
    registers
}

/// The signals of the slices to and from the pads, nets inside the chip.
#[derive(Clone, Copy)]
pub(crate) struct Outputs<const SLICES: usize> {
    /// A and B of each slice in turn, with the PWM's drivers on them.
    nets: [[(NetId, DriverId); 2]; SLICES],
    /// The B input of each slice, which IO_BANK0 drives.
    pub inputs: [NetId; SLICES],
    /// The DREQ of each slice's wraps, from DREQ_PWM_WRAP0 on.
    pub wraps: [Pulse; SLICES],
}

impl<const SLICES: usize> Outputs<SLICES> {
    /// The outputs, low as after reset, the inputs and the DREQs.
    pub(crate) fn new(sim: &mut sim::Builder) -> Self {
        let nets = std::array::from_fn(|slice| {
            ["A", "B"].map(|channel| {
                let net = sim.net_add(format!("PWM{slice}_{channel}"));
                let driver = sim.driver_add(net, INTERNAL);
                sim.drive(driver, Drive::Low);
                (net, driver)
            })
        });
        let inputs = std::array::from_fn(|slice| sim.net_add(format!("PWM{slice}_B_IN")));
        let wraps = std::array::from_fn(|slice| Pulse::new(sim, &format!("DREQ_PWM_WRAP{slice}")));
        Outputs { nets, inputs, wraps }
    }

    /// The net of the output that GPIO `pin` has with PWM as its function.
    pub(crate) fn of_gpio(&self, pin: usize) -> NetId {
        self.nets[slice_of_gpio(pin)][pin % 2].0
    }

    /// Drive the outputs to `levels`, a bit each, high for 1, and not
    /// those in `released`.
    pub(crate) fn drive(&self, levels: u32, released: u32, cx: &mut BusCx) {
        for (channel, &(_, driver)) in self.nets.iter().flatten().enumerate() {
            let drive = match (released >> channel & 1, levels >> channel & 1) {
                (1, _) => Drive::HighZ,
                (_, 1) => Drive::High,
                _ => Drive::Low,
            };
            if cx.nets.drive_of(driver) != drive {
                cx.drive(driver, drive);
            }
        }
    }
}

/// The slice that GPIO `pin` has with PWM as its function: its A if the pin is
/// even, and its B if it is odd.
///
/// Table 536: GPIO0 to GPIO15 have slices 0 to 7 in turn, and GPIO16 to GPIO29
/// again from slice 0. RP2350 datasheet, table 1183: GPIO32 to GPIO39 have
/// slices 8 to 11, and so do GPIO40 to GPIO47.
fn slice_of_gpio(pin: usize) -> usize {
    match pin {
        0..32 => pin % 16 / 2,
        _ => 8 + pin % 8 / 2,
    }
}

/// The slice whose B input GPIO `pin` is, with PWM as its function.
pub(crate) fn b_input_of_gpio(pin: usize) -> Option<usize> {
    (pin % 2 == 1).then(|| slice_of_gpio(pin))
}

/// A phase adjustment that is due.
#[derive(Clone, Copy, PartialEq)]
enum Adjust {
    Advance,
    Retard,
}

/// A slice.
#[derive(Clone, Copy)]
struct Slice {
    csr: u32,
    div: u32,
    /// The counter.
    ctr: u32,
    /// CC and TOP as software wrote them.
    cc: u32,
    top: u32,
    /// The copies of CC and TOP that the counter and the outputs work
    /// with, taken at each wrap, and at each write while the slice is
    /// disabled.
    latched_cc: u32,
    latched_top: u32,
    /// The counter counts down, in phase-correct mode.
    down: bool,
    /// The edge since which the divider counts, and the sum it had then,
    /// in 16ths of a count.
    from: u64,
    sum: u64,
    /// The B input at the edge `from`, and at the one before. It stays as
    /// it was at `from` until the next change, which the model sees.
    input: bool,
    before: bool,
    /// The clock that the B input carries, if the slice counts the edges of
    /// one, which then go on after `from`.
    clock: Option<Wave>,
    /// PH_ADV and PH_RET, until they take effect.
    adjust: u32,
    /// The edge of the wrap that set the slice's bit in INTR.
    wrapped_at: u64,
    /// The edge of the last wrap.
    last_wrap: Option<u64>,
}

impl Slice {
    const RESET: Slice = Slice {
        csr: 0,
        div: DIV_RESET,
        ctr: 0,
        cc: 0,
        top: TOP_RESET,
        latched_cc: 0,
        latched_top: TOP_RESET,
        down: false,
        from: 0,
        sum: 0,
        input: false,
        before: false,
        clock: None,
        adjust: 0,
        wrapped_at: 0,
        last_wrap: None,
    };

    fn enabled(&self) -> bool {
        self.csr & CSR_EN != 0
    }

    fn phase_correct(&self) -> bool {
        self.csr & PH_CORRECT != 0
    }

    fn divmode(&self) -> u32 {
        self.csr >> DIVMODE & 3
    }

    /// Whether the B pin is an input: "In any other mode [than
    /// free-running], the B pin becomes an input" (section 4.5.2.5).
    fn b_is_input(&self) -> bool {
        self.divmode() != FREE
    }

    /// The divisor in 16ths: INT and FRAC, where an INT of 0 is 256
    /// (section 4.5.2.5: "At maximum division (writing 0 to DIV_INT)").
    fn divisor(&self) -> u64 {
        let int = match self.div >> 4 {
            0 => 256,
            int => u64::from(int),
        };
        16 * int + u64::from(self.div & 0xF)
    }

    /// Whether the divider's event comes at every edge from `from` on.
    fn every_edge(&self) -> bool {
        match self.divmode() {
            FREE => true,
            LEVEL => self.input,
            _ => false,
        }
    }

    /// The counts in a period of the latched TOP.
    fn period(&self) -> u64 {
        (u64::from(self.latched_top) + 1) * if self.phase_correct() { 2 } else { 1 }
    }

    /// Where the counter is in its period: the counts since it wrapped.
    fn position(&self) -> u64 {
        let (ctr, top) = (u64::from(self.ctr), u64::from(self.latched_top));
        if self.phase_correct() && self.down { 2 * top + 1 - ctr } else { ctr }
    }

    /// Put the counter `position` counts into its period.
    fn position_set(&mut self, position: u64) {
        let top = u64::from(self.latched_top);
        self.down = self.phase_correct() && position > top;
        let ctr = if self.down { 2 * top + 1 - position } else { position };
        self.ctr = ctr as u32;
    }

    /// The level of output `channel`, 0 for A and 1 for B: high while the
    /// counter is below the latched compare value, unless inverted.
    ///
    /// Figure 105: "When the input value is higher than the counter, the
    /// output is driven high. Otherwise, the output is low."
    fn level(&self, channel: usize) -> bool {
        let cc = self.latched_cc >> (16 * channel) & 0xFFFF;
        (self.ctr < cc) ^ (self.csr & A_INV << channel != 0)
    }

    /// Whether the B input changed at the edge `from` in the way that the
    /// edge-sensitive mode counts.
    fn changed(&self) -> bool {
        self.input != self.before && self.input == (self.divmode() == RISE)
    }

    /// The edges of the clock on the B input that the slice counts.
    fn counted(&self) -> Option<Edges> {
        self.clock?.edges_to(if self.divmode() == RISE { Level::High } else { Level::Low })
    }

    /// The divider's events from `from` up to the edge `cycle` of `clock`, the
    /// PWM's.
    ///
    /// In the edge-sensitive modes a change of the input at an edge gives an
    /// event at the next. After `from` only a clock on the input has changes.
    fn events(&self, cycle: u64, clock: &Clock) -> u64 {
        let edges = cycle - self.from;
        match self.divmode() {
            FREE => edges,
            LEVEL => u64::from(self.input) * edges,
            _ if edges == 0 => 0,
            _ => {
                let [from, last] = [self.from, cycle - 1].map(|edge| clock.time_of_edge(edge));
                let later = self.counted().map_or(0, |edges| edges.between(from, last));
                u64::from(self.changed()) + later
            }
        }
    }

    /// The edge of the `event`th event of the divider from `from`, if the
    /// input going on as it does gives one.
    fn edge_of_event(&self, event: u64, clock: &Clock) -> Option<u64> {
        if self.divmode() == FREE || self.divmode() == LEVEL && self.input {
            return Some(self.from + event);
        }
        let first = u64::from(self.divmode() != LEVEL && self.changed());
        if event <= first {
            return Some(self.from + event);
        }
        let time = self.counted()?.nth_after(clock.time_of_edge(self.from), event - first)?;
        Some(clock.edge_at_or_after(time) + 1)
    }

    /// The counts that the divider gives from `from` up to the edge
    /// `cycle`.
    fn counts(&self, cycle: u64, clock: &Clock) -> u64 {
        (self.sum + 16 * self.events(cycle, clock)) / self.divisor()
    }

    /// The edge of the `count`th count from `from`, if the input going on as
    /// it does gives it.
    fn edge_of(&self, count: u64, clock: &Clock) -> Option<u64> {
        self.edge_of_event((count * self.divisor() - self.sum).div_ceil(16), clock)
    }

    /// Take the copies of CC and TOP.
    fn latch(&mut self) {
        (self.latched_cc, self.latched_top) = (self.cc, self.top);
    }

    /// The counts to the next wrap.
    fn until_wrap(&self) -> u64 {
        self.period() - self.position()
    }

    /// Move `counts` counts on. Returns whether the counter wrapped.
    fn step(&mut self, counts: u64) -> bool {
        let to_wrap = self.until_wrap();
        if counts < to_wrap {
            self.position_set(self.position() + counts);
            return false;
        }
        self.latch();
        self.position_set((counts - to_wrap) % self.period());
        true
    }

    /// Move `from` on to the edge `cycle`, with the sum less `counts`
    /// counts.
    fn rebase(&mut self, cycle: u64, counts: u64, clock: &Clock) {
        self.sum = self.sum + 16 * self.events(cycle, clock) - counts * self.divisor();
        self.pass(cycle, clock);
    }

    /// Move `from` on to the edge `cycle`, with the B input as it is there.
    fn pass(&mut self, cycle: u64, clock: &Clock) {
        if cycle > self.from {
            let high = |edge, wave: Wave| wave.at(clock.time_of_edge(edge)) == Level::High;
            self.before = self.clock.map_or(self.input, |wave| high(cycle - 1, wave));
            self.input = self.clock.map_or(self.input, |wave| high(cycle, wave));
        }
        self.from = cycle;
    }

    /// Count up to the edge `cycle`. Returns the edge of the first wrap,
    /// if the counter wrapped, and keeps that of the last.
    fn advance(&mut self, cycle: u64, clock: &Clock) -> Option<u64> {
        if !self.enabled() {
            self.pass(cycle, clock);
            return None;
        }
        let (counts, to_wrap) = (self.counts(cycle, clock), self.until_wrap());
        let first = (counts >= to_wrap)
            .then(|| self.edge_of(to_wrap, clock).expect("a count up to the cycle has an edge"));
        self.step(counts);
        if first.is_some() {
            let last = counts - self.position();
            self.last_wrap = self.edge_of(last, clock);
        }
        self.rebase(cycle, counts, clock);
        first
    }

    /// Start the divider at the edge `cycle`, with the B input `input`.
    fn restart(&mut self, cycle: u64, input: bool) {
        (self.from, self.sum, self.input, self.before) = (cycle, 0, input, input);
    }

    /// The edge at which the counter would not count, from `from` on, if
    /// the input goes on as it does.
    fn gap(&self, clock: &Clock) -> Option<u64> {
        if self.every_edge() && self.divisor() == 16 {
            return None;
        }
        // A divisor above 1 leaves an edge without a count within as many
        // edges as it has 16ths.
        let last = self.from + self.divisor() + 1;
        ((self.from + 1)..=last)
            .find(|&edge| self.counts(edge, clock) == self.counts(edge - 1, clock))
    }

    /// The phase adjustment that is due next, and its edge, if the input
    /// going on as it does gives one.
    fn adjustment(&self, clock: &Clock) -> Option<(u64, Adjust)> {
        if !self.enabled() {
            return None;
        }
        let advance = (self.adjust & PH_ADV != 0).then(|| self.gap(clock)).flatten();
        let retard = (self.adjust & PH_RET != 0).then(|| self.edge_of(1, clock)).flatten();
        let adjustments = [(advance, Adjust::Advance), (retard, Adjust::Retard)];
        adjustments
            .into_iter()
            .filter_map(|(edge, adjust)| Some((edge?, adjust)))
            .min_by_key(|a| a.0)
    }

    /// Make the adjustment `adjust` at the edge `edge`, after counting up
    /// to it. Returns the edges of the wraps.
    fn adjust(&mut self, edge: u64, adjust: Adjust, clock: &Clock) -> [Option<u64>; 2] {
        match adjust {
            // "Phase advance forces the clock enable high on cycles where it
            // is low, causing the counter to jump forward by one count."
            Adjust::Advance => {
                let before = self.advance(edge, clock);
                self.adjust &= !PH_ADV;
                let wrapped = self.step(1).then_some(edge);
                if wrapped.is_some() {
                    self.last_wrap = wrapped;
                }
                [before, wrapped]
            }
            // "Phase retard forces the clock enable low when it would be
            // high, holding the counter back by one count."
            Adjust::Retard => {
                let before = self.advance(edge - 1, clock);
                self.rebase(edge, 1, clock);
                self.adjust &= !PH_RET;
                [before, None]
            }
        }
    }

    /// The edge of the next count at which an output changes, or at which
    /// the counter wraps and `wrap` says the wrap is needed or the copies
    /// of CC and TOP change, if the input going on as it does gives one.
    fn next(&self, wrap: bool, clock: &Clock) -> Option<u64> {
        if !self.enabled() {
            return None;
        }
        let (top, period) = (u64::from(self.latched_top), self.period());
        // The positions in the period at which something happens.
        let mut positions = Vec::new();
        if wrap || (self.cc, self.top) != (self.latched_cc, self.latched_top) {
            positions.push(0);
        }
        let channels = if self.b_is_input() { 1 } else { 2 };
        for channel in 0..channels {
            let cc = u64::from(self.latched_cc >> (16 * channel) & 0xFFFF);
            if (1..=top).contains(&cc) {
                positions.push(cc);
                positions.push(if self.phase_correct() { 2 * top + 2 - cc } else { 0 });
            }
        }
        let position = self.position();
        let counts = positions
            .into_iter()
            .map(|at| if at > position { at - position } else { at + period - position });
        let count = counts.min().and_then(|count| self.edge_of(count, clock));
        let adjustment = self.adjustment(clock).map(|(edge, _)| edge);
        count.into_iter().chain(adjustment).min()
    }
}

/// What the PWM waits for.
#[derive(Default)]
struct Next {
    /// The next edge at which something changes, or is to be seen.
    edge: Option<u64>,
    /// The nets to follow at each change: whether the DREQs pace a channel, and
    /// the inputs with a clock whose edges the slice has to see one by one.
    changes: Vec<NetId>,
    /// The other inputs that slices count, of which only a new level or clock
    /// matters.
    waves: Vec<NetId>,
}

/// The PWM with `SLICES` slices and `LINES` interrupt lines.
#[derive(Clone)]
pub(crate) struct Pwm<const SLICES: usize, const LINES: usize> {
    /// The numbers of its interrupts.
    lines: [u32; LINES],
    outputs: Outputs<SLICES>,
    slices: [Slice; SLICES],
    intr: u32,
    /// The enables and the forces of each line.
    inte: [u32; LINES],
    intf: [u32; LINES],
    /// The levels the outputs are driven to, a bit each, and those not
    /// driven.
    driven: (u32, u32),
    /// The DREQs driven high, a bit each.
    pulsing: u32,
    /// The edge with which its clock last started.
    started: u64,
}

impl<const SLICES: usize, const LINES: usize> Pwm<SLICES, LINES> {
    /// EN and INTR, and the first of the lines' registers.
    const EN: u32 = en(SLICES);
    const INTR: u32 = Self::EN + 4;
    const FIRST_LINE: u32 = Self::EN + 8;

    pub(crate) fn new(lines: [u32; LINES], outputs: Outputs<SLICES>) -> Self {
        Pwm {
            lines,
            outputs,
            slices: [Slice::RESET; SLICES],
            intr: 0,
            inte: [0; LINES],
            intf: [0; LINES],
            driven: (0, 0),
            pulsing: 0,
            started: 0,
        }
    }

    /// The interrupt line whose register is at `offset`, and which of the
    /// line's it is.
    fn line_at(offset: u32) -> Option<(usize, u32)> {
        let offset = offset.checked_sub(Self::FIRST_LINE)?;
        let line = (offset / LINE_REGISTERS) as usize;
        (line < LINES).then_some((line, offset % LINE_REGISTERS))
    }

    /// The levels of the outputs, a bit each, and the outputs that are not
    /// driven: B of the slices whose B pin is an input.
    fn levels(&self) -> (u32, u32) {
        let (mut levels, mut released) = (0, 0);
        for (index, slice) in self.slices.iter().enumerate() {
            for channel in 0..2 {
                levels |= u32::from(slice.level(channel)) << (2 * index + channel);
            }
            released |= u32::from(slice.b_is_input()) << (2 * index + 1);
        }
        (levels & !released, released)
    }

    /// The B input of slice `index`, as IO_BANK0 drives it from the pins.
    fn input(&self, index: usize, cx: &BusCx) -> Option<bool> {
        match self.wave(index, cx).at(cx.time()) {
            Level::High => Some(true),
            Level::Low => Some(false),
            _ => None,
        }
    }

    /// What the B input of slice `index` carries: a level, or a clock.
    fn wave(&self, index: usize, cx: &BusCx) -> Wave {
        cx.nets.wave(self.outputs.inputs[index])
    }

    /// The clock on the B input of slice `index`, if the slice counts its edges
    /// and none of them is missed.
    ///
    /// Section 4.5.2.5: "the low period and high period of the measured signal
    /// must both be strictly greater than the system clock period".
    fn counted_clock(&self, index: usize, cx: &BusCx) -> Option<Wave> {
        let wave = self.wave(index, cx);
        let cycle = cx.clock.longest_cycle(cx.cycle.saturating_sub(1), cx.cycle + 1);
        let sampled = wave.clock()?.half_period() > cycle;
        let edges = matches!(self.slices[index].divmode(), RISE | FALL);
        (edges && sampled && wave.edges_to(Level::High).is_some()).then_some(wave)
    }

    /// Have slice `index`'s bit in INTR set by a wrap at `edge`, unless it
    /// is set already.
    ///
    /// Section 4.5.2.7: "A slice generates an interrupt request each time
    /// its counter wraps (or, if CSR_PH_CORRECT is enabled, each time the
    /// counter returns to 0). This sets the flag corresponding to this
    /// slice in the raw interrupt status register, INTR".
    fn wrapped(&mut self, index: usize, edge: Option<u64>) {
        if let Some(edge) = edge
            && self.intr & 1 << index == 0
        {
            self.intr |= 1 << index;
            self.slices[index].wrapped_at = edge;
        }
    }

    /// Count up to the edge `cx.cycle`, and have the outputs driven as the
    /// counters say. A slice that wraps sets its bit in INTR. Fails if a
    /// slice counts a B input that nothing drives.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), Refused> {
        // The edges of a clock on a B input are worked out from the time.
        let started = cx.clock_started();
        if started != std::mem::replace(&mut self.started, started)
            && self.slices.iter().any(|slice| slice.enabled() && slice.clock.is_some())
        {
            return Err(Refused::Unmodelled("a gated clock while a slice counts a clock on B"));
        }
        for index in 0..SLICES {
            while let Some((edge, adjust)) = self.slices[index].adjustment(cx.clock)
                && edge <= cx.cycle
            {
                for wrap in self.slices[index].adjust(edge, adjust, cx.clock) {
                    self.wrapped(index, wrap);
                }
            }
            let wrap = self.slices[index].advance(cx.cycle, cx.clock);
            self.wrapped(index, wrap);
            let (input, clock) = (self.input(index, cx), self.counted_clock(index, cx));
            let slice = &mut self.slices[index];
            slice.clock = clock;
            match input {
                Some(level) => slice.input = level,
                None if slice.enabled() && slice.b_is_input() => {
                    let what = "a B input that no pin with its input enabled drives";
                    return Err(Refused::Unmodelled(what));
                }
                None => slice.input = false,
            }
        }
        self.publish(cx);
        Ok(())
    }

    /// Have the outputs driven as the counters say, and the DREQs that
    /// pace a busy DMA channel high for the cycle after a wrap.
    ///
    /// Section 4.5.2.7: "The same pulse which sets the interrupt flag in
    /// INTR is also available as a one-cycle data request to the RP2040
    /// system DMA."
    fn publish(&mut self, cx: &mut BusCx) {
        let levels = self.levels();
        if levels != self.driven {
            self.outputs.drive(levels.0, levels.1, cx);
            self.driven = levels;
        }
        for (index, wrap) in self.outputs.wraps.iter().enumerate() {
            let wrapped = self.slices[index].last_wrap == Some(cx.cycle);
            let high = wrapped && wrap.served(cx.nets);
            if high != (self.pulsing >> index & 1 != 0) {
                wrap.drive(high, cx);
                self.pulsing ^= 1 << index;
            }
        }
    }

    /// What [`run`] has next to look at the slices for, if the B inputs go on
    /// as they do.
    ///
    /// A wrap is needed where it raises the interrupt, as the slice's bit
    /// in INTR is clear and in INTE set, or pulses the DREQ. A pulse ends
    /// at the next edge.
    fn next(&self, cx: &BusCx) -> Next {
        let slices = self.slices.iter().enumerate();
        let enabled = self.inte.iter().fold(0, |all, inte| all | inte);
        let wrap = |index: usize| {
            (enabled & !self.intr) & 1 << index != 0 || self.outputs.wraps[index].served(cx.nets)
        };
        let next = slices.clone().filter_map(|(index, slice)| slice.next(wrap(index), cx.clock));
        let pulse_ends = (self.pulsing != 0).then_some(cx.cycle + 1);
        let edge = next.chain(pulse_ends).min();
        let mut changes: Vec<_> = self.outputs.wraps.iter().map(Pulse::served_net).collect();
        let mut waves = Vec::new();
        for (index, slice) in slices.filter(|(_, slice)| slice.enabled() && slice.b_is_input()) {
            let edges = slice.clock.is_none() && self.wave(index, cx).clock().is_some();
            if edges { &mut changes } else { &mut waves }.push(self.outputs.inputs[index]);
        }
        Next { edge, changes, waves }
    }

    /// Enable or disable slice `index` at the edge `cycle`.
    fn set_enabled(&mut self, index: usize, enabled: bool, cx: &BusCx) -> Result<(), Refused> {
        let input = self.input(index, cx).unwrap_or(false);
        let slice = &mut self.slices[index];
        if enabled && !slice.enabled() {
            if slice.ctr > slice.latched_top {
                return Err(Refused::Unmodelled("a counter above TOP while the slice runs"));
            }
            slice.restart(cx.cycle, input);
            slice.csr |= CSR_EN;
        } else if !enabled {
            slice.csr &= !CSR_EN;
        }
        Ok(())
    }

    /// A write of `value` to CSR of slice `index`.
    fn csr_write(&mut self, index: usize, value: u32, cx: &BusCx) -> Result<(), Refused> {
        let slice = &mut self.slices[index];
        let runs = slice.enabled() && value & CSR_EN != 0;
        let adjust = value & (PH_ADV | PH_RET);
        if adjust != 0 && !runs {
            let what = "phase advance or retard of a slice that is not running";
            return Err(Refused::Unmodelled(what));
        }
        // "PH_ADV requires DIV_INT > 1 or DIV_FRAC > 0" (section 4.5.2.8).
        if adjust & PH_ADV != 0 && value >> DIVMODE & 3 == FREE && slice.divisor() == 16 {
            return Err(Refused::Unmodelled("phase advance at a divisor of 1 while free-running"));
        }
        let changed = (slice.csr ^ value) & PH_CORRECT != 0;
        if changed && runs {
            return Err(Refused::Unmodelled("a change of PH_CORRECT while the slice runs"));
        }
        if changed {
            slice.down = false;
        }
        slice.csr = slice.csr & CSR_EN | value & CSR_BITS & !CSR_EN;
        slice.adjust |= adjust;
        self.set_enabled(index, value & CSR_EN != 0, cx)
    }

    /// A write of `value` to register `register` of slice `index`.
    fn slice_write(
        &mut self,
        index: usize,
        register: u32,
        value: u32,
        cx: &BusCx,
    ) -> Result<(), Refused> {
        if register == CSR {
            return self.csr_write(index, value, cx);
        }
        let input = self.input(index, cx).unwrap_or(false);
        let slice = &mut self.slices[index];
        match register {
            DIV => {
                let div = value & DIV_BITS;
                if div >> 4 == 0 && div & 0xF != 0 {
                    return Err(Refused::Unmodelled("a divisor with an INT of 0 and a FRAC"));
                }
                slice.div = div;
                slice.restart(cx.cycle, input);
            }
            CTR => {
                let ctr = value & 0xFFFF;
                if slice.enabled() && ctr > slice.latched_top {
                    return Err(Refused::Unmodelled("a counter above TOP while the slice runs"));
                }
                slice.ctr = ctr;
            }
            // "Software can modify its copy of the register at will, but the
            // changes are not captured by the PWM output until the next wrap"
            // (section 4.5.2.3).
            CC | TOP => {
                if register == CC {
                    slice.cc = value;
                } else {
                    slice.top = value & 0xFFFF;
                }
                if !slice.enabled() {
                    slice.latch();
                }
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// A write of `value` to EN.
    ///
    /// "For each channel, there is only one physical EN register bit, which can
    /// be accessed through here or CHx_CSR" (table 537).
    fn en_write(&mut self, value: u32, cx: &BusCx) -> Result<(), Refused> {
        let starts = |(index, slice): (usize, &Slice)| value >> index & 1 != 0 && !slice.enabled();
        let mut started = self.slices.iter().enumerate().filter(|&slice| starts(slice));
        if started.any(|(_, slice)| slice.ctr > slice.latched_top) {
            return Err(Refused::Unmodelled("a counter above TOP while the slice runs"));
        }
        for index in 0..SLICES {
            self.set_enabled(index, value >> index & 1 != 0, cx)?;
        }
        Ok(())
    }
}

/// Count, drive the outputs and the DREQs and raise the wrap interrupt.
/// Again at the next edge where something changes, when a register is
/// written, or when a B input that a slice counts or the DMA's use of a
/// DREQ changes. A B input that nothing drives stops the run.
pub(crate) async fn run<const SLICES: usize, const LINES: usize>(cx: Cx<Bus<Pwm<SLICES, LINES>>>) {
    loop {
        let next = cx.access(|pwm, bus| {
            if pwm.in_reset(bus) {
                return Ok(Next::default());
            }
            match pwm.block.catch_up(bus) {
                Ok(()) => Ok(pwm.block.next(bus)),
                Err(Refused::Unmodelled(what)) => {
                    bus.fault(PeripheralFault::Unmodelled { what });
                    Err(())
                }
                Err(Refused::NoModel | Refused::BusError | Refused::Circuit { .. }) => {
                    unreachable!("catching up refuses only what has no model")
                }
            }
        });
        let Ok(Next { edge, changes, waves }) = next else { return };
        let mut waits = vec![cx.written()];
        // A clock's edges come at other cycles once the PWM's own changes.
        waits.extend((!waves.is_empty()).then(|| cx.clock_changed()));
        waits.extend(changes.into_iter().map(|net| cx.changed(net)));
        waits.extend(waves.into_iter().map(|net| cx.wave_changed(net)));
        waits.extend(edge.map(|cycle| cx.until(cycle)));
        first(waits).await;
    }
}

impl<const SLICES: usize, const LINES: usize> Block for Pwm<SLICES, LINES> {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.catch_up(cx)?;
        if offset < Self::EN {
            let slice = &self.slices[(offset / SLICE_REGISTERS) as usize];
            return match offset % SLICE_REGISTERS {
                CSR => Ok(slice.csr | slice.adjust),
                DIV => Ok(slice.div),
                CTR => Ok(slice.ctr),
                CC => Ok(slice.cc),
                _ => Ok(slice.top),
            };
        }
        if let Some((line, register)) = Self::line_at(offset) {
            return Ok(match register {
                INTE => self.inte[line],
                INTF => self.intf[line],
                // "Interrupt status after masking & forcing" (table 547).
                INTS => self.intr & self.inte[line] | self.intf[line],
                _ => return Err(Refused::NoModel),
            });
        }
        match offset - Self::EN {
            0 => Ok(self.slices.iter().rev().fold(0, |en, slice| en << 1 | slice.csr & CSR_EN)),
            4 => Ok(self.intr),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.catch_up(cx)?;
        if offset < Self::EN {
            let index = (offset / SLICE_REGISTERS) as usize;
            self.slice_write(index, offset % SLICE_REGISTERS, value, cx)?;
        } else if let Some((line, register)) = Self::line_at(offset) {
            // A bit for each slice (tables 545 and 546).
            let slices = value & ((1 << SLICES) - 1);
            match register {
                INTE => self.inte[line] = slices,
                INTF => self.intf[line] = slices,
                // Read-only in table 547, which does not say what a write does.
                INTS => return Err(Refused::Unmodelled("a write to the read-only INTS")),
                _ => return Err(Refused::NoModel),
            }
        } else if offset == Self::EN {
            self.en_write(value, cx)?;
        } else if offset == Self::INTR {
            // Write 1 to clear (table 544).
            self.intr &= !value;
        } else {
            return Err(Refused::NoModel);
        }
        self.publish(cx);
        Ok(())
    }

    /// The outputs are driven low by RESETS when it puts the PWM into reset.
    fn clears(&self, offset: u32) -> u32 {
        match offset {
            _ if offset == Self::INTR => !0,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        *self = Pwm { started: self.started, ..Pwm::new(self.lines, self.outputs) };
    }

    /// A wrap at one edge requests the interrupt from the next, as the
    /// timer's alarms do.
    fn interrupts(&self, cycle: u64) -> u64 {
        let wrapped = self.slices.iter().enumerate().filter(|(_, slice)| slice.wrapped_at < cycle);
        let intr = self.intr & wrapped.fold(0, |all, (index, _)| all | 1 << index);
        let requests = |line: usize| intr & self.inte[line] | self.intf[line];
        let requested = (0..LINES).filter(|&line| requests(line) != 0);
        requested.fold(0, |all, line| all | 1 << self.lines[line])
    }
}
