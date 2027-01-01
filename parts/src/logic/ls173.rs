//! The 74LS173: a 4-bit register with data enables, a clear and 3-state
//! outputs.
//!
//! Written from Texas Instruments' SN54LS173A/SN74LS173A datasheet,
//! SDLS067A, revised June 1999. Other makers' parts behave the same, with
//! their own timing.
//!
//! What happens is in the function table on page 2. CLR is active high
//! and acts at once, whatever CLK does: it clears every flip-flop. While
//! CLR is low, on a rising edge of CLK, each flip-flop takes its D if both
//! data enables G1 and G2 are low, and holds what it has if either is
//! high. While M or N is high, the outputs are in the high-impedance state,
//! and the flip-flops go on as before (page 2, below the function table).
//!
//! The inputs are checked against the timing requirements of the
//! SN74LS173A (page 7), and what misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met: on hardware, what
//! happens is not known. The setup and hold times of D apply only to an
//! edge that loads it. The maximum clock frequency, 25 MHz, is not checked
//! on its own: two minimum clock pulses of 25 ns make 20 MHz, and those are
//! checked.
//!
//! The datasheet does not say what the flip-flops hold after power-up.
//! The model does not know either: until they are loaded or cleared, each
//! enabled Q is driven to a level nobody knows. So is it while CLR floats
//! or is at a level nobody knows. A D driven to such a level is loaded as a
//! bit nobody knows. A D, G1, G2 or CLR that floats or is at a level nobody
//! knows is a finding when a clock edge samples it: TTL inputs left open
//! tend to read high, but the datasheet gives them no level. While M or N
//! leaves it unknown whether the outputs are enabled, they are driven to a
//! level nobody knows, so a bus they share is contended.
//!
//! Each flip-flop drives a net of its own inside the chip, which a
//! [`buffer`](fn@crate::buffer::buffer) shows on its Q while M and N
//! are low.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::pulse_check;
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::{Electrical, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_core::units::Voltage;

use super::outputs::LS_BUS;
use super::supply::LS;
use crate::bits::drive;
use crate::buffer::{self, Disable, buffer};
use crate::description::{Column, Description};

/// What drives a net inside the chip, which carries no current.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// M, an output control, active high: either M or N high disables the
    /// outputs.
    pub m: NetId,
    /// N, the other output control.
    pub n: NetId,
    /// G1, a data enable, active low: both G1 and G2 low enable a load.
    pub g1: NetId,
    /// G2, the other data enable.
    pub g2: NetId,
    /// CLK.
    pub clk: NetId,
    /// CLR, active high.
    pub clr: NetId,
    /// 1D to 4D.
    pub d: [NetId; 4],
    /// 1Q to 4Q.
    pub q: [NetId; 4],
}

/// Propagation, enable and disable times, from the datasheet's switching
/// characteristics of the SN74LS173A at VCC = 5 V and 25 °C (page 8), and
/// what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from CLK to Q.
    pub clock_to_q: Delays,
    /// tPHL, from CLR to Q.
    pub clear_to_q: Time,
    /// tPZH and tPZL, from M or N to Q.
    pub enable: Delays,
    /// tPHZ and tPLZ, from M or N to Q.
    pub disable: Disable,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse durations, setup times and hold times, from the
/// SN74LS173A's timing requirements (page 7).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tw, CLK high or low, or CLR high.
    pub pulse: Time,
    /// tsu, G1 and G2 before CLK↑.
    pub g_before_clk: Time,
    /// tsu, D before CLK↑.
    pub d_before_clk: Time,
    /// tsu, CLR inactive (low) before CLK↑.
    pub clr_before_clk: Time,
    /// th, G1 and G2 after CLK↑.
    pub g_after_clk: Time,
    /// th, D after CLK↑.
    pub d_after_clk: Time,
}

impl Requirements {
    /// The SN74LS173A's minimum.
    pub const SN74LS173A: Requirements = Requirements {
        pulse: Time::from_ns(25),
        g_before_clk: Time::from_ns(35),
        d_before_clk: Time::from_ns(17),
        clr_before_clk: Time::from_ns(10),
        g_after_clk: Time::ZERO,
        d_after_clk: Time::from_ns(3),
    };
}

impl Timing {
    /// Typical, with the minimum requirements.
    pub const TYPICAL_5V: Timing = Timing {
        clock_to_q: Delays::ns(17, 22),
        clear_to_q: Time::from_ns(26),
        enable: Delays::ns(15, 18),
        disable: Disable { from_high: Time::from_ns(11), from_low: Time::from_ns(11) },
        requirements: Requirements::SN74LS173A,
    };

    /// The maximum, with the minimum requirements.
    pub const MAX_5V: Timing = Timing {
        clock_to_q: Delays::ns(25, 30),
        clear_to_q: Time::from_ns(35),
        enable: Delays::ns(23, 27),
        disable: Disable { from_high: Time::from_ns(20), from_low: Time::from_ns(17) },
        requirements: Requirements::SN74LS173A,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_q: Delays { rise: time("tPLH"), fall: time("tPHL(CLK-Q)") },
            clear_to_q: time("tPHL(CLR-Q)"),
            enable: Delays { rise: time("tPZH"), fall: time("tPZL") },
            disable: Disable { from_high: time("tPHZ"), from_low: time("tPLZ") },
            requirements,
        }
    }
}

/// What findings name each flip-flop's pins by: D, D before CLK↑, D after
/// CLK↑, Q and the net inside the chip that its flip-flop drives.
const NAMES: [[&str; 5]; 4] = [
    ["1D", "1D before CLK↑", "1D after CLK↑", "1Q", "1Q inside"],
    ["2D", "2D before CLK↑", "2D after CLK↑", "2Q", "2Q inside"],
    ["3D", "3D before CLK↑", "3D after CLK↑", "3Q", "3Q inside"],
    ["4D", "4D before CLK↑", "4D after CLK↑", "4Q", "4Q inside"],
];

/// What findings name G1 and G2 by: the pin, before CLK↑ and after CLK↑.
const G: [[&str; 3]; 2] =
    [["G1", "G1 before CLK↑", "G1 after CLK↑"], ["G2", "G2 before CLK↑", "G2 after CLK↑"]];

/// What the flip-flops hold while CLR is at `clr`: cleared while it is
/// high, what they held while it is low, and nothing anyone knows else.
fn cleared(clr: Option<bool>, held: [Option<bool>; 4]) -> [Option<bool>; 4] {
    match clr {
        Some(true) => [Some(false); 4],
        Some(false) => held,
        None => [None; 4],
    }
}

/// The bit a D gives a flip-flop: none for a level nobody knows. A
/// floating D is a finding, and reads as low.
fn take(input: In) -> Option<bool> {
    match input.level() {
        Level::Unknown => None,
        _ => Some(input.is_high()),
    }
}

/// Whether M and N enable the outputs: both low enable them, either high
/// disables them, and nobody knows else.
fn enabled([m, n]: [Level; 2]) -> Option<bool> {
    match (m.bit(), n.bit()) {
        (Some(true), _) | (_, Some(true)) => Some(false),
        (Some(false), Some(false)) => Some(true),
        _ => None,
    }
}

/// Put a 74LS173 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = LS_BUS.of(sim);
    let clk = In::new(sim, pins.clk).named("CLK");
    let controls = [In::new(sim, pins.m).named("M"), In::new(sim, pins.n).named("N")];
    let mut d = [clk; 4];
    let mut inside = Vec::with_capacity(4);
    let delays = buffer::Timing {
        propagation: Delays::ns(0, 0),
        enable: timing.enable,
        disable: timing.disable,
    };
    for (index, [name, _, _, q_name, inside_name]) in NAMES.into_iter().enumerate() {
        d[index] = In::new(sim, pins.d[index]).named(name);
        let net = sim.net_add(inside_name);
        inside.push(Out::delayed(sim, net, Time::ZERO, INTERNAL));
        let output = Out::delayed(sim, pins.q[index], Time::ZERO, &through).push_pull(sim, q_name);
        buffer(sim, In::new(sim, net), controls, enabled, output, delays);
    }
    let chip = Ls173 {
        clr: In::new(sim, pins.clr).named("CLR"),
        clk,
        g: [(pins.g1, G[0][0]), (pins.g2, G[1][0])]
            .map(|(net, name)| In::new(sim, net).named(name)),
        d,
        inside,
        timing,
        held: [None; 4],
        before: Levels {
            clr: Level::Unknown,
            clk: Level::Unknown,
            d: [Level::Unknown; 4],
            g: [Level::Unknown; 2],
        },
        loaded_at: None,
        clocked_at: None,
    };
    sim.powered_spawn(move |cx| {
        let mut chip = chip.clone();
        async move {
            chip.power_up();
            loop {
                // Changes are found here rather than waited for one by one, so
                // that changes at the same instant are all seen.
                first(chip.inputs().map(In::changed)).await;
                chip.step(cx);
            }
        }
    });
}

/// The levels of the 74LS173's inputs at one instant.
#[derive(Clone, Copy)]
struct Levels {
    clr: Level,
    clk: Level,
    d: [Level; 4],
    /// G1 and G2.
    g: [Level; 2],
}

/// A 74LS173 on the board: its pins, its flip-flops and what its task has
/// seen of its inputs.
///
/// The flip-flops drive nets inside the chip, which the three-state buffers
/// that M and N enable drive the Q outputs from.
#[derive(Clone)]
struct Ls173 {
    clr: In,
    clk: In,
    /// G1 and G2.
    g: [In; 2],
    d: [In; 4],
    inside: Vec<Out>,
    timing: Timing,
    /// What the flip-flops hold.
    held: [Option<bool>; 4],
    /// The levels of the inputs before this instant's changes.
    before: Levels,
    /// When CLK last loaded the flip-flops, for the hold time of D.
    loaded_at: Option<Time>,
    /// When CLK last counted at all, for the hold time of G1 and G2.
    clocked_at: Option<Time>,
}

impl Ls173 {
    /// Every input but M and N, each of whose changes the chip looks at.
    fn inputs(&self) -> impl Iterator<Item = In> + use<> {
        [self.clr, self.clk].into_iter().chain(self.d).chain(self.g)
    }

    fn levels(&self) -> Levels {
        Levels {
            clr: self.clr.level(),
            clk: self.clk.level(),
            d: self.d.map(In::level),
            g: self.g.map(In::level),
        }
    }

    /// Drive the flip-flops as they are from power-up: to what CLR says, or
    /// to levels nobody knows.
    fn power_up(&mut self) {
        self.held = cleared(self.clr.bit(), [None; 4]);
        for (bit, pin) in self.inside.iter_mut().enumerate() {
            pin.drive_after(drive(self.held[bit]), Time::ZERO);
        }
        self.before = self.levels();
    }

    /// Act on the inputs' changes at this instant.
    fn step(&mut self, cx: TaskCx) {
        let now = self.levels();
        self.pulses_check(cx);
        self.check_holds(cx, now);
        let before = std::mem::replace(&mut self.before, now);
        let was = self.held;
        let clear = Delays { rise: self.timing.clear_to_q, fall: self.timing.clear_to_q };
        if before.clr != now.clr {
            self.held = cleared(self.clr.bit(), self.held);
        }
        // A clock edge counts only while CLR is low.
        let clk_rose = before.clk != Level::High && now.clk == Level::High;
        let loaded = clk_rose && !self.clr.is_high() && self.clock(cx);
        if self.held != was {
            let delays = if loaded { self.timing.clock_to_q } else { clear };
            for (bit, pin) in self.inside.iter_mut().enumerate() {
                let level = drive(self.held[bit]);
                pin.drive_after(level, delays.to(level));
            }
        }
    }

    /// Report the CLR and CLK pulses that just ended too short.
    fn pulses_check(&self, cx: TaskCx) {
        let pulse = self.timing.requirements.pulse;
        pulse_check(cx, self.clr, self.before.clr, None, Some(("CLR high", pulse)));
        let (low, high) = (("CLK low", pulse), ("CLK high", pulse));
        pulse_check(cx, self.clk, self.before.clk, Some(low), Some(high));
    }

    /// Report the inputs that changed too soon after the edge that sampled
    /// them.
    fn check_holds(&self, cx: TaskCx, now: Levels) {
        let (required, before) = (self.timing.requirements, self.before);
        let at = cx.now();
        let soon_after = |edge: Option<Time>, hold: Time| edge.is_some_and(|edge| at - edge < hold);
        for ((input, [_, _, after, ..]), (was, is)) in
            self.d.iter().zip(NAMES).zip(before.d.iter().zip(&now.d))
        {
            if was != is && soon_after(self.loaded_at, required.d_after_clk) {
                cx.report(Finding::hold_time(input.net(), at, after));
            }
        }
        for ((input, [_, _, after]), (was, is)) in
            self.g.iter().zip(G).zip(before.g.iter().zip(&now.g))
        {
            if was != is && soon_after(self.clocked_at, required.g_after_clk) {
                cx.report(Finding::hold_time(input.net(), at, after));
            }
        }
    }

    /// Take a clock edge while CLR is low: load D while G1 and G2 are both
    /// low. Gives whether it loaded.
    fn clock(&mut self, cx: TaskCx) -> bool {
        let required = self.timing.requirements;
        let at = cx.now();
        let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
        if too_soon(self.clr, required.clr_before_clk) {
            let by = "CLR inactive before CLK↑";
            cx.report(Finding::setup_time(self.clr.net(), at, by));
        }
        for (&input, [_, before_clk, _]) in self.g.iter().zip(G) {
            if too_soon(input, required.g_before_clk) {
                cx.report(Finding::setup_time(input.net(), at, before_clk));
            }
        }
        self.clocked_at = Some(at);
        if self.g.map(In::is_high) != [false, false] {
            return false;
        }
        for (&input, [_, before_clk, ..]) in self.d.iter().zip(NAMES) {
            if too_soon(input, required.d_before_clk) {
                cx.report(Finding::setup_time(input.net(), at, before_clk));
            }
        }
        self.held = self.d.map(take);
        self.loaded_at = Some(at);
        true
    }
}

/// The SN74LS173A's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH", TYPICAL.clock_to_q.rise, MAX.clock_to_q.rise),
            Row::delay("tPHL(CLK-Q)", TYPICAL.clock_to_q.fall, MAX.clock_to_q.fall),
            Row::delay("tPHL(CLR-Q)", TYPICAL.clear_to_q, MAX.clear_to_q),
            Row::delay("tPZH", TYPICAL.enable.rise, MAX.enable.rise),
            Row::delay("tPZL", TYPICAL.enable.fall, MAX.enable.fall),
            Row::delay("tPHZ", TYPICAL.disable.from_high, MAX.disable.from_high),
            Row::delay("tPLZ", TYPICAL.disable.from_low, MAX.disable.from_low),
        ],
    }
};

/// TI's SN74LS173A, from pages 1, 7 and 8 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS173A: Description = Description {
    names: &[("SN74LS173AD", "D16"), ("SN74LS173AN", "N16")],
    pins: &[
        "M", "N", "1Q", "2Q", "3Q", "4Q", "CLK", "GND", "G1", "G2", "4D", "3D", "2D", "1D", "CLR",
        "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_BUS],
    contents: None,
    documents: &[Document::new(
        "SDLS067",
        "A",
        "SN54173, SN54LS173A, SN74173, SN74LS173A 4-bit D-type registers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls173a.pdf",
    )],
    symbols: &[
        ("tPLH", "Delay from CLK to Q rising"),
        ("tPHL(CLK-Q)", "Delay from CLK to Q falling"),
        ("tPHL(CLR-Q)", "Delay from CLR to Q falling"),
        ("tPZH", "Delay from M or N to Q driven high"),
        ("tPZL", "Delay from M or N to Q driven low"),
        ("tPHZ", "Delay from M or N to Q released from high"),
        ("tPLZ", "Delay from M or N to Q released from low"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4750),
        parameters: TABLE,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74LS173A, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS173A`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        m: pin("M"),
        n: pin("N"),
        g1: pin("G1"),
        g2: pin("G2"),
        clk: pin("CLK"),
        clr: pin("CLR"),
        d: NAMES.map(|[d, ..]| pin(d)),
        q: NAMES.map(|[_, _, _, q, _]| pin(q)),
    }
}

#[cfg(test)]
mod tests;
