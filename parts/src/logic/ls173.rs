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
//! [`buffer`](fn@microsim_logic::buffer::buffer) shows on its Q while M and N
//! are low.

use microsim_core::Finding;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Sim, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::buffer::{self, Disable, buffer};
use microsim_logic::check::check_pulse;
use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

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
}

/// What findings name each flip-flop's pins by: D, D before CLK↑, D after
/// CLK↑, Q and the net inside the chip that its flip-flop drives.
const NAMES: [[&str; 5]; 4] = [
    [
        "74LS173 1D",
        "74LS173 1D before CLK↑",
        "74LS173 1D after CLK↑",
        "74LS173 1Q",
        "74LS173 1Q inside",
    ],
    [
        "74LS173 2D",
        "74LS173 2D before CLK↑",
        "74LS173 2D after CLK↑",
        "74LS173 2Q",
        "74LS173 2Q inside",
    ],
    [
        "74LS173 3D",
        "74LS173 3D before CLK↑",
        "74LS173 3D after CLK↑",
        "74LS173 3Q",
        "74LS173 3Q inside",
    ],
    [
        "74LS173 4D",
        "74LS173 4D before CLK↑",
        "74LS173 4D after CLK↑",
        "74LS173 4Q",
        "74LS173 4Q inside",
    ],
];

/// What findings name G1 and G2 by: the pin, before CLK↑ and after CLK↑.
const G: [[&str; 3]; 2] = [
    ["74LS173 G1", "74LS173 G1 before CLK↑", "74LS173 G1 after CLK↑"],
    ["74LS173 G2", "74LS173 G2 before CLK↑", "74LS173 G2 after CLK↑"],
];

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
#[expect(
    clippy::too_many_lines,
    reason = "the part's behaviour is one task whose loop keeps its state in locals"
)]
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let clr = In::new(sim, pins.clr).named("74LS173 CLR");
    let clk = In::new(sim, pins.clk).named("74LS173 CLK");
    let g =
        [(pins.g1, G[0][0]), (pins.g2, G[1][0])].map(|(net, name)| In::new(sim, net).named(name));
    let controls =
        [In::new(sim, pins.m).named("74LS173 M"), In::new(sim, pins.n).named("74LS173 N")];
    let mut d = [clk; 4];
    let mut inside = Vec::with_capacity(4);
    let delays = buffer::Timing {
        propagation: Delays::ns(0, 0),
        enable: timing.enable,
        disable: timing.disable,
    };
    for (index, [name, _, _, q_name, inside_name]) in NAMES.into_iter().enumerate() {
        d[index] = In::new(sim, pins.d[index]).named(name);
        let net = sim.add_net(inside_name);
        inside.push(Out::delayed(sim, net, Time::ZERO));
        let output = Out::delayed(sim, pins.q[index], Time::ZERO).push_pull(sim, q_name);
        buffer(sim, In::new(sim, net), controls, enabled, output, delays);
    }

    let required = timing.requirements;
    sim.spawn(move |cx| async move {
        // From power-up, each flip-flop drives what CLR says or a level
        // nobody knows.
        let mut held = cleared(clr.bit(), [None; 4]);
        for (bit, pin) in inside.iter_mut().enumerate() {
            pin.drive_after(drive(held[bit]), Time::ZERO);
        }
        let mut before = (clr.level(), clk.level(), d.map(In::level), g.map(In::level));
        // When CLK last loaded the flip-flops, and last counted at all, for
        // the hold times.
        let (mut loaded_at, mut clocked_at): (Option<Time>, Option<Time>) = (None, None);
        loop {
            // Changes are found here rather than waited for one by one, so
            // that changes at the same instant are all seen.
            first([clr, clk].into_iter().chain(d).chain(g).map(In::changed)).await;
            let now = (clr.level(), clk.level(), d.map(In::level), g.map(In::level));
            let at = cx.now();
            let pulse = required.pulse;
            check_pulse(cx, clr, before.0, None, Some(("74LS173 CLR high", pulse)));
            let (low, high) = (("74LS173 CLK low", pulse), ("74LS173 CLK high", pulse));
            check_pulse(cx, clk, before.1, Some(low), Some(high));
            let soon_after =
                |edge: Option<Time>, hold: Time| edge.is_some_and(|edge| at - edge < hold);
            for ((input, [_, _, after, ..]), (was, is)) in
                d.iter().zip(NAMES).zip(before.2.iter().zip(&now.2))
            {
                if was != is && soon_after(loaded_at, required.d_after_clk) {
                    cx.report(Finding::hold_time(input.net(), at, after));
                }
            }
            for ((input, [_, _, after]), (was, is)) in
                g.iter().zip(G).zip(before.3.iter().zip(&now.3))
            {
                if was != is && soon_after(clocked_at, required.g_after_clk) {
                    cx.report(Finding::hold_time(input.net(), at, after));
                }
            }
            let clr_changed = before.0 != now.0;
            let clk_rose = before.1 != Level::High && now.1 == Level::High;
            before = now;

            let was = held;
            let mut delays = Delays { rise: timing.clear_to_q, fall: timing.clear_to_q };
            if clr_changed {
                held = cleared(clr.bit(), held);
            }
            // A clock edge counts only while CLR is low.
            if clk_rose && !clr.is_high() {
                let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
                if too_soon(clr, required.clr_before_clk) {
                    let by = "74LS173 CLR inactive before CLK↑";
                    cx.report(Finding::setup_time(clr.net(), at, by));
                }
                for (&input, [_, before_clk, _]) in g.iter().zip(G) {
                    if too_soon(input, required.g_before_clk) {
                        cx.report(Finding::setup_time(input.net(), at, before_clk));
                    }
                }
                clocked_at = Some(at);
                let loads = g.map(In::is_high) == [false, false];
                if loads {
                    for (&input, [_, before_clk, ..]) in d.iter().zip(NAMES) {
                        if too_soon(input, required.d_before_clk) {
                            cx.report(Finding::setup_time(input.net(), at, before_clk));
                        }
                    }
                    held = d.map(take);
                    loaded_at = Some(at);
                    delays = timing.clock_to_q;
                }
            }
            if held == was {
                continue;
            }
            for (bit, pin) in inside.iter_mut().enumerate() {
                let level = drive(held[bit]);
                pin.drive_after(level, delays.to(level));
            }
        }
    });
}

/// The pins of the SN74LS173A's D and N packages: 16, with VCC on 16 and GND on
/// 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        m: pin(1),
        n: pin(2),
        g1: pin(9),
        g2: pin(10),
        clk: pin(7),
        clr: pin(15),
        d: [14, 13, 12, 11].map(&pin),
        q: [3, 4, 5, 6].map(&pin),
    }
}

#[cfg(test)]
mod tests;
