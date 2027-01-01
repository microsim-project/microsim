//! The 74HC74: two D-type flip-flops with preset and clear.
//!
//! Written from Texas Instruments' SNx4HC74 datasheet, SCLS094 rev F.
//! Other makers' parts behave the same, with their own timing.
//!
//! What happens is in table 8-1 of the datasheet. On a rising edge of CLK,
//! while PRE and CLR are both high, Q takes D and Q̄ its complement. PRE
//! and CLR are active low and act at once, whatever CLK does: PRE sets Q,
//! CLR clears it. While both are low, Q and Q̄ are both high. That does not
//! persist when they return high (note 1): the one still low decides, and
//! when both return high at the same instant, what the flip-flop holds is
//! not known.
//!
//! The inputs are checked against the minimum pulse durations and set-up
//! times of section 6.7, and what misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) or
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding. The model
//! still acts on such an input as if it had been met: on hardware, what
//! happens is not known.
//!
//! The datasheet does not say what a flip-flop holds after power-up. The
//! model does not know either: until it is clocked, preset or cleared, Q
//! and Q̄ are driven to levels nobody knows. So are they while PRE or CLR
//! floats or is at a level nobody knows. A D driven to such a level, as by
//! another flip-flop's Q, is clocked in as an unknown bit. A D that floats
//! is a finding, as is a PRE or CLR that is not a plain 0 or 1 at a clock
//! edge.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::pulse_check;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, Time, first};
use microsim_core::units::Voltage;

use super::outputs::HC_STANDARD;
use super::supply::HC;
use crate::bits::drive;
use crate::description::{Column, Description};

/// The nets one flip-flop's pins are on. Pin names as in the datasheet's
/// section 5, without the flip-flop's number. PRE and CLR are active low.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub d: NetId,
    pub clk: NetId,
    pub pre: NetId,
    pub clr: NetId,
    pub q: NetId,
    /// Q̄.
    pub q_bar: NetId,
}

/// Propagation delays, from the datasheet's section 6.9, and what the chip
/// asks of its inputs, from section 6.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, PRE or CLR to Q or Q̄.
    pub preset_clear_to_q: Time,
    /// tpd, CLK to Q or Q̄.
    pub clock_to_q: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse durations and set-up times, from the datasheet's section
/// 6.7.
///
/// The hold time of D after CLK↑ is 0 ns in every column, so a change at
/// the edge itself is a set-up time missed. The maximum clock frequency is
/// not checked on its own: it is the one that two minimum clock pulses
/// make, 31 MHz from 16 ns and 25 MHz from 20 ns, and those are checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tw, CLK high or low.
    pub clock_pulse: Time,
    /// tw, PRE or CLR low.
    pub preset_clear_pulse: Time,
    /// tsu, D before CLK↑.
    pub d_before_clk: Time,
    /// tsu, PRE or CLR inactive (high) before CLK↑.
    pub inactive_before_clk: Time,
}

impl Requirements {
    /// The minimum at VCC = 4.5 V and 25 °C.
    pub const AT_25C_4V5: Requirements = Requirements {
        clock_pulse: Time::from_ns(16),
        preset_clear_pulse: Time::from_ns(20),
        d_before_clk: Time::from_ns(20),
        inactive_before_clk: Time::from_ns(5),
    };

    /// The SN74HC74's minimum over its temperature range, at VCC = 2 V.
    pub const SN74_2V: Requirements = Requirements {
        clock_pulse: Time::from_ns(100),
        preset_clear_pulse: Time::from_ns(125),
        d_before_clk: Time::from_ns(125),
        inactive_before_clk: Time::from_ns(30),
    };

    /// The SN74HC74's minimum over its temperature range, at VCC = 4.5 V.
    pub const SN74_4V5: Requirements = Requirements {
        clock_pulse: Time::from_ns(20),
        preset_clear_pulse: Time::from_ns(25),
        d_before_clk: Time::from_ns(25),
        inactive_before_clk: Time::from_ns(6),
    };
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C, with the minimum requirements at
    /// 25 °C.
    pub const TYPICAL_4V5: Timing = Timing {
        preset_clear_to_q: Time::from_ns(20),
        clock_to_q: Time::from_ns(20),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The SN74HC74's maximum over its temperature range, at VCC = 4.5 V,
    /// with its minimum requirements over that range.
    pub const MAX_SN74_4V5: Timing = Timing {
        preset_clear_to_q: Time::from_ns(58),
        clock_to_q: Time::from_ns(44),
        requirements: Requirements::SN74_4V5,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            preset_clear_to_q: time("tpd(PRE,CLR-Q)"),
            clock_to_q: time("tpd(CLK-Q)"),
            requirements,
        }
    }
}

/// What findings name each flip-flop's pins by.
struct Names {
    d: &'static str,
    clk: &'static str,
    pre: &'static str,
    clr: &'static str,
    clk_low: &'static str,
    clk_high: &'static str,
    pre_low: &'static str,
    clr_low: &'static str,
    d_before_clk: &'static str,
    pre_before_clk: &'static str,
    clr_before_clk: &'static str,
    q: &'static str,
    q_bar: &'static str,
}

const NAMES: [Names; 2] = [
    Names {
        d: "1D",
        clk: "1CLK",
        pre: "1PRE",
        clr: "1CLR",
        clk_low: "1CLK low",
        clk_high: "1CLK high",
        pre_low: "1PRE low",
        clr_low: "1CLR low",
        d_before_clk: "1D before 1CLK↑",
        pre_before_clk: "1PRE inactive before 1CLK↑",
        clr_before_clk: "1CLR inactive before 1CLK↑",
        q: "1Q",
        q_bar: "1Q̄",
    },
    Names {
        d: "2D",
        clk: "2CLK",
        pre: "2PRE",
        clr: "2CLR",
        clk_low: "2CLK low",
        clk_high: "2CLK high",
        pre_low: "2PRE low",
        clr_low: "2CLR low",
        d_before_clk: "2D before 2CLK↑",
        pre_before_clk: "2PRE inactive before 2CLK↑",
        clr_before_clk: "2CLR inactive before 2CLK↑",
        q: "2Q",
        q_bar: "2Q̄",
    },
];

/// What a flip-flop holding `held` holds, and what Q and Q̄ show, while
/// PRE and CLR are at `pre` and `clr`, as in table 8-1.
///
/// While both are low, it holds nothing anyone knows: what it holds after
/// depends on which returns high first, and when both do at once, nobody
/// knows.
fn preset_clear(
    pre: Option<bool>,
    clr: Option<bool>,
    held: Option<bool>,
) -> (Option<bool>, Option<bool>, Option<bool>) {
    match (pre, clr) {
        (Some(false), Some(false)) => (None, Some(true), Some(true)),
        (Some(false), Some(true)) => (Some(true), Some(true), Some(false)),
        (Some(true), Some(false)) => (Some(false), Some(false), Some(true)),
        (Some(true), Some(true)) => (held, held, held.map(|bit| !bit)),
        _ => (None, None, None),
    }
}

/// Put a 74HC74 on the board: flip-flop 1, then flip-flop 2.
pub fn add(sim: &mut Builder, flip_flops: [Pins; 2], timing: Timing) {
    for (pins, names) in flip_flops.into_iter().zip(&NAMES) {
        flip_flop_add(sim, pins, names, timing);
    }
}

/// Put one of the chip's flip-flops on the board.
fn flip_flop_add(sim: &mut Builder, pins: Pins, names: &'static Names, timing: Timing) {
    let through = HC_STANDARD.of(sim);
    let d = In::new(sim, pins.d).named(names.d);
    let clk = In::new(sim, pins.clk).named(names.clk);
    let pre = In::new(sim, pins.pre).named(names.pre);
    let clr = In::new(sim, pins.clr).named(names.clr);
    let q = Out::delayed(sim, pins.q, timing.clock_to_q, &through).push_pull(sim, names.q);
    let q_bar =
        Out::delayed(sim, pins.q_bar, timing.clock_to_q, &through).push_pull(sim, names.q_bar);

    let required = timing.requirements;
    sim.powered_spawn(move |cx| {
        let (mut q, mut q_bar) = (q.clone(), q_bar.clone());
        async move {
            let controls = [clk, pre, clr];
            let mut before = controls.map(In::level);
            // From power-up, Q and Q̄ are driven, to what PRE and CLR say or to
            // levels nobody knows. `held` is what the flip-flop holds, if
            // anyone knows.
            let (mut held, q_now, q_bar_now) = preset_clear(pre.bit(), clr.bit(), None);
            q.drive_after(drive(q_now), Time::ZERO);
            q_bar.drive_after(drive(q_bar_now), Time::ZERO);
            loop {
                // Edges are found here rather than waited for one by one, so
                // that edges at the same instant, as of PRE and CLR rising
                // together, are all seen.
                first(controls.map(In::changed)).await;
                let now = controls.map(In::level);
                let clk_rose = before[0] != Level::High && now[0] == Level::High;
                let clock = required.clock_pulse;
                pulse_check(
                    cx,
                    clk,
                    before[0],
                    Some((names.clk_low, clock)),
                    Some((names.clk_high, clock)),
                );
                let preset_clear_pulse = required.preset_clear_pulse;
                pulse_check(cx, pre, before[1], Some((names.pre_low, preset_clear_pulse)), None);
                pulse_check(cx, clr, before[2], Some((names.clr_low, preset_clear_pulse)), None);
                let preset_or_clear_changed = before[1..] != now[1..];
                before = now;
                if preset_or_clear_changed {
                    let (q_now, q_bar_now);
                    (held, q_now, q_bar_now) = preset_clear(pre.bit(), clr.bit(), held);
                    q.drive_after(drive(q_now), timing.preset_clear_to_q);
                    q_bar.drive_after(drive(q_bar_now), timing.preset_clear_to_q);
                }
                if !clk_rose {
                    continue;
                }

                // A clock edge, which counts only while PRE and CLR are high.
                let (pre_high, clr_high) = (pre.is_high(), clr.is_high());
                if !(pre_high && clr_high) {
                    continue;
                }
                let at = cx.now();
                let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
                if too_soon(d, required.d_before_clk) {
                    cx.report(Finding::setup_time(d.net(), at, names.d_before_clk));
                }
                for (input, by) in [(pre, names.pre_before_clk), (clr, names.clr_before_clk)] {
                    if too_soon(input, required.inactive_before_clk) {
                        cx.report(Finding::setup_time(input.net(), at, by));
                    }
                }
                held = match d.level() {
                    Level::Unknown => None,
                    _ => Some(d.is_high()),
                };
                q.drive_after(drive(held), timing.clock_to_q);
                q_bar.drive_after(drive(held.map(|bit| !bit)), timing.clock_to_q);
            }
        }
    });
}

/// The SN74HC74's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd(PRE,CLR-Q)", Time::from_ns(70), Time::from_ns(290)),
        Row::delay("tpd(CLK-Q)", Time::from_ns(70), Time::from_ns(220)),
    ],
};

/// The SN74HC74's delays at VCC = 4.5 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_SN74_4V5;
    Table {
        rows: &[
            Row::delay("tpd(PRE,CLR-Q)", TYPICAL.preset_clear_to_q, MAX.preset_clear_to_q),
            Row::delay("tpd(CLK-Q)", TYPICAL.clock_to_q, MAX.clock_to_q),
        ],
    }
};

/// TI's SN74HC74, from sections 5, 6.3, 6.7 and 6.9 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC74: Description = Description {
    names: &[
        ("SN74HC74D", "D14"),
        ("SN74HC74DB", "DB14"),
        ("SN74HC74N", "N14"),
        ("SN74HC74NS", "NS14"),
        ("SN74HC74PW", "PW14"),
    ],
    pins: &[
        "1CLR", "1D", "1CLK", "1PRE", "1Q", "1Q_BAR", "GND", "2Q_BAR", "2Q", "2PRE", "2CLK", "2D",
        "2CLR", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCLS094",
        "F",
        "SNx4HC74 dual D-type positive-edge-triggered flip-flops with clear and preset, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc74.pdf",
    )],
    symbols: &[
        ("tpd(PRE,CLR-Q)", "Delay from PRE or CLR to Q or its complement"),
        ("tpd(CLK-Q)", "Delay from CLK to Q or its complement"),
    ],
    columns: &[
        Column {
            from: Voltage::from_volts(2),
            parameters: SN74_2V,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74_2V, sim));
                None
            },
        },
        Column {
            from: Voltage::from_mv(4500),
            parameters: SN74_4V5,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74_4V5, sim));
                None
            },
        },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74HC74`] by
/// name: flip-flop 1, then flip-flop 2.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> [Pins; 2] {
    NAMES.map(|names| Pins {
        d: pin(names.d),
        clk: pin(names.clk),
        pre: pin(names.pre),
        clr: pin(names.clr),
        q: pin(names.q),
        q_bar: pin(&format!("{}_BAR", names.q)),
    })
}

#[cfg(test)]
mod tests;
