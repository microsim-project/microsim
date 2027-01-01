//! The 74LS107: two J-K flip-flops with clear, clocked on the falling edge.
//!
//! Written from Texas Instruments' SN54LS107A/SN74LS107A datasheet,
//! SDLS036, revised March 1988, a scan. Other makers' parts behave the
//! same, with their own timing.
//!
//! What happens is in the 'LS107A's function table on page 1. CLR is
//! active low and acts at once, whatever CLK does: Q goes low and Q̄ high.
//! While CLR is high, on a falling edge of CLK, J and K low hold, J high
//! sets Q, K high resets it, and both high toggle it. While CLK is high,
//! nothing changes. Q̄ is always the complement of Q.
//!
//! The inputs are checked against the recommended operating conditions of
//! the SN74LS107A (page 5), and what misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime),
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) or
//! [`ClockFrequency`](microsim_core::FindingKind::ClockFrequency) finding.
//! The model still acts on such an input as if it had been met: on
//! hardware, what happens is not known. The datasheet gives a minimum
//! pulse for CLK high but not for CLK low, so the maximum clock frequency,
//! 30 MHz, is checked on its own, between falling edges that clock the
//! flip-flop.
//!
//! The datasheet does not say what a flip-flop holds after power-up. The
//! model does not know either: until it is cleared, set or reset, Q and Q̄
//! are driven to levels nobody knows. A flip-flop that holds a level nobody
//! knows still sets and resets, as those do not depend on it. So are they
//! while CLR floats or is at a level nobody knows. A J or K driven to such
//! a level is clocked in as a bit nobody knows, and the flip-flop holds
//! what its other inputs settle. A J, K or CLR that floats when a clock
//! edge samples it is a finding: TTL inputs left open tend to read high,
//! but the datasheet gives them no level.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::Delays;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::jk;
use super::outputs::LS_STANDARD;
use super::supply::LS;
use crate::description::{Column, Description};

/// The nets one flip-flop's pins are on, by the names of the datasheet's
/// page 1 without the flip-flop's number.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub j: NetId,
    pub k: NetId,
    /// CLK, which clocks the flip-flop on its falling edge.
    pub clk: NetId,
    /// CLR, active low.
    pub clr: NetId,
    pub q: NetId,
    /// Q̄.
    pub q_bar: NetId,
}

/// Propagation delays, from the datasheet's switching characteristics at
/// VCC = 5 V and 25 °C (page 5), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from CLR or CLK to Q or Q̄.
    pub to_q: Delays,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse durations, setup and hold times, and the maximum clock
/// frequency, from the SN74LS107A's recommended operating conditions
/// (page 5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fclock, in hertz.
    pub max_clock_hz: u64,
    /// tw, CLK high.
    pub clock_high: Time,
    /// tw, CLR low.
    pub clear_low: Time,
    /// tsu, J and K before CLK↓.
    pub data_before_clk: Time,
    /// tsu, CLR inactive (high) before CLK↓.
    pub clr_before_clk: Time,
    /// th, J and K after CLK↓.
    pub data_after_clk: Time,
}

impl Requirements {
    /// The SN74LS107A's.
    pub const SN74LS107A: Requirements = Requirements {
        max_clock_hz: 30_000_000,
        clock_high: Time::from_ns(20),
        clear_low: Time::from_ns(25),
        data_before_clk: Time::from_ns(20),
        clr_before_clk: Time::from_ns(25),
        data_after_clk: Time::ZERO,
    };
}

impl Timing {
    /// Typical, with the requirements.
    pub const TYPICAL_5V: Timing =
        Timing { to_q: Delays::ns(15, 15), requirements: Requirements::SN74LS107A };

    /// The maximum, with the requirements.
    pub const MAX_5V: Timing =
        Timing { to_q: Delays::ns(20, 20), requirements: Requirements::SN74LS107A };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing { to_q: Delays { rise: time("tPLH"), fall: time("tPHL") }, requirements }
    }
}

/// What findings name each flip-flop's pins and requirements by.
const NAMES: [jk::Names; 2] = [
    jk::Names {
        j: "1J",
        k: "1K",
        clk: "1CLK",
        pre: "",
        clr: "1CLR",
        q: "1Q",
        q_bar: "1Q̄",
        clk_high: "1CLK high",
        clk_frequency: "1CLK frequency",
        pre_low: "",
        clr_low: "1CLR low",
        j_before_clk: "1J before 1CLK↓",
        k_before_clk: "1K before 1CLK↓",
        pre_before_clk: "",
        clr_before_clk: "1CLR inactive before 1CLK↓",
        j_after_clk: "1J after 1CLK↓",
        k_after_clk: "1K after 1CLK↓",
    },
    jk::Names {
        j: "2J",
        k: "2K",
        clk: "2CLK",
        pre: "",
        clr: "2CLR",
        q: "2Q",
        q_bar: "2Q̄",
        clk_high: "2CLK high",
        clk_frequency: "2CLK frequency",
        pre_low: "",
        clr_low: "2CLR low",
        j_before_clk: "2J before 2CLK↓",
        k_before_clk: "2K before 2CLK↓",
        pre_before_clk: "",
        clr_before_clk: "2CLR inactive before 2CLK↓",
        j_after_clk: "2J after 2CLK↓",
        k_after_clk: "2K after 2CLK↓",
    },
];

/// Put a 74LS107 on the board: flip-flop 1, then flip-flop 2.
pub fn add(sim: &mut Builder, flip_flops: [Pins; 2], timing: Timing) {
    let required = timing.requirements;
    let required = jk::Requirements {
        max_clock_hz: required.max_clock_hz,
        clock_high: required.clock_high,
        clear_low: required.clear_low,
        preset_low: Time::ZERO,
        data_before_clk: required.data_before_clk,
        clr_before_clk: required.clr_before_clk,
        pre_before_clk: Time::ZERO,
        data_after_clk: required.data_after_clk,
    };
    for (pins, names) in flip_flops.into_iter().zip(&NAMES) {
        let pins = jk::Pins {
            j: pins.j,
            k: pins.k,
            clk: pins.clk,
            pre: None,
            clr: pins.clr,
            q: pins.q,
            q_bar: pins.q_bar,
        };
        jk::add(sim, pins, names, timing.to_q, required);
    }
}

/// The SN74LS107A's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH", TYPICAL.to_q.rise, MAX.to_q.rise),
            Row::delay("tPHL", TYPICAL.to_q.fall, MAX.to_q.fall),
        ],
    }
};

/// TI's SN74LS107A, from pages 1 and 5 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS107A: Description = Description {
    names: &[("SN74LS107AD", "D14"), ("SN74LS107AN", "N14")],
    pins: &[
        "1J", "1Q_BAR", "1Q", "1K", "2Q", "2Q_BAR", "GND", "2J", "2CLK", "2CLR", "2K", "1CLK",
        "1CLR", "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS036",
        "1988-03",
        "SN54107, SN54LS107A, SN74107, SN74LS107A dual J-K flip-flops with clear, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls107a.pdf",
    )],
    symbols: &[
        ("tPLH", "Delay from CLK or CLR to Q or its complement rising"),
        ("tPHL", "Delay from CLK or CLR to Q or its complement falling"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4750),
        parameters: TABLE,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74LS107A, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS107A`] by
/// name: flip-flop 1, then flip-flop 2.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> [Pins; 2] {
    NAMES.map(|names| Pins {
        j: pin(names.j),
        k: pin(names.k),
        clk: pin(names.clk),
        clr: pin(names.clr),
        q: pin(names.q),
        q_bar: pin(&format!("{}_BAR", names.q)),
    })
}

#[cfg(test)]
mod tests;
