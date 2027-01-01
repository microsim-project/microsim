//! The 74LS76: two J-K flip-flops with preset and clear, clocked on the
//! falling edge.
//!
//! Written from Texas Instruments' SN5476/SN54LS76A/SN7476/SN74LS76A
//! datasheet, SDLS121, revised March 1988, a scan. Other makers' parts
//! behave the same, with their own timing. The 7476 of the same datasheet
//! is a master-slave flip-flop that takes J and K while CLK is high, and is
//! not this model.
//!
//! What happens is in the 'LS76A's function table on page 1. PRE and CLR
//! are active low and act at once, whatever CLK does: PRE sets Q, CLR
//! clears it. While both are low, Q and Q̄ are both high, which "will not
//! persist when either preset or clear returns to its inactive (high)
//! level": the one still low decides, and when both return high at the same
//! instant, what the flip-flop holds is not known. While PRE and CLR are
//! high, on a falling edge of CLK, J and K low hold, J high sets Q, K high
//! resets it, and both high toggle it. While CLK is high, nothing changes.
//!
//! The inputs are checked against the recommended operating conditions of
//! the SN74LS76A (page 6), and what misses them is reported as a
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
//! model does not know either: until it is preset, cleared or clocked, Q
//! and Q̄ are driven to levels nobody knows. So are they while PRE or CLR
//! floats or is at a level nobody knows. A J or K driven to such a level is
//! clocked in as a bit nobody knows, and the flip-flop holds what its other
//! inputs settle. A J, K, PRE or CLR that floats when a clock edge samples
//! it is a finding: TTL inputs left open tend to read high, but the
//! datasheet gives them no level.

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
    /// PRE, active low.
    pub pre: NetId,
    /// CLR, active low.
    pub clr: NetId,
    pub q: NetId,
    /// Q̄.
    pub q_bar: NetId,
}

/// Propagation delays, from the datasheet's switching characteristics at
/// VCC = 5 V and 25 °C (page 6), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from PRE, CLR or CLK to Q or Q̄.
    pub to_q: Delays,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse durations, setup and hold times, and the maximum clock
/// frequency, from the SN74LS76A's recommended operating conditions
/// (page 6).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fclock, in hertz.
    pub max_clock_hz: u64,
    /// tw, CLK high.
    pub clock_high: Time,
    /// tw, PRE or CLR low.
    pub preset_clear_low: Time,
    /// tsu, J and K before CLK↓.
    pub data_before_clk: Time,
    /// tsu, CLR inactive (high) before CLK↓.
    pub clr_before_clk: Time,
    /// tsu, PRE inactive (high) before CLK↓.
    pub pre_before_clk: Time,
    /// th, J and K after CLK↓.
    pub data_after_clk: Time,
}

impl Requirements {
    /// The SN74LS76A's.
    pub const SN74LS76A: Requirements = Requirements {
        max_clock_hz: 30_000_000,
        clock_high: Time::from_ns(20),
        preset_clear_low: Time::from_ns(25),
        data_before_clk: Time::from_ns(20),
        clr_before_clk: Time::from_ns(20),
        pre_before_clk: Time::from_ns(25),
        data_after_clk: Time::ZERO,
    };
}

impl Timing {
    /// Typical, with the requirements.
    pub const TYPICAL_5V: Timing =
        Timing { to_q: Delays::ns(15, 15), requirements: Requirements::SN74LS76A };

    /// The maximum, with the requirements.
    pub const MAX_5V: Timing =
        Timing { to_q: Delays::ns(20, 20), requirements: Requirements::SN74LS76A };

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
        pre: "1PRE",
        clr: "1CLR",
        q: "1Q",
        q_bar: "1Q̄",
        clk_high: "1CLK high",
        clk_frequency: "1CLK frequency",
        pre_low: "1PRE low",
        clr_low: "1CLR low",
        j_before_clk: "1J before 1CLK↓",
        k_before_clk: "1K before 1CLK↓",
        pre_before_clk: "1PRE inactive before 1CLK↓",
        clr_before_clk: "1CLR inactive before 1CLK↓",
        j_after_clk: "1J after 1CLK↓",
        k_after_clk: "1K after 1CLK↓",
    },
    jk::Names {
        j: "2J",
        k: "2K",
        clk: "2CLK",
        pre: "2PRE",
        clr: "2CLR",
        q: "2Q",
        q_bar: "2Q̄",
        clk_high: "2CLK high",
        clk_frequency: "2CLK frequency",
        pre_low: "2PRE low",
        clr_low: "2CLR low",
        j_before_clk: "2J before 2CLK↓",
        k_before_clk: "2K before 2CLK↓",
        pre_before_clk: "2PRE inactive before 2CLK↓",
        clr_before_clk: "2CLR inactive before 2CLK↓",
        j_after_clk: "2J after 2CLK↓",
        k_after_clk: "2K after 2CLK↓",
    },
];

/// Put a 74LS76 on the board: flip-flop 1, then flip-flop 2.
pub fn add(sim: &mut Builder, flip_flops: [Pins; 2], timing: Timing) {
    let required = timing.requirements;
    let required = jk::Requirements {
        max_clock_hz: required.max_clock_hz,
        clock_high: required.clock_high,
        clear_low: required.preset_clear_low,
        preset_low: required.preset_clear_low,
        data_before_clk: required.data_before_clk,
        clr_before_clk: required.clr_before_clk,
        pre_before_clk: required.pre_before_clk,
        data_after_clk: required.data_after_clk,
    };
    for (pins, names) in flip_flops.into_iter().zip(&NAMES) {
        let pins = jk::Pins {
            j: pins.j,
            k: pins.k,
            clk: pins.clk,
            pre: Some(pins.pre),
            clr: pins.clr,
            q: pins.q,
            q_bar: pins.q_bar,
        };
        jk::add(sim, pins, names, timing.to_q, required);
    }
}

/// The SN74LS76A's delays, typical and at most, at VCC = 5 V and 25 °C.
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

/// TI's SN74LS76A, from pages 1 and 6 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply. Page 6 has
/// 5.75 V as the highest supply. That is more than the SN54LS76A's 5.5 V beside
/// it, and SDLS036 page 5 gives the SN74LS107A, the same flip-flop without PRE,
/// 5.25 V, as other datasheets give the rest of the family. The lower one is
/// taken, so that a supply that may be too high is a finding.
pub static SN74LS76A: Description = Description {
    names: &[("SN74LS76AD", "D16"), ("SN74LS76AN", "N16")],
    pins: &[
        "1CLK", "1PRE", "1CLR", "1J", "VCC", "2CLK", "2PRE", "2CLR", "2J", "2Q_BAR", "2Q", "2K",
        "GND", "1Q_BAR", "1Q", "1K",
    ],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS121",
        "1988-03",
        "SN5476, SN54LS76A, SN7476, SN74LS76A dual J-K flip-flops with preset and clear, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn54ls76a.pdf",
    )],
    symbols: &[
        ("tPLH", "Delay from CLK, PRE or CLR to Q or its complement rising"),
        ("tPHL", "Delay from CLK, PRE or CLR to Q or its complement falling"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4750),
        parameters: TABLE,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74LS76A, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS76A`] by
/// name: flip-flop 1, then flip-flop 2.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> [Pins; 2] {
    NAMES.map(|names| Pins {
        j: pin(names.j),
        k: pin(names.k),
        clk: pin(names.clk),
        pre: pin(names.pre),
        clr: pin(names.clr),
        q: pin(names.q),
        q_bar: pin(&format!("{}_BAR", names.q)),
    })
}

#[cfg(test)]
mod tests;
