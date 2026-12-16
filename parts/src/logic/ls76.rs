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

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Sim, Time};
use microsim_logic::Delays;
use microsim_logic::package::Package;

use super::jk;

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
}

/// What findings name each flip-flop's pins and requirements by.
const NAMES: [jk::Names; 2] = [
    jk::Names {
        j: "74LS76 1J",
        k: "74LS76 1K",
        clk: "74LS76 1CLK",
        pre: "74LS76 1PRE",
        clr: "74LS76 1CLR",
        q: "74LS76 1Q",
        q_bar: "74LS76 1Q̄",
        clk_high: "74LS76 1CLK high",
        clk_frequency: "74LS76 1CLK frequency",
        pre_low: "74LS76 1PRE low",
        clr_low: "74LS76 1CLR low",
        j_before_clk: "74LS76 1J before 1CLK↓",
        k_before_clk: "74LS76 1K before 1CLK↓",
        pre_before_clk: "74LS76 1PRE inactive before 1CLK↓",
        clr_before_clk: "74LS76 1CLR inactive before 1CLK↓",
        j_after_clk: "74LS76 1J after 1CLK↓",
        k_after_clk: "74LS76 1K after 1CLK↓",
    },
    jk::Names {
        j: "74LS76 2J",
        k: "74LS76 2K",
        clk: "74LS76 2CLK",
        pre: "74LS76 2PRE",
        clr: "74LS76 2CLR",
        q: "74LS76 2Q",
        q_bar: "74LS76 2Q̄",
        clk_high: "74LS76 2CLK high",
        clk_frequency: "74LS76 2CLK frequency",
        pre_low: "74LS76 2PRE low",
        clr_low: "74LS76 2CLR low",
        j_before_clk: "74LS76 2J before 2CLK↓",
        k_before_clk: "74LS76 2K before 2CLK↓",
        pre_before_clk: "74LS76 2PRE inactive before 2CLK↓",
        clr_before_clk: "74LS76 2CLR inactive before 2CLK↓",
        j_after_clk: "74LS76 2J after 2CLK↓",
        k_after_clk: "74LS76 2K after 2CLK↓",
    },
];

/// Put a 74LS76 on the board: flip-flop 1, then flip-flop 2.
pub fn add(sim: &mut Sim, flip_flops: [Pins; 2], timing: Timing) {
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

/// The pins of the SN74LS76A's D and N packages: 16, with VCC on 5 and GND
/// on 13.
pub const PACKAGE: Package =
    Package { pins: 16, vcc: 5, gnd: 13, second_vcc: None, second_gnd: None };

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [Pins; 2] {
    [
        Pins {
            clk: pin(1),
            pre: pin(2),
            clr: pin(3),
            j: pin(4),
            k: pin(16),
            q: pin(15),
            q_bar: pin(14),
        },
        Pins {
            clk: pin(6),
            pre: pin(7),
            clr: pin(8),
            j: pin(9),
            k: pin(12),
            q: pin(11),
            q_bar: pin(10),
        },
    ]
}

#[cfg(test)]
mod tests;
