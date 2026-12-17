//! The 74LS161: a synchronous 4-bit binary counter with direct clear.
//!
//! Written from Texas Instruments' SN54LS161A/SN74LS161A datasheet,
//! SDLS060, revised March 1988, a scan that covers the '160 to '163. Other
//! makers' parts behave the same, with their own timing.
//!
//! CLR is active low and acts at once, whatever CLK does: it clears every
//! flip-flop (page 1). While CLR is high, on a rising edge of CLK, the
//! counter takes A to D while LOAD is low, whatever the count enables do.
//! While LOAD is high, it counts up, from 15 to 0, if ENP and ENT are both
//! high, and holds its count if either is low (pages 1 and 2). RCO is high
//! while ENT is high and the count is 15 (page 2, and the logic diagram on
//! page 7).
//!
//! The inputs are checked against the recommended operating conditions of
//! the SN74LS161A (page 14), and what misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met: on hardware, what
//! happens is not known. Page 2 says that the function "will be dictated
//! solely by the conditions meeting the stable setup and hold times", so
//! the inputs are checked around the edges at which they decide anything:
//! LOAD at every edge, A to D at an edge that loads, and ENP and ENT at an
//! edge that does not. The maximum clock frequency, 25 MHz, is checked
//! too, between the edges that clock the counter, though two minimum clock
//! pulses of 25 ns make 20 MHz, so a clock too fast misses those first.
//!
//! The datasheet does not say what the counter holds after power-up. The
//! model does not know either: until it is loaded or cleared, its outputs
//! are driven to levels nobody knows. A count that is partly unknown still
//! counts: a bit whose carry in is known stays known. A data input driven
//! to a level nobody knows is loaded as a bit nobody knows. While CLR floats
//! or is at a level nobody knows, so is the count. A CLR, LOAD, ENP, ENT or
//! data input that floats or is at a level nobody knows when an edge
//! samples it is a finding: TTL inputs left open tend to read high, but the
//! datasheet gives them no level.
//!
//! # Timing
//!
//! The outputs follow CLK, CLR and ENT after the delays of the switching
//! characteristics (page 15). The datasheet gives no delay from CLR to RCO,
//! which is gated from the flip-flops' outputs (page 7): the model takes
//! the delay from CLR to Q.

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Sim, Time};
use microsim_logic::Delays;
use microsim_logic::package::Package;

use super::counter;

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CLR, active low.
    pub clr: NetId,
    /// CLK.
    pub clk: NetId,
    /// LOAD, active low.
    pub load: NetId,
    /// ENP, a count enable.
    pub enp: NetId,
    /// ENT, the other count enable, which also enables RCO.
    pub ent: NetId,
    /// A to D, A the least significant.
    pub data: [NetId; 4],
    /// QA to QD, QA the least significant.
    pub q: [NetId; 4],
    /// RCO, the ripple carry output.
    pub rco: NetId,
}

/// Propagation delays, from the datasheet's switching characteristics at
/// VCC = 5 V and 25 °C (page 15), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from CLK to any Q, whether LOAD is high or low.
    pub clock_to_q: Delays,
    /// tPLH and tPHL, from CLK to RCO.
    pub clock_to_rco: Delays,
    /// tPLH and tPHL, from ENT to RCO.
    pub ent_to_rco: Delays,
    /// tPHL, from CLR to any Q.
    pub clear_to_q: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// The maximum clock frequency, and minimum pulse widths, setup times and
/// hold time, from the SN74LS161A's recommended operating conditions
/// (page 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fclock, the clock frequency, at most.
    pub max_clock_hz: u64,
    /// tw(clock), CLK high or low.
    pub clock_pulse: Time,
    /// tw(clear), CLR low.
    pub clear_pulse: Time,
    /// tsu, A to D before CLK↑.
    pub data_before_clk: Time,
    /// tsu, ENP or ENT before CLK↑.
    pub enable_before_clk: Time,
    /// tsu, LOAD before CLK↑, low or in its inactive state alike.
    pub load_before_clk: Time,
    /// tsu, CLR in its inactive state before CLK↑.
    pub clr_before_clk: Time,
    /// th, any input after CLK↑.
    pub after_clk: Time,
}

impl Requirements {
    /// The SN74LS161A's minimum.
    pub const SN74LS161A: Requirements = Requirements {
        max_clock_hz: 25_000_000,
        clock_pulse: Time::from_ns(25),
        clear_pulse: Time::from_ns(20),
        data_before_clk: Time::from_ns(20),
        enable_before_clk: Time::from_ns(20),
        load_before_clk: Time::from_ns(20),
        clr_before_clk: Time::from_ns(25),
        after_clk: Time::from_ns(3),
    };
}

impl Timing {
    /// Typical, with the minimum requirements.
    pub const TYPICAL_5V: Timing = Timing {
        clock_to_q: Delays::ns(13, 18),
        clock_to_rco: Delays::ns(20, 18),
        ent_to_rco: Delays::ns(9, 9),
        clear_to_q: Time::from_ns(20),
        requirements: Requirements::SN74LS161A,
    };

    /// The maximum, with the minimum requirements.
    pub const MAX_5V: Timing = Timing {
        clock_to_q: Delays::ns(24, 27),
        clock_to_rco: Delays::ns(35, 35),
        ent_to_rco: Delays::ns(14, 14),
        clear_to_q: Time::from_ns(28),
        requirements: Requirements::SN74LS161A,
    };
}

/// What findings name the chip's pins and requirements by.
const NAMES: counter::Names = counter::Names {
    clr: "74LS161 CLR",
    clk: "74LS161 CLK",
    load: "74LS161 LOAD",
    enables: [
        ["74LS161 ENP", "74LS161 ENP before CLK↑", "74LS161 ENP after CLK↑"],
        ["74LS161 ENT", "74LS161 ENT before CLK↑", "74LS161 ENT after CLK↑"],
    ],
    data: [
        ["74LS161 A", "74LS161 A before CLK↑", "74LS161 A after CLK↑", "74LS161 QA"],
        ["74LS161 B", "74LS161 B before CLK↑", "74LS161 B after CLK↑", "74LS161 QB"],
        ["74LS161 C", "74LS161 C before CLK↑", "74LS161 C after CLK↑", "74LS161 QC"],
        ["74LS161 D", "74LS161 D before CLK↑", "74LS161 D after CLK↑", "74LS161 QD"],
    ],
    rco: "74LS161 RCO",
    clr_low: "74LS161 CLR low",
    clk_low: "74LS161 CLK low",
    clk_high: "74LS161 CLK high",
    clk_frequency: "74LS161 CLK frequency",
    clr_before_clk: "74LS161 CLR inactive before CLK↑",
    load_before_clk: "74LS161 LOAD before CLK↑",
    load_after_clk: "74LS161 LOAD after CLK↑",
};

/// Put a 74LS161 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let pins = counter::Pins {
        clr: pins.clr,
        clk: pins.clk,
        load: pins.load,
        enp: pins.enp,
        ent: pins.ent,
        data: pins.data,
        q: pins.q,
        rco: pins.rco,
    };
    let required = timing.requirements;
    let required = counter::Requirements {
        max_clock_hz: required.max_clock_hz,
        clock_low: required.clock_pulse,
        clock_high: Some(required.clock_pulse),
        clear_pulse: required.clear_pulse,
        data_before_clk: required.data_before_clk,
        enable_before_clk: required.enable_before_clk,
        load_before_clk: required.load_before_clk,
        clr_before_clk: required.clr_before_clk,
        data_after_clk: required.after_clk,
        enable_after_clk: required.after_clk,
        load_after_clk: required.after_clk,
    };
    let timing = counter::Timing {
        clock_to_q: timing.clock_to_q,
        clock_to_rco: timing.clock_to_rco,
        ent_to_rco: timing.ent_to_rco,
        clear_to_q: timing.clear_to_q,
        clear_to_rco: timing.clear_to_q,
    };
    counter::add(sim, pins, &NAMES, timing, required);
}

/// The pins of the SN74LS161A's D and N packages: 16, with VCC on 16 and GND on
/// 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        clr: pin(1),
        clk: pin(2),
        load: pin(9),
        enp: pin(7),
        ent: pin(10),
        data: [3, 4, 5, 6].map(&pin),
        q: [14, 13, 12, 11].map(&pin),
        rco: pin(15),
    }
}

#[cfg(test)]
mod tests;
