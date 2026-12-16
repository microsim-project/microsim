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

use microsim_core::Finding;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Sim, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::check::{check_frequency, check_pulse};
use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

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
}

/// What findings name each flip-flop's pins and requirements by.
struct Names {
    j: &'static str,
    k: &'static str,
    clk: &'static str,
    clr: &'static str,
    q: &'static str,
    q_bar: &'static str,
    clk_high: &'static str,
    clk_frequency: &'static str,
    clr_low: &'static str,
    j_before_clk: &'static str,
    k_before_clk: &'static str,
    clr_before_clk: &'static str,
    j_after_clk: &'static str,
    k_after_clk: &'static str,
}

const NAMES: [Names; 2] = [
    Names {
        j: "74LS107 1J",
        k: "74LS107 1K",
        clk: "74LS107 1CLK",
        clr: "74LS107 1CLR",
        q: "74LS107 1Q",
        q_bar: "74LS107 1Q̄",
        clk_high: "74LS107 1CLK high",
        clk_frequency: "74LS107 1CLK frequency",
        clr_low: "74LS107 1CLR low",
        j_before_clk: "74LS107 1J before 1CLK↓",
        k_before_clk: "74LS107 1K before 1CLK↓",
        clr_before_clk: "74LS107 1CLR inactive before 1CLK↓",
        j_after_clk: "74LS107 1J after 1CLK↓",
        k_after_clk: "74LS107 1K after 1CLK↓",
    },
    Names {
        j: "74LS107 2J",
        k: "74LS107 2K",
        clk: "74LS107 2CLK",
        clr: "74LS107 2CLR",
        q: "74LS107 2Q",
        q_bar: "74LS107 2Q̄",
        clk_high: "74LS107 2CLK high",
        clk_frequency: "74LS107 2CLK frequency",
        clr_low: "74LS107 2CLR low",
        j_before_clk: "74LS107 2J before 2CLK↓",
        k_before_clk: "74LS107 2K before 2CLK↓",
        clr_before_clk: "74LS107 2CLR inactive before 2CLK↓",
        j_after_clk: "74LS107 2J after 2CLK↓",
        k_after_clk: "74LS107 2K after 2CLK↓",
    },
];

/// What a flip-flop that holds `q` holds after a falling edge of CLK with
/// `j` and `k`, as the function table says. Where an input is not known,
/// the result is known only if every level it could have gives the same.
fn clocked(j: Option<bool>, k: Option<bool>, q: Option<bool>) -> Option<bool> {
    let levels = |bit: Option<bool>| match bit {
        Some(bit) => vec![bit],
        None => vec![false, true],
    };
    let mut results = levels(j).into_iter().flat_map(|j| {
        levels(k).into_iter().flat_map(move |k| {
            levels(q).into_iter().map(move |q| match (j, k) {
                (false, false) => q,
                (true, false) => true,
                (false, true) => false,
                (true, true) => !q,
            })
        })
    });
    let first = results.next().expect("at least one");
    results.all(|result| result == first).then_some(first)
}

/// The bit a J or K gives the flip-flop: none for a level nobody knows. A
/// floating input is a finding, and reads as low.
fn take(input: In) -> Option<bool> {
    match input.level() {
        Level::Unknown => None,
        _ => Some(input.is_high()),
    }
}

/// Put a 74LS107 on the board: flip-flop 1, then flip-flop 2.
pub fn add(sim: &mut Sim, flip_flops: [Pins; 2], timing: Timing) {
    for (pins, names) in flip_flops.into_iter().zip(&NAMES) {
        add_flip_flop(sim, pins, names, timing);
    }
}

/// Put one of the chip's flip-flops on the board.
fn add_flip_flop(sim: &mut Sim, pins: Pins, names: &'static Names, timing: Timing) {
    let j = In::new(sim, pins.j).named(names.j);
    let k = In::new(sim, pins.k).named(names.k);
    let clk = In::new(sim, pins.clk).named(names.clk);
    let clr = In::new(sim, pins.clr).named(names.clr);
    let mut q = Out::delayed(sim, pins.q, Time::ZERO).push_pull(sim, names.q);
    let mut q_bar = Out::delayed(sim, pins.q_bar, Time::ZERO).push_pull(sim, names.q_bar);

    let required = timing.requirements;
    sim.spawn(move |cx| async move {
        let mut show = |held: Option<bool>, delays: Delays| {
            for (pin, bit) in [(&mut q, held), (&mut q_bar, held.map(|bit| !bit))] {
                let level = drive(bit);
                pin.drive_after(level, delays.to(level));
            }
        };
        // From power-up, Q and Q̄ are driven, to what CLR says or to levels
        // nobody knows.
        let mut held = match clr.bit() {
            Some(false) => Some(false),
            _ => None,
        };
        show(held, Delays::ns(0, 0));
        let inputs = [clk, clr, j, k];
        let mut before = inputs.map(In::level);
        // When CLK last clocked the flip-flop, for the hold time and the
        // clock frequency.
        let mut clocked_at: Option<Time> = None;
        loop {
            // Changes are found here rather than waited for one by one, so
            // that changes at the same instant are all seen.
            first(inputs.map(In::changed)).await;
            let now = inputs.map(In::level);
            let at = cx.now();
            check_pulse(cx, clk, before[0], None, Some((names.clk_high, required.clock_high)));
            check_pulse(cx, clr, before[1], Some((names.clr_low, required.clear_low)), None);
            let soon_after = clocked_at.is_some_and(|edge| at - edge < required.data_after_clk);
            for (input, by, index) in [(j, names.j_after_clk, 2), (k, names.k_after_clk, 3)] {
                if before[index] != now[index] && soon_after {
                    cx.report(Finding::hold_time(input.net(), at, by));
                }
            }
            let clr_changed = before[1] != now[1];
            let clk_fell = before[0] != Level::Low && now[0] == Level::Low;
            before = now;

            let was = held;
            if clr_changed {
                held = match clr.bit() {
                    Some(false) => Some(false),
                    Some(true) => held,
                    None => None,
                };
            }
            // A clock edge counts only while CLR is high.
            if clk_fell && clr.is_high() {
                check_frequency(cx, clk, clocked_at, required.max_clock_hz, names.clk_frequency);
                let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
                for (input, by) in [(j, names.j_before_clk), (k, names.k_before_clk)] {
                    if too_soon(input, required.data_before_clk) {
                        cx.report(Finding::setup_time(input.net(), at, by));
                    }
                }
                if too_soon(clr, required.clr_before_clk) {
                    cx.report(Finding::setup_time(clr.net(), at, names.clr_before_clk));
                }
                held = clocked(take(j), take(k), held);
                clocked_at = Some(at);
            }
            if held != was {
                show(held, timing.to_q);
            }
        }
    });
}

/// The pins of the SN74LS107A's D and N packages: 14, with VCC on 14 and GND on 7.
pub const PACKAGE: Package = Package::dip(14);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [Pins; 2] {
    [
        Pins { j: pin(1), k: pin(4), clk: pin(12), clr: pin(13), q: pin(3), q_bar: pin(2) },
        Pins { j: pin(8), k: pin(11), clk: pin(9), clr: pin(10), q: pin(5), q_bar: pin(6) },
    ]
}

#[cfg(test)]
mod tests;
