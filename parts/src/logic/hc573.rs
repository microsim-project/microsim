//! The 74HC573: eight transparent D-type latches with 3-state outputs.
//!
//! Written from Texas Instruments' SNx4HC573A datasheet, SCLS147 rev G.
//! Other makers' parts behave the same, with their own timing.
//!
//! While LE is high, each latch follows its D. When LE falls, it holds the
//! level D had. Q shows the latch while OE is low, and is in the
//! high-impedance state while OE is high (table 8-1). OE does not affect
//! the latches: they take new data while the outputs are off (section
//! 8.1).
//!
//! The inputs are checked against the minimum pulse duration, set-up time
//! and hold time of section 6.6, and what misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met.
//!
//! The outputs are push-pull: while one drives its net, another driver
//! that drives the net too is a
//! [`Contention`](microsim_core::FindingKind::Contention) finding. Section
//! 8.1 asks for a pull-up on OE, to keep the outputs off the bus during
//! power up: while OE floats or is at a level nobody knows, the outputs are
//! driven to a level nobody knows.
//!
//! The datasheet does not say what the latches hold after power-up. The
//! model does not know either: until LE has been high, a latch's bit is
//! not known, and an enabled output that shows it is driven to a level
//! nobody knows. So are the latches while LE floats or is at a level
//! nobody knows. A D driven to such a level gives a bit nobody knows, and
//! one that floats is a finding when LE falls and the latch holds it.

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Time, first};

use microsim_logic::bits::Bits;
use microsim_logic::check::check_pulse;
use microsim_logic::{In, Out};

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 5.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// OE, active low.
    pub oe: NetId,
    pub le: NetId,
    /// 1D to 8D.
    pub d: [NetId; 8],
    /// 1Q to 8Q.
    pub q: [NetId; 8],
}

/// Propagation, enable and disable times, from the datasheet's section
/// 6.7, and what the chip asks of its inputs, from section 6.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from D to Q.
    pub d_to_q: Time,
    /// tpd, from LE to any Q.
    pub le_to_q: Time,
    /// ten, from OE to any Q.
    pub enable: Time,
    /// tdis, from OE to any Q.
    pub disable: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse duration, set-up time and hold time, from the datasheet's
/// section 6.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tw, LE high.
    pub le_pulse: Time,
    /// tsu, data before LE↓.
    pub d_before_le: Time,
    /// th, data after LE↓.
    pub d_after_le: Time,
}

impl Requirements {
    /// The minimum at VCC = 4.5 V and 25 °C.
    pub const AT_25C_4V5: Requirements = Requirements {
        le_pulse: Time::from_ns(16),
        d_before_le: Time::from_ns(10),
        d_after_le: Time::from_ns(5),
    };

    /// The SN74HC573A's minimum over its temperature range, at VCC = 4.5 V.
    pub const SN74_4V5: Requirements = Requirements {
        le_pulse: Time::from_ns(20),
        d_before_le: Time::from_ns(13),
        d_after_le: Time::from_ns(5),
    };
}

impl Timing {
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load, with the minimum
    /// requirements at 25 °C.
    pub const TYPICAL_4V5: Timing = Timing {
        d_to_q: Time::from_ns(26),
        le_to_q: Time::from_ns(27),
        enable: Time::from_ns(24),
        disable: Time::from_ns(23),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The SN74HC573A's maximum over its temperature range, at VCC = 4.5 V
    /// and a 50 pF load, with its minimum requirements over that range.
    pub const MAX_SN74_4V5: Timing = Timing {
        d_to_q: Time::from_ns(44),
        le_to_q: Time::from_ns(44),
        enable: Time::from_ns(38),
        disable: Time::from_ns(38),
        requirements: Requirements::SN74_4V5,
    };
}

/// What findings name each latch's D, its timing and its Q by.
const NAMES: [[&str; 4]; 8] = [
    ["74HC573 1D", "74HC573 1D before LE↓", "74HC573 1D after LE↓", "74HC573 1Q"],
    ["74HC573 2D", "74HC573 2D before LE↓", "74HC573 2D after LE↓", "74HC573 2Q"],
    ["74HC573 3D", "74HC573 3D before LE↓", "74HC573 3D after LE↓", "74HC573 3Q"],
    ["74HC573 4D", "74HC573 4D before LE↓", "74HC573 4D after LE↓", "74HC573 4Q"],
    ["74HC573 5D", "74HC573 5D before LE↓", "74HC573 5D after LE↓", "74HC573 5Q"],
    ["74HC573 6D", "74HC573 6D before LE↓", "74HC573 6D after LE↓", "74HC573 6Q"],
    ["74HC573 7D", "74HC573 7D before LE↓", "74HC573 7D after LE↓", "74HC573 7Q"],
    ["74HC573 8D", "74HC573 8D before LE↓", "74HC573 8D after LE↓", "74HC573 8Q"],
];

/// How an output that shows `bit` of `latches` is driven, with OE at `oe`.
fn output(latches: Bits, bit: usize, oe: Level) -> Drive {
    match oe {
        Level::Low => latches.drive(bit),
        Level::High => Drive::HighZ,
        _ => Drive::Unknown,
    }
}

/// Put a 74HC573 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let oe = In::new(sim, pins.oe).named("74HC573 OE");
    let le = In::new(sim, pins.le).named("74HC573 LE");
    let mut d = [oe; 8];
    let mut q = Vec::with_capacity(8);
    for (index, [name, .., q_name]) in NAMES.into_iter().enumerate() {
        d[index] = In::new(sim, pins.d[index]).named(name);
        q.push(Out::delayed(sim, pins.q[index], timing.d_to_q).push_pull(sim, q_name));
    }

    let required = timing.requirements;
    sim.spawn(move |cx| async move {
        // What the latches hold while LE is high: D, followed without
        // findings. Those come when LE falls.
        let transparent = || Bits::new(d.map(In::bit));
        let mut latches = if le.level() == Level::High { transparent() } else { Bits::UNKNOWN };
        // From power-up, enabled outputs are driven, to what the latches
        // hold or to a level nobody knows.
        for (bit, pin) in q.iter_mut().enumerate() {
            pin.drive_after(output(latches, bit, oe.level()), Time::ZERO);
        }
        let mut before = (oe.level(), le.level(), d.map(In::level));
        // When LE last fell, for the hold time.
        let mut latched_at: Option<Time> = None;
        loop {
            first([oe, le].into_iter().chain(d).map(In::changed)).await;
            let now = (oe.level(), le.level(), d.map(In::level));
            let at = cx.now();
            check_pulse(cx, le, before.1, None, Some(("74HC573 LE high", required.le_pulse)));
            for ((input, [.., after, _]), (was, is)) in
                d.iter().zip(NAMES).zip(before.2.iter().zip(&now.2))
            {
                if was != is && latched_at.is_some_and(|edge| at - edge < required.d_after_le) {
                    cx.report(Finding::hold_time(input.net(), at, after));
                }
            }
            let le_rose = before.1 != Level::High && now.1 == Level::High;
            let le_fell = before.1 == Level::High && now.1 != Level::High;
            let oe_changed = before.0 != now.0;
            let held = latches;
            let was_oe = before.0;
            before = now;

            match now.1 {
                Level::High => latches = transparent(),
                Level::Low if le_fell => {
                    for (&input, [_, before_le, ..]) in d.iter().zip(NAMES) {
                        if at - input.changed_at() < required.d_before_le {
                            cx.report(Finding::setup_time(input.net(), at, before_le));
                        }
                    }
                    latched_at = Some(at);
                    latches = Bits::new(d.map(|input| match input.level() {
                        Level::Unknown => None,
                        _ => Some(input.is_high()),
                    }));
                }
                Level::Low => {}
                _ => latches = Bits::UNKNOWN,
            }

            let delay = match (oe_changed, now.0) {
                (true, Level::High) => timing.disable,
                (true, _) => timing.enable,
                (false, _) if le_rose => timing.le_to_q,
                (false, _) => timing.d_to_q,
            };
            for (bit, pin) in q.iter_mut().enumerate() {
                let (was, is) = (output(held, bit, was_oe), output(latches, bit, now.0));
                if was != is {
                    pin.drive_after(is, delay);
                }
            }
        }
    });
}

#[cfg(test)]
mod tests;
