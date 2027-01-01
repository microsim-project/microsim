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
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::pulse_check;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Builder, Time, first};
use microsim_core::units::Voltage;

use super::outputs::HC_BUS;
use super::supply::HC;
use crate::bits::Bits;
use crate::description::{Column, Description};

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

    /// The SN74HC573A's minimum over its temperature range, at VCC = 2 V.
    pub const SN74_2V: Requirements = Requirements {
        le_pulse: Time::from_ns(100),
        d_before_le: Time::from_ns(63),
        d_after_le: Time::from_ns(24),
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

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            d_to_q: time("tpd(D-Q)"),
            le_to_q: time("tpd(LE-Q)"),
            enable: time("ten"),
            disable: time("tdis"),
            requirements,
        }
    }
}

/// What findings name each latch's D, its timing and its Q by.
const NAMES: [[&str; 4]; 8] = [
    ["1D", "1D before LE↓", "1D after LE↓", "1Q"],
    ["2D", "2D before LE↓", "2D after LE↓", "2Q"],
    ["3D", "3D before LE↓", "3D after LE↓", "3Q"],
    ["4D", "4D before LE↓", "4D after LE↓", "4Q"],
    ["5D", "5D before LE↓", "5D after LE↓", "5Q"],
    ["6D", "6D before LE↓", "6D after LE↓", "6Q"],
    ["7D", "7D before LE↓", "7D after LE↓", "7Q"],
    ["8D", "8D before LE↓", "8D after LE↓", "8Q"],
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
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = HC_BUS.of(sim);
    let oe = In::new(sim, pins.oe).named("OE");
    let le = In::new(sim, pins.le).named("LE");
    let mut d = [oe; 8];
    let mut q = Vec::with_capacity(8);
    for (index, [name, .., q_name]) in NAMES.into_iter().enumerate() {
        d[index] = In::new(sim, pins.d[index]).named(name);
        q.push(Out::delayed(sim, pins.q[index], timing.d_to_q, &through).push_pull(sim, q_name));
    }

    let required = timing.requirements;
    sim.powered_spawn(move |cx| {
        let mut q = q.clone();
        async move {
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
                pulse_check(cx, le, before.1, None, Some(("LE high", required.le_pulse)));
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
        }
    });
}

/// The SN74HC573A's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd(D-Q)", Time::from_ns(77), Time::from_ns(220)),
        Row::delay("tpd(LE-Q)", Time::from_ns(87), Time::from_ns(220)),
        Row::delay("ten", Time::from_ns(68), Time::from_ns(190)),
        Row::delay("tdis", Time::from_ns(47), Time::from_ns(190)),
    ],
};

/// The SN74HC573A's delays at VCC = 4.5 V: typical at 25 °C, and at most over
/// −40 °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_SN74_4V5;
    Table {
        rows: &[
            Row::delay("tpd(D-Q)", TYPICAL.d_to_q, MAX.d_to_q),
            Row::delay("tpd(LE-Q)", TYPICAL.le_to_q, MAX.le_to_q),
            Row::delay("ten", TYPICAL.enable, MAX.enable),
            Row::delay("tdis", TYPICAL.disable, MAX.disable),
        ],
    }
};

/// TI's SN74HC573A, from sections 5, 6.3, 6.6 and 6.7 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC573A: Description = Description {
    names: &[
        ("SN74HC573ADB", "DB20"),
        ("SN74HC573ADW", "DW20"),
        ("SN74HC573AN", "N20"),
        ("SN74HC573APW", "PW20"),
    ],
    pins: &[
        "OE", "1D", "2D", "3D", "4D", "5D", "6D", "7D", "8D", "GND", "LE", "8Q", "7Q", "6Q", "5Q",
        "4Q", "3Q", "2Q", "1Q", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_BUS],
    contents: None,
    documents: &[Document::new(
        "SCLS147",
        "G",
        "SNx4HC573A octal transparent D-type latches with 3-state outputs, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc573a.pdf",
    )],
    symbols: &[
        ("tpd(D-Q)", "Delay from D to Q"),
        ("tpd(LE-Q)", "Delay from LE to Q"),
        ("ten", "Delay from OE to Q driven"),
        ("tdis", "Delay from OE to Q released"),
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

/// The nets of the chip's pins, from the net on each pin of [`SN74HC573A`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        oe: pin("OE"),
        le: pin("LE"),
        d: NAMES.map(|[d, ..]| pin(d)),
        q: NAMES.map(|[.., q]| pin(q)),
    }
}

#[cfg(test)]
mod tests;
