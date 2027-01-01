//! The 74HCT574: eight D-type flip-flops with 3-state outputs.
//!
//! Written from Texas Instruments' CDx4HC374 datasheet, SCHS183 rev E,
//! which covers the CD74HCT574. Other makers' parts behave the same, with
//! their own timing. The 74HC574 of the same datasheet has other input
//! levels and another disable time, and is not this model.
//!
//! On a rising edge of CP, each flip-flop takes its D. Q shows the
//! flip-flop while OE is low, and is in the high-impedance state while OE
//! is high (table 7-1). OE "is independent of the register operation"
//! (section 7.1): the flip-flops take new data while the outputs are off.
//!
//! The inputs are checked against the prerequisites for switching
//! characteristics of section 5.5, and what misses them is reported as a
//! [`ClockFrequency`](microsim_core::FindingKind::ClockFrequency),
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met.
//!
//! The outputs are push-pull: while one drives its net, another driver
//! that drives the net too is a
//! [`Contention`](microsim_core::FindingKind::Contention) finding. While OE
//! floats or is at a level nobody knows, the outputs are driven to a level
//! nobody knows.
//!
//! The datasheet does not say what the flip-flops hold after power-up. The
//! model does not know either: until CP has risen, a flip-flop's bit is not
//! known, and an enabled output that shows it is driven to a level nobody
//! knows. While CP floats or is at a level nobody knows, nobody knows
//! whether it rose, and the flip-flops lose what they held until CP next
//! rises from low. A D driven to a level nobody knows is clocked in as a
//! bit nobody knows, and one that floats when CP rises is a finding:
//! section 9.1 says that inputs "must not ever be left floating".
//!
//! # Timing
//!
//! The outputs follow CP and OE after the delays of section 5.6. The
//! datasheet gives tPLH and tPHL as one figure, and so tPZL and tPZH, and
//! tPLZ and tPHZ (figure 6-7), so rising and falling outputs take the same
//! time.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::{frequency_check, pulse_check};
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Builder, Time, first};
use microsim_core::units::Voltage;

use super::supply::HCT;
use crate::bits::Bits;
use crate::description::{Column, Description};
use crate::output::{Loaded, Output, Voltages};

/// The outputs, from the datasheet's section 5.4. Its section 5.1 has two
/// maximum currents for a pin that is between the rails: 35 mA of "drain
/// current" and 25 mA of "output source or sink current". This is the lower.
const OUTPUT: Output =
    Output::new(&[Voltages::new(4_500, Loaded::limit(330, 6_000), Loaded::limit(3_840, 6_000))])
        .at_most(25);

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 4.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// OE, active low.
    pub oe: NetId,
    /// CP, the clock.
    pub cp: NetId,
    /// D0 to D7.
    pub d: [NetId; 8],
    /// Q0 to Q7.
    pub q: [NetId; 8],
}

/// Propagation, enable and disable times, from the datasheet's section
/// 5.6, and what the chip asks of its inputs, from section 5.5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from CP to any Q.
    pub clock_to_q: Time,
    /// tPZL and tPZH, from OE to any Q.
    pub enable: Time,
    /// tPLZ and tPHZ, from OE to any Q.
    pub disable: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// The maximum clock frequency, and minimum pulse width, setup time and
/// hold time, from the datasheet's section 5.5, at VCC = 4.5 V.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fMAX, the clock frequency, at most.
    pub max_clock_hz: u64,
    /// tW, CP high or low.
    pub clock_pulse: Time,
    /// tSU, D before CP↑.
    pub d_before_cp: Time,
    /// tH, D after CP↑.
    pub d_after_cp: Time,
}

impl Requirements {
    /// What the chip asks at 25 °C.
    pub const AT_25C_4V5: Requirements = Requirements {
        max_clock_hz: 30_000_000,
        clock_pulse: Time::from_ns(16),
        d_before_cp: Time::from_ns(12),
        d_after_cp: Time::from_ns(5),
    };

    /// What the chip asks over −40 °C to 85 °C.
    pub const AT_85C_4V5: Requirements = Requirements {
        max_clock_hz: 25_000_000,
        clock_pulse: Time::from_ns(20),
        d_before_cp: Time::from_ns(15),
        d_after_cp: Time::from_ns(5),
    };

    /// What the chip asks over −55 °C to 125 °C.
    pub const AT_125C_4V5: Requirements = Requirements {
        max_clock_hz: 20_000_000,
        clock_pulse: Time::from_ns(24),
        d_before_cp: Time::from_ns(18),
        d_after_cp: Time::from_ns(5),
    };
}

impl Timing {
    /// Typical, at VCC = 5 V, 25 °C and a load of 15 pF, the only typical
    /// figures the datasheet gives, with what the chip asks at 25 °C.
    pub const TYPICAL_5V: Timing = Timing {
        clock_to_q: Time::from_ns(15),
        enable: Time::from_ns(12),
        disable: Time::from_ns(11),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The maximum at VCC = 4.5 V, 25 °C and a load of 50 pF, with what
    /// the chip asks at 25 °C.
    pub const MAX_25C_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(33),
        enable: Time::from_ns(30),
        disable: Time::from_ns(28),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The maximum over −40 °C to 85 °C, at VCC = 4.5 V and a load of
    /// 50 pF, with what the chip asks there.
    pub const MAX_85C_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(41),
        enable: Time::from_ns(38),
        disable: Time::from_ns(35),
        requirements: Requirements::AT_85C_4V5,
    };

    /// The maximum over −55 °C to 125 °C, at VCC = 4.5 V and a load of
    /// 50 pF, with what the chip asks there.
    pub const MAX_125C_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(50),
        enable: Time::from_ns(45),
        disable: Time::from_ns(42),
        requirements: Requirements::AT_125C_4V5,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_q: time("tPLH,tPHL"),
            enable: time("tPZL,tPZH"),
            disable: time("tPLZ,tPHZ"),
            requirements,
        }
    }
}

/// What findings name each flip-flop's D, its timing and its Q by.
const NAMES: [[&str; 4]; 8] = [
    ["D0", "D0 before CP↑", "D0 after CP↑", "Q0"],
    ["D1", "D1 before CP↑", "D1 after CP↑", "Q1"],
    ["D2", "D2 before CP↑", "D2 after CP↑", "Q2"],
    ["D3", "D3 before CP↑", "D3 after CP↑", "Q3"],
    ["D4", "D4 before CP↑", "D4 after CP↑", "Q4"],
    ["D5", "D5 before CP↑", "D5 after CP↑", "Q5"],
    ["D6", "D6 before CP↑", "D6 after CP↑", "Q6"],
    ["D7", "D7 before CP↑", "D7 after CP↑", "Q7"],
];

/// How an output that shows `bit` of `register` is driven, with OE at `oe`.
fn output(register: Bits, bit: usize, oe: Level) -> Drive {
    match oe {
        Level::Low => register.drive(bit),
        Level::High => Drive::HighZ,
        _ => Drive::Unknown,
    }
}

/// Put a 74HCT574 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = OUTPUT.of(sim);
    let oe = In::new(sim, pins.oe).named("OE");
    let cp = In::new(sim, pins.cp).named("CP");
    let mut d = [oe; 8];
    let mut q = Vec::with_capacity(8);
    for (index, [name, .., q_name]) in NAMES.into_iter().enumerate() {
        d[index] = In::new(sim, pins.d[index]).named(name);
        q.push(
            Out::delayed(sim, pins.q[index], timing.clock_to_q, &through).push_pull(sim, q_name),
        );
    }

    let required = timing.requirements;
    sim.powered_spawn(move |cx| {
        let mut q = q.clone();
        async move {
            let mut register = Bits::UNKNOWN;
            // From power-up, enabled outputs are driven, to a level nobody
            // knows.
            for (bit, pin) in q.iter_mut().enumerate() {
                pin.drive_after(output(register, bit, oe.level()), Time::ZERO);
            }
            let mut before = (oe.level(), cp.level(), d.map(In::level));
            // When CP last rose, for the hold time and the clock frequency.
            let mut clocked_at: Option<Time> = None;
            loop {
                first([oe, cp].into_iter().chain(d).map(In::changed)).await;
                let now = (oe.level(), cp.level(), d.map(In::level));
                let at = cx.now();
                let pulse = required.clock_pulse;
                let (low, high) = (("CP low", pulse), ("CP high", pulse));
                pulse_check(cx, cp, before.1, Some(low), Some(high));
                for ((input, [.., after, _]), (was, is)) in
                    d.iter().zip(NAMES).zip(before.2.iter().zip(&now.2))
                {
                    if was != is && clocked_at.is_some_and(|edge| at - edge < required.d_after_cp) {
                        cx.report(Finding::hold_time(input.net(), at, after));
                    }
                }
                let cp_rose = before.1 == Level::Low && now.1 == Level::High;
                let cp_unclear = !matches!(now.1, Level::Low | Level::High);
                let oe_changed = before.0 != now.0;
                let held = register;
                let was_oe = before.0;
                before = now;

                if cp_rose {
                    let by = "CP frequency";
                    frequency_check(cx, cp, clocked_at, required.max_clock_hz, by);
                    for (&input, [_, before_cp, ..]) in d.iter().zip(NAMES) {
                        if at - input.changed_at() < required.d_before_cp {
                            cx.report(Finding::setup_time(input.net(), at, before_cp));
                        }
                    }
                    clocked_at = Some(at);
                    register = Bits::new(d.map(|input| match input.level() {
                        Level::Unknown => None,
                        _ => Some(input.is_high()),
                    }));
                } else if cp_unclear {
                    register = Bits::UNKNOWN;
                }

                let delay = match (oe_changed, now.0) {
                    (true, Level::High) => timing.disable,
                    (true, _) => timing.enable,
                    (false, _) => timing.clock_to_q,
                };
                for (bit, pin) in q.iter_mut().enumerate() {
                    let (was, is) = (output(held, bit, was_oe), output(register, bit, now.0));
                    if was != is {
                        pin.drive_after(is, delay);
                    }
                }
            }
        }
    });
}

/// The CD74HCT574's delays: typical at VCC = 5 V, 25 °C and 15 pF, and at most
/// at VCC = 4.5 V and 50 pF over −40 °C to 85 °C.
pub const CD74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_85C_4V5;
    Table {
        rows: &[
            Row::delay("tPLH,tPHL", TYPICAL.clock_to_q, MAX.clock_to_q),
            Row::delay("tPZL,tPZH", TYPICAL.enable, MAX.enable),
            Row::delay("tPLZ,tPHZ", TYPICAL.disable, MAX.disable),
        ],
    }
};

/// TI's CD74HCT574, from sections 4, 5.2, 5.5 and 5.6 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static CD74HCT574: Description = Description {
    names: &[("CD74HCT574E", "N20"), ("CD74HCT574M", "DW20"), ("CD74HCT574PW", "PW20")],
    pins: &[
        "OE", "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "GND", "CP", "Q7", "Q6", "Q5", "Q4",
        "Q3", "Q2", "Q1", "Q0", "VCC",
    ],
    supply: Some(HCT),
    outputs: &[&OUTPUT],
    contents: None,
    documents: &[Document::new(
        "SCHS183",
        "E",
        "CD54HC374, CD74HC374, CD54HCT374, CD74HCT374, CD54HC574, CD74HC574, CD54HCT574, CD74HCT574 octal D-type flip-flops, 3-state, positive-edge triggered, datasheet",
        "https://www.ti.com/lit/ds/symlink/cd74hct574.pdf",
    )],
    symbols: &[
        ("tPLH,tPHL", "Delay from CP to Q"),
        ("tPZL,tPZH", "Delay from OE to Q driven"),
        ("tPLZ,tPHZ", "Delay from OE to Q released"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4500),
        parameters: CD74_4V5,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, Requirements::AT_85C_4V5, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`CD74HCT574`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        oe: pin("OE"),
        cp: pin("CP"),
        d: NAMES.map(|[d, ..]| pin(d)),
        q: NAMES.map(|[.., q]| pin(q)),
    }
}

#[cfg(test)]
mod tests;
