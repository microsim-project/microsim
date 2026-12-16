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
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Time, first};

use microsim_logic::bits::Bits;
use microsim_logic::check::{check_frequency, check_pulse};
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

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
}

/// What findings name each flip-flop's D, its timing and its Q by.
const NAMES: [[&str; 4]; 8] = [
    ["74HCT574 D0", "74HCT574 D0 before CP↑", "74HCT574 D0 after CP↑", "74HCT574 Q0"],
    ["74HCT574 D1", "74HCT574 D1 before CP↑", "74HCT574 D1 after CP↑", "74HCT574 Q1"],
    ["74HCT574 D2", "74HCT574 D2 before CP↑", "74HCT574 D2 after CP↑", "74HCT574 Q2"],
    ["74HCT574 D3", "74HCT574 D3 before CP↑", "74HCT574 D3 after CP↑", "74HCT574 Q3"],
    ["74HCT574 D4", "74HCT574 D4 before CP↑", "74HCT574 D4 after CP↑", "74HCT574 Q4"],
    ["74HCT574 D5", "74HCT574 D5 before CP↑", "74HCT574 D5 after CP↑", "74HCT574 Q5"],
    ["74HCT574 D6", "74HCT574 D6 before CP↑", "74HCT574 D6 after CP↑", "74HCT574 Q6"],
    ["74HCT574 D7", "74HCT574 D7 before CP↑", "74HCT574 D7 after CP↑", "74HCT574 Q7"],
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
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let oe = In::new(sim, pins.oe).named("74HCT574 OE");
    let cp = In::new(sim, pins.cp).named("74HCT574 CP");
    let mut d = [oe; 8];
    let mut q = Vec::with_capacity(8);
    for (index, [name, .., q_name]) in NAMES.into_iter().enumerate() {
        d[index] = In::new(sim, pins.d[index]).named(name);
        q.push(Out::delayed(sim, pins.q[index], timing.clock_to_q).push_pull(sim, q_name));
    }

    let required = timing.requirements;
    sim.spawn(move |cx| async move {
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
            let (low, high) = (("74HCT574 CP low", pulse), ("74HCT574 CP high", pulse));
            check_pulse(cx, cp, before.1, Some(low), Some(high));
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
                let by = "74HCT574 CP frequency";
                check_frequency(cx, cp, clocked_at, required.max_clock_hz, by);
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
    });
}

/// The pins of the CD74HCT574's DW, N and PW packages: 20, with VCC on 20
/// and GND on 10.
pub const PACKAGE: Package = Package::dip(20);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        oe: pin(1),
        cp: pin(11),
        d: [2, 3, 4, 5, 6, 7, 8, 9].map(&pin),
        q: [19, 18, 17, 16, 15, 14, 13, 12].map(&pin),
    }
}

#[cfg(test)]
mod tests;
