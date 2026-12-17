//! The CD4017B: a decade counter with ten decoded outputs.
//!
//! Written from Texas Instruments' CD4017B datasheet, SCHS027 rev C, a
//! scan of Harris Semiconductor's. Its pages are numbered 3-51 to 3-55.
//! Other makers' parts behave the same, with their own timing.
//!
//! The counter advances one count on a rising CLOCK while CLOCK INHIBIT is
//! low, and holds while CLOCK INHIBIT is high (page 3-51). The two are
//! gated together, so a falling CLOCK INHIBIT while CLOCK is high advances
//! it too: the note on page 3-51 counts on that, to clock it on the falling
//! edge of a clock on CLOCK INHIBIT. A high RESET clears it to zero, at
//! once. The decoded output of the count is high, the others low. CARRY OUT
//! is high for counts 0 to 4 and low for 5 to 9 (figure 2), so it rises
//! every ten clocks, to clock the next counter in a chain.
//!
//! The inputs are checked against the minimum pulse widths, the set-up
//! time of CLOCK INHIBIT and the removal time of RESET of the recommended
//! operating conditions (page 3-51). What misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) or
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding. The model
//! still acts on such an input as if it had been met.
//!
//! The datasheet does not say what the counter holds after power-up, only
//! that its anti-lock gating assures the proper sequence. The model does
//! not know either: until it is reset, every output is driven to a level
//! nobody knows. So is every output while RESET floats or is at a level
//! nobody knows. At a clock edge, a CLOCK INHIBIT or RESET that floats is
//! a finding.
//!
//! The datasheet gives timing at VDD = 5, 10 and 15 V and 25 °C. The
//! model has that at 5 V.

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Time, first};

use microsim_logic::check::check_pulse;
use microsim_logic::{In, Out};

/// The nets the chip's pins are on, by the names of the datasheet's
/// terminal diagram.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub clock: NetId,
    pub clock_inhibit: NetId,
    pub reset: NetId,
    /// The decoded outputs, 0 to 9.
    pub outputs: [NetId; 10],
    pub carry_out: NetId,
}

/// Propagation delays, from the datasheet's dynamic electrical
/// characteristics on page 3-54, and what the chip asks of its inputs, from
/// the recommended operating conditions on page 3-51.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPHL and tPLH, from CLOCK to a decoded output.
    pub clock_to_output: Time,
    /// tPHL and tPLH, from CLOCK to CARRY OUT.
    pub clock_to_carry: Time,
    /// tPHL and tPLH, from RESET to CARRY OUT or a decoded output.
    pub reset_to_output: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse widths, set-up and removal times, from the recommended
/// operating conditions on the datasheet's page 3-51.
///
/// The maximum clock frequency is not checked on its own: at 5 V it is
/// 2.5 MHz, the one that two minimum clock pulses of 200 ns make, and
/// those are checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tW, CLOCK high or low.
    pub clock_pulse: Time,
    /// tS, CLOCK INHIBIT before CLOCK↑.
    pub inhibit_before_clock: Time,
    /// tW, RESET high.
    pub reset_pulse: Time,
    /// tREM, RESET low before CLOCK↑.
    pub reset_removal: Time,
}

impl Requirements {
    /// The minimum at VDD = 5 V.
    pub const AT_5V: Requirements = Requirements {
        clock_pulse: Time::from_ns(200),
        inhibit_before_clock: Time::from_ns(230),
        reset_pulse: Time::from_ns(260),
        reset_removal: Time::from_ns(400),
    };
}

impl Timing {
    /// Typical, at VDD = 5 V, 25 °C and a 50 pF load.
    pub const TYPICAL_5V: Timing = Timing {
        clock_to_output: Time::from_ns(325),
        clock_to_carry: Time::from_ns(300),
        reset_to_output: Time::from_ns(265),
        requirements: Requirements::AT_5V,
    };

    /// The maximum at VDD = 5 V, 25 °C and a 50 pF load.
    pub const MAX_5V: Timing = Timing {
        clock_to_output: Time::from_ns(650),
        clock_to_carry: Time::from_ns(600),
        reset_to_output: Time::from_ns(530),
        requirements: Requirements::AT_5V,
    };
}

/// How the decoded outputs and CARRY OUT are driven at `count`, if anyone
/// knows it.
fn outputs(count: Option<u8>) -> ([Drive; 10], Drive) {
    let level = |high| if high { Drive::High } else { Drive::Low };
    match count {
        None => ([Drive::Unknown; 10], Drive::Unknown),
        Some(count) => {
            (std::array::from_fn(|output| level(output == usize::from(count))), level(count < 5))
        }
    }
}

/// What contention findings name the decoded outputs by.
const OUTPUTS: [&str; 10] = [
    "CD4017B 0",
    "CD4017B 1",
    "CD4017B 2",
    "CD4017B 3",
    "CD4017B 4",
    "CD4017B 5",
    "CD4017B 6",
    "CD4017B 7",
    "CD4017B 8",
    "CD4017B 9",
];

/// Put a CD4017B on the board.
#[expect(
    clippy::too_many_lines,
    reason = "the part's behaviour is one task whose loop keeps its state in locals"
)]
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let clock = In::new(sim, pins.clock).named("CD4017B CLOCK");
    let inhibit = In::new(sim, pins.clock_inhibit).named("CD4017B CLOCK INHIBIT");
    let reset = In::new(sim, pins.reset).named("CD4017B RESET");
    let mut names = OUTPUTS.into_iter();
    let mut decoded = pins.outputs.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.clock_to_output).push_pull(sim, name)
    });
    let mut carry = Out::delayed(sim, pins.carry_out, timing.clock_to_carry)
        .push_pull(sim, "CD4017B CARRY OUT");

    let required = timing.requirements;
    sim.spawn(move |cx| async move {
        let inputs = [clock, inhibit, reset];
        let mut before = inputs.map(In::level);
        // From power-up, the outputs are driven, to levels nobody knows
        // unless RESET is high.
        let mut count = (reset.level() == Level::High).then_some(0);
        // Drive the outputs to show `count`, the decoded ones after
        // `to_output` and CARRY OUT after `to_carry`.
        let mut drive = |count, to_output, to_carry| {
            let (decodes, carries) = outputs(count);
            for (output, drive) in decoded.iter_mut().zip(decodes) {
                output.drive_after(drive, to_output);
            }
            carry.drive_after(carries, to_carry);
        };
        drive(count, Time::ZERO, Time::ZERO);
        loop {
            first(inputs.map(In::changed)).await;
            let now = inputs.map(In::level);
            let [clock_was, inhibit_was, reset_was] = before;
            let [clock_is, inhibit_is, reset_is] = now;
            let clock_pulse = required.clock_pulse;
            check_pulse(
                cx,
                clock,
                clock_was,
                Some(("CD4017B CLOCK low", clock_pulse)),
                Some(("CD4017B CLOCK high", clock_pulse)),
            );
            check_pulse(
                cx,
                reset,
                reset_was,
                None,
                Some(("CD4017B RESET high", required.reset_pulse)),
            );
            before = now;

            let held = count;
            let reset_changed = reset_was != reset_is;
            match reset_is {
                Level::High => count = Some(0),
                Level::Low => {}
                _ => count = None,
            }
            // A clock edge: CLOCK rises, or CLOCK INHIBIT falls while CLOCK is
            // high. Whether a rising CLOCK counts depends on CLOCK INHIBIT,
            // which is a finding if it is not a plain 0 or 1.
            let at = cx.now();
            let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
            let clock_rose = clock_was != Level::High && clock_is == Level::High;
            let inhibit_fell =
                inhibit_was == Level::High && inhibit_is == Level::Low && clock_is == Level::High;
            let advances = match (clock_rose, inhibit_fell) {
                (true, _) => {
                    if too_soon(inhibit, required.inhibit_before_clock) {
                        let by = "CD4017B CLOCK INHIBIT before CLOCK↑";
                        cx.report(Finding::setup_time(inhibit.net(), at, by));
                    }
                    inhibit.sample().map(|inhibited| !inhibited)
                }
                (false, true) => Some(true),
                (false, false) => Some(false),
            };
            if advances != Some(false) {
                // A high RESET holds the count at zero.
                match (advances, reset.sample()) {
                    (_, Some(true)) => {}
                    (Some(true), Some(false)) => {
                        if too_soon(reset, required.reset_removal) {
                            let by = "CD4017B RESET removal before CLOCK↑";
                            cx.report(Finding::setup_time(reset.net(), at, by));
                        }
                        count = count.map(|count| (count + 1) % 10);
                    }
                    _ => count = None,
                }
            }
            if count != held {
                match reset_changed {
                    true => drive(count, timing.reset_to_output, timing.reset_to_output),
                    false => drive(count, timing.clock_to_output, timing.clock_to_carry),
                }
            }
        }
    });
}

#[cfg(test)]
mod tests;
