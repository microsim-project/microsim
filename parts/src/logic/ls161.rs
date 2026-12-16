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
//! edge that does not. The maximum clock frequency, 25 MHz, is not checked
//! on its own: two minimum clock pulses of 25 ns make 20 MHz, and those
//! are checked.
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

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::check::check_pulse;
use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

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

/// Minimum pulse widths, setup times and hold time, from the SN74LS161A's
/// recommended operating conditions (page 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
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

/// What findings name each data input and output by: the input, the input
/// before CLK↑, the input after CLK↑, and the output.
const DATA: [[&str; 4]; 4] = [
    ["74LS161 A", "74LS161 A before CLK↑", "74LS161 A after CLK↑", "74LS161 QA"],
    ["74LS161 B", "74LS161 B before CLK↑", "74LS161 B after CLK↑", "74LS161 QB"],
    ["74LS161 C", "74LS161 C before CLK↑", "74LS161 C after CLK↑", "74LS161 QC"],
    ["74LS161 D", "74LS161 D before CLK↑", "74LS161 D after CLK↑", "74LS161 QD"],
];

/// What findings name ENP and ENT by: the input, before CLK↑ and after
/// CLK↑.
const ENABLES: [[&str; 3]; 2] = [
    ["74LS161 ENP", "74LS161 ENP before CLK↑", "74LS161 ENP after CLK↑"],
    ["74LS161 ENT", "74LS161 ENT before CLK↑", "74LS161 ENT after CLK↑"],
];

/// A count, bit 0 for QA, each bit `None` if nobody knows it.
type Count = [Option<bool>; 4];

/// The count after `count`, from 15 to 0. A bit is known while it and its
/// carry in are, or while its carry in is known to be 0.
fn next(count: Count) -> Count {
    let mut carry = Some(true);
    count.map(|bit| {
        let next = match (bit, carry) {
            (Some(bit), Some(carry)) => Some(bit ^ carry),
            (_, Some(false)) => bit,
            _ => None,
        };
        carry = match (bit, carry) {
            (Some(false), _) | (_, Some(false)) => Some(false),
            (Some(true), Some(true)) => Some(true),
            _ => None,
        };
        next
    })
}

/// RCO for `count` while ENT is at `ent`: high while ENT is high and the
/// count is 15, low while either is known not to be.
fn ripple_carry(count: Count, ent: Option<bool>) -> Drive {
    let all = count.into_iter().chain([ent]);
    if all.clone().any(|bit| bit == Some(false)) {
        Drive::Low
    } else if all.into_iter().all(|bit| bit == Some(true)) {
        Drive::High
    } else {
        Drive::Unknown
    }
}

/// The bit a data input gives the counter: none for a level nobody knows.
/// A floating input is a finding, and reads as low.
fn take(input: In) -> Option<bool> {
    match input.level() {
        Level::Unknown => None,
        _ => Some(input.is_high()),
    }
}

/// Put a 74LS161 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let clr = In::new(sim, pins.clr).named("74LS161 CLR");
    let clk = In::new(sim, pins.clk).named("74LS161 CLK");
    let load = In::new(sim, pins.load).named("74LS161 LOAD");
    let enables = [(pins.enp, ENABLES[0][0]), (pins.ent, ENABLES[1][0])]
        .map(|(net, name)| In::new(sim, net).named(name));
    let mut data = [clk; 4];
    let mut q = Vec::with_capacity(4);
    for (index, [name, .., q_name]) in DATA.into_iter().enumerate() {
        data[index] = In::new(sim, pins.data[index]).named(name);
        q.push(Out::delayed(sim, pins.q[index], Time::ZERO).push_pull(sim, q_name));
    }
    let mut rco = Out::delayed(sim, pins.rco, Time::ZERO).push_pull(sim, "74LS161 RCO");
    let clear_delays = Delays { rise: timing.clear_to_q, fall: timing.clear_to_q };

    let required = timing.requirements;
    sim.spawn(move |cx| async move {
        let ent = enables[1];
        // From power-up, the outputs are driven, to what CLR says or to
        // levels nobody knows.
        let mut count = match clr.bit() {
            Some(false) => [Some(false); 4],
            _ => [None; 4],
        };
        for (bit, pin) in q.iter_mut().enumerate() {
            pin.drive_after(drive(count[bit]), Time::ZERO);
        }
        rco.drive_after(ripple_carry(count, ent.bit()), Time::ZERO);
        let levels = || {
            (clr.level(), clk.level(), load.level(), enables.map(In::level), data.map(In::level))
        };
        let mut before = levels();
        // When CLK last counted at all, last loaded, and last decided by
        // ENP and ENT, for the hold times.
        let (mut clocked_at, mut loaded_at, mut enabled_at) = (None, None, None);
        loop {
            // Changes are found here rather than waited for one by one, so
            // that changes at the same instant are all seen.
            let inputs = [clr, clk, load].into_iter().chain(enables).chain(data);
            first(inputs.map(In::changed)).await;
            let now = levels();
            let at = cx.now();
            check_pulse(cx, clr, before.0, Some(("74LS161 CLR low", required.clear_pulse)), None);
            let clock = required.clock_pulse;
            let (low, high) = (("74LS161 CLK low", clock), ("74LS161 CLK high", clock));
            check_pulse(cx, clk, before.1, Some(low), Some(high));

            // Hold times: a change soon after the edge it decided.
            let soon_after =
                |edge: Option<Time>| edge.is_some_and(|edge| at - edge < required.after_clk);
            if before.2 != now.2 && soon_after(clocked_at) {
                cx.report(Finding::hold_time(load.net(), at, "74LS161 LOAD after CLK↑"));
            }
            for ((input, [_, _, after]), (was, is)) in
                enables.iter().zip(ENABLES).zip(before.3.iter().zip(&now.3))
            {
                if was != is && soon_after(enabled_at) {
                    cx.report(Finding::hold_time(input.net(), at, after));
                }
            }
            for ((input, [_, _, after, _]), (was, is)) in
                data.iter().zip(DATA).zip(before.4.iter().zip(&now.4))
            {
                if was != is && soon_after(loaded_at) {
                    cx.report(Finding::hold_time(input.net(), at, after));
                }
            }
            let clr_changed = before.0 != now.0;
            let clk_rose = before.1 != Level::High && now.1 == Level::High;
            let ent_changed = before.3[1] != now.3[1];
            before = now;

            let was = count;
            if clr_changed {
                count = match clr.bit() {
                    Some(false) => [Some(false); 4],
                    Some(true) => count,
                    None => [None; 4],
                };
            }
            // A clock edge counts only while CLR is high.
            let clocked = clk_rose && clr.is_high();
            if clocked {
                let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
                if too_soon(clr, required.clr_before_clk) {
                    let by = "74LS161 CLR inactive before CLK↑";
                    cx.report(Finding::setup_time(clr.net(), at, by));
                }
                if too_soon(load, required.load_before_clk) {
                    cx.report(Finding::setup_time(load.net(), at, "74LS161 LOAD before CLK↑"));
                }
                clocked_at = Some(at);
                if load.is_high() {
                    for (&input, [_, before_clk, _]) in enables.iter().zip(ENABLES) {
                        if too_soon(input, required.enable_before_clk) {
                            cx.report(Finding::setup_time(input.net(), at, before_clk));
                        }
                    }
                    enabled_at = Some(at);
                    if enables.map(In::is_high) == [true, true] {
                        count = next(count);
                    }
                } else {
                    for (&input, [_, before_clk, ..]) in data.iter().zip(DATA) {
                        if too_soon(input, required.data_before_clk) {
                            cx.report(Finding::setup_time(input.net(), at, before_clk));
                        }
                    }
                    loaded_at = Some(at);
                    count = data.map(take);
                }
            }

            if count != was {
                let delays = if clocked { timing.clock_to_q } else { clear_delays };
                for (bit, pin) in q.iter_mut().enumerate() {
                    let level = drive(count[bit]);
                    pin.drive_after(level, delays.to(level));
                }
            }
            // RCO follows whichever of the count and ENT changed, after the
            // longest of their delays.
            let carry = ripple_carry(count, ent.bit());
            let causes = [
                (count != was && clocked, timing.clock_to_rco),
                (count != was && !clocked, clear_delays),
                (ent_changed, timing.ent_to_rco),
            ];
            let delay = causes
                .into_iter()
                .filter(|&(caused, _)| caused)
                .map(|(_, delays)| delays.to(carry))
                .max();
            if let Some(delay) = delay {
                rco.drive_after(carry, delay);
            }
        }
    });
}

/// The pins of the SN74LS161A's D and N packages: 16, with VCC on 16 and GND on 8.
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
