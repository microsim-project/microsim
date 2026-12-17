//! The synchronous 4-bit binary counter with direct clear that the 74LS161,
//! 74HC161 and 74HCT161 share.
//!
//! Each chip's module says what its datasheet gives. This is what they
//! have in common:
//!
//! - CLR is active low and acts at once, whatever CLK does: it clears the
//!   count. While CLR is high, on a rising edge of CLK, the counter takes
//!   A to D while LOAD is low, whatever the count enables do. While LOAD is
//!   high, it counts up, from 15 to 0, if ENP and ENT are both high, and
//!   holds its count if either is low. RCO is high while ENT is high and
//!   the count is 15.
//! - The inputs are checked around the edges at which they decide anything:
//!   LOAD at every edge, A to D at an edge that loads, and ENP and ENT at an
//!   edge that does not. Pulse durations, setup and hold times and a clock
//!   frequency that are missed are findings. A width for CLK high is
//!   checked only where the chip's datasheet gives one. The frequency is
//!   that between the edges that clock the counter while CLR is high. The
//!   model still acts on such an input as if it had been met.
//! - The outputs are driven from power-up, to levels nobody knows until the
//!   counter is loaded or cleared. A count that is partly unknown still
//!   counts: a bit whose carry in is known stays known. A data input at a
//!   level nobody knows is loaded as a bit nobody knows. While CLR floats or
//!   is at a level nobody knows, so is the count. A CLR, LOAD, ENP, ENT or
//!   data input that floats or is at a level nobody knows when an edge
//!   samples it is a finding.
//! - RCO follows whichever of the count and ENT changed, after the longest
//!   of their delays.

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::check::{check_frequency, check_pulse};
use microsim_logic::{Delays, In, Out};

/// The nets of the counter's pins, bit 0 the least significant.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pins {
    pub clr: NetId,
    pub clk: NetId,
    pub load: NetId,
    pub enp: NetId,
    pub ent: NetId,
    pub data: [NetId; 4],
    pub q: [NetId; 4],
    pub rco: NetId,
}

/// The counter's propagation delays.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timing {
    /// From CLK to any Q, whether LOAD is high or low.
    pub clock_to_q: Delays,
    /// From CLK to RCO.
    pub clock_to_rco: Delays,
    /// From ENT to RCO.
    pub ent_to_rco: Delays,
    /// From CLR to any Q.
    pub clear_to_q: Time,
    /// From CLR to RCO.
    pub clear_to_rco: Time,
}

/// What the counter asks of its inputs.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Requirements {
    /// The clock frequency, at most.
    pub max_clock_hz: u64,
    /// CLK low.
    pub clock_low: Time,
    /// CLK high, if the datasheet gives it.
    pub clock_high: Option<Time>,
    /// CLR low.
    pub clear_pulse: Time,
    /// A to D before CLK↑.
    pub data_before_clk: Time,
    /// ENP or ENT before CLK↑.
    pub enable_before_clk: Time,
    /// LOAD before CLK↑, low or in its inactive state alike.
    pub load_before_clk: Time,
    /// CLR in its inactive state before CLK↑.
    pub clr_before_clk: Time,
    /// A to D after CLK↑.
    pub data_after_clk: Time,
    /// ENP or ENT after CLK↑.
    pub enable_after_clk: Time,
    /// LOAD after CLK↑.
    pub load_after_clk: Time,
}

/// What findings name the counter's pins and requirements by.
pub(crate) struct Names {
    pub clr: &'static str,
    pub clk: &'static str,
    pub load: &'static str,
    /// ENP, then ENT: the input, before CLK↑ and after CLK↑.
    pub enables: [[&'static str; 3]; 2],
    /// A to D: the input, before CLK↑ and after CLK↑, and the output.
    pub data: [[&'static str; 4]; 4],
    pub rco: &'static str,
    pub clr_low: &'static str,
    pub clk_low: &'static str,
    pub clk_high: &'static str,
    pub clk_frequency: &'static str,
    pub clr_before_clk: &'static str,
    pub load_before_clk: &'static str,
    pub load_after_clk: &'static str,
}

/// A count, bit 0 for QA, each bit `None` if nobody knows it.
type Count = [Option<bool>; 4];

/// The count after `count`, bit 0 the least significant, from all ones to
/// 0. A bit is known while it and its carry in are, or while its carry in
/// is known to be 0.
pub(crate) fn next<const N: usize>(count: [Option<bool>; N]) -> [Option<bool>; N] {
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

/// Put a counter on the board.
#[expect(
    clippy::too_many_lines,
    reason = "the part's behaviour is one task whose loop keeps its state in locals"
)]
pub(crate) fn add(
    sim: &mut Sim,
    pins: Pins,
    names: &'static Names,
    timing: Timing,
    required: Requirements,
) {
    let clr = In::new(sim, pins.clr).named(names.clr);
    let clk = In::new(sim, pins.clk).named(names.clk);
    let load = In::new(sim, pins.load).named(names.load);
    let enables = [(pins.enp, names.enables[0][0]), (pins.ent, names.enables[1][0])]
        .map(|(net, name)| In::new(sim, net).named(name));
    let mut data = [clk; 4];
    let mut q = Vec::with_capacity(4);
    for (index, [name, .., q_name]) in names.data.into_iter().enumerate() {
        data[index] = In::new(sim, pins.data[index]).named(name);
        q.push(Out::delayed(sim, pins.q[index], Time::ZERO).push_pull(sim, q_name));
    }
    let mut rco = Out::delayed(sim, pins.rco, Time::ZERO).push_pull(sim, names.rco);
    let both = |time: Time| Delays { rise: time, fall: time };
    let (clear_to_q, clear_to_rco) = (both(timing.clear_to_q), both(timing.clear_to_rco));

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
            check_pulse(cx, clr, before.0, Some((names.clr_low, required.clear_pulse)), None);
            let low = (names.clk_low, required.clock_low);
            let high = required.clock_high.map(|high| (names.clk_high, high));
            check_pulse(cx, clk, before.1, Some(low), high);

            // Hold times: a change soon after the edge it decided.
            let soon_after =
                |edge: Option<Time>, hold: Time| edge.is_some_and(|edge| at - edge < hold);
            if before.2 != now.2 && soon_after(clocked_at, required.load_after_clk) {
                cx.report(Finding::hold_time(load.net(), at, names.load_after_clk));
            }
            for ((input, [_, _, after]), (was, is)) in
                enables.iter().zip(names.enables).zip(before.3.iter().zip(&now.3))
            {
                if was != is && soon_after(enabled_at, required.enable_after_clk) {
                    cx.report(Finding::hold_time(input.net(), at, after));
                }
            }
            for ((input, [_, _, after, _]), (was, is)) in
                data.iter().zip(names.data).zip(before.4.iter().zip(&now.4))
            {
                if was != is && soon_after(loaded_at, required.data_after_clk) {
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
                check_frequency(cx, clk, clocked_at, required.max_clock_hz, names.clk_frequency);
                let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
                if too_soon(clr, required.clr_before_clk) {
                    cx.report(Finding::setup_time(clr.net(), at, names.clr_before_clk));
                }
                if too_soon(load, required.load_before_clk) {
                    cx.report(Finding::setup_time(load.net(), at, names.load_before_clk));
                }
                clocked_at = Some(at);
                if load.is_high() {
                    for (&input, [_, before_clk, _]) in enables.iter().zip(names.enables) {
                        if too_soon(input, required.enable_before_clk) {
                            cx.report(Finding::setup_time(input.net(), at, before_clk));
                        }
                    }
                    enabled_at = Some(at);
                    if enables.map(In::is_high) == [true, true] {
                        count = next(count);
                    }
                } else {
                    for (&input, [_, before_clk, ..]) in data.iter().zip(names.data) {
                        if too_soon(input, required.data_before_clk) {
                            cx.report(Finding::setup_time(input.net(), at, before_clk));
                        }
                    }
                    loaded_at = Some(at);
                    count = data.map(take);
                }
            }

            if count != was {
                let delays = if clocked { timing.clock_to_q } else { clear_to_q };
                for (bit, pin) in q.iter_mut().enumerate() {
                    let level = drive(count[bit]);
                    pin.drive_after(level, delays.to(level));
                }
            }
            let carry = ripple_carry(count, ent.bit());
            let causes = [
                (count != was && clocked, timing.clock_to_rco),
                (count != was && !clocked, clear_to_rco),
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
