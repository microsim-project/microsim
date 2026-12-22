//! The J-K flip-flop that the 74LS76 and 74LS107 share, clocked on the
//! falling edge of CLK, with an active-low clear and, on the 74LS76, an
//! active-low preset.
//!
//! Each chip's module says what its datasheet gives. This is what they
//! have in common:
//!
//! - PRE and CLR act at once, whatever CLK does. PRE sets Q, CLR clears it.
//!   While both are low, Q and Q̄ are both high. That does not persist when they
//!   return high: the one still low decides, and when both return high at the
//!   same instant, what the flip-flop holds is not known.
//! - While PRE and CLR are high, on a falling edge of CLK, J and K low hold, J
//!   high sets Q, K high resets it, and both high toggle it. While CLK is high,
//!   nothing changes.
//! - Q and Q̄ are driven from power-up, to levels nobody knows until the
//!   flip-flop is cleared, preset or clocked. So are they while PRE or CLR
//!   floats or is at a level nobody knows.
//! - A J or K at a level nobody knows is clocked in as a bit nobody knows. A J,
//!   K, PRE or CLR that floats when a clock edge samples it is a finding.
//! - Pulse durations, setup and hold times and the clock frequency are checked,
//!   and what misses them is a finding. The model still acts on such an input
//!   as if it had been met.

use microsim_core::Finding;
use microsim_core::pin::check::{check_frequency, check_pulse};
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::{Electrical, Level, NetId};
use microsim_core::sim::{Builder, Time, first};

use crate::bits::drive;

/// The electrical characteristics of the model's drivers.
// TODO: the values from the datasheet.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// The nets one flip-flop's pins are on.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pins {
    pub j: NetId,
    pub k: NetId,
    pub clk: NetId,
    /// PRE, if the flip-flop has one.
    pub pre: Option<NetId>,
    pub clr: NetId,
    pub q: NetId,
    pub q_bar: NetId,
}

/// What a flip-flop asks of its inputs. Those for PRE apply only to a
/// flip-flop that has one.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Requirements {
    pub max_clock_hz: u64,
    pub clock_high: Time,
    pub clear_low: Time,
    pub preset_low: Time,
    pub data_before_clk: Time,
    pub clr_before_clk: Time,
    pub pre_before_clk: Time,
    pub data_after_clk: Time,
}

/// What findings name a flip-flop's pins and requirements by. Those for
/// PRE are used only by a flip-flop that has one.
pub(crate) struct Names {
    pub j: &'static str,
    pub k: &'static str,
    pub clk: &'static str,
    pub pre: &'static str,
    pub clr: &'static str,
    pub q: &'static str,
    pub q_bar: &'static str,
    pub clk_high: &'static str,
    pub clk_frequency: &'static str,
    pub pre_low: &'static str,
    pub clr_low: &'static str,
    pub j_before_clk: &'static str,
    pub k_before_clk: &'static str,
    pub pre_before_clk: &'static str,
    pub clr_before_clk: &'static str,
    pub j_after_clk: &'static str,
    pub k_after_clk: &'static str,
}

/// What a flip-flop that holds `q` holds after a falling edge of CLK with
/// `j` and `k`, as the function table says. Where an input is not known,
/// the result is known only if every level it could have gives the same.
pub(crate) fn clocked(j: Option<bool>, k: Option<bool>, q: Option<bool>) -> Option<bool> {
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

/// What a flip-flop holding `held` holds, and what Q and Q̄ show, while PRE
/// and CLR are at `pre` and `clr`.
///
/// While both are low, it holds nothing anyone knows: what it holds after
/// depends on which returns high first, and when both do at once, nobody
/// knows.
pub(crate) fn preset_clear(
    pre: Option<bool>,
    clr: Option<bool>,
    held: Option<bool>,
) -> (Option<bool>, Option<bool>, Option<bool>) {
    match (pre, clr) {
        (Some(false), Some(false)) => (None, Some(true), Some(true)),
        (Some(false), Some(true)) => (Some(true), Some(true), Some(false)),
        (Some(true), Some(false)) => (Some(false), Some(false), Some(true)),
        (Some(true), Some(true)) => (held, held, held.map(|bit| !bit)),
        _ => (None, None, None),
    }
}

/// The bit a J or K gives the flip-flop: none for a level nobody knows. A
/// floating input is a finding, and reads as low.
fn take(input: In) -> Option<bool> {
    match input.level() {
        Level::Unknown => None,
        _ => Some(input.is_high()),
    }
}

/// Put one flip-flop on the board, with Q and Q̄ `to_q` after the input
/// that changes them.
pub(crate) fn add(
    sim: &mut Builder,
    pins: Pins,
    names: &'static Names,
    to_q: Delays,
    required: Requirements,
) {
    let j = In::new(sim, pins.j).named(names.j);
    let k = In::new(sim, pins.k).named(names.k);
    let clk = In::new(sim, pins.clk).named(names.clk);
    let clr = In::new(sim, pins.clr).named(names.clr);
    let pre = pins.pre.map(|net| In::new(sim, net).named(names.pre));
    let q = Out::delayed(sim, pins.q, Time::ZERO, ELECTRICAL).push_pull(sim, names.q);
    let q_bar = Out::delayed(sim, pins.q_bar, Time::ZERO, ELECTRICAL).push_pull(sim, names.q_bar);

    sim.spawn_powered(move |cx| {
        let (mut q, mut q_bar) = (q.clone(), q_bar.clone());
        async move {
            // Without PRE, the flip-flop is as one whose PRE is high.
            let pre_bit = || pre.map_or(Some(true), In::bit);
            let mut show = |shown: (Option<bool>, Option<bool>), delays: Delays| {
                for (pin, bit) in [(&mut q, shown.0), (&mut q_bar, shown.1)] {
                    let level = drive(bit);
                    pin.drive_after(level, delays.to(level));
                }
            };
            // From power-up, Q and Q̄ are driven, to what PRE and CLR say or to
            // levels nobody knows. `held` is what the flip-flop holds, if
            // anyone knows.
            let (mut held, q_now, q_bar_now) = preset_clear(pre_bit(), clr.bit(), None);
            let mut shown = (q_now, q_bar_now);
            show(shown, Delays::ns(0, 0));
            let inputs: Vec<In> = [clk, clr, j, k].into_iter().chain(pre).collect();
            let mut before: Vec<Level> = inputs.iter().map(|input| input.level()).collect();
            // When CLK last clocked the flip-flop, for the hold time and the
            // clock frequency.
            let mut clocked_at: Option<Time> = None;
            loop {
                // Changes are found here rather than waited for one by one, so
                // that changes at the same instant are all seen.
                first(inputs.iter().map(|input| input.changed())).await;
                let now: Vec<Level> = inputs.iter().map(|input| input.level()).collect();
                let at = cx.now();
                check_pulse(cx, clk, before[0], None, Some((names.clk_high, required.clock_high)));
                check_pulse(cx, clr, before[1], Some((names.clr_low, required.clear_low)), None);
                if let Some(pre) = pre {
                    check_pulse(
                        cx,
                        pre,
                        before[4],
                        Some((names.pre_low, required.preset_low)),
                        None,
                    );
                }
                let soon_after = clocked_at.is_some_and(|edge| at - edge < required.data_after_clk);
                for (input, by, index) in [(j, names.j_after_clk, 2), (k, names.k_after_clk, 3)] {
                    if before[index] != now[index] && soon_after {
                        cx.report(Finding::hold_time(input.net(), at, by));
                    }
                }
                let clk_fell = before[0] != Level::Low && now[0] == Level::Low;
                before = now;

                // A clock edge counts only while PRE and CLR are high.
                if clk_fell && clr.is_high() && pre.is_none_or(In::is_high) {
                    check_frequency(
                        cx,
                        clk,
                        clocked_at,
                        required.max_clock_hz,
                        names.clk_frequency,
                    );
                    let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
                    for (input, by) in [(j, names.j_before_clk), (k, names.k_before_clk)] {
                        if too_soon(input, required.data_before_clk) {
                            cx.report(Finding::setup_time(input.net(), at, by));
                        }
                    }
                    if too_soon(clr, required.clr_before_clk) {
                        cx.report(Finding::setup_time(clr.net(), at, names.clr_before_clk));
                    }
                    if let Some(pre) = pre
                        && too_soon(pre, required.pre_before_clk)
                    {
                        cx.report(Finding::setup_time(pre.net(), at, names.pre_before_clk));
                    }
                    held = clocked(take(j), take(k), held);
                    clocked_at = Some(at);
                }
                let (q_now, q_bar_now);
                (held, q_now, q_bar_now) = preset_clear(pre_bit(), clr.bit(), held);
                if (q_now, q_bar_now) != shown {
                    shown = (q_now, q_bar_now);
                    show(shown, to_q);
                }
            }
        }
    });
}
