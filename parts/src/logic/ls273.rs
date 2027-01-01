//! The 74LS273: eight D-type flip-flops with a common clock and clear.
//!
//! Written from Texas Instruments' SN54LS273/SN74LS273 datasheet, SDLS090,
//! revised March 1988. Other makers' parts behave the same, with their own
//! timing.
//!
//! What happens is in the function table on page 1. On a rising edge of
//! CLK while CLR is high, each Q takes its D. CLR is active low and acts at
//! once, whatever CLK does: it clears every flip-flop. While CLK is high or
//! low, D has no effect (page 1, description).
//!
//! The inputs are checked against the minimum pulse widths, setup times and
//! hold time of the recommended operating conditions (page 4), and what
//! misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met: on hardware, what
//! happens is not known. The maximum clock frequency, 30 MHz, is not
//! checked on its own: two minimum clock pulses of 20 ns make 25 MHz, and
//! those are checked.
//!
//! The datasheet does not say what the flip-flops hold after power-up. The
//! model does not know either: until they are clocked or cleared, every Q
//! is driven to a level nobody knows. So is it while CLR floats or is at a
//! level nobody knows. A D driven to such a level, as by another chip's
//! output, is clocked in as a bit nobody knows. A D that floats is a
//! finding when it is clocked in, as is a CLR that is not a plain 0 or 1
//! at a clock edge: TTL inputs left open tend to read high, but the
//! datasheet gives them no level.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::pulse_check;
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, Time, first};
use microsim_core::units::Voltage;

use super::outputs::LS_STANDARD;
use super::supply::LS;
use crate::bits::Bits;
use crate::description::{Column, Description};

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CLR, active low.
    pub clr: NetId,
    /// CLK.
    pub clk: NetId,
    /// 1D to 8D.
    pub d: [NetId; 8],
    /// 1Q to 8Q.
    pub q: [NetId; 8],
}

/// Propagation delays, from the datasheet's switching characteristics at
/// VCC = 5 V and 25 °C (page 5), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from CLK to Q.
    pub clock_to_q: Delays,
    /// tPHL, from CLR to Q.
    pub clear_to_q: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse widths, setup times and hold time, from the SN74LS273's
/// recommended operating conditions (page 4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tw, CLK high or low, or CLR low.
    pub pulse: Time,
    /// tsu, D before CLK↑.
    pub d_before_clk: Time,
    /// tsu, CLR inactive (high) before CLK↑.
    pub clr_before_clk: Time,
    /// th, D after CLK↑.
    pub d_after_clk: Time,
}

impl Requirements {
    /// The SN74LS273's minimum.
    pub const SN74LS273: Requirements = Requirements {
        pulse: Time::from_ns(20),
        d_before_clk: Time::from_ns(20),
        clr_before_clk: Time::from_ns(25),
        d_after_clk: Time::from_ns(5),
    };
}

impl Timing {
    /// Typical, with the minimum requirements.
    pub const TYPICAL_5V: Timing = Timing {
        clock_to_q: Delays::ns(17, 18),
        clear_to_q: Time::from_ns(18),
        requirements: Requirements::SN74LS273,
    };

    /// The maximum, with the minimum requirements.
    pub const MAX_5V: Timing = Timing {
        clock_to_q: Delays::ns(27, 27),
        clear_to_q: Time::from_ns(27),
        requirements: Requirements::SN74LS273,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_q: Delays { rise: time("tPLH"), fall: time("tPHL(CLK-Q)") },
            clear_to_q: time("tPHL(CLR-Q)"),
            requirements,
        }
    }
}

/// What findings name each flip-flop's pins by: D, D before CLK↑, D after
/// CLK↑ and Q.
const NAMES: [[&str; 4]; 8] = [
    ["1D", "1D before CLK↑", "1D after CLK↑", "1Q"],
    ["2D", "2D before CLK↑", "2D after CLK↑", "2Q"],
    ["3D", "3D before CLK↑", "3D after CLK↑", "3Q"],
    ["4D", "4D before CLK↑", "4D after CLK↑", "4Q"],
    ["5D", "5D before CLK↑", "5D after CLK↑", "5Q"],
    ["6D", "6D before CLK↑", "6D after CLK↑", "6Q"],
    ["7D", "7D before CLK↑", "7D after CLK↑", "7Q"],
    ["8D", "8D before CLK↑", "8D after CLK↑", "8Q"],
];

/// What the flip-flops hold while CLR is at `clr`: cleared while it is
/// low, what they held while it is high, and nothing anyone knows else.
fn cleared(clr: Option<bool>, held: Bits) -> Bits {
    match clr {
        Some(false) => Bits::CLEAR,
        Some(true) => held,
        None => Bits::UNKNOWN,
    }
}

/// The bit a D gives a flip-flop: none for a level nobody knows. A
/// floating D is a finding, and reads as low.
fn take(input: In) -> Option<bool> {
    match input.level() {
        Level::Unknown => None,
        _ => Some(input.is_high()),
    }
}

/// Put a 74LS273 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = LS_STANDARD.of(sim);
    let clr = In::new(sim, pins.clr).named("CLR");
    let clk = In::new(sim, pins.clk).named("CLK");
    let mut d = [clk; 8];
    let mut q = Vec::with_capacity(8);
    for (index, [name, .., q_name]) in NAMES.into_iter().enumerate() {
        d[index] = In::new(sim, pins.d[index]).named(name);
        q.push(Out::delayed(sim, pins.q[index], Time::ZERO, &through).push_pull(sim, q_name));
    }

    let required = timing.requirements;
    sim.powered_spawn(move |cx| {
        let mut q = q.clone();
        async move {
            // From power-up, every Q is driven, to what CLR says or to a level
            // nobody knows.
            let mut held = cleared(clr.bit(), Bits::UNKNOWN);
            for (bit, pin) in q.iter_mut().enumerate() {
                pin.drive_after(held.drive(bit), Time::ZERO);
            }
            let mut before = (clr.level(), clk.level(), d.map(In::level));
            // When CLK last clocked the flip-flops, for the hold time.
            let mut clocked_at: Option<Time> = None;
            loop {
                // Changes are found here rather than waited for one by one, so
                // that changes at the same instant are all seen.
                first([clr, clk].into_iter().chain(d).map(In::changed)).await;
                let now = (clr.level(), clk.level(), d.map(In::level));
                let at = cx.now();
                let pulse = required.pulse;
                pulse_check(cx, clr, before.0, Some(("CLR low", pulse)), None);
                let (low, high) = (("CLK low", pulse), ("CLK high", pulse));
                pulse_check(cx, clk, before.1, Some(low), Some(high));
                for ((input, [_, _, after, _]), (was, is)) in
                    d.iter().zip(NAMES).zip(before.2.iter().zip(&now.2))
                {
                    if was != is && clocked_at.is_some_and(|edge| at - edge < required.d_after_clk)
                    {
                        cx.report(Finding::hold_time(input.net(), at, after));
                    }
                }
                let clr_changed = before.0 != now.0;
                let clk_rose = before.1 != Level::High && now.1 == Level::High;
                before = now;

                let was = held;
                // CLR drives Q low, or to a level nobody knows while it is not
                // a plain 0 or 1, after the same delay.
                let mut delays = Delays { rise: timing.clear_to_q, fall: timing.clear_to_q };
                if clr_changed {
                    held = cleared(clr.bit(), held);
                }
                // A clock edge counts only while CLR is high.
                if clk_rose && clr.is_high() {
                    let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
                    for (&input, [_, before_clk, ..]) in d.iter().zip(NAMES) {
                        if too_soon(input, required.d_before_clk) {
                            cx.report(Finding::setup_time(input.net(), at, before_clk));
                        }
                    }
                    if too_soon(clr, required.clr_before_clk) {
                        let by = "CLR inactive before CLK↑";
                        cx.report(Finding::setup_time(clr.net(), at, by));
                    }
                    held = Bits::new(d.map(take));
                    clocked_at = Some(at);
                    delays = timing.clock_to_q;
                }
                if held == was {
                    continue;
                }
                for (bit, pin) in q.iter_mut().enumerate() {
                    let drive = held.drive(bit);
                    pin.drive_after(drive, delays.to(drive));
                }
            }
        }
    });
}

/// The SN74LS273's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH", TYPICAL.clock_to_q.rise, MAX.clock_to_q.rise),
            Row::delay("tPHL(CLK-Q)", TYPICAL.clock_to_q.fall, MAX.clock_to_q.fall),
            Row::delay("tPHL(CLR-Q)", TYPICAL.clear_to_q, MAX.clear_to_q),
        ],
    }
};

/// TI's SN74LS273, from pages 1, 4 and 5 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS273: Description = Description {
    names: &[("SN74LS273DW", "DW20"), ("SN74LS273N", "N20")],
    pins: &[
        "CLR", "1Q", "1D", "2D", "2Q", "3Q", "3D", "4D", "4Q", "GND", "CLK", "5Q", "5D", "6D",
        "6Q", "7Q", "7D", "8D", "8Q", "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS090",
        "1988-03",
        "SN54273, SN54LS273, SN74273, SN74LS273 octal D-type flip-flop with clear, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls273.pdf",
    )],
    symbols: &[
        ("tPLH", "Delay from CLK to Q rising"),
        ("tPHL(CLK-Q)", "Delay from CLK to Q falling"),
        ("tPHL(CLR-Q)", "Delay from CLR to Q falling"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4750),
        parameters: TABLE,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74LS273, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS273`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        clr: pin("CLR"),
        clk: pin("CLK"),
        d: NAMES.map(|[d, ..]| pin(d)),
        q: NAMES.map(|[.., q]| pin(q)),
    }
}

#[cfg(test)]
mod tests;
