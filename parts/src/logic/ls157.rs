//! The 74LS157: four 2-to-1 data selectors, with a common select and
//! strobe.
//!
//! Written from Texas Instruments' SN54LS157/SN74LS157 datasheet, SDLS058,
//! revised March 1988, a scan. Other makers' parts behave the same, with
//! their own timing.
//!
//! While the strobe G is high, every Y is low, whatever the other inputs
//! do. While G is low, each Y shows its A while A/B is low, and its B
//! while A/B is high, whatever the other data input does (page 1, function
//! table).
//!
//! As with a [`gate`](microsim_logic::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: G, or A/B
//! while G is low, or the data input A/B selects. The function table gives
//! no level for an A/B that is neither, even where A and B agree. That
//! includes an open input: TTL inputs left open tend to read high, but the
//! datasheet gives them no level.
//!
//! # Timing
//!
//! Each output follows a change of its data input, of G or of A/B after
//! the delay the datasheet gives from that input (page 5). When several
//! inputs change at once, it follows after the longest of their delays.

use microsim_core::sim::net::{Drive, NetId, Resistances};
use microsim_core::sim::{Builder, Time, first};

use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets of one selector's pins, by the names of the datasheet's page 1
/// without the selector's number.
#[derive(Clone, Copy, Debug)]
pub struct Selector {
    /// A, shown while A/B is low.
    pub a: NetId,
    /// B, shown while A/B is high.
    pub b: NetId,
    /// Y.
    pub y: NetId,
}

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A/B, the select input common to the four selectors.
    pub select: NetId,
    /// G, the strobe, active low.
    pub g: NetId,
    /// Selectors 1 to 4.
    pub selectors: [Selector; 4],
}

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A or B to Y.
    pub data: Delays,
    /// From G to Y.
    pub strobe: Delays,
    /// From A/B to Y.
    pub select: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing =
        Timing { data: Delays::ns(9, 9), strobe: Delays::ns(13, 14), select: Delays::ns(15, 18) };

    /// The maximum.
    pub const MAX_5V: Timing =
        Timing { data: Delays::ns(14, 14), strobe: Delays::ns(20, 21), select: Delays::ns(23, 27) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// What a selector drives Y to, from G, A/B, A and B.
fn select(g: Option<bool>, select: Option<bool>, a: Option<bool>, b: Option<bool>) -> Drive {
    let shown = match (g, select) {
        (Some(true), _) => Some(false),
        (Some(false), Some(false)) => a,
        (Some(false), Some(true)) => b,
        _ => None,
    };
    match shown {
        Some(true) => Drive::High,
        Some(false) => Drive::Low,
        None => Drive::Unknown,
    }
}

/// Put a 74LS157 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let g = In::new(sim, pins.g);
    let s = In::new(sim, pins.select);
    for (pins, name) in pins.selectors.into_iter().zip(Y) {
        let [a, b] = [pins.a, pins.b].map(|net| In::new(sim, net));
        let mut output = Out::delayed(sim, pins.y, Time::ZERO, RESISTANCES).push_pull(sim, name);
        sim.spawn(move |cx| async move {
            loop {
                let drive = select(g.bit(), s.bit(), a.bit(), b.bit());
                let inputs =
                    [(g, timing.strobe), (s, timing.select), (a, timing.data), (b, timing.data)];
                let delays = inputs
                    .into_iter()
                    .filter(|(input, _)| input.changed_at() == cx.now())
                    .map(|(_, delays)| delays.to(drive));
                output.drive_after(drive, delays.max().unwrap_or(Time::ZERO));
                first([g, s, a, b].map(In::changed)).await;
            }
        });
    }
}

/// The pins of the SN74LS157's D and N packages: 16, with VCC on 16 and GND on
/// 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        select: pin(1),
        g: pin(15),
        selectors: [(2, 3, 4), (5, 6, 7), (11, 10, 9), (14, 13, 12)].map(|(a, b, y)| Selector {
            a: pin(a),
            b: pin(b),
            y: pin(y),
        }),
    }
}

#[cfg(test)]
mod tests;
