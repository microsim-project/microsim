//! The 74HCT151: an 8-to-1 data selector with a strobe and true and
//! complement outputs.
//!
//! Written from Texas Instruments' CDx4HC151 datasheet, SCHS150 rev D,
//! which covers the CD74HCT151. Other makers' parts behave the same, with
//! their own timing.
//!
//! While the enable G is high, Y is low and W high, whatever the other
//! inputs do. While G is low, Y shows the data input D0 to D7 that C, B and
//! A select, C the high bit, and W its complement, whatever the other data
//! inputs do (section 7.3).
//!
//! As with a [`gate`](microsim_logic::gate), the outputs are driven to a
//! level nobody knows while an input they depend on is not a plain 0 or 1:
//! G, or A, B or C while G is low, or the data input they select. The
//! function table gives no level for a select input that is neither, even
//! where the data inputs it could select agree, and a select input between
//! the logic levels may leave both paths of the selector half on.
//!
//! # Timing
//!
//! Each output follows a change of a data input, of a select input or of
//! G after tpd from that input to that output (section 5.5). When several
//! inputs change at once, it follows after the longest of their delays.
//! The datasheet gives tpd as the longer of tPLH and tPHL (section 6), so
//! rising and falling outputs take the same time.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time, first};

use microsim_logic::bits::drive;
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 4.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A, B and C, A the least significant.
    pub select: [NetId; 3],
    /// G, the enable, active low.
    pub g: NetId,
    /// D0 to D7, the data inputs.
    pub d: [NetId; 8],
    /// Y, the selected data input.
    pub y: NetId,
    /// W, its complement.
    pub w: NetId,
}

/// The propagation delays to one output, tpd.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Paths {
    /// From any data input.
    pub data: Time,
    /// From any select input.
    pub select: Time,
    /// From G.
    pub enable: Time,
}

/// The propagation delays of the HCT types, from the datasheet's section
/// 5.5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// To Y.
    pub y: Paths,
    /// To W.
    pub w: Paths,
}

impl Timing {
    /// Typical, at VCC = 5 V, 25 °C and a load of 15 pF.
    ///
    /// The table puts the typical delay from G to W in its minimum column,
    /// with the note that marks the other typical delays.
    pub const TYPICAL_5V: Timing = Timing {
        y: Paths { data: Time::from_ns(16), select: Time::from_ns(17), enable: Time::from_ns(12) },
        w: Paths { data: Time::from_ns(15), select: Time::from_ns(18), enable: Time::from_ns(15) },
    };

    /// The maximum at 25 °C, at VCC = 4.5 V and a load of 50 pF.
    pub const MAX_25C_4V5: Timing = Timing {
        y: Paths { data: Time::from_ns(38), select: Time::from_ns(41), enable: Time::from_ns(29) },
        w: Paths { data: Time::from_ns(36), select: Time::from_ns(43), enable: Time::from_ns(36) },
    };

    /// The maximum over −40 °C to 85 °C, at VCC = 4.5 V and a load of
    /// 50 pF.
    pub const MAX_85C_4V5: Timing = Timing {
        y: Paths { data: Time::from_ns(48), select: Time::from_ns(51), enable: Time::from_ns(36) },
        w: Paths { data: Time::from_ns(45), select: Time::from_ns(54), enable: Time::from_ns(46) },
    };

    /// The maximum over −55 °C to 125 °C, at VCC = 4.5 V and a load of
    /// 50 pF.
    pub const MAX_125C_4V5: Timing = Timing {
        y: Paths { data: Time::from_ns(57), select: Time::from_ns(62), enable: Time::from_ns(44) },
        w: Paths { data: Time::from_ns(54), select: Time::from_ns(65), enable: Time::from_ns(54) },
    };
}

/// What Y shows, from G, A to C and D0 to D7, if anyone knows.
fn select(g: Option<bool>, select: [Option<bool>; 3], d: [Option<bool>; 8]) -> Option<bool> {
    match (g, select) {
        (Some(true), _) => Some(false),
        (Some(false), [Some(a), Some(b), Some(c)]) => {
            d[usize::from(c) * 4 + usize::from(b) * 2 + usize::from(a)]
        }
        _ => None,
    }
}

/// Put a 74HCT151 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let g = In::new(sim, pins.g);
    let select_inputs = pins.select.map(|net| In::new(sim, net));
    let d = pins.d.map(|net| In::new(sim, net));
    let mut y = Out::delayed(sim, pins.y, Time::ZERO, RESISTANCES).push_pull(sim, "Y");
    let mut w = Out::delayed(sim, pins.w, Time::ZERO, RESISTANCES).push_pull(sim, "W");
    sim.spawn(move |cx| async move {
        loop {
            let shown = select(g.bit(), select_inputs.map(In::bit), d.map(In::bit));
            // The longest delay to `paths`' output from the inputs that
            // changed just now.
            let delay = |paths: Paths| {
                let inputs = [(g, paths.enable)]
                    .into_iter()
                    .chain(select_inputs.map(|input| (input, paths.select)))
                    .chain(d.map(|input| (input, paths.data)));
                inputs
                    .filter(|(input, _)| input.changed_at() == cx.now())
                    .map(|(_, delay)| delay)
                    .max()
                    .unwrap_or(Time::ZERO)
            };
            y.drive_after(drive(shown), delay(timing.y));
            w.drive_after(drive(shown.map(|bit| !bit)), delay(timing.w));
            first([g].into_iter().chain(select_inputs).chain(d).map(In::changed)).await;
        }
    });
}

/// The pins of the CD74HCT151's N and D packages: 16, with VCC on 16 and
/// GND on 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        select: [11, 10, 9].map(&pin),
        g: pin(7),
        d: [4, 3, 2, 1, 15, 14, 13, 12].map(&pin),
        y: pin(5),
        w: pin(6),
    }
}

#[cfg(test)]
mod tests;
