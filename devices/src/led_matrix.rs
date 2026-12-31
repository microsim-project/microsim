//! What the LEDs of a matrix show, as a camera on the test bench would see it.
//!
//! An LED of a matrix is between an anode that it shares with those of its row,
//! and a cathode that it shares with those of its column, or the other way
//! round. It is lit while its anode is high and its cathode is low. The LEDs
//! themselves are not simulated, so a board needs no more than the nets they
//! are on: a [`LedMatrix`] works out from what the nets carried for how long
//! each was lit. An RGB LED is three LEDs.
//!
//! The rows are lit one after another, and a picture is there once all have
//! been: [`LedMatrix::frames`] has the pictures of a run, one by one.
//!
//! ```
//! use microsim_core::sim::net::{Drive, Electrical};
//! use microsim_core::sim::{Sim, Time};
//! use microsim_devices::led_matrix::LedMatrix;
//!
//! let mut sim = Sim::new();
//! let rails = sim.supply_add("VCC", "GND", 5.0);
//! let [row, column] = ["ROW", "COLUMN"].map(|name| sim.net_add(name));
//! let mut bench = sim.component_build("bench", None).on(rails);
//! let [row_pin, column_pin] =
//!     [row, column].map(|net| bench.driver_add(net, Electrical::PLACEHOLDER));
//! bench.drive(row_pin, Drive::High);
//! bench.drive(column_pin, Drive::High);
//! sim.run_until(Time::from_us(3)).unwrap();
//! sim.drive(column_pin, Drive::Low);
//! sim.run_until(Time::from_us(4)).unwrap();
//!
//! let matrix = LedMatrix::new([row], [column]);
//! let light = matrix.light(&sim, Time::ZERO..sim.now())?;
//! assert_eq!(light.lit(0, 0), Time::from_us(1));
//! assert_eq!(light.duty(0, 0), 0.25);
//! # Ok::<(), microsim_devices::led_matrix::Undecided>(())
//! ```
//!
//! # Not modelled
//!
//! How bright an LED is while it is lit, which depends on its current, and the
//! paths that a current can take through several LEDs. An LED counts as lit
//! too if only a pull holds its anode high or its cathode low.

use std::fmt;
use std::ops::Range;

use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Sim, Time};

/// The nets of a matrix of LEDs, each of which is between one of the anodes and
/// one of the cathodes.
#[derive(Clone, Debug)]
pub struct LedMatrix {
    anodes: Vec<NetId>,
    cathodes: Vec<NetId>,
}

/// For how long each LED of a [`LedMatrix`] was lit in a window of time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Light {
    window: Range<Time>,
    cathodes: usize,
    /// By anode, and then by cathode.
    lit: Vec<Time>,
}

/// Nobody can say whether an LED was lit, as one of its nets was at a level
/// nobody knows while the other would have lit it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Undecided {
    /// The name of the net.
    pub net: String,
    /// Since when.
    pub time: Time,
}

impl fmt::Display for Undecided {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Undecided { net, time } = self;
        write!(f, "nobody knows the level of {net} at {time}, which decides if an LED is lit")
    }
}

impl std::error::Error for Undecided {}

/// A stretch of time in which a net lights its LEDs, or may.
struct Stretch {
    start: Time,
    end: Time,
    is_known: bool,
}

impl LedMatrix {
    /// The matrix with an LED from each of `anodes` to each of `cathodes`.
    /// Those that are not there are taken for LEDs like the others.
    pub fn new(
        anodes: impl IntoIterator<Item = NetId>,
        cathodes: impl IntoIterator<Item = NetId>,
    ) -> LedMatrix {
        LedMatrix { anodes: anodes.into_iter().collect(), cathodes: cathodes.into_iter().collect() }
    }

    /// For how long each LED was lit in `window`, or which net leaves that
    /// open.
    ///
    /// # Panics
    ///
    /// If the window ends after the simulation's time, or before it starts.
    pub fn light(&self, sim: &Sim, window: Range<Time>) -> Result<Light, Undecided> {
        window_check(sim, &window);
        let stretches = |nets: &[NetId], lights| -> Vec<_> {
            nets.iter().map(|&net| stretches(sim, net, lights, &window)).collect()
        };
        let anodes = stretches(&self.anodes, Level::High);
        let cathodes = stretches(&self.cathodes, Level::Low);
        let mut lit = Vec::with_capacity(anodes.len() * cathodes.len());
        for (&anode, highs) in self.anodes.iter().zip(&anodes) {
            for (&cathode, lows) in self.cathodes.iter().zip(&cathodes) {
                lit.push(both(highs, lows).map_err(|(is_anode, time)| {
                    let net = if is_anode { anode } else { cathode };
                    Undecided { net: sim.nets().name(net).to_owned(), time }
                })?);
            }
        }
        Ok(Light { window, cathodes: self.cathodes.len(), lit })
    }

    /// The light of each whole picture in `window`, for a matrix that is lit
    /// row by row. A picture lasts from when `row` gets its turn, one of the
    /// anodes that goes high or one of the cathodes that goes low, to when it
    /// gets the next.
    ///
    /// A firmware that goes through the rows several times for a picture, as
    /// for the bits of a colour, has several of these for each. Then
    /// [`LedMatrix::light`] over all of them gives the picture.
    ///
    /// # Panics
    ///
    /// If `row` is not a net of the matrix, or as [`LedMatrix::light`] does.
    pub fn frames(
        &self,
        sim: &Sim,
        row: NetId,
        window: Range<Time>,
    ) -> Result<Vec<Light>, Undecided> {
        window_check(sim, &window);
        let lights = match (self.anodes.contains(&row), self.cathodes.contains(&row)) {
            (true, _) => Level::High,
            (_, true) => Level::Low,
            _ => panic!("{} is not a net of the matrix", sim.nets().name(row)),
        };
        let turns = stretches(sim, row, lights, &window);
        if let Some(unknown) = turns.iter().find(|turn| !turn.is_known) {
            let net = sim.nets().name(row).to_owned();
            return Err(Undecided { net, time: unknown.start });
        }
        // One that had begun before the window has not started in it.
        let starts = turns.iter().map(|turn| turn.start);
        let starts: Vec<_> =
            starts.filter(|&start| sim.nets().level_before(row, start) != lights).collect();
        starts.windows(2).map(|frame| self.light(sim, frame[0]..frame[1])).collect()
    }
}

impl Light {
    /// From when to when it is.
    pub fn window(&self) -> Range<Time> {
        self.window.clone()
    }

    /// For how long the LED between the anode and the cathode at these places
    /// in the matrix was lit, both counted from 0.
    ///
    /// # Panics
    ///
    /// If the matrix has no such LED.
    pub fn lit(&self, anode: usize, cathode: usize) -> Time {
        assert!(cathode < self.cathodes, "there are {} cathodes, not {cathode}", self.cathodes);
        self.lit[anode * self.cathodes + cathode]
    }

    /// For how much of the window it was lit, from 0 to 1. In a window of no
    /// length that is 0. Panics as [`Light::lit`] does.
    pub fn duty(&self, anode: usize, cathode: usize) -> f64 {
        let span = self.window.end - self.window.start;
        let lit = self.lit(anode, cathode);
        if span == Time::ZERO { 0.0 } else { lit.as_ps() as f64 / span.as_ps() as f64 }
    }
}

fn window_check(sim: &Sim, window: &Range<Time>) {
    let Range { start, end } = *window;
    assert!(start <= end, "a window from {start} ends at {end}, before it starts");
    assert!(end <= sim.now(), "a window ends at {end}, but the simulation is at {}", sim.now());
}

/// The stretches of `window` in which `net` was at the level `lights`, or may
/// have been, oldest first.
fn stretches(sim: &Sim, net: NetId, lights: Level, window: &Range<Time>) -> Vec<Stretch> {
    let nets = sim.nets();
    let changes = nets.changes_in(net, window.clone());
    let mut stretches = Vec::new();
    let mut add = |start: Time, end: Time, level: Level| {
        let is_known = !matches!(level, Level::Unknown | Level::Conflict);
        if start < end && (level == lights || !is_known) {
            stretches.push(Stretch { start, end, is_known });
        }
    };
    let (mut since, mut level) = (window.start, nets.level_at(net, window.start));
    for change in changes {
        add(since, change.time, level);
        (since, level) = (change.time, change.to);
    }
    add(since, window.end, level);
    stretches
}

/// For how long both an anode and a cathode light an LED, or the time from
/// which nobody knows, and whether that is for the anode.
fn both(anode: &[Stretch], cathode: &[Stretch]) -> Result<Time, (bool, Time)> {
    let (mut anodes, mut cathodes) = (anode.iter().peekable(), cathode.iter().peekable());
    let mut total = Time::ZERO;
    while let (Some(high), Some(low)) = (anodes.peek(), cathodes.peek()) {
        let (start, end) = (high.start.max(low.start), high.end.min(low.end));
        if start < end {
            if !(high.is_known && low.is_known) {
                return Err((!high.is_known, start));
            }
            total += end - start;
        }
        if high.end <= low.end {
            anodes.next();
        } else {
            cathodes.next();
        }
    }
    Ok(total)
}

#[cfg(test)]
mod tests;
