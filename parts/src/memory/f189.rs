//! The 74F189: a 16 × 4 static RAM whose 3-state outputs show the
//! complement of what it stores.
//!
//! Written from Fairchild's 74F189 datasheet, DS009493, revised June 2002.
//! The 74LS189 that some designs use behaves the same, with its own timing.
//!
//! What it does is in the function table on page 2. With CS and WE low, it
//! writes D0 to D3 to the word at A0 to A3, and its outputs are at high
//! impedance. With CS low and WE high, it reads: Ō0 to Ō3 show the
//! complement of the word at A0 to A3. With CS high, it does neither, and
//! its outputs are at high impedance.
//!
//! The datasheet has no waveforms to say which edge of WE its setup and
//! hold times are measured from (page 4). The block diagram on page 2
//! gates the data buffers with WE low and CS low, so the model takes a
//! write to last while both are low and to store the data at its end. The
//! address must then be steady from tS before WE falls to tH after WE
//! rises, the data tS before WE rises and tH after, and CS low from tS
//! before WE falls to tH after WE rises. What misses them is reported as a
//! [`SetupTime`](microsim_core::FindingKind::SetupTime),
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) or
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) finding,
//! and the model still acts on such an input as if it had been met. The
//! requirements are those at 25 °C.
//!
//! The datasheet does not say what the RAM holds after power-up. The model
//! does not know either: until a word is written, its outputs show levels
//! nobody knows, and whatever samples them reports it. A data input driven
//! to a level nobody knows is written as a bit nobody knows. So, while an
//! address input floats or is at a level nobody knows, are the outputs. An
//! address input that floats or is at a level nobody knows when a write
//! starts is a finding, and the write leaves every word unknown. So is a
//! floating data input when a write ends, and a CS or WE that floats or is
//! at a level nobody knows while the other would make a write of it: TTL
//! inputs left open tend to read high, but the datasheet gives them no
//! level. While CS or WE is not a plain 0 or 1, the outputs are driven to
//! levels nobody knows.
//!
//! # Timing
//!
//! The outputs follow the address after the access time, and are enabled
//! and disabled after the delays from CS or WE, whichever changed (page
//! 4). A change of the address while an output is still being enabled
//! shows once that is done, if its own delay is shorter.

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::buffer::Disable;
use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A3, A0 the least significant.
    pub a: [NetId; 4],
    /// CS, chip select, active low.
    pub cs: NetId,
    /// WE, write enable, active low.
    pub we: NetId,
    /// D0 to D3.
    pub d: [NetId; 4],
    /// Ō0 to Ō3, the complement of the stored data.
    pub o: [NetId; 4],
}

/// Propagation delays, from the datasheet's AC electrical characteristics
/// at VCC = 5 V and 25 °C (page 4), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, access time from An to Ōn.
    pub access: Delays,
    /// tPZH and tPZL, access time from CS to Ōn.
    pub cs_enable: Delays,
    /// tPHZ and tPLZ, disable time from CS to Ōn.
    pub cs_disable: Disable,
    /// tPZH and tPZL, write recovery time from WE to Ōn.
    pub we_enable: Delays,
    /// tPHZ and tPLZ, disable time from WE to Ōn.
    pub we_disable: Disable,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Setup and hold times and the write pulse width, from the AC operating
/// requirements at VCC = 5 V and 25 °C (page 4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tS, An to WE: the address before WE falls.
    pub address_before_we: Time,
    /// tH, An to WE: the address after WE rises.
    pub address_after_we: Time,
    /// tS, Dn to WE: the data before WE rises.
    pub data_before_we: Time,
    /// tH, Dn to WE: the data after WE rises.
    pub data_after_we: Time,
    /// tS, CS to WE: CS low before WE falls.
    pub cs_before_we: Time,
    /// tH, CS to WE: CS low after WE rises.
    pub cs_after_we: Time,
    /// tW, WE pulse width, low.
    pub we_low: Time,
}

impl Requirements {
    /// The 74F189's minimum at 25 °C.
    pub const F189_25C: Requirements = Requirements {
        address_before_we: Time::ZERO,
        address_after_we: Time::from_ps(2_000),
        data_before_we: Time::from_ns(10),
        data_after_we: Time::ZERO,
        cs_before_we: Time::ZERO,
        cs_after_we: Time::from_ns(6),
        we_low: Time::from_ns(6),
    };
}

/// Disable times of `high` and `low` picoseconds.
const fn disable(high: u64, low: u64) -> Disable {
    Disable { from_high: Time::from_ps(high), from_low: Time::from_ps(low) }
}

/// Delays of `rise` and `fall` picoseconds, for the datasheet's halves of
/// a nanosecond.
const fn delays(rise: u64, fall: u64) -> Delays {
    Delays { rise: Time::from_ps(rise), fall: Time::from_ps(fall) }
}

impl Timing {
    /// Typical, with the minimum requirements.
    pub const TYPICAL_5V: Timing = Timing {
        access: delays(18_500, 13_500),
        cs_enable: delays(6_000, 9_000),
        cs_disable: disable(4_000, 5_500),
        we_enable: delays(15_000, 11_000),
        we_disable: disable(7_000, 9_000),
        requirements: Requirements::F189_25C,
    };

    /// The maximum, with the minimum requirements.
    pub const MAX_5V: Timing = Timing {
        access: delays(26_000, 19_000),
        cs_enable: delays(8_500, 13_000),
        cs_disable: disable(6_000, 8_000),
        we_enable: delays(28_000, 15_500),
        we_disable: disable(10_000, 13_000),
        requirements: Requirements::F189_25C,
    };
}

/// What findings name the inputs and outputs by.
const A: [&str; 4] = ["74F189 A0", "74F189 A1", "74F189 A2", "74F189 A3"];
const D: [&str; 4] = ["74F189 D0", "74F189 D1", "74F189 D2", "74F189 D3"];
const O: [&str; 4] = ["74F189 Ō0", "74F189 Ō1", "74F189 Ō2", "74F189 Ō3"];

/// A word, each bit `None` if nobody knows it.
type Word = [Option<bool>; 4];

/// The address A0 to A3 give, if every one is a plain 0 or 1.
fn address(a: [In; 4]) -> Option<usize> {
    a.iter()
        .enumerate()
        .try_fold(0, |address, (bit, input)| Some(address | usize::from(input.bit()?) << bit))
}

/// Whether CS and WE make a write: both low. Where one of them floats or
/// is at a level nobody knows while the other is low, it is sampled, which
/// is a finding.
fn writing(cs: In, we: In) -> bool {
    if cs.bit() == Some(true) || we.bit() == Some(true) {
        return false;
    }
    let cs_low = cs.sample() == Some(false);
    let we_low = we.sample() == Some(false);
    cs_low && we_low
}

/// Whether the outputs are enabled: CS low and WE high. `None` while CS or
/// WE leaves it unknown.
fn enabled(cs: Level, we: Level) -> Option<bool> {
    match (cs.bit(), we.bit()) {
        (Some(true), _) | (_, Some(false)) => Some(false),
        (Some(false), Some(true)) => Some(true),
        _ => None,
    }
}

/// Put a 74F189 on the board.
#[expect(
    clippy::too_many_lines,
    reason = "the part's behaviour is one task whose loop keeps its state in locals"
)]
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let a = std::array::from_fn(|bit| In::new(sim, pins.a[bit]).named(A[bit]));
    let d: [In; 4] = std::array::from_fn(|bit| In::new(sim, pins.d[bit]).named(D[bit]));
    let cs = In::new(sim, pins.cs).named("74F189 CS");
    let we = In::new(sim, pins.we).named("74F189 WE");
    let mut o: Vec<Out> = (0..4)
        .map(|bit| Out::delayed(sim, pins.o[bit], Time::ZERO).push_pull(sim, O[bit]))
        .collect();
    let required = timing.requirements;

    sim.spawn(move |cx| async move {
        let mut memory: [Word; 16] = [[None; 4]; 16];
        // What the outputs show while enabled: the complement of the word
        // at the address.
        let inside = |memory: &[Word; 16]| match address(a) {
            Some(address) => memory[address].map(|bit| bit.map(|bit| !bit)),
            None => [None; 4],
        };
        let shows = |enabled: Option<bool>, inside: Word| -> [Drive; 4] {
            match enabled {
                Some(true) => inside.map(drive),
                Some(false) => [Drive::HighZ; 4],
                None => [Drive::Unknown; 4],
            }
        };
        let mut was = enabled(cs.level(), we.level());
        let mut driven = shows(was, inside(&memory));
        for (output, drive) in o.iter_mut().zip(driven) {
            output.drive_after(drive, Time::ZERO);
        }
        // When the last enable is done.
        let mut switched = Time::ZERO;
        // The write: when it started, and the address it latched, if any.
        let mut write: Option<(Time, Option<usize>)> = None;
        let mut ended_at: Option<Time> = None;
        let mut before = (a.map(In::level), d.map(In::level), cs.level(), we.level());
        loop {
            let inputs = a.into_iter().chain(d).chain([cs, we]);
            first(inputs.map(In::changed)).await;
            let at = cx.now();
            let now = (a.map(In::level), d.map(In::level), cs.level(), we.level());
            let (cs_changed, we_changed) = (before.2 != now.2, before.3 != now.3);
            let soon_after = |limit: Time| ended_at.is_some_and(|end| at - end < limit);

            // The address must be steady from the start of a write to tH
            // after its end.
            if write.is_some() || soon_after(required.address_after_we) {
                for (input, (was, is)) in a.iter().zip(before.0.iter().zip(&now.0)) {
                    if was != is {
                        let by = "74F189 An after WE↑";
                        cx.report(Finding::hold_time(input.net(), at, by));
                    }
                }
            }
            if soon_after(required.data_after_we) {
                for (input, (was, is)) in d.iter().zip(before.1.iter().zip(&now.1)) {
                    if was != is {
                        cx.report(Finding::hold_time(input.net(), at, "74F189 Dn after WE↑"));
                    }
                }
            }
            if cs_changed && soon_after(required.cs_after_we) {
                cx.report(Finding::hold_time(cs.net(), at, "74F189 CS after WE↑"));
            }
            before = now;

            match (write, writing(cs, we)) {
                (None, true) => {
                    let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
                    for input in a {
                        if too_soon(input, required.address_before_we) {
                            let by = "74F189 An before WE↓";
                            cx.report(Finding::setup_time(input.net(), at, by));
                        }
                    }
                    // A write started by CS falling, after WE, has CS late.
                    let cs_late = !we_changed || too_soon(cs, required.cs_before_we);
                    if cs_late {
                        cx.report(Finding::setup_time(cs.net(), at, "74F189 CS before WE↓"));
                    }
                    let mut latched = Some(0);
                    for (bit, input) in a.iter().enumerate() {
                        latched = match (latched, input.sample()) {
                            (Some(address), Some(high)) => Some(address | usize::from(high) << bit),
                            _ => None,
                        };
                    }
                    write = Some((at, latched));
                }
                (Some((started, latched)), false) => {
                    write = None;
                    ended_at = Some(at);
                    if cs_changed {
                        // CS rose before WE: it was not low tH after WE rose.
                        cx.report(Finding::hold_time(cs.net(), at, "74F189 CS after WE↑"));
                    } else if at - started < required.we_low {
                        cx.report(Finding::pulse_duration(we.net(), at, "74F189 WE low"));
                    }
                    for input in d {
                        if at - input.changed_at() < required.data_before_we {
                            cx.report(Finding::setup_time(input.net(), at, "74F189 Dn before WE↑"));
                        }
                    }
                    let word: Word = d.map(|input| match input.level() {
                        Level::Unknown => None,
                        _ => Some(input.is_high()),
                    });
                    match latched {
                        Some(address) => memory[address] = word,
                        None => memory = [[None; 4]; 16],
                    }
                }
                _ => {}
            }

            // The outputs.
            let is = enabled(cs.level(), we.level());
            let drives = shows(is, inside(&memory));
            for ((output, drive), was_driving) in o.iter_mut().zip(drives).zip(&mut driven) {
                let delay = if was == is {
                    timing.access.to(drive).max(switched.max(at) - at)
                } else {
                    // The control that changed, or the slower if both did.
                    let by_cs = cs_changed.then_some((timing.cs_enable, timing.cs_disable));
                    let by_we = we_changed.then_some((timing.we_enable, timing.we_disable));
                    [by_cs, by_we]
                        .into_iter()
                        .flatten()
                        .map(|(enable, disable)| match (is, *was_driving) {
                            (Some(false), Drive::High) => disable.from_high,
                            (Some(false), Drive::Low) => disable.from_low,
                            (Some(false), _) => disable.from_high.min(disable.from_low),
                            _ => enable.to(drive),
                        })
                        .max()
                        .unwrap_or(Time::ZERO)
                };
                if was != is && is != Some(false) {
                    switched = switched.max(at + delay);
                }
                output.drive_after(drive, delay);
                *was_driving = drive;
            }
            was = is;
        }
    });
}

/// The pins of the 74F189's SOIC, SOP and PDIP packages: 16, with VCC on 16 and
/// GND on 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        a: [1, 15, 14, 13].map(&pin),
        cs: pin(2),
        we: pin(3),
        d: [4, 6, 10, 12].map(&pin),
        o: [5, 7, 9, 11].map(&pin),
    }
}

#[cfg(test)]
mod tests;
