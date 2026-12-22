//! A clock oscillator: a module with a crystal and its amplifier, which drives
//! a square wave.
//!
//! It stands for no maker's part, but for a clock from outside, as a test bench
//! has one. It is exactly at its frequency, high for half of each period, and
//! starts at once with its power, with a rising edge. It has no pin that
//! disables it.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, Electrical, NetId, Square};
use microsim_core::units::Frequency;

/// Drive a clock of `frequency` onto `out`, on the rails of the component, for
/// as long as it has power.
///
/// # Panics
///
/// If the component is on no rails, or the frequency is zero or more than
/// 500 GHz.
pub fn add(sim: &mut Builder, out: NetId, frequency: Frequency) {
    let rails = sim.rails(sim.component()).expect("an oscillator is on rails");
    // Refused here rather than when it starts.
    let _ = Square::new(frequency, sim.now());
    sim.power_from(rails.vcc, rails.gnd);
    let driver = sim.add_driver(out, Electrical::PLACEHOLDER);
    sim.push_pull(driver, "OUT");
    sim.spawn_powered(move |cx| async move {
        cx.drive(driver, Drive::Clock(Square::new(frequency, cx.now())));
    });
}

#[cfg(test)]
mod tests;
