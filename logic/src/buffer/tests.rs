use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Sim, Time};

use super::{Delays, buffer};
use crate::testing::output_delay;
use crate::{In, Out};

/// A buffer enabled while its one control is low, with delays that differ.
fn chip(sim: &mut Sim, [enable, input]: [NetId; 2], [output]: [NetId; 1]) {
    let delays = Delays {
        propagation: Time::from_ns(10),
        enable: Time::from_ns(20),
        disable: Time::from_ns(30),
    };
    let control = In::new(sim, enable);
    let input = In::new(sim, input);
    let output = Out::delayed(sim, output, delays.propagation);
    buffer(
        sim,
        input,
        [control],
        |[control]: [Level; 1]| control.bit().map(|high| !high),
        output,
        delays,
    );
}

/// Each change takes the delay of what changed: the input, or the enable one way or the other.
///
/// This is simulation machinery shared by the buffers. The chips' tests check their datasheets'
/// delays.
#[test]
fn each_change_takes_its_own_delay() {
    let ns = Time::from_ns;
    assert_eq!(output_delay(chip, [false, false], [false, true], 0), ns(10));
    assert_eq!(output_delay(chip, [true, true], [false, true], 0), ns(20));
    assert_eq!(output_delay(chip, [false, true], [true, true], 0), ns(30));
}
