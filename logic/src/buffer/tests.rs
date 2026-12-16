use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Sim, Time};

use super::{Delays, buffer};
use crate::testing::output_delay;
use crate::{In, Out};

/// A buffer enabled while its one control is low, with delays that differ.
fn chip(sim: &mut Sim, [enable, input]: [NetId; 2], [output]: [NetId; 1]) {
    let delays = Delays::same(Time::from_ns(10), Time::from_ns(20), Time::from_ns(30));
    let control = In::new(sim, enable);
    let input = In::new(sim, input);
    let output = Out::delayed(sim, output, Time::ZERO);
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

/// A change of the input while the output is being enabled takes effect once it is enabled.
///
/// This is simulation machinery shared by the buffers: an output cannot follow its input before
/// it drives at all.
#[test]
fn an_input_change_during_an_enable_waits_for_it() {
    let ns = Time::from_ns;
    // Enabled at 0, enable time 20 ns. The input changes 5 ns into it, and
    // would take 10 ns: the output follows at 20 ns.
    let mut sim = Sim::new();
    let [enable, input, output] = ["EN", "IN", "OUT"].map(|name| sim.add_net(name));
    chip(&mut sim, [enable, input], [output]);
    let [en, data] = [enable, input].map(|net| sim.add_driver(net));
    sim.drive(en, microsim_core::sim::net::Drive::High);
    sim.drive(data, microsim_core::sim::net::Drive::Low);
    sim.spawn(move |cx| async move {
        cx.delay(ns(100)).await;
        cx.drive(en, microsim_core::sim::net::Drive::Low);
        cx.delay(ns(5)).await;
        cx.drive(data, microsim_core::sim::net::Drive::High);
    });
    assert_eq!(sim.run_until(ns(200)), Ok(microsim_core::sim::Stop::Deadline));
    let after: Vec<_> =
        sim.nets().history(output).iter().copied().filter(|&(time, _)| time > ns(100)).collect();
    assert_eq!(after, [(ns(120), Level::High)]);
}
