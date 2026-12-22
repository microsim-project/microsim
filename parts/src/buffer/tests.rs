use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Sim, Time};

use super::{Timing, buffer, inverting_buffer};
use crate::testing::{check_function_table, output_delay};

/// A buffer enabled while its one control is low, with delays that differ.
fn chip(sim: &mut Builder, [enable, input]: [NetId; 2], [output]: [NetId; 1]) {
    let delays = Timing::same(Time::from_ns(10), Time::from_ns(20), Time::from_ns(30));
    let control = In::new(sim, enable);
    let input = In::new(sim, input);
    let output = Out::delayed(sim, output, Time::ZERO, Electrical::PLACEHOLDER);
    buffer(
        sim,
        input,
        [control],
        |[control]: [Level; 1]| control.bit().map(|high| !high),
        output,
        delays,
    );
}

/// Each change takes the delay of what changed: the input, or the enable one
/// way or the other.
///
/// This is simulation machinery shared by the buffers. The chips' tests check
/// their datasheets' delays.
#[test]
fn each_change_takes_its_own_delay() {
    let ns = Time::from_ns;
    assert_eq!(output_delay(chip, [false, false], [false, true], 0), ns(10));
    assert_eq!(output_delay(chip, [true, true], [false, true], 0), ns(20));
    assert_eq!(output_delay(chip, [false, true], [true, true], 0), ns(30));
}

/// A change of the input while the output is being enabled takes effect once it
/// is enabled.
///
/// This is simulation machinery shared by the buffers: an output cannot follow
/// its input before it drives at all.
#[test]
fn an_input_change_during_an_enable_waits_for_it() {
    let ns = Time::from_ns;
    // Enabled at 0, enable time 20 ns. The input changes 5 ns into it, and
    // would take 10 ns: the output follows at 20 ns.
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let [enable, input, output] = ["EN", "IN", "OUT"].map(|name| sim.add_net(name));
    let u1 = sim.add_component("U1", None);
    sim.set_rails(u1, rails);
    chip(&mut sim.build(u1), [enable, input], [output]);
    let mut bench = sim.build_component("bench", None).on(rails);
    let [en, data] = [enable, input].map(|net| bench.add_driver(net, Electrical::PLACEHOLDER));
    bench.drive(en, Drive::High);
    bench.drive(data, Drive::Low);
    bench.spawn(move |cx| async move {
        cx.delay(ns(100)).await;
        cx.drive(en, Drive::Low);
        cx.delay(ns(5)).await;
        cx.drive(data, Drive::High);
    });
    assert_eq!(sim.run_until(ns(200)), Ok(microsim_core::sim::Stop::Deadline));
    let after: Vec<_> =
        sim.nets().history(output).iter().copied().filter(|&(time, _)| time > ns(100)).collect();
    assert_eq!(after, [(ns(120), Level::High)]);
}

/// An inverting buffer drives the complement of its input while enabled, and is
/// off the bus while not.
///
/// This is simulation machinery shared by the inverting buffers. The chips'
/// tests check their datasheets' function tables.
#[test]
fn an_inverting_buffer_drives_the_complement() {
    let chip = |sim: &mut Builder, [enable, input]: [NetId; 2], [output]: [NetId; 1]| {
        let delays = Timing::same(Time::from_ns(10), Time::from_ns(20), Time::from_ns(30));
        let (control, input) = (In::new(sim, enable), In::new(sim, input));
        let output = Out::delayed(sim, output, Time::ZERO, Electrical::PLACEHOLDER);
        let enabled = |[control]: [Level; 1]| control.bit().map(|high| !high);
        inverting_buffer(sim, input, [control], enabled, output, delays);
    };
    #[rustfmt::skip]
    let rows = [
        // EN IN OUT
        "L L  H",
        "L H  L",
        "H X  Z",
    ];
    check_function_table(chip, &rows);
}
