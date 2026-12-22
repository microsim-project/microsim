//! Combinational logic.

use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, NetId};
use microsim_core::sim::{Builder, first};

/// Combinational logic: `output` follows `function` of the `inputs`, after
/// the output's delay. While any input is not a plain 0 or 1, the output
/// is driven to a level nobody knows.
///
/// ```
/// # use microsim_core::sim::net::Electrical;
/// # use microsim_core::sim::{Sim, Time};
/// # use microsim_core::pin::{In, Out};
/// # use microsim_parts::gate::gate;
/// # let mut sim = Sim::new();
/// # let [a, b, y] = ["A", "B", "Y"].map(|name| sim.add_net(name));
/// let u1 = sim.add_component("U1", Some("74HC00"));
/// let mut u1 = sim.build(u1);
/// let inputs = [In::new(&u1, a), In::new(&u1, b)];
/// let output = Out::delayed(&mut u1, y, Time::from_ns(9), Electrical::PLACEHOLDER);
/// gate(&mut u1, inputs, output, |[a, b]| !(a && b));
/// ```
pub fn gate<const N: usize>(
    sim: &mut Builder,
    inputs: [In; N],
    output: Out,
    function: impl Fn([bool; N]) -> bool + Clone + Send + 'static,
) {
    sim.spawn_powered(move |_| {
        let (mut output, function) = (output.clone(), function.clone());
        async move {
            loop {
                let bits = inputs.map(In::bit);
                let drive = match bits.iter().all(Option::is_some) {
                    true => match function(bits.map(|bit| bit.expect("checked"))) {
                        true => Drive::High,
                        false => Drive::Low,
                    },
                    false => Drive::Unknown,
                };
                output.drive(drive);
                first(inputs.map(In::changed)).await;
            }
        }
    });
}

/// The nets of a gate with two inputs, by the names of a 74-series
/// datasheet without the gate's number: 1A, 1B and 1Y are `a`, `b` and
/// `y` of the first.
#[derive(Clone, Copy, Debug)]
pub struct TwoInputs {
    pub a: NetId,
    pub b: NetId,
    pub y: NetId,
}

/// The nets of a gate with three inputs, by the names of a 74-series
/// datasheet without the gate's number.
#[derive(Clone, Copy, Debug)]
pub struct ThreeInputs {
    pub a: NetId,
    pub b: NetId,
    pub c: NetId,
    pub y: NetId,
}

/// The nets of an inverter, by the names of a 74-series datasheet without
/// the inverter's number.
#[derive(Clone, Copy, Debug)]
pub struct OneInput {
    pub a: NetId,
    pub y: NetId,
}

#[cfg(test)]
mod tests;
