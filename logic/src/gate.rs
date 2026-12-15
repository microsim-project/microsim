//! Combinational logic.

use microsim_core::sim::net::Drive;
use microsim_core::sim::{Sim, first};

use crate::{In, Out};

/// Combinational logic: `output` follows `function` of the `inputs`, after
/// the output's delay. While any input is not a plain 0 or 1, the output
/// is driven to a level nobody knows.
///
/// ```
/// # use microsim_core::sim::{Sim, Time};
/// # use microsim_logic::{In, Out, gate};
/// # let mut sim = Sim::new();
/// # let [a, b, y] = ["A", "B", "Y"].map(|name| sim.add_net(name));
/// let inputs = [In::new(&sim, a), In::new(&sim, b)];
/// let output = Out::delayed(&mut sim, y, Time::from_ns(9));
/// gate(&mut sim, inputs, output, |[a, b]| !(a && b));
/// ```
pub fn gate<const N: usize>(
    sim: &mut Sim,
    inputs: [In; N],
    mut output: Out,
    function: impl Fn([bool; N]) -> bool + Send + 'static,
) {
    sim.spawn(move |_| async move {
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
    });
}
