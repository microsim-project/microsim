//! The pins of the parts that are gates, by the names their datasheets give
//! them: 1A, 1B and 1Y are those of the first gate.

use microsim_core::sim::net::NetId;
use microsim_logic::{OneInput, ThreeInputs, TwoInputs};

/// The net on each pin by name.
type Pin<'a> = &'a dyn Fn(&str) -> NetId;

/// The nets of `N` gates, from the first on, as `gate` makes each from the net
/// on its pin of a letter.
fn gates<Gate, const N: usize>(pin: Pin, gate: impl Fn(Pin) -> Gate) -> [Gate; N] {
    std::array::from_fn(|index| gate(&|letter| pin(&format!("{}{letter}", index + 1))))
}

/// The nets of `N` inverters.
pub(super) fn one_input<const N: usize>(pin: Pin) -> [OneInput; N] {
    gates(pin, |pin| OneInput { a: pin("A"), y: pin("Y") })
}

/// The nets of `N` gates with two inputs.
pub(super) fn two_inputs<const N: usize>(pin: Pin) -> [TwoInputs; N] {
    gates(pin, |pin| TwoInputs { a: pin("A"), b: pin("B"), y: pin("Y") })
}

/// The nets of `N` gates with three inputs.
pub(super) fn three_inputs<const N: usize>(pin: Pin) -> [ThreeInputs; N] {
    gates(pin, |pin| ThreeInputs { a: pin("A"), b: pin("B"), c: pin("C"), y: pin("Y") })
}

/// The numbers of the pins of each gate that `description` has, A, B and C
/// before Y, after a check that every other pin is a supply: VCC on the last,
/// and GND on the last of the first row.
#[cfg(test)]
pub(super) fn gate_pins(description: &crate::description::Description) -> Vec<Vec<usize>> {
    let pins = description.pins;
    assert_eq!((pins[pins.len() - 1], pins[pins.len() / 2 - 1]), ("VCC", "GND"));
    let numbers = |gate: usize| {
        let number = |letter| pins.iter().position(|pin| *pin == format!("{gate}{letter}"));
        ["A", "B", "C", "Y"].into_iter().filter_map(number).map(|index| index + 1).collect()
    };
    let gates: Vec<Vec<usize>> =
        (1..).map(numbers).take_while(|gate: &Vec<_>| !gate.is_empty()).collect();
    assert_eq!(gates.iter().flatten().count(), pins.len() - 2);
    gates
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::Sim;

    use super::*;

    #[test]
    fn each_gate_gets_the_nets_of_the_pins_with_its_number() {
        let mut sim = Sim::new();
        let names = ["1A", "1B", "1C", "1Y", "2A", "2B", "2C", "2Y"];
        let nets = names.map(|name| sim.add_net(name));
        let pin = |name: &str| nets[names.iter().position(|other| *other == name).unwrap()];
        let [_, second]: [OneInput; 2] = one_input(&pin);
        assert_eq!([second.a, second.y], [nets[4], nets[7]]);
        let [_, second]: [TwoInputs; 2] = two_inputs(&pin);
        assert_eq!([second.a, second.b, second.y], [nets[4], nets[5], nets[7]]);
        let [first, second]: [ThreeInputs; 2] = three_inputs(&pin);
        assert_eq!([first.a, first.b, first.c, first.y], nets[..4]);
        assert_eq!([second.a, second.b, second.c, second.y], nets[4..]);
    }
}
