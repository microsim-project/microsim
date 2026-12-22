//! The 4-bit binary full adder with fast carry that the 74LS283 and 74HC283
//! share.
//!
//! Each chip's module says what its datasheet gives. This is what they
//! have in common:
//!
//! - The sum outputs and the carry out are the sum of the two words and the
//!   carry in.
//! - An output is driven to a level nobody knows while it depends on an input
//!   that is not a plain 0 or 1. Each sum depends on its own operands and on
//!   the carry into its bit. A carry is the majority of the operands and carry
//!   of the bit below, so it is known while two of them are known and agree,
//!   whatever the third does.
//! - Each output follows a change of an input after the delay from that input.
//!   When several inputs change at once, it follows after the longest of their
//!   delays. Neither datasheet gives a delay from an operand to the sum of a
//!   higher bit, which it reaches through the carry: the model takes the longer
//!   of the delays from the operand to its own sum and from the carry in to
//!   that higher sum, both of which run through the same look-ahead logic.

use microsim_core::sim::net::{Electrical, NetId};
use microsim_core::sim::{Builder, Time, first};

use microsim_logic::bits::drive;
use microsim_logic::{Delays, In, Out};

/// The electrical characteristics of the model's drivers.
// TODO: the values from the datasheet.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// The nets of the adder's pins, bit 0 the least significant.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pins {
    pub a: [NetId; 4],
    pub b: [NetId; 4],
    pub carry_in: NetId,
    pub sum: [NetId; 4],
    pub carry_out: NetId,
}

/// The adder's propagation delays.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timing {
    /// From the carry in to the sum of each bit.
    pub carry_in_to_sum: [Delays; 4],
    /// From a bit's operands to its own sum.
    pub operand_to_sum: Delays,
    /// From the carry in to the carry out.
    pub carry_in_to_carry: Delays,
    /// From any operand to the carry out.
    pub operand_to_carry: Delays,
}

/// An input: the carry in, or the A or B of a bit, by its index.
#[derive(Clone, Copy)]
enum Input {
    CarryIn,
    Operand(usize),
}

/// An output: the sum of a bit, by its index, or the carry out.
#[derive(Clone, Copy)]
enum Output {
    Sum(usize),
    CarryOut,
}

impl Timing {
    /// The delays from a change of `input` to `output`, if it reaches it.
    fn delays(self, input: Input, output: Output) -> Option<Delays> {
        match (input, output) {
            (Input::CarryIn, Output::Sum(sum)) => Some(self.carry_in_to_sum[sum]),
            (Input::CarryIn, Output::CarryOut) => Some(self.carry_in_to_carry),
            (Input::Operand(_), Output::CarryOut) => Some(self.operand_to_carry),
            (Input::Operand(bit), Output::Sum(sum)) if bit == sum => Some(self.operand_to_sum),
            (Input::Operand(bit), Output::Sum(sum)) if bit < sum => Some(Delays {
                rise: self.operand_to_sum.rise.max(self.carry_in_to_sum[sum].rise),
                fall: self.operand_to_sum.fall.max(self.carry_in_to_sum[sum].fall),
            }),
            // A higher bit does not reach a lower sum.
            (Input::Operand(_), Output::Sum(_)) => None,
        }
    }
}

/// The four sums and the carry out from A, B and the carry in, where `None`
/// is a level nobody knows.
fn add_bits(
    a: [Option<bool>; 4],
    b: [Option<bool>; 4],
    carry_in: Option<bool>,
) -> [Option<bool>; 5] {
    let mut out = [None; 5];
    let mut carry = carry_in;
    for bit in 0..4 {
        let inputs = [a[bit], b[bit], carry];
        out[bit] = inputs.into_iter().try_fold(false, |sum, input| Some(sum ^ input?));
        let ones = inputs.iter().filter(|&&input| input == Some(true)).count();
        let zeros = inputs.iter().filter(|&&input| input == Some(false)).count();
        carry = match (ones, zeros) {
            (2.., _) => Some(true),
            (_, 2..) => Some(false),
            _ => None,
        };
    }
    out[4] = carry;
    out
}

/// Put an adder on the board, its outputs named in contention findings by
/// `names`: the four sums, then the carry out.
pub(crate) fn add(sim: &mut Builder, pins: Pins, timing: Timing, names: [&'static str; 5]) {
    let a = pins.a.map(|net| In::new(sim, net));
    let b = pins.b.map(|net| In::new(sim, net));
    let carry_in = In::new(sim, pins.carry_in);
    let nets = [pins.sum[0], pins.sum[1], pins.sum[2], pins.sum[3], pins.carry_out];
    let mut names = names.into_iter();
    let outputs = nets.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, Time::ZERO, ELECTRICAL).push_pull(sim, name)
    });
    let inputs: Vec<(Input, In)> = std::iter::once((Input::CarryIn, carry_in))
        .chain(
            (0..4).flat_map(|bit| [(Input::Operand(bit), a[bit]), (Input::Operand(bit), b[bit])]),
        )
        .collect();
    sim.spawn_powered(move |cx| {
        let (inputs, mut outputs) = (inputs.clone(), outputs.clone());
        async move {
            // A return of the power counts as a change of every input.
            let powered_at = cx.now();
            loop {
                let levels = add_bits(a.map(In::bit), b.map(In::bit), carry_in.bit());
                for (index, (output, level)) in outputs.iter_mut().zip(levels).enumerate() {
                    let level = drive(level);
                    let which = if index < 4 { Output::Sum(index) } else { Output::CarryOut };
                    let delay = inputs
                        .iter()
                        .filter(|(_, pin)| pin.changed_at().max(powered_at) == cx.now())
                        .filter_map(|&(input, _)| timing.delays(input, which))
                        .map(|delays| delays.to(level))
                        .max();
                    output.drive_after(level, delay.unwrap_or(Time::ZERO));
                }
                first(inputs.iter().map(|(_, pin)| pin.changed())).await;
            }
        }
    });
}
