//! The 74LS283: a 4-bit binary full adder with fast carry.
//!
//! Written from Texas Instruments' SN54LS283/SN74LS283 datasheet, SDLS095A,
//! revised March 1988. Other makers' parts behave the same, with their own
//! timing.
//!
//! Σ1 to Σ4 and C4 are the sum of the words A and B and the carry in C0,
//! with C4 the carry out (page 1, description and function table).
//!
//! An output is driven to a level nobody knows while it depends on an
//! input that is not a plain 0 or 1. Each Σ depends on its own A and B and
//! on the carry into its bit. A carry is the majority of the A, B and carry
//! of the bit below, so it is known while two of them are known and agree,
//! whatever the third does. That includes an open input: TTL inputs left
//! open tend to read high, but the datasheet gives them no level.
//!
//! # Timing
//!
//! Each output follows a change of an input after the delay the datasheet
//! gives from that input (page 4). When several inputs change at once, it
//! follows after the longest of their delays. The datasheet gives no delay
//! from A or B to the Σ of a higher bit, which they reach through the
//! carry. The model takes the longer of the delays from A or B to its own
//! Σ and from C0 to any Σ, both of which run through the same look-ahead
//! logic (page 2, logic diagram).

use microsim_core::sim::net::{Drive, NetId};
use microsim_core::sim::{Sim, Time, first};

use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A1 to A4, A1 the least significant.
    pub a: [NetId; 4],
    /// B1 to B4, B1 the least significant.
    pub b: [NetId; 4],
    /// C0, the carry in.
    pub c0: NetId,
    /// Σ1 to Σ4, Σ1 the least significant.
    pub sum: [NetId; 4],
    /// C4, the carry out.
    pub c4: NetId,
}

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From C0 to any Σ.
    pub carry_in_to_sum: Delays,
    /// From Ai or Bi to Σi.
    pub operand_to_sum: Delays,
    /// From C0 to C4.
    pub carry_in_to_carry: Delays,
    /// From any A or B to C4.
    pub operand_to_carry: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing {
        carry_in_to_sum: Delays::ns(16, 15),
        operand_to_sum: Delays::ns(15, 15),
        carry_in_to_carry: Delays::ns(11, 11),
        operand_to_carry: Delays::ns(11, 12),
    };

    /// The maximum.
    pub const MAX_5V: Timing = Timing {
        carry_in_to_sum: Delays::ns(24, 24),
        operand_to_sum: Delays::ns(24, 24),
        carry_in_to_carry: Delays::ns(17, 22),
        operand_to_carry: Delays::ns(17, 17),
    };

    /// The delay from a change of `input` to an output going to `drive`.
    fn delay(self, input: Input, output: Output, drive: Drive) -> Time {
        let delays = match (input, output) {
            (Input::CarryIn, Output::Sum(_)) => self.carry_in_to_sum,
            (Input::CarryIn, Output::CarryOut) => self.carry_in_to_carry,
            (Input::Operand(_), Output::CarryOut) => self.operand_to_carry,
            (Input::Operand(bit), Output::Sum(sum)) if bit == sum => self.operand_to_sum,
            (Input::Operand(bit), Output::Sum(sum)) if bit < sum => Delays {
                rise: self.operand_to_sum.rise.max(self.carry_in_to_sum.rise),
                fall: self.operand_to_sum.fall.max(self.carry_in_to_sum.fall),
            },
            // A higher bit does not reach a lower Σ.
            (Input::Operand(_), Output::Sum(_)) => return Time::ZERO,
        };
        delays.to(drive)
    }
}

/// An input: C0, or the A or B of a bit, by its index.
#[derive(Clone, Copy)]
enum Input {
    CarryIn,
    Operand(usize),
}

/// An output: the Σ of a bit, by its index, or C4.
#[derive(Clone, Copy)]
enum Output {
    Sum(usize),
    CarryOut,
}

/// What contention findings name the outputs by.
const NAMES: [&str; 5] = ["74LS283 Σ1", "74LS283 Σ2", "74LS283 Σ3", "74LS283 Σ4", "74LS283 C4"];

/// Σ1 to Σ4 and C4 from A, B and C0, where `None` is a level nobody knows.
fn add_bits(a: [Option<bool>; 4], b: [Option<bool>; 4], c0: Option<bool>) -> [Option<bool>; 5] {
    let mut out = [None; 5];
    let mut carry = c0;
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

/// Put a 74LS283 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let a = pins.a.map(|net| In::new(sim, net));
    let b = pins.b.map(|net| In::new(sim, net));
    let c0 = In::new(sim, pins.c0);
    let nets = [pins.sum[0], pins.sum[1], pins.sum[2], pins.sum[3], pins.c4];
    let mut names = NAMES.into_iter();
    let mut outputs = nets.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, Time::ZERO).push_pull(sim, name)
    });
    let inputs: Vec<(Input, In)> = std::iter::once((Input::CarryIn, c0))
        .chain(
            (0..4).flat_map(|bit| [(Input::Operand(bit), a[bit]), (Input::Operand(bit), b[bit])]),
        )
        .collect();
    sim.spawn(move |cx| async move {
        loop {
            let levels = add_bits(a.map(In::bit), b.map(In::bit), c0.bit());
            for (index, (output, level)) in outputs.iter_mut().zip(levels).enumerate() {
                let drive = match level {
                    Some(true) => Drive::High,
                    Some(false) => Drive::Low,
                    None => Drive::Unknown,
                };
                let which = if index < 4 { Output::Sum(index) } else { Output::CarryOut };
                let delays = inputs
                    .iter()
                    .filter(|(_, pin)| pin.changed_at() == cx.now())
                    .map(|&(input, _)| timing.delay(input, which, drive));
                output.drive_after(drive, delays.max().unwrap_or(Time::ZERO));
            }
            first(inputs.iter().map(|(_, pin)| pin.changed())).await;
        }
    });
}

/// The pins of the SN74LS283's D and N packages: 16, with VCC on 16 and GND on 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        a: [5, 3, 14, 12].map(&pin),
        b: [6, 2, 15, 11].map(&pin),
        c0: pin(7),
        sum: [4, 1, 13, 10].map(&pin),
        c4: pin(9),
    }
}

#[cfg(test)]
mod tests;
