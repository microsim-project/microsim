//! The W29N01HV: a 1 Gbit NAND flash memory on eight lines, with pages of 2048
//! and 64 bytes and blocks of 64 pages.
//!
//! Written from Winbond's W29N01HV datasheet, revision C, January 11, 2018, by
//! section.
//!
//! # What is modelled
//!
//! Every command of table 8.1: reading a page, a column of it, the ID, the
//! parameter page and the status, programming a page whole or in parts, copying
//! one, erasing a block and resetting the chip. RY/#BY, which is an open drain
//! and needs a pull-up on the board, and #WP.
//!
//! Commands that come while the chip is busy are ignored, but for Read Status
//! and Reset, and are a [`Busy`](microsim_core::FindingKind::Busy) finding. So
//! are all that come within tWB after the one that makes it busy.
//!
//! The memory is as it is once what goes on is done. What a reset or a loss of
//! power cuts short leaves bytes that nobody knows, where "the data can be
//! partially programmed or erased" (section 9.5.1). Reading them is a finding
//! for whoever samples them.
//!
//! # Invalid blocks
//!
//! Up to 20 of the 1024 blocks can be invalid as the chip is shipped. The model
//! has none, unless [`Flash::block_invalidate`] makes some. With
//! [`Flash::block_wear`] a block wears out later. In both, a program and an
//! erase fail, as the status says, and leave bytes that nobody knows.
//!
//! # What the datasheet leaves open
//!
//! These stop the run with [`ComponentFault::Undefined`]:
//!
//! - a command that is not in table 8.1, or not in its place in a sequence,
//! - address bits that have to be low and are not, and a column that a page
//!   does not have,
//! - more data than a page takes,
//! - CLE and ALE high together, and #WE and #RE low together,
//! - #WP changing between the first command of a program or an erase and its
//!   end.
//!
//! Reads of more than there is show levels nobody knows, as do reads of data
//! while the chip is busy, and before it has any.
//!
//! These are a [`Protocol`](microsim_core::FindingKind::Protocol) finding, and
//! the run can go on after it: programming the pages of a block out of order,
//! a page more than 4 times, and a bit that is programmed already.
//!
//! Status bits that an operation does "not use" are 0. So is the one for a
//! failure after a program or an erase that #WP kept from happening. Bytes that
//! a program does not load stay as they are.
// TODO: measure on hardware: the status after a protected program.
//!
//! The parameter page's "Integrity CRC" is the one of the ONFI specification,
//! with the polynomial 8005h from 4F4Eh on. Copies of the page fill the 2048
//! bytes.
//!
//! # Timing
//!
//! What misses one of the [`Requirements`] is a finding, and the model carries
//! on as if it had been met. Between the shortest and the longest delay that
//! the datasheet gives, the outputs are at levels nobody knows. RY/#BY falls
//! tWB after #WE rises, and not before.
//!
//! After power-up the chip takes no command for 1 ms, and is busy until 5 ms,
//! the longest that figure 10-1 has.
//!
//! [`ComponentFault::Undefined`]: microsim_core::ComponentFault::Undefined

use chip::{Chip, Inputs, Outputs};
use microsim_core::param::Parameters;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Electricals, NetId};
use microsim_core::sim::{Builder, Sim, State, Time};
use store::Store;

use crate::output::{Loaded, Output, Voltages};

mod chip;
mod described;
mod store;

pub use described::*;

/// The outputs, from table 10.3.
const OUTPUT: Output =
    Output::new(&[Voltages::new(2_700, Loaded::limit(400, 2_100), Loaded::limit(2_400, 400))]);

/// The bytes of a page, of which the first 2048 are data and the others spare.
pub const PAGE: usize = 2048 + 64;
/// The pages of a block.
pub const PAGES: usize = 64;
/// The blocks of the memory.
pub const BLOCKS: usize = 1024;
/// The size of the memory in bytes, with the spare ones.
pub const SIZE: usize = PAGE * PAGES * BLOCKS;

/// The first spare byte of a page, which marks an invalid block.
const MARK: usize = 2048;

/// The nets the chip's pins are on, by the names of table 3.1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// I/O0 to I/O7.
    pub io: [NetId; 8],
    /// CLE, command latch enable.
    pub cle: NetId,
    /// ALE, address latch enable.
    pub ale: NetId,
    /// #CE, chip enable, active low.
    pub ce: NetId,
    /// #WE, write enable, active low.
    pub we: NetId,
    /// #RE, read enable, active low.
    pub re: NetId,
    /// #WP, write protect, active low.
    pub wp: NetId,
    /// RY/#BY, high if the chip is ready. An open drain.
    pub ready: NetId,
}

/// The chip's delays, and what it asks of its inputs: tables 10.5 to 10.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tREA, from #RE low to the data, at most.
    pub re_to_output: Time,
    /// tCEA, from #CE low to the data, at most.
    pub ce_to_output: Time,
    /// tRHOH and tCOH, from #RE or #CE high to the end of the data, at least.
    pub output_hold: Time,
    /// tRLOH, from #RE low to the end of the data before, at least.
    pub output_hold_low: Time,
    /// tRHZ, from #RE high to outputs at high impedance, at most.
    pub re_disable: Time,
    /// tCHZ, the same from #CE high.
    pub ce_disable: Time,
    /// tWB, from #WE high to RY/#BY low, at most.
    pub write_to_busy: Time,
    /// How long the chip is busy.
    pub cycles: Cycles,
    pub requirements: Requirements,
}

/// How long the chip is busy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cycles {
    /// tR, a read of a page.
    pub read: Time,
    /// tPROG, a program of a page.
    pub program: Time,
    /// tBERS, an erase of a block.
    pub erase: Time,
    /// tRST, a reset of a chip that reads or is idle, one that programs and one
    /// that erases.
    pub reset: [Time; 3],
    /// From power-up on (figure 10-1).
    pub power_up: Time,
}

impl Cycles {
    /// The longest times.
    pub const MAX: Cycles = Cycles {
        read: Time::from_us(25),
        program: Time::from_us(700),
        erase: Time::from_ms(10),
        reset: [Time::from_us(5), Time::from_us(10), Time::from_us(500)],
        power_up: Time::from_ms(5),
    };
}

/// What is checked on the inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tADL, from the last address to the first data.
    pub address_to_data: Time,
    /// tCLS and tALS, CLE and ALE before #WE rises.
    pub latch_before_end: Time,
    /// tCS, #CE before #WE rises.
    pub ce_before_end: Time,
    /// tDS, the data before #WE rises.
    pub data_before_end: Time,
    /// tCLH, tALH, tCH and tDH, the inputs after #WE rises.
    pub after_end: Time,
    /// tWC and tRC, from one cycle to the next.
    pub cycle: Time,
    /// tWP and tRP, #WE or #RE low.
    pub pulse: Time,
    /// tWH and tREH, #WE or #RE high.
    pub gap: Time,
    /// tWW, #WP before the #WE of a first command rises.
    pub protect_before_end: Time,
    /// tAR and tCLR, ALE and CLE low before #RE falls.
    pub latch_to_read: Time,
    /// tRR, from RY/#BY high to #RE low.
    pub ready_to_read: Time,
    /// tRHW, from #RE high to #WE low.
    pub read_to_write: Time,
    /// tWHR, from #WE high to #RE low.
    pub write_to_read: Time,
    /// From power-up to the first command (section 10.3).
    pub power_up: Time,
}

impl Timing {
    /// The longest delays, and the requirements.
    pub const MAX: Timing = Timing {
        re_to_output: Time::from_ns(20),
        ce_to_output: Time::from_ns(25),
        output_hold: Time::from_ns(15),
        output_hold_low: Time::from_ns(5),
        re_disable: Time::from_ns(100),
        ce_disable: Time::from_ns(30),
        write_to_busy: Time::from_ns(100),
        cycles: Cycles::MAX,
        requirements: Requirements {
            address_to_data: Time::from_ns(70),
            latch_before_end: Time::from_ns(10),
            ce_before_end: Time::from_ns(15),
            data_before_end: Time::from_ns(10),
            after_end: Time::from_ns(5),
            cycle: Time::from_ns(25),
            pulse: Time::from_ns(12),
            gap: Time::from_ns(10),
            protect_before_end: Time::from_ns(100),
            latch_to_read: Time::from_ns(10),
            ready_to_read: Time::from_ns(20),
            read_to_write: Time::from_ns(100),
            write_to_read: Time::from_ns(60),
            power_up: Time::from_ms(1),
        },
    };

    /// This timing with the delays and the cycles of `parameters`, for the
    /// component that `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        let cycles = Cycles {
            read: time("tR"),
            program: time("tPROG"),
            erase: time("tBERS"),
            ..self.cycles
        };
        Timing {
            re_to_output: time("tREA"),
            ce_to_output: time("tCEA"),
            re_disable: time("tRHZ"),
            ce_disable: time("tCHZ"),
            write_to_busy: time("tWB"),
            cycles,
            ..self
        }
    }
}

/// What findings name the data inputs and outputs by.
const IO: [&str; 8] = ["IO0", "IO1", "IO2", "IO3", "IO4", "IO5", "IO6", "IO7"];

/// A W29N01HV on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Flash {
    store: State<Store>,
}

impl Flash {
    /// What `page` holds, which counts through the whole memory: `None` where
    /// nobody knows a byte.
    pub fn page(&self, sim: &mut Sim, page: usize) -> Vec<Option<u8>> {
        sim.with_state(&self.store, |store| store.page(page))
    }

    /// Make `block` one that was invalid as the chip was shipped: a byte that
    /// is not FFh marks it in the spare bytes of its first two pages, and its
    /// programs and erases fail (section 12.2).
    ///
    /// # Panics
    ///
    /// For block 0, which "is guaranteed to be a valid block".
    pub fn block_invalidate(&self, sim: &mut Sim, block: usize) {
        assert!((1..BLOCKS).contains(&block), "block {block} of a W29N01HV is never invalid");
        sim.with_state(&self.store, |store| {
            for page in [0, 1] {
                store.byte_set(block * PAGES + page, MARK, 0);
            }
            store.worn.insert(block);
        });
    }

    /// Have the programs and erases of `block` fail from now on (section 12.3).
    pub fn block_wear(&self, sim: &mut Sim, block: usize) {
        assert!(block < BLOCKS, "a W29N01HV has {BLOCKS} blocks");
        sim.with_state(&self.store, |store| store.worn.insert(block));
    }
}

/// Put a W29N01HV on the board. Its memory holds `image` from its first byte
/// on, each page with its spare bytes, and is erased after it, as the chip is
/// shipped (section 12.2).
///
/// # Panics
///
/// If the image is larger than the memory.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing, image: &[u8]) -> Flash {
    assert!(image.len() <= SIZE, "a W29N01HV holds {SIZE} bytes, not {}", image.len());
    let through: Electricals = (&OUTPUT.of(sim)).into();
    let input = |net, name| In::new(sim, net).named(name);
    let inputs = Inputs {
        io: std::array::from_fn(|bit| input(pins.io[bit], IO[bit])),
        cle: input(pins.cle, "CLE"),
        ale: input(pins.ale, "ALE"),
        ce: input(pins.ce, "#CE"),
        we: input(pins.we, "#WE"),
        re: input(pins.re, "#RE"),
        wp: input(pins.wp, "#WP"),
    };
    let io = (0..8)
        .map(|bit| Out::delayed(sim, pins.io[bit], Time::ZERO, &through).push_pull(sim, IO[bit]))
        .collect();
    let ready = Out::delayed(sim, pins.ready, Time::ZERO, &through);
    let outputs = Outputs::new(io, ready);
    let store = sim.state(Store::new(image));
    let kept = store.clone();
    sim.powered_spawn(move |cx| Chip::new(cx, inputs, outputs.clone(), timing, kept.clone()).run());
    Flash { store }
}

#[cfg(test)]
mod tests;
