//! The CPU cores on bare machines, which have memory and nothing else.
//!
//! Every core runs the same workloads, as far as it can:
//!
//! - `arith`: the arithmetic program of `firmware/arith.c`, which checks what a
//!   compiler makes of integers, floats, copies and calls. The Hazard3, the
//!   ESP-RISC-V CPU and the STM8 run it without its floats. The QingKe, the
//!   AVRrc, the MSP430's own CPU and the W65C02S do not have it:
//!   `bench/firmware/build.sh` says why.
//! - `alu`: additions, XORs and a shift between registers.
//! - `memory`: loads and stores.
//! - `branch`: a conditional branch that is not taken and one that is.
//! - `call`: calls of a function that returns at once.
//!
//! The last four are kernels in assembly. Each does [`ROUNDS`] rounds of 16
//! equal units and each unit adds 1 to a count, so that the count at the end
//! shows that every instruction did what it should. A branch that goes the
//! wrong way ends in a jump to itself, before the count is complete.

mod arm;
mod avr;
mod msp430;
mod riscv;
mod stm8;
mod wdc;

use crate::benchmark::Benchmark;

/// The rounds of a kernel. Its assembly has the same number.
const ROUNDS: u32 = 3999;

/// What a kernel counts to. It fits 16 bits.
const COUNT: u32 = ROUNDS * 16;

/// The instructions after which a run is given up.
const LIMIT: u64 = 100_000_000;

/// The groups of the arithmetic program, and how many of them have no floats.
pub const GROUPS: usize = 12;
const GROUPS_NO_FLOAT: usize = 10;

pub fn benchmarks() -> Vec<Benchmark> {
    [
        arm::BENCHMARKS,
        avr::BENCHMARKS,
        avr::rc::BENCHMARKS,
        avr::xt::BENCHMARKS,
        riscv::BENCHMARKS,
        stm8::BENCHMARKS,
        msp430::BENCHMARKS,
        wdc::BENCHMARKS,
    ]
    .concat()
}

/// Checks the results of the first `groups` groups of the arithmetic program,
/// which `peek` reads by their offset, against those of the host.
pub fn arith_check(groups: usize, mut peek: impl FnMut(usize) -> Option<u8>) {
    let expected = include_bytes!("../../firmware/arith.expected");
    for (group, expected) in expected.chunks(4).take(groups).enumerate() {
        let actual: Vec<_> = (0..4).map(|n| peek(group * 4 + n).unwrap()).collect();
        assert_eq!(actual, expected, "group {group} differs from the host");
    }
}

/// Checks the count of a kernel, which `peek` reads by its offset. It has as
/// many bytes as the core's registers.
fn count_check(bytes: usize, peek: impl Fn(usize) -> Option<u8>) {
    let actual: Vec<_> = (0..bytes).map(|n| peek(n).unwrap()).collect();
    assert_eq!(actual, COUNT.to_le_bytes()[..bytes], "the kernel's count");
}
