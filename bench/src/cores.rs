//! The CPU cores on bare machines, which have flash and RAM and nothing else.

use microsim_arm::bare::{Machine, Stop};

use crate::benchmark::{Benchmark, Run, Work, arm_firmware};

pub const BENCHMARKS: &[Benchmark] =
    &[Benchmark { name: "cortex-m0plus/arith", prepare: cortex_m0plus_arith }];

/// The arithmetic program of `firmware/arith.c`, run to its end.
fn cortex_m0plus_arith() -> Run {
    let mut machine = Machine::new();
    machine.load(&arm_firmware("arm/tests/firmware/arith-O2.elf")).unwrap();
    machine.reset().unwrap();
    Box::new(move || {
        assert_eq!(machine.run(100_000_000).unwrap(), Stop::Halted);
        // The results are at the start of the RAM.
        let expected = include_bytes!("../../firmware/arith.expected");
        assert_eq!(&machine.mem.ram()[..expected.len()], expected);
        Work::cycles(machine.cycles())
    })
}
