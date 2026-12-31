//! The STM8 core.

use microsim_asm::stm8_asm;
use microsim_loader::ihex_parse;
use microsim_stm8::bare::{Machine, Stop};

use super::{GROUPS_NO_FLOAT, LIMIT, arith_check, count_check};
use crate::benchmark::{Benchmark, Run, Work, firmware};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm8/arith", prepare: arith },
    Benchmark { name: "stm8/alu", prepare: || kernel(ALU) },
    Benchmark { name: "stm8/memory", prepare: || kernel(MEMORY) },
    Benchmark { name: "stm8/branch", prepare: || kernel(BRANCH) },
    Benchmark { name: "stm8/call", prepare: || kernel(CALL) },
];

/// Where the arithmetic program puts its results: RESULTS_ADDRESS in
/// `bench/firmware/build.sh`.
const RESULTS: usize = 0x1000;

fn arith() -> Run {
    let hex = String::from_utf8(firmware("bench/firmware/arith-stm8.ihx")).unwrap();
    run(&hex, |ram| arith_check(GROUPS_NO_FLOAT, |n| ram.get(RESULTS + n).copied()))
}

/// The kernel in `hex`, run to its end. The STM8 is big endian.
fn kernel(hex: &str) -> Run {
    run(hex, |ram| count_check(2, |n| ram.get(1 - n).copied()))
}

fn run(hex: &str, check: fn(&[u8])) -> Run {
    let mut machine = Machine::new();
    machine.load(&ihex_parse(hex).unwrap()).unwrap();
    machine.reset();
    Box::new(move || {
        assert_eq!(machine.run(LIMIT), Ok(Stop::Halted));
        check(machine.mem.ram());
        Work::cycles(machine.cycles())
    })
}

const ALU: &str = stm8_asm!(
    "
        int start
    start:
        ldw y, #3999
        clrw x
    round:
        .rept 16
        addw x, #5
        ld a, xl
        xor a, #0x55
        xor a, #0x55
        ld xl, a
        sll a
        subw x, #4
        .endm
        decw y
        jreq done
        jp round
    done:
        ldw 0x0000, x
        jra .
    "
);

const MEMORY: &str = stm8_asm!(
    "
        int start
    start:
        ldw y, #3999
        clrw x
        ldw 0x0000, x
    round:
        .rept 16
        ldw x, 0x0000
        incw x
        ldw 0x0000, x
        ld a, 0x0001
        ld 0x0008, a
        .endm
        decw y
        jreq done
        jp round
    done:
        jra .
    "
);

// The JREQ goes to the JRA, and the JRNE past it.
const BRANCH: &str = stm8_asm!(
    "
        int start
    start:
        ldw y, #3999
        clrw x
    round:
        .rept 16
        cpw x, #0xFFFF
        jreq . + 4
        jrne . + 4
        jra .
        incw x
        .endm
        decw y
        jreq done
        jp round
    done:
        ldw 0x0000, x
        jra .
    "
);

const CALL: &str = stm8_asm!(
    "
        int start
    start:
        ldw y, #3999
        clrw x
    round:
        .rept 16
        call add
        .endm
        decw y
        jrne round
        ldw 0x0000, x
        jra .
    add:
        incw x
        ret
    "
);
