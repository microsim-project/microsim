//! The RV32 core, Hazard3 as the RP2350 has it.

use microsim_asm::riscv_asm;
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::hazard3::bare::{Machine, Stop};

use super::{GROUPS_NO_FLOAT, LIMIT, arith_check, count_check};
use crate::benchmark::{Benchmark, Run, Work, firmware};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "rv32/arith", prepare: arith },
    Benchmark { name: "rv32/alu", prepare: || kernel(alu()) },
    Benchmark { name: "rv32/memory", prepare: || kernel(memory()) },
    Benchmark { name: "rv32/branch", prepare: || kernel(branch()) },
    Benchmark { name: "rv32/call", prepare: || kernel(call()) },
];

fn arith() -> Run {
    run(&firmware("bench/firmware/arith-rv32.elf"), |ram| {
        arith_check(GROUPS_NO_FLOAT, |n| ram.get(n).copied());
    })
}

/// The kernel in `elf`, run to its end.
fn kernel(elf: &[u8]) -> Run {
    run(elf, |ram| count_check(4, |n| ram.get(n).copied()))
}

fn run(elf: &[u8], check: fn(&[u8])) -> Run {
    let mut machine = Machine::new();
    machine.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    machine.reset();
    Box::new(move || {
        assert_eq!(machine.run(LIMIT), Ok(Stop::Halted));
        check(machine.mem.ram());
        Work::cycles(machine.cycles())
    })
}

fn alu() -> &'static [u8] {
    riscv_asm!(
        "
            li t0, 3999
            li a0, 0
            li a1, 0x55
        1:
            .rept 16
            addi a0, a0, 5
            xor a0, a0, a1
            xor a0, a0, a1
            slli a2, a0, 3
            addi a0, a0, -4
            .endr
            addi t0, t0, -1
            bnez t0, 1b
            li a4, 0x20000000
            sw a0, 0(a4)
            j .
        "
    )
}

fn memory() -> &'static [u8] {
    riscv_asm!(
        "
            li t0, 3999
            li a4, 0x20000000
            sw zero, 0(a4)
        1:
            .rept 16
            lw a0, 0(a4)
            addi a0, a0, 1
            sw a0, 0(a4)
            lbu a1, 1(a4)
            sb a1, 8(a4)
            .endr
            addi t0, t0, -1
            bnez t0, 1b
            j .
        "
    )
}

fn branch() -> &'static [u8] {
    riscv_asm!(
        "
            li t0, 3999
            li a0, 0
        1:
            .rept 16
            bne a0, a0, 2f
            beq a0, a0, 3f
        2:  j .
        3:  addi a0, a0, 1
            .endr
            addi t0, t0, -1
            bnez t0, 1b
            li a4, 0x20000000
            sw a0, 0(a4)
            j .
        "
    )
}

fn call() -> &'static [u8] {
    riscv_asm!(
        "
            li t0, 3999
            li a0, 0
        1:
            .rept 16
            jal add
            .endr
            addi t0, t0, -1
            bnez t0, 1b
            li a4, 0x20000000
            sw a0, 0(a4)
            j .
        add:
            addi a0, a0, 1
            ret
        "
    )
}
