//! The RV32 cores: Hazard3 as the RP2350 has it, the QingKe V2A of the CH32V003
//! and the ESP-RISC-V CPU of the ESP32-C3.
//!
//! All run the same kernels, in registers that RV32E has too, each assembled
//! for its own extensions.

use microsim_asm::riscv_asm;
use microsim_loader::{EM_RISCV, Segment, elf_parse};
use microsim_riscv::{esp_rv, hazard3, qingke};

use super::{GROUPS_NO_FLOAT, LIMIT, arith_check, count_check};
use crate::benchmark::{Benchmark, Run, Work, firmware};

/// A kernel, assembled for `march`.
/// It expects the address of its count in [`A4`].
macro_rules! kernel_asm {
    (alu, $march:literal) => {
        riscv_asm!(
            march = $march,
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
            sw a0, 0(a4)
            j .
        "
        )
    };
    (memory, $march:literal) => {
        riscv_asm!(
            march = $march,
            "
            li t0, 3999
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
    };
    (branch, $march:literal) => {
        riscv_asm!(
            march = $march,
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
            sw a0, 0(a4)
            j .
        "
        )
    };
    (call, $march:literal) => {
        riscv_asm!(
            march = $march,
            "
            li t0, 3999
            li a0, 0
        1:
            .rept 16
            jal add
            .endr
            addi t0, t0, -1
            bnez t0, 1b
            sw a0, 0(a4)
            j .
        add:
            addi a0, a0, 1
            ret
        "
        )
    };
}

macro_rules! hazard3_asm {
    ($kernel:ident) => {
        kernel_asm!($kernel, "rv32ima_zicsr_zifencei_zba_zbb_zbs_zbkb_zca_zcb_zcmp")
    };
}

macro_rules! qingke_asm {
    ($kernel:ident) => {
        kernel_asm!($kernel, "rv32ec_zicsr_zifencei")
    };
}

macro_rules! esp_rv_asm {
    ($kernel:ident) => {
        kernel_asm!($kernel, "rv32imc_zicsr_zifencei")
    };
}

/// The register that has the address of the RAM as a kernel starts.
const A4: usize = 14;

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "rv32/arith", prepare: arith },
    Benchmark { name: "rv32/alu", prepare: || hazard3_kernel(hazard3_asm!(alu)) },
    Benchmark { name: "rv32/memory", prepare: || hazard3_kernel(hazard3_asm!(memory)) },
    Benchmark { name: "rv32/branch", prepare: || hazard3_kernel(hazard3_asm!(branch)) },
    Benchmark { name: "rv32/call", prepare: || hazard3_kernel(hazard3_asm!(call)) },
    Benchmark { name: "qingke/alu", prepare: || qingke_kernel(qingke_asm!(alu)) },
    Benchmark { name: "qingke/memory", prepare: || qingke_kernel(qingke_asm!(memory)) },
    Benchmark { name: "qingke/branch", prepare: || qingke_kernel(qingke_asm!(branch)) },
    Benchmark { name: "qingke/call", prepare: || qingke_kernel(qingke_asm!(call)) },
    Benchmark { name: "esp-rv/arith", prepare: esp_rv_arith },
    Benchmark { name: "esp-rv/alu", prepare: || esp_rv_kernel(esp_rv_asm!(alu)) },
    Benchmark { name: "esp-rv/memory", prepare: || esp_rv_kernel(esp_rv_asm!(memory)) },
    Benchmark { name: "esp-rv/branch", prepare: || esp_rv_kernel(esp_rv_asm!(branch)) },
    Benchmark { name: "esp-rv/call", prepare: || esp_rv_kernel(esp_rv_asm!(call)) },
];

/// The arithmetic program on the Hazard3, run to its end.
fn arith() -> Run {
    hazard3_run(&firmware("bench/firmware/arith-rv32.elf"), |ram| {
        arith_check(GROUPS_NO_FLOAT, |n| ram.get(n).copied());
    })
}

/// The kernel in `elf` on the Hazard3, run to its end.
fn hazard3_kernel(elf: &[u8]) -> Run {
    hazard3_run(elf, |ram| count_check(4, |n| ram.get(n).copied()))
}

fn hazard3_run(elf: &[u8], check: fn(&[u8])) -> Run {
    let mut machine = hazard3::bare::Machine::new();
    machine.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    machine.reset();
    machine.cpu.set_x(A4, hazard3::bare::RAM_BASE);
    Box::new(move || {
        assert_eq!(machine.run(LIMIT), Ok(hazard3::bare::Stop::Halted));
        check(machine.mem.ram());
        Work::cycles(machine.cycles())
    })
}

/// The kernel in `elf` on the QingKe, run to its end.
fn qingke_kernel(elf: &[u8]) -> Run {
    let mut machine = qingke::bare::Machine::new();
    machine.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    machine.reset();
    machine.cpu.set_x(A4, qingke::bare::RAM_BASE);
    Box::new(move || {
        assert_eq!(machine.run(LIMIT), Ok(qingke::bare::Stop::Halted));
        count_check(4, |n| machine.mem.ram().get(n).copied());
        Work::cycles(machine.cycles())
    })
}

/// The arithmetic program on the ESP-RISC-V CPU, run to its end.
fn esp_rv_arith() -> Run {
    esp_rv_run(&elf_parse(&firmware("bench/firmware/arith-esp-rv.elf"), EM_RISCV).unwrap(), |ram| {
        arith_check(GROUPS_NO_FLOAT, |n| ram.get(n).copied());
    })
}

/// The kernel in `elf` on the ESP-RISC-V CPU, run to its end.
fn esp_rv_kernel(elf: &[u8]) -> Run {
    let mut segments = elf_parse(elf, EM_RISCV).unwrap();
    // The kernels are linked at 0, and run anywhere.
    segments.iter_mut().for_each(|segment| segment.addr += esp_rv::bare::FLASH_BASE);
    esp_rv_run(&segments, |ram| count_check(4, |n| ram.get(n).copied()))
}

fn esp_rv_run(segments: &[Segment], check: fn(&[u8])) -> Run {
    let mut machine = esp_rv::bare::Machine::new();
    machine.load(segments).unwrap();
    machine.reset();
    machine.cpu.set_x(A4, esp_rv::bare::RAM_BASE);
    Box::new(move || {
        assert_eq!(machine.run(LIMIT), Ok(esp_rv::bare::Stop::Halted));
        check(machine.mem.ram());
        Work::cycles(machine.cycles())
    })
}
