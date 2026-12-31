//! The MSP430's CPU and the MSP430X's CPUX.
//!
//! Both run the same kernels, in the MSP430's instructions.

use microsim_asm::msp430_asm;
use microsim_loader::{EM_MSP430, elf_parse};
use microsim_msp430::bare::{Core, Machine, Stop};

use super::{GROUPS, LIMIT, arith_check, count_check};
use crate::benchmark::{Benchmark, Run, Work, firmware};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "msp430/alu", prepare: || kernel(Machine::new(), alu()) },
    Benchmark { name: "msp430/memory", prepare: || kernel(Machine::new(), memory()) },
    Benchmark { name: "msp430/branch", prepare: || kernel(Machine::new(), branch()) },
    Benchmark { name: "msp430/call", prepare: || kernel(Machine::new(), call()) },
    Benchmark { name: "msp430x/arith", prepare: arith },
    Benchmark { name: "msp430x/alu", prepare: || kernel(Machine::extended(), alu()) },
    Benchmark { name: "msp430x/memory", prepare: || kernel(Machine::extended(), memory()) },
    Benchmark { name: "msp430x/branch", prepare: || kernel(Machine::extended(), branch()) },
    Benchmark { name: "msp430x/call", prepare: || kernel(Machine::extended(), call()) },
];

fn arith() -> Run {
    run(Machine::extended(), &firmware("bench/firmware/arith-msp430x.elf"), |ram| {
        arith_check(GROUPS, |n| ram.get(n).copied());
    })
}

/// The kernel in `elf`, run to its end.
fn kernel<C: Core + 'static>(machine: Machine<C>, elf: &[u8]) -> Run {
    run(machine, elf, |ram| count_check(2, |n| ram.get(n).copied()))
}

fn run<C: Core + 'static>(mut machine: Machine<C>, elf: &[u8], check: fn(&[u8])) -> Run {
    machine.load(&elf_parse(elf, EM_MSP430).unwrap()).unwrap();
    machine.reset();
    Box::new(move || {
        assert_eq!(machine.run(LIMIT), Ok(Stop::Halted));
        check(machine.mem.ram());
        Work::cycles(machine.cycles())
    })
}

fn alu() -> &'static [u8] {
    msp430_asm!(
        "
            mov #3999, r11
            clr r12
            mov #0x5555, r14
        1:
            .rept 16
            add #5, r12
            xor r14, r12
            xor r14, r12
            mov r12, r13
            rla r13
            sub #4, r12
            .endr
            dec r11
            jnz 1b
            mov r12, &0x0200
            jmp .
        "
    )
}

fn memory() -> &'static [u8] {
    msp430_asm!(
        "
            mov #3999, r11
            clr &0x0200
        1:
            .rept 16
            mov &0x0200, r12
            inc r12
            mov r12, &0x0200
            mov.b &0x0201, r13
            mov.b r13, &0x0208
            .endr
            dec r11
            jnz 1b
            jmp .
        "
    )
}

fn branch() -> &'static [u8] {
    msp430_asm!(
        "
            mov #3999, r11
            clr r12
        1:
            .rept 16
            cmp r12, r12
            jne 2f
            jeq 3f
        2:  jmp .
        3:  inc r12
            .endr
            dec r11
            jnz 1b
            mov r12, &0x0200
            jmp .
        "
    )
}

fn call() -> &'static [u8] {
    msp430_asm!(
        "
            mov #0x0400, r1
            mov #3999, r11
            clr r12
        1:
            .rept 16
            call #add_one
            .endr
            dec r11
            jnz 1b
            mov r12, &0x0200
            jmp .
        add_one:
            inc r12
            ret
        "
    )
}
