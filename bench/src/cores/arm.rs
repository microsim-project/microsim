//! The Cortex-M0+, M4 and M33.
//!
//! All three run the same kernels, in the instructions of ARMv6-M. The
//! arithmetic program is built for each, with the FPU for the M4 and the M33.

use microsim_arm::bare::{BareCore, Machine, RAM_BASE, Stop};
use microsim_arm::v7m;
use microsim_arm::v8m::{self, Attribute, Idau, Security};
use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::{GROUPS, LIMIT, arith_check, count_check};
use crate::benchmark::{Benchmark, Run, Work, firmware};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "cortex-m0plus/arith", prepare: || arith(m0plus(), "arith-O2.elf") },
    Benchmark { name: "cortex-m0plus/alu", prepare: || kernel(m0plus(), alu()) },
    Benchmark { name: "cortex-m0plus/memory", prepare: || kernel(m0plus(), memory()) },
    Benchmark { name: "cortex-m0plus/branch", prepare: || kernel(m0plus(), branch()) },
    Benchmark { name: "cortex-m0plus/call", prepare: || kernel(m0plus(), call()) },
    Benchmark { name: "cortex-m4/arith", prepare: || arith(m4(), "arith-m4f-O2.elf") },
    Benchmark { name: "cortex-m4/alu", prepare: || kernel(m4(), alu()) },
    Benchmark { name: "cortex-m4/memory", prepare: || kernel(m4(), memory()) },
    Benchmark { name: "cortex-m4/branch", prepare: || kernel(m4(), branch()) },
    Benchmark { name: "cortex-m4/call", prepare: || kernel(m4(), call()) },
    Benchmark { name: "cortex-m33/arith", prepare: || arith(m33(), "arith-m33f-O2.elf") },
    Benchmark { name: "cortex-m33/alu", prepare: || kernel(m33(), alu()) },
    Benchmark { name: "cortex-m33/memory", prepare: || kernel(m33(), memory()) },
    Benchmark { name: "cortex-m33/branch", prepare: || kernel(m33(), branch()) },
    Benchmark { name: "cortex-m33/call", prepare: || kernel(m33(), call()) },
    Benchmark { name: "cortex-m33-secure/alu", prepare: || kernel(m33_secure(), alu()) },
    Benchmark { name: "cortex-m33-secure/memory", prepare: || kernel(m33_secure(), memory()) },
];

fn m0plus() -> Machine {
    Machine::new()
}

fn m4() -> Machine<v7m::Cpu> {
    Machine::cortex_m4()
}

fn m33() -> Machine<v8m::Cpu> {
    Machine::cortex_m33()
}

/// A Cortex-M33 with both Security states, in Secure state, whose attribution
/// units have something to say of each access.
fn m33_secure() -> Machine<v8m::Cpu> {
    let idau = |_, _| Idau { attribute: Attribute::NonSecure, region: None };
    Machine::with_v8m_config(v8m::Config {
        security: Security::Secure { sau_regions: 8, idau },
        stop_on_hard_fault: true,
        ..v8m::Config::cortex_m33()
    })
}

/// The arithmetic program `name`, run to its end.
fn arith<C: BareCore + 'static>(machine: Machine<C>, name: &str) -> Run {
    let elf = firmware(&format!("arm/tests/firmware/{name}"));
    let segments = elf_parse(&elf, EM_ARM).unwrap();
    run(machine, &segments, |machine| arith_check(GROUPS, |n| ram_peek(machine, n)))
}

/// The kernel in `elf`, run to its end.
fn kernel<C: BareCore + 'static>(machine: Machine<C>, elf: &[u8]) -> Run {
    let segments = elf_parse(elf, EM_ARM).unwrap();
    run(machine, &segments, |machine| count_check(4, |n| ram_peek(machine, n)))
}

fn run<C: BareCore + 'static>(
    mut machine: Machine<C>,
    segments: &[Segment],
    check: fn(&Machine<C>),
) -> Run {
    machine.load(segments).unwrap();
    machine.reset().unwrap();
    Box::new(move || {
        assert_eq!(machine.run(LIMIT), Ok(Stop::Halted));
        check(&machine);
        Work::cycles(machine.cycles())
    })
}

/// The byte of RAM at `offset`.
fn ram_peek<C>(machine: &Machine<C>, offset: usize) -> Option<u8> {
    machine.mem.peek(RAM_BASE + offset as u32, Size::Byte).map(|byte| byte as u8)
}

fn alu() -> &'static [u8] {
    thumb_asm!(
        "
            .p2align 2
            .word 0x20001000, reset
            .thumb_func
        reset:
            ldr r7, =3999
            movs r0, #0
            movs r1, #0x55
        1:
            .rept 16
            adds r0, r0, #5
            eors r0, r1
            eors r0, r1
            lsls r2, r0, #3
            subs r0, r0, #4
            .endr
            subs r7, r7, #1
            bne 1b
            ldr r4, =0x20000000
            str r0, [r4]
            b .
        "
    )
}

fn memory() -> &'static [u8] {
    thumb_asm!(
        "
            .p2align 2
            .word 0x20001000, reset
            .thumb_func
        reset:
            ldr r7, =3999
            ldr r4, =0x20000000
            movs r0, #0
            str r0, [r4]
        1:
            .rept 16
            ldr r0, [r4]
            adds r0, r0, #1
            str r0, [r4]
            ldrb r1, [r4, #1]
            strb r1, [r4, #8]
            .endr
            subs r7, r7, #1
            bne 1b
            b .
        "
    )
}

fn branch() -> &'static [u8] {
    thumb_asm!(
        "
            .p2align 2
            .word 0x20001000, reset
            .thumb_func
        reset:
            ldr r7, =3999
            movs r0, #0
        1:
            .rept 16
            cmp r0, r0
            bne 2f
            beq 3f
        2:  b .
        3:  adds r0, r0, #1
            .endr
            subs r7, r7, #1
            bne 1b
            ldr r4, =0x20000000
            str r0, [r4]
            b .
        "
    )
}

fn call() -> &'static [u8] {
    thumb_asm!(
        "
            .p2align 2
            .word 0x20001000, reset
            .thumb_func
        reset:
            ldr r7, =3999
            movs r0, #0
        1:
            .rept 16
            bl add
            .endr
            subs r7, r7, #1
            bne 1b
            ldr r4, =0x20000000
            str r0, [r4]
            b .
            .thumb_func
        add:
            push {r4, lr}
            adds r0, r0, #1
            pop {r4, pc}
        "
    )
}
