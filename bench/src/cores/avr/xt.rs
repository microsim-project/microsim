//! The AVRxt core, as the ATtiny1614 has it.

use microsim_asm::avr_asm;
use microsim_avr::xt::bare::{Machine, Memory};
use microsim_loader::{EM_AVR, elf_parse};

use crate::benchmark::{Benchmark, Run, Work, firmware};
use crate::cores::{GROUPS, LIMIT, arith_check, count_check};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "avr-xt/arith", prepare: arith },
    Benchmark { name: "avr-xt/alu", prepare: || kernel(alu()) },
    Benchmark { name: "avr-xt/memory", prepare: || kernel(memory()) },
    Benchmark { name: "avr-xt/branch", prepare: || kernel(branch()) },
    Benchmark { name: "avr-xt/call", prepare: || kernel(call()) },
];

/// The bytes of the ATtiny1614's flash and SRAM. DS40002204A section 6.2.
const FLASH: usize = 0x4000;
const RAM: usize = 0x0800;
/// The first address of its SRAM. DS40002204A figure 6-1.
const RAM_START: u16 = 0x3800;
/// Where the arithmetic program puts its results: RESULTS in
/// `firmware/arith.c`.
const RESULTS: u16 = 0x3D00;

fn arith() -> Run {
    run(&firmware("bench/firmware/arith-avrxt.elf"), |memory| {
        arith_check(GROUPS, |n| memory.peek(RESULTS + n as u16));
    })
}

/// The kernel in `elf`, run to its end.
fn kernel(elf: &[u8]) -> Run {
    run(elf, |memory| count_check(2, |n| memory.peek(RAM_START + n as u16)))
}

fn run(elf: &[u8], check: fn(&Memory)) -> Run {
    let mut machine = Machine::new(FLASH, RAM);
    machine.load(&elf_parse(elf, EM_AVR).unwrap()).unwrap();
    Box::new(move || {
        let mut cycles = 0;
        for _ in 0..LIMIT {
            let at = machine.cpu.pc;
            cycles += u64::from(machine.step().unwrap());
            if machine.cpu.pc == at {
                check(&machine.mem);
                return Work::cycles(cycles);
            }
        }
        panic!("the program did not end");
    })
}

fn alu() -> &'static [u8] {
    avr_asm!(
        mcu = "attiny1614",
        "
            ldi r26, lo8(3999)
            ldi r27, hi8(3999)
            ldi r24, 0
            ldi r25, 0
            ldi r16, 0x55
        1:
            .rept 16
            adiw r24, 5
            eor r24, r16
            eor r24, r16
            mov r18, r24
            lsl r18
            sbiw r24, 4
            .endr
            sbiw r26, 1
            breq 2f
            rjmp 1b
        2:  sts 0x3800, r24
            sts 0x3801, r25
        3:  rjmp 3b
        "
    )
}

fn memory() -> &'static [u8] {
    avr_asm!(
        mcu = "attiny1614",
        "
            ldi r26, lo8(3999)
            ldi r27, hi8(3999)
            ldi r30, 0x00
            ldi r31, 0x38
        1:
            .rept 16
            ld r24, Z
            ldd r25, Z+1
            adiw r24, 1
            st Z, r24
            std Z+1, r25
            lds r18, 0x3801
            sts 0x3808, r18
            .endr
            sbiw r26, 1
            breq 2f
            rjmp 1b
        2:  rjmp 2b
        "
    )
}

fn branch() -> &'static [u8] {
    avr_asm!(
        mcu = "attiny1614",
        "
            ldi r26, lo8(3999)
            ldi r27, hi8(3999)
            ldi r24, 0
            ldi r25, 0
        1:
            .rept 16
            cp r24, r24
            brne 2f
            breq 3f
        2:  rjmp 2b
        3:  adiw r24, 1
            .endr
            sbiw r26, 1
            breq 4f
            rjmp 1b
        4:  sts 0x3800, r24
            sts 0x3801, r25
        5:  rjmp 5b
        "
    )
}

fn call() -> &'static [u8] {
    avr_asm!(
        mcu = "attiny1614",
        "
            ldi r26, lo8(3999)
            ldi r27, hi8(3999)
            ldi r24, 0
            ldi r25, 0
        1:
            .rept 16
            call add
            .endr
            sbiw r26, 1
            brne 1b
            sts 0x3800, r24
            sts 0x3801, r25
        2:  rjmp 2b
        add:
            adiw r24, 1
            ret
        "
    )
}
