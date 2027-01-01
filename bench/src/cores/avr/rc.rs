//! The AVRrc core, as the ATtiny10 has it.

use microsim_asm::avr_asm;
use microsim_avr::cpu::{Config, ReducedCpu};

use super::{Memory, cpu_run};
use crate::benchmark::{Benchmark, Run};
use crate::cores::count_check;

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "avr-rc/alu", prepare: || kernel(alu()) },
    Benchmark { name: "avr-rc/memory", prepare: || kernel(memory()) },
    Benchmark { name: "avr-rc/branch", prepare: || kernel(branch()) },
    Benchmark { name: "avr-rc/call", prepare: || kernel(call()) },
];

/// The words of the ATtiny10's flash. DS40002060A section 6.1.
const FLASH_WORDS: usize = 0x200;
/// The first and the last address of its SRAM. DS40002060A figure 6-1.
const RAM_START: u16 = 0x40;
const RAM_END: u16 = 0x5F;

/// The kernel in `elf`, run to its end.
fn kernel(elf: &[u8]) -> Run {
    let cpu = ReducedCpu::new(Config {
        pc_mask: FLASH_WORDS as u32 - 1,
        sp_reset: RAM_END,
        sph: true,
        ram_start: RAM_START,
        reset_vector: 0,
        three_byte_pc: false,
        eind_mask: 0,
        rampz_mask: 0,
        multiply: false,
        long_jumps: false,
    });
    cpu_run(cpu, Memory::new(elf, FLASH_WORDS, RAM_END), |data| {
        count_check(2, |n| data.get(usize::from(RAM_START) + n).copied());
    })
}

fn alu() -> &'static [u8] {
    avr_asm!(
        mcu = "attiny10",
        "
            ldi r26, lo8(3999)
            ldi r27, hi8(3999)
            ldi r24, 0
            ldi r25, 0
            ldi r16, 0x55
        1:
            .rept 16
            subi r24, lo8(-5)
            sbci r25, hi8(-5)
            eor r24, r16
            eor r24, r16
            mov r18, r24
            lsl r18
            subi r24, 4
            sbci r25, 0
            .endr
            subi r26, 1
            sbci r27, 0
            breq 2f
            rjmp 1b
        2:  sts 0x40, r24
            sts 0x41, r25
        3:  rjmp 3b
        "
    )
}

fn memory() -> &'static [u8] {
    avr_asm!(
        mcu = "attiny10",
        "
            ldi r26, lo8(3999)
            ldi r27, hi8(3999)
            ldi r28, 0x40
            ldi r29, 0
            ldi r30, 0x41
            ldi r31, 0
        1:
            .rept 16
            ld r24, Y
            ld r25, Z
            subi r24, lo8(-1)
            sbci r25, hi8(-1)
            st Y, r24
            st Z, r25
            lds r18, 0x41
            sts 0x48, r18
            .endr
            subi r26, 1
            sbci r27, 0
            breq 2f
            rjmp 1b
        2:  rjmp 2b
        "
    )
}

fn branch() -> &'static [u8] {
    avr_asm!(
        mcu = "attiny10",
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
        3:  subi r24, lo8(-1)
            sbci r25, hi8(-1)
            .endr
            subi r26, 1
            sbci r27, 0
            breq 4f
            rjmp 1b
        4:  sts 0x40, r24
            sts 0x41, r25
        5:  rjmp 5b
        "
    )
}

fn call() -> &'static [u8] {
    avr_asm!(
        mcu = "attiny10",
        "
            ldi r26, lo8(3999)
            ldi r27, hi8(3999)
            ldi r24, 0
            ldi r25, 0
        1:
            .rept 16
            rcall add
            .endr
            subi r26, 1
            sbci r27, 0
            brne 1b
            sts 0x40, r24
            sts 0x41, r25
        2:  rjmp 2b
        add:
            subi r24, lo8(-1)
            sbci r25, hi8(-1)
            ret
        "
    )
}
