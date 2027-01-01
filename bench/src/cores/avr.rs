//! The AVR cores: the classic one as the ATmega328P has it, and the others in
//! their modules.

pub mod rc;
pub mod xt;

use microsim_asm::avr_asm;
use microsim_avr::cpu::{AvrCpu, Config, Cpu, InstructionSet};
use microsim_avr::{Bus, ComponentFault, Cycles};
use microsim_core::FindingKind;
use microsim_loader::{EM_AVR, elf_parse};

use super::{GROUPS, LIMIT, arith_check, count_check};
use crate::benchmark::{Benchmark, Run, Work, firmware};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "avr/arith", prepare: arith },
    Benchmark { name: "avr/alu", prepare: || kernel(alu()) },
    Benchmark { name: "avr/memory", prepare: || kernel(memory()) },
    Benchmark { name: "avr/branch", prepare: || kernel(branch()) },
    Benchmark { name: "avr/call", prepare: || kernel(call()) },
];

/// The words of the ATmega328P's flash. DS40002061B section 8.2.
const FLASH_WORDS: usize = 0x4000;
/// The first and the last address of its SRAM. DS40002061B section 8.3.
const RAM_START: u16 = 0x0100;
const RAM_END: u16 = 0x08FF;
/// Where the arithmetic program puts its results: RESULTS in
/// `firmware/arith.c`.
const RESULTS: usize = 0x0600;

fn arith() -> Run {
    run(&firmware("avr/tests/firmware/arith-O2.elf"), |data| {
        arith_check(GROUPS, |n| data.get(RESULTS + n).copied());
    })
}

/// The kernel in `elf`, run to its end.
fn kernel(elf: &[u8]) -> Run {
    run(elf, |data| count_check(2, |n| data.get(usize::from(RAM_START) + n).copied()))
}

fn run(elf: &[u8], check: fn(&[u8])) -> Run {
    let cpu = Cpu::new(Config {
        pc_mask: FLASH_WORDS as u32 - 1,
        sp_reset: RAM_END,
        sph: true,
        ram_start: RAM_START,
        reset_vector: 0,
        three_byte_pc: false,
        eind_mask: 0,
        rampz_mask: 0,
        multiply: true,
        long_jumps: true,
    });
    cpu_run(cpu, Memory::new(elf, FLASH_WORDS, RAM_END), check)
}

/// `cpu` with `memory`, run until an instruction jumps to itself, by when the
/// data memory passes `check`.
fn cpu_run<I: InstructionSet>(mut cpu: AvrCpu<I>, mut memory: Memory, check: fn(&[u8])) -> Run {
    Box::new(move || {
        let mut cycles = 0;
        for _ in 0..LIMIT {
            let at = cpu.pc;
            cycles += u64::from(cpu.step(&mut memory).unwrap());
            if cpu.pc == at {
                check(&memory.data);
                return Work::cycles(cycles);
            }
        }
        panic!("the program did not end");
    })
}

/// Flash, and data memory up to the end of SRAM without any peripheral.
struct Memory {
    flash: Vec<u16>,
    data: Vec<u8>,
}

impl Memory {
    /// The program `elf` in `flash_words` of flash, and data up to `ram_end`.
    fn new(elf: &[u8], flash_words: usize, ram_end: u16) -> Memory {
        let mut flash = vec![0xFF; flash_words * 2];
        for segment in elf_parse(elf, EM_AVR).unwrap() {
            let start = segment.addr as usize;
            flash[start..start + segment.data.len()].copy_from_slice(&segment.data);
        }
        let flash = flash.chunks(2).map(|word| u16::from_le_bytes([word[0], word[1]])).collect();
        Memory { flash, data: vec![0; usize::from(ram_end) + 1] }
    }
}

impl Bus for Memory {
    type Error = ComponentFault;

    fn fetch(&mut self, word_addr: u32) -> Result<u16, ComponentFault> {
        let word = self.flash.get(word_addr as usize).copied();
        word.ok_or(ComponentFault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16, _: Cycles) -> Result<u8, ComponentFault> {
        let byte = self.data.get(usize::from(addr)).copied();
        byte.ok_or(ComponentFault::BadDataAddress { addr: addr.into() })
    }

    fn write(&mut self, addr: u16, value: u8, _: Cycles) -> Result<(), ComponentFault> {
        let byte = self.data.get_mut(usize::from(addr));
        *byte.ok_or(ComponentFault::BadDataAddress { addr: addr.into() })? = value;
        Ok(())
    }

    fn bit_write(&mut self, _: u16, _: u8, _: bool, _: Cycles) -> Result<(), ComponentFault> {
        unreachable!("no program here uses SBI or CBI")
    }

    fn report(&mut self, kind: FindingKind, _: Cycles) -> Result<(), ComponentFault> {
        panic!("{kind:?}")
    }

    fn sleep(&mut self) -> Result<bool, ComponentFault> {
        unreachable!("no program here sleeps")
    }

    fn watchdog_restart(&mut self) -> Result<(), ComponentFault> {
        unreachable!("no program here uses WDR")
    }
}

fn alu() -> &'static [u8] {
    avr_asm!(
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
        2:  sts 0x0100, r24
            sts 0x0101, r25
        3:  rjmp 3b
        "
    )
}

fn memory() -> &'static [u8] {
    avr_asm!(
        "
            ldi r26, lo8(3999)
            ldi r27, hi8(3999)
            ldi r30, 0x00
            ldi r31, 0x01
        1:
            .rept 16
            ld r24, Z
            ldd r25, Z+1
            adiw r24, 1
            st Z, r24
            std Z+1, r25
            lds r18, 0x0101
            sts 0x0108, r18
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
        4:  sts 0x0100, r24
            sts 0x0101, r25
        5:  rjmp 5b
        "
    )
}

fn call() -> &'static [u8] {
    avr_asm!(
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
            sts 0x0100, r24
            sts 0x0101, r25
        2:  rjmp 2b
        add:
            adiw r24, 1
            ret
        "
    )
}
