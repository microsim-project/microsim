//! The RP2040's pins, and the boot ROM that its benchmarks run from.
//!
//! The programs are in the ROM's place, so nothing runs from flash.

use microsim_asm::thumb_asm;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_rp::rp2040::{Config, Standalone, Stop, device};

use crate::benchmark::{Benchmark, Run, Work};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "rp2040/toggle", prepare: || prepare(&rom(toggle()), "GPIO0") },
    Benchmark { name: "rp2040/toggle-both", prepare: || prepare(&rom_both(toggle_own()), "GPIO0") },
];

/// The simulated time of the run.
const TIME: Time = Time::from_ms(10);

/// The chip with the boot ROM `rom`, to run for [`TIME`], in which `pin`
/// changes all the time.
fn prepare(rom: &[u8], pin: &'static str) -> Run {
    let mut chip = Standalone::new(Config::new(device(), rom)).unwrap();
    Box::new(move || {
        assert_eq!(chip.run_until(TIME), Ok(Stop::Deadline));
        let changes = chip.nets().history(chip.pad(pin).unwrap()).len();
        assert!(changes > 1000, "{pin} changed only {changes} times");
        Work::cycles(chip.cycles())
    })
}

/// Toggles GPIO0 for ever.
fn toggle() -> &'static [u8] {
    thumb_asm!(
        "
            ldr r0, =0x4000F000     @ RESETS, clearing
            ldr r1, =0x120          @ IO_BANK0 and PADS_BANK0
            str r1, [r0]
            ldr r0, =0x40014000     @ IO_BANK0
            movs r1, #5             @ the SIO
            str r1, [r0, #0x04]     @ GPIO0_CTRL
            ldr r0, =0xD0000000     @ the SIO
            movs r1, #1
            str r1, [r0, #0x24]     @ GPIO_OE_SET
        1:  str r1, [r0, #0x1C]     @ GPIO_OUT_XOR
            b 1b
        "
    )
}

/// Toggles GPIO0 for ever on core 0, and GPIO1 on core 1.
fn toggle_own() -> &'static [u8] {
    thumb_asm!(
        "
            ldr r0, =0x4000F000     @ RESETS, clearing
            ldr r1, =0x120          @ IO_BANK0 and PADS_BANK0
            str r1, [r0]
            ldr r0, =0x40014000     @ IO_BANK0
            movs r1, #5             @ the SIO
            str r1, [r0, #0x04]     @ GPIO0_CTRL
            str r1, [r0, #0x0C]     @ GPIO1_CTRL
            ldr r0, =0xD0000000     @ the SIO
            ldr r2, [r0]            @ CPUID
            movs r1, #1
            lsls r1, r2
            str r1, [r0, #0x24]     @ GPIO_OE_SET
        1:  str r1, [r0, #0x1C]     @ GPIO_OUT_XOR
            b 1b
        "
    )
}

/// Has core 1 sleep for good, and core 0 go on at 0x200.
fn start() -> &'static [u8] {
    thumb_asm!(
        "
            ldr r0, =0xD0000000     @ the SIO
            ldr r0, [r0]            @ CPUID
            cmp r0, #0
            beq 2f
            cpsid i
        1:  wfi
            b 1b
        2:  ldr r0, =0x201
            bx r0
        "
    )
}

/// The code of the program in `elf`.
fn code(elf: &[u8]) -> Vec<u8> {
    let segments = elf_parse(elf, EM_ARM).unwrap();
    let [program] = &segments[..] else { panic!("the program is one segment") };
    program.data.clone()
}

/// A boot ROM that starts the program in `elf` on core 0, with the stack at the
/// top of the SRAM.
pub fn rom(elf: &[u8]) -> Vec<u8> {
    let mut rom = vec![0; 0x4000];
    rom[..4].copy_from_slice(&0x2004_2000_u32.to_le_bytes());
    rom[4..8].copy_from_slice(&0x0000_0101_u32.to_le_bytes());
    for (at, program) in [(0x100, code(start())), (0x200, code(elf))] {
        rom[at..at + program.len()].copy_from_slice(&program);
    }
    rom
}

/// A boot ROM that starts the program in `elf` on both cores.
fn rom_both(elf: &[u8]) -> Vec<u8> {
    let mut rom = rom(elf);
    rom[4..8].copy_from_slice(&0x0000_0201_u32.to_le_bytes());
    rom
}
