//! Moving the interrupt vectors with IVSEL and IVCE, from DS40002061B section
//! 12.5.1. DS40002065A section 12.4.2, DS40002211A section 14.4.1, Atmel-7766J
//! section 9.2.1 and Atmel-7799E section 11.3.1 say the same.
//! `mchp` runs the sequences against Microchip's simulator core step by step,
//! in `the_interrupt_vectors_move_as_in_microchips_core`.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_loader::Segment;

use super::*;
use crate::device::Device;
use crate::mega::Stop;
use crate::testing::{Board, crystal_for, elf_flash, in_u1, without_self_programming};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega2560};

/// Ten slots, each of which counts itself in r20 unless a test puts another
/// instruction there, with the EEPROM Ready interrupt requested from before
/// the first. SEI lets the first run before any interrupt.
///
/// The interrupt's vector in the application section jumps to 0x180, and
/// leaves 1 in r21. The one in the boot loader section jumps to 0x190, and
/// leaves 2. r22 has the count then.
const SLOTS: &[u8] = avr_asm!(
    "
        rjmp main
        .org 0x180
        ldi r21, 1
        rjmp handler
        .org 0x190
        ldi r21, 2
    handler:
        cbi EECR, EERIE
        mov r22, r20
        reti
        .org 0x200
    main:
        ldi r16, 0
        ldi r17, 1 << IVCE
        ldi r18, 1 << IVSEL
        ldi r19, (1 << IVCE) | (1 << IVSEL)
        ldi r20, 0
        ldi r21, 0
        ldi r22, 0
        sbi EECR, EERIE
        sei
        .rept 10                ; from 0x212
        inc r20
        .endr
        cli
    done:
        rjmp done
    "
);
/// The byte address of the first slot.
const FIRST: u32 = 0x212;

/// `out MCUCR, r16` to `r19`, which write 0, IVCE, IVSEL and both.
const NEITHER: u16 = 0xBF05;
const IVCE: u16 = 0xBF15;
const IVSEL: u16 = 0xBF25;
const BOTH: u16 = 0xBF35;
/// `in r24, MCUCR`, `in r25, SREG` and `sleep`.
const READ_MCUCR: u16 = 0xB785;
const READ_SREG: u16 = 0xB79F;
const SLEEP: u16 = 0x9588;
const INC_R20: u16 = 0x9543;

const APPLICATION: u8 = 1;
const BOOT: u8 = 2;

fn on(device: &'static Device) -> Board {
    crystal_for(device, 16_000_000).fuse("CKSEL", 0b1111).fuse("SUT", 0b11)
}

/// A chip with [`SLOTS`] in both sections, and the lock byte `lock`. Its boot
/// loader section starts at the byte address `boot`, and `vector` is the word
/// address of its EEPROM Ready vector.
fn chip_with(board: Board, boot: u32, vector: u32, lock: u8) -> Standalone {
    let mut mcu = board.build().unwrap();
    let program = elf_flash(SLOTS);
    let segments =
        [Segment { addr: 0, data: program.clone() }, Segment { addr: 0x83_0000, data: vec![lock] }];
    mcu.load(&segments).unwrap();
    mcu.mem.load_flash(boot, &program).unwrap();
    for (section, handler) in [(0, 0x180 / 2), (boot, 0x190 / 2)] {
        let jump: [u16; 2] = [0x940C, handler];
        let jump: Vec<u8> = jump.iter().flat_map(|word| word.to_le_bytes()).collect();
        mcu.mem.load_flash(section + 2 * vector, &jump).unwrap();
    }
    mcu
}

/// Table 27-13: the byte address of the ATmega328P's boot loader section with
/// BOOTSZ at its default. Table 12-6: its EEPROM Ready vector.
const BOOT_328P: u32 = 2 * 0x3800;
const EE_READY_328P: u32 = 0x2C;

fn atmega328p_with(lock: u8) -> Standalone {
    chip_with(on(atmega328p::device()), BOOT_328P, EE_READY_328P, lock)
}

/// Put `instructions` into their slots, in the section at the byte address
/// `section`.
fn fill(mcu: &mut Standalone, section: u32, instructions: &[(u32, u16)]) {
    for &(slot, word) in instructions {
        mcu.mem.load_flash(section + FIRST + 2 * slot, &word.to_le_bytes()).unwrap();
    }
}

/// Which vector the interrupt takes with `instructions` in their slots, and
/// how many of the other slots have run by then.
fn taken(mcu: &mut Standalone, instructions: &[(u32, u16)]) -> (u8, u8) {
    fill(mcu, 0, instructions);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    (mcu.cpu.r[21], mcu.cpu.r[22])
}

/// As [`taken`], on an ATmega328P as shipped.
fn on_atmega328p(instructions: &[(u32, u16)]) -> (u8, u8) {
    taken(&mut atmega328p_with(0xFF), instructions)
}

/// "When this bit is set (one), the Interrupt Vectors are moved to the
/// beginning of the Boot Loader section of the Flash", at the same addresses
/// from there: the note of tables 12-4 and 12-6 of DS40002061B.
///
/// The section's start with BOOTSZ at its default is in DS40002061B table
/// 27-13, DS40002065A table 27-10, DS40002211A table 29-13, Atmel-7766J table
/// 27-8 and Atmel-7799E table 23-11. The vector is in DS40002061B table 12-6,
/// DS40002065A table 12-4, DS40002211A table 14-1, Atmel-7766J table 9-1 and
/// Atmel-7799E table 11-1.
#[test]
fn ivsel_moves_the_vectors_to_the_boot_loader_section() {
    for (device, boot, vector) in [
        (atmega328p::device(), 0x3800, 0x2C),
        (atmega168p::device(), 0x1C00, 0x2C),
        (atmega2560::device(), 0x1F000, 0x3C),
        (atmega32u4::device(), 0x3800, 0x3C),
        (atmega16u2::device(), 0x1800, 0x36),
    ] {
        let chip = || chip_with(on(device), 2 * boot, vector, 0xFF);
        assert_eq!(taken(&mut chip(), &[]), (APPLICATION, 1), "{}", device.name);
        let moved = taken(&mut chip(), &[(0, IVCE), (1, IVSEL)]);
        assert_eq!(moved, (BOOT, 1), "{}", device.name);
    }
}

/// "The actual address of the start of the Boot Flash Section is determined by
/// the BOOTSZ Fuses". Table 27-13: with BOOTSZ at 10 it is 0x3E00.
#[test]
fn bootsz_decides_where_the_vectors_move() {
    let board = on(atmega328p::device()).fuse("BOOTSZ", 0b10);
    let mut mcu = chip_with(board, 2 * 0x3E00, EE_READY_328P, 0xFF);
    assert_eq!(taken(&mut mcu, &[(0, IVCE), (1, IVSEL)]), (BOOT, 1));
}

/// "Within four cycles, write the desired value to IVSEL while writing a zero
/// to IVCE." The write has to come in the fourth cycle at the latest.
#[test]
fn ivsel_changes_within_four_cycles_of_ivce() {
    assert_eq!(on_atmega328p(&[(0, IVCE), (4, IVSEL)]), (BOOT, 4));
    assert_eq!(on_atmega328p(&[(0, IVCE), (5, IVSEL)]), (APPLICATION, 4));
}

/// "The IVCE bit must be written to logic one to enable change of the IVSEL
/// bit." A write of IVSEL without it does nothing and disables nothing.
#[test]
fn ivsel_does_not_change_without_ivce() {
    assert_eq!(on_atmega328p(&[(0, IVSEL)]), (APPLICATION, 0));
}

/// The sequence has IVSEL written "while writing a zero to IVCE": written
/// along with a one it stays, and IVCE is set.
#[test]
fn ivsel_does_not_change_along_with_ivce() {
    let mut mcu = atmega328p_with(0xFF);
    assert_eq!(taken(&mut mcu, &[(0, BOTH), (1, READ_MCUCR)]), (APPLICATION, 4));
    assert_eq!(mcu.cpu.r[24], MCUCR_IVCE);
}

/// "When the IVSEL bit is cleared (zero), the Interrupt Vectors are placed at
/// the start of the Flash memory": the same sequence moves them back.
#[test]
fn the_vectors_move_back_to_the_application_section() {
    let back = [(0, IVCE), (1, IVSEL), (2, IVCE), (3, NEITHER)];
    assert_eq!(on_atmega328p(&back), (APPLICATION, 1));
}

/// "IVCE is cleared by hardware four cycles after it is written or when IVSEL
/// is written."
#[test]
fn ivce_clears_after_four_cycles_or_with_the_write_of_ivsel() {
    for (instructions, mcucr) in
        [([(0, IVCE), (4, READ_MCUCR)], MCUCR_IVCE), ([(0, IVCE), (5, READ_MCUCR)], 0)]
    {
        let mut mcu = atmega328p_with(0xFF);
        taken(&mut mcu, &instructions);
        assert_eq!(mcu.cpu.r[24], mcucr);
    }
    let mut mcu = atmega328p_with(0xFF);
    taken(&mut mcu, &[(0, IVCE), (1, IVSEL), (2, READ_MCUCR)]);
    assert_eq!(mcu.cpu.r[24], MCUCR_IVSEL);
}

/// "If IVSEL is not written, interrupts remain disabled for four cycles."
///
/// Microchip's simulator core runs a fifth instruction of one cycle before
/// it takes the interrupt, as IVCE has to be clear for a cycle first. So does
/// an ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/eeprom.c`).
#[test]
fn ivce_disables_interrupts_for_four_cycles() {
    assert_eq!(on_atmega328p(&[(0, IVCE)]), (APPLICATION, 5));
}

/// Interrupts "remain disabled until after the instruction following the write
/// to IVSEL", whether or not that changes IVSEL.
#[test]
fn one_instruction_runs_after_the_write_of_ivsel_before_an_interrupt() {
    assert_eq!(on_atmega328p(&[(0, IVCE), (1, IVSEL)]), (BOOT, 1));
    assert_eq!(on_atmega328p(&[(0, IVCE), (1, NEITHER)]), (APPLICATION, 1));
}

/// "The I-bit in the Status Register is unaffected by the automatic
/// disabling."
#[test]
fn ivce_leaves_the_i_bit_set() {
    let mut mcu = atmega328p_with(0xFF);
    taken(&mut mcu, &[(0, IVCE), (1, READ_SREG)]);
    assert_eq!(mcu.cpu.r[25] & 0x80, 0x80);
}

/// "Initial Value 0": a reset puts the vectors back.
#[test]
fn a_reset_puts_the_vectors_back() {
    let mut mcu = atmega328p_with(0xFF);
    assert_eq!(taken(&mut mcu, &[(0, IVCE), (1, IVSEL)]), (BOOT, 1));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(u32::from(MCUCR), Size::Byte), Ok(0));
    assert_eq!(taken(&mut mcu, &[(0, INC_R20), (1, INC_R20)]), (APPLICATION, 1));
}

/// "If Interrupt Vectors are placed in the Boot Loader section and Boot Lock
/// bit BLB02 is programmed, interrupts are disabled while executing from the
/// Application section."
#[test]
fn blb02_disables_interrupts_in_the_application_section_with_the_vectors_in_boot() {
    let moved = [(0, IVCE), (1, IVSEL)];
    // BLB0 modes 3 and 4, table 27-2.
    for lock in [0xF3, 0xF7] {
        assert_eq!(taken(&mut atmega328p_with(lock), &moved), (0, 0), "{lock:#04x}");
        assert_eq!(taken(&mut atmega328p_with(lock), &[]), (APPLICATION, 1), "{lock:#04x}");
    }
    // BLB1 mode 4 does not say so of the application section.
    assert_eq!(taken(&mut atmega328p_with(0xDF), &moved), (BOOT, 1));
}

/// "If Interrupt Vectors are placed in the Application section and Boot Lock
/// bit BLB12 is programed, interrupts are disabled while executing from the
/// Boot Loader section." Moved there, they are not.
#[test]
fn blb12_leaves_interrupts_in_the_boot_loader_section_with_the_vectors_there() {
    for (instructions, expected) in [(&[(0, IVCE), (1, IVSEL)][..], (BOOT, 1)), (&[], (0, 0))] {
        let board = on(atmega328p::device()).program("BOOTRST");
        let mut mcu = chip_with(board, BOOT_328P, EE_READY_328P, 0xDF);
        fill(&mut mcu, BOOT_328P, instructions);
        assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
        assert_eq!((mcu.cpu.r[21], mcu.cpu.r[22]), expected);
    }
}

/// The datasheet has IVCE cleared "four cycles after it is written", which does
/// not say whether another write while it is set starts them again. On an
/// ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/eeprom.c`) it does
/// not: five instructions run after the first write, as without the second.
/// Microchip's simulator core does not either.
#[test]
fn a_write_of_ivce_while_it_is_set_does_not_start_its_cycles_again() {
    assert_eq!(on_atmega328p(&[(0, IVCE), (2, IVCE)]), (APPLICATION, 4));
}

/// The board wrote IVSEL as it was along with the second IVCE. A change of
/// IVSEL then faults.
// TODO: measure on hardware.
#[test]
fn a_change_of_ivsel_along_with_ivce_while_it_is_set_faults() {
    let what = "a change of IVSEL along with IVCE while IVCE is set (MCUCR)";
    let fault = in_atmega328p(in_peripheral("SYSTEM", PeripheralFault::Undefined { what }));
    let mut mcu = atmega328p_with(0xFF);
    fill(&mut mcu, 0, &[(0, IVCE), (1, BOTH)]);
    assert_eq!(mcu.run(10_000), Err(fault));
}

/// The datasheet does not say whether an interrupt wakes the chip while IVCE
/// disables interrupts. It faults. After the write of IVSEL, SLEEP is the one
/// instruction that runs first, and the interrupt wakes the chip.
#[test]
fn an_interrupt_in_sleep_while_ivce_is_set_faults() {
    let asleep = |instructions: &[(u32, u16)]| {
        let mut mcu = atmega328p_with(0xFF);
        // Idle, with SE set.
        mcu.write(u32::from(SMCR), Size::Byte, 1).unwrap();
        fill(&mut mcu, 0, instructions);
        let stop = mcu.run(10_000);
        (stop, mcu.cpu.r[21])
    };
    let what = "an interrupt in sleep while a write of IVCE disables interrupts";
    let fault = in_atmega328p(ComponentFault::Undefined { what });
    assert_eq!(asleep(&[(0, IVCE), (1, SLEEP)]), (Err(fault), 0));
    assert_eq!(asleep(&[(0, IVCE), (1, IVSEL), (2, SLEEP)]), (Ok(Stop::Halted), BOOT));
}

/// Without a model of self-programming, the chip does not know its boot loader
/// section.
#[test]
fn vectors_in_the_boot_loader_section_fault_without_self_programming() {
    let device = without_self_programming();
    let mut mcu = chip_with(on(device), BOOT_328P, EE_READY_328P, 0xFF);
    fill(&mut mcu, 0, &[(0, IVCE), (1, IVSEL)]);
    let what = "interrupt vectors in the boot loader section (IVSEL) without self-programming";
    let fault = in_u1(&device.name, ComponentFault::Unmodelled { what });
    assert_eq!(mcu.run(10_000), Err(fault));
}
