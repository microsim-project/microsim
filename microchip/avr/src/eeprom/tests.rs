//! The EEPROM, from DS40002061B sections 8.4 and 8.6, and where it says
//! nothing, from Microchip's simulator core for the ATmega168P.
//! `microchip/mchp` runs the same reads against the core step by step, in
//! `eeprom_reads_go_as_in_microchips_core`.

use super::*;
use crate::atmega168p;
use crate::device::Device;
use crate::mega::{Mega, Standalone, Stop};
use crate::testing::{crystal, crystal_for, in_atmega328p, in_peripheral, load_elf, load_elf_for};
use microsim_asm::avr_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_loader::{EM_AVR, LoadError, Segment, parse_elf};

/// A read fills EEDR at once and halts the CPU for four cycles.
///
/// DS40002061B section 8.6.3: "The EEPROM read access takes one instruction,
/// and the requested data is available immediately. When the EEPROM is read,
/// the CPU is halted for four cycles before the next instruction is
/// executed."
#[test]
fn a_read_fills_eedr_at_once_and_halts_the_cpu_for_four_cycles() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, hi8(0x305)
            out EEARH, r16
            ldi r16, lo8(0x305)
            out EEARL, r16
            sbi EECR, EERE          ; two cycles, and four halted
            in r2, EEDR
            ldi r16, 1 << EERE
            out EECR, r16           ; one, and four
            in r3, EEDR
        done:
            rjmp done
        "
    ));
    mcu.eeprom_mut().contents_mut()[0x305] = 0x5A;
    for _ in 0..4 {
        mcu.step().unwrap();
    }
    let before = mcu.cycles();
    mcu.step().unwrap();
    assert_eq!(mcu.cycles() - before, 2 + 4, "SBI");
    for _ in 0..2 {
        mcu.step().unwrap();
    }
    let before = mcu.cycles();
    mcu.step().unwrap();
    assert_eq!(mcu.cycles() - before, 1 + 4, "OUT");
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x5A, 0x5A));
}

/// Erased EEPROM reads as 0xFF.
///
/// DS40002061B does not say what an erased EEPROM holds. Microchip's
/// simulator core has 0xFF.
#[test]
fn erased_eeprom_reads_as_all_ones() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, hi8(0x3FF)
            out EEARH, r16
            ldi r16, lo8(0x3FF)
            out EEARL, r16
            sbi EECR, EERE
            in r2, EEDR
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[2], 0xFF);
}

/// EEAR keeps the bits that address the EEPROM.
///
/// DS40002061B section 8.6.1: EEAR addresses 1 KiB on the ATmega328P. On the
/// ATmega168P, with 512 bytes, Microchip's simulator core keeps EEAR8 and
/// drops EEAR9.
#[test]
fn eear_keeps_the_bits_that_address_the_eeprom() {
    let program = avr_asm!(
        "
            ldi r16, 0xFF
            out EEARH, r16
            out EEARL, r16
            in r2, EEARH
            in r3, EEARL
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf(program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x03, 0xFF));

    let atmega168p = crystal_for(atmega168p::device(), 16_000_000);
    let mut mcu = load_elf_for(atmega168p, program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x01, 0xFF));
}

/// EECR keeps EEPM and EERIE. EERE and EEPE read as zero.
///
/// DS40002061B section 8.6.3: EERE is a strobe, and setting EEPE without
/// EEMPE "will have no effect". Microchip's simulator core reads EERE and
/// EEPE as zero after either.
#[test]
fn eecr_keeps_the_mode_and_the_interrupt_enable_only() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, hi8(0)
            out EEARH, r16
            ldi r16, lo8(0)
            out EEARL, r16
            ldi r16, (1 << EEPM1) | (1 << EEPM0) | (1 << EERE)
            out EECR, r16           ; EEPM, and a read
            in r2, EECR
            ldi r16, 1 << EEPE
            out EECR, r16           ; EEPE alone
            in r3, EECR
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x30, 0x00));
}

/// EEDR holds what software writes until a read replaces it.
///
/// DS40002061B section 8.6.2.
#[test]
fn a_read_replaces_what_was_written_to_eedr() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, hi8(1)
            out EEARH, r16
            ldi r16, lo8(1)
            out EEARL, r16
            ldi r16, 0x07
            out EEDR, r16
            in r2, EEDR
            sbi EECR, EERE
            in r3, EEDR
        done:
            rjmp done
        "
    ));
    mcu.eeprom_mut().contents_mut()[1] = 0x42;
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x07, 0x42));
}

/// A read before EEAR is written stops the run.
///
/// DS40002061B section 8.6.1: "The initial value of EEAR is undefined. A
/// proper value must be written before the EEPROM may be accessed."
/// Microchip's simulator core starts it at 0.
#[test]
fn eear_is_undefined_until_written() {
    let read =
        PeripheralFault::Undefined { what: "an EEPROM read before EEARL and EEARH were written" };
    let mut mcu = load_elf(avr_asm!(
        "
            sbi EECR, EERE
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Err(in_atmega328p(in_peripheral("EEPROM", read.clone()))));

    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0
            out EEARL, r16
            sbi EECR, EERE          ; EEAR9:8 still undefined
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Err(in_atmega328p(in_peripheral("EEPROM", read))));

    let mut mcu = load_elf(avr_asm!(
        "
            in r2, EEARL
        done:
            rjmp done
        "
    ));
    assert_eq!(
        mcu.run(100),
        Err(in_atmega328p(in_peripheral(
            "EEPROM",
            PeripheralFault::Undefined { what: "a read of EEARL before it was written" }
        )))
    );

    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0
            out EEARL, r16
            in r2, EEARH
        done:
            rjmp done
        "
    ));
    assert_eq!(
        mcu.run(100),
        Err(in_atmega328p(in_peripheral(
            "EEPROM",
            PeripheralFault::Undefined { what: "a read of EEARH before it was written" }
        )))
    );
}

/// A write to the EEPROM is a fault, as writes are not modelled.
///
/// DS40002061B section 8.6.3: a write starts with EEMPE.
#[test]
fn a_write_faults() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, hi8(0)
            out EEARH, r16
            ldi r16, lo8(0)
            out EEARL, r16
            ldi r16, 0x09
            out EEDR, r16
            sbi EECR, EEMPE
            sbi EECR, EEPE
        done:
            rjmp done
        "
    ));
    assert_eq!(
        mcu.run(100),
        Err(in_atmega328p(in_peripheral(
            "EEPROM",
            PeripheralFault::Unmodelled { what: "writing the EEPROM" }
        )))
    );
}

/// The EEPROM ready interrupt is requested for as long as it is enabled and
/// no write is in progress.
///
/// DS40002061B section 8.6.3: "The EEPROM Ready interrupt generates a
/// constant interrupt when EEPE is cleared." The handler runs again after
/// every instruction outside it, as in Microchip's simulator core.
#[test]
fn the_ready_interrupt_is_requested_while_it_is_enabled() {
    let mut mcu = load_elf(avr_asm!(
        "
            jmp main
            .org 4 * EE_READY_vect_num, 0xff
            jmp ready
            .org _VECTORS_SIZE, 0xff
        main:
            ldi r16, 1 << EERIE
            out EECR, r16
            sei
            .rept 7
            nop
            .endr
            cli
        done:
            rjmp done
        ready:
            inc r20
            reti
        "
    ));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    // SEI lets one more instruction run before the first.
    assert_eq!(mcu.cpu.r[20], 7);
}

/// Firmware's `.eeprom` section goes into the EEPROM, and the rest of the
/// EEPROM keeps what it had.
///
/// avr-gcc links the section at 0x810000.
#[test]
fn firmware_brings_its_eeprom_contents_in_its_eeprom_section() {
    let elf = avr_asm!(
        r#"
            nop
            .section .eeprom, "aw"
            .byte 3, 4
        "#
    );
    let mut mcu = Standalone::new(crystal(16_000_000)).unwrap();
    mcu.eeprom_mut().contents_mut()[0x10] = 0x77;
    mcu.load(&parse_elf(elf, EM_AVR).unwrap()).unwrap();
    assert_eq!(mcu.eeprom().contents()[..4], [3, 4, 0xFF, 0xFF]);
    assert_eq!(mcu.eeprom().contents()[0x10], 0x77);

    let past = Segment { addr: 0x81_03FF, data: vec![1, 2] };
    assert_eq!(mcu.load(&[past]), Err(LoadError::OutOfRange { addr: 0x81_03FF, len: 2 }));
}

/// A reset keeps the EEPROM's contents and leaves EEAR undefined again.
///
/// DS40002061B section 11.1: "During reset, all I/O Registers are set to
/// their initial values", and EEAR's is undefined (section 8.6.1). The
/// EEPROM is non-volatile.
#[test]
fn a_reset_keeps_the_contents_and_leaves_eear_undefined() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, hi8(0x305)
            out EEARH, r16
            ldi r16, lo8(0x305)
            out EEARL, r16
        done:
            rjmp done
        "
    ));
    mcu.eeprom_mut().contents_mut()[0x305] = 0x5A;
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.read(u32::from(EEARL), Size::Byte), Ok(0x05));
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    let undefined = PeripheralFault::Undefined { what: "a read of EEARL before it was written" };
    let fault = in_atmega328p(in_peripheral("EEPROM", undefined));
    assert_eq!(mcu.read(u32::from(EEARL), Size::Byte), Err(fault));
    assert_eq!(mcu.eeprom().contents()[0x305], 0x5A);
}

/// The ATmega328P with the 4 kB EEPROM of the ATmega2560 and its EEAR, which
/// has EEAR11 to EEAR0.
fn with_4_kb() -> &'static Device {
    let text = crate::atmega48::ATMEGA328P
        .replace(
            "eeprom = { space = \"eeprom\", start = 0x0000, size = 0x0400,",
            "eeprom = { space = \"eeprom\", start = 0x0000, size = 0x1000,",
        )
        .replace(
            "at = { EECR = 0x3F, EEDR = 0x40, EEAR = 0x41 }",
            "at = { EECR = 0x3F, EEDR = 0x40, EEAR = 0x41 }\nreset = { EEAR = \"0b0000_XXXX_XXXX_XXXX\" }",
        );
    let chip = crate::atmega48::chip(&text).unwrap_or_else(|error| panic!("{error}"));
    Box::leak(Box::new(Device::new(&chip, crate::atmega328p::PART).unwrap()))
}

/// A 4 kB EEPROM reads at its top address, and EEAR keeps the twelve bits
/// that address it.
///
/// DS40002211A section 8.3: "The ATmega640/1280/1281/2560/2561 contains
/// 4Kbytes of data EEPROM memory." Section 9.2.1.1: EEAR11 to EEAR0 address
/// it, and bits 15 to 12 read as zero.
#[test]
fn a_4_kb_eeprom_reads_at_its_top_address() {
    let program = avr_asm!(
        "
            ldi r16, 0xFF
            out EEARH, r16
            out EEARL, r16
            in r2, EEARH
            sbi EECR, EERE
            in r3, EEDR
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf_for(crystal_for(with_4_kb(), 16_000_000), program);
    assert_eq!(mcu.eeprom().contents().len(), 0x1000);
    mcu.eeprom_mut().contents_mut()[0xFFF] = 0x5A;
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x0F, 0x5A));
}
