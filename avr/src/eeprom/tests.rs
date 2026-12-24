//! The EEPROM, from DS40002061B sections 8.4 and 8.6, and where it says
//! nothing, from Microchip's simulator core for the ATmega168P.
//! `mchp` runs reads and writes against the core step by step, in
//! `eeprom_reads_go_as_in_microchips_core` and
//! `eeprom_writes_go_as_in_microchips_core`.

use microsim_asm::avr_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_loader::{EM_AVR, LoadError, Segment, parse_elf};

use super::*;
use crate::device::Device;
use crate::mega::{Mega, Standalone, Stop};
use crate::testing::{
    crystal, crystal_for, in_atmega328p, in_peripheral, load_elf, load_elf_for, run_to_halt,
};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega328p, atmega2560};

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

/// Write r18 to the byte at 0x105 in the mode of EECR = r17, then wait until
/// EEPE is clear.
const WRITE: &[u8] = avr_asm!(
    "
        ldi r16, hi8(0x105)
        out EEARH, r16
        ldi r16, lo8(0x105)
        out EEARL, r16
        out EEDR, r18
        out EECR, r17
        sbi EECR, EEMPE
        sbi EECR, EEPE
    wait:
        sbic EECR, EEPE
        rjmp wait
    done:
        rjmp done
    "
);

/// A chip at 16 MHz with [`WRITE`], for `data` over `old` in the mode of EECR
/// = `eecr`.
fn writes(device: &'static Device, eecr: u8, old: u8, data: u8) -> Standalone {
    // CKSEL 1111 is a crystal of 8 to 16 MHz on every chip.
    let board = crystal_for(device, 16_000_000).fuse("CKSEL", 0b1111).fuse("SUT", 0b11);
    let mut mcu = load_elf_for(board, WRITE);
    mcu.eeprom_mut().contents_mut()[0x105] = old;
    (mcu.cpu.r[17], mcu.cpu.r[18]) = (eecr, data);
    mcu
}

/// The time of `ms` tenths of a millisecond in cycles of 16 MHz.
const fn tenths(ms: u64) -> u64 {
    ms * 1_600
}

/// The programming modes, with EEPM at 00, 01 and 10, and the times each takes.
///
/// DS40002061B and DS40002065A table 8-1, DS40002211A table 9-1, Atmel-7766J
/// table 5-2 and Atmel-7799E table 7-1: 3.4 ms to erase and write "in one
/// operation", and 1.8 ms to erase only or to write only. DS40002061B and
/// DS40002065A table 8-2, DS40002211A table 8-1, Atmel-7766J table 5-3 and
/// Atmel-7799E table 7-2 have 3.3 ms for a write. The byte changes at the end.
#[test]
fn a_write_takes_its_modes_time_and_does_what_the_mode_says() {
    let cases = [
        (0x00, 0x3C, 0x5A, 0x5A, tenths(34)),
        (0x10, 0x3C, 0x5A, 0xFF, tenths(18)),
        (0x20, 0xFF, 0x5A, 0x5A, tenths(18)),
        (0x20, 0x3C, 0x18, 0x18, tenths(18)),
    ];
    let devices = [
        atmega328p::device(),
        atmega168p::device(),
        atmega2560::device(),
        atmega32u4::device(),
        atmega16u2::device(),
    ];
    for device in devices {
        for (eecr, old, data, expected, time) in cases {
            let name = format!("{}: EECR {eecr:#04x}, {data:#04x} over {old:#04x}", device.name);
            let mut mcu = writes(device, eecr, old, data);
            while mcu.cycles() < time {
                mcu.step().unwrap();
            }
            assert_eq!(mcu.eeprom().contents()[0x105], old, "{name}: before the end");
            let cycles = run_to_halt(&mut mcu);
            assert!((time..time + 30).contains(&cycles), "{name}: {cycles}");
            assert_eq!(mcu.eeprom().contents()[0x105], expected, "{name}");
            let others = mcu.eeprom().contents().iter().enumerate().filter(|&(at, _)| at != 0x105);
            assert!(others.into_iter().all(|(_, &byte)| byte == 0xFF), "{name}");
        }
    }
}

/// DS40002061B section 8.6.3: "The calibrated Oscillator is used to time the
/// EEPROM accesses", so a slower system clock takes fewer cycles.
#[test]
fn a_write_takes_as_long_on_a_slower_clock() {
    let mut mcu = load_elf_for(crystal(4_000_000), WRITE);
    (mcu.cpu.r[17], mcu.cpu.r[18]) = (0, 0x5A);
    let cycles = run_to_halt(&mut mcu);
    assert!((tenths(34) / 4..tenths(34) / 4 + 30).contains(&cycles), "{cycles}");
}

/// DS40002061B section 8.6.3: "When EEPE has been set, the CPU is halted for
/// two cycles before the next instruction is executed."
#[test]
fn a_write_halts_the_cpu_for_two_cycles() {
    let mut mcu = writes(atmega328p::device(), 0, 0xFF, 0x5A);
    for _ in 0..7 {
        mcu.step().unwrap();
    }
    let before = mcu.cycles();
    mcu.step().unwrap();
    assert_eq!(mcu.cycles() - before, 2 + 2, "SBI");
}

/// DS40002061B section 8.6.3: "When EEMPE is set, setting EEPE within four
/// clock cycles will write data to the EEPROM", and "hardware clears the bit to
/// zero after four clock cycles". Microchip's core takes the fourth too.
#[test]
fn eepe_starts_a_write_within_four_cycles_of_eempe() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0
            out EEARH, r16
            out EEARL, r16
            ldi r17, 1 << EEMPE
            ldi r18, 1 << EEPE
            out EECR, r17
            nop
            nop
            nop
            nop
            in r2, EECR
            out EECR, r17
            nop
            nop
            nop
            in r3, EECR
            out EECR, r18           ; in the fifth cycle
            in r4, EECR
            out EECR, r17
            nop
            nop
            nop
            out EECR, r18           ; in the fourth
            in r5, EECR
        done:
            rjmp done
        "
    ));
    mcu.run(100).unwrap();
    assert_eq!(mcu.cpu.r[2..6], [0, EEMPE, 0, EEPE]);
}

/// Step 5 of the procedure in DS40002061B section 8.6.3: "Write a logical one
/// to the EEMPE bit while writing a zero to EEPE". Microchip's core does not
/// set EEMPE otherwise. "If EEMPE is zero, setting EEPE will have no effect."
#[test]
fn eempe_written_along_with_eepe_starts_no_write() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 0
            out EEARH, r16
            out EEARL, r16
            ldi r17, (1 << EEMPE) | (1 << EEPE)
            out EECR, r17
            out EECR, r17
            in r2, EECR
        done:
            rjmp done
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[2], 0);
}

/// DS40002061B section 8.6.3: during a write it is not possible "to change the
/// EEAR Register", and "any write to EEPMn will be ignored".
#[test]
fn eear_and_eepm_keep_what_they_have_during_a_write() {
    let mut mcu = load_elf(avr_asm!(
        "
            ldi r16, 1
            out EEARH, r16
            ldi r16, 5
            out EEARL, r16
            sbi EECR, EEMPE
            sbi EECR, EEPE
            ldi r16, 0x77
            out EEARH, r16
            out EEARL, r16
            ldi r16, (1 << EEPM0) | (1 << EERIE)
            out EECR, r16
            in r2, EEARH
            in r3, EEARL
            in r4, EECR
        done:
            rjmp done
        "
    ));
    mcu.run(100).unwrap();
    assert_eq!(mcu.cpu.r[2..5], [0x01, 0x05, EEPE | EERIE]);
}

/// Three writes of EECR, r17 to r19, and one of EEDR.
const ACCESSES: &[u8] = avr_asm!(
    "
        ldi r16, 0
        out EEARH, r16
        out EEARL, r16
        ldi r16, 0x5A
        out EEDR, r16
        out EECR, r17
        out EECR, r18
        out EECR, r19
        out EEDR, r16
    done:
        rjmp done
    "
);

/// What DS40002061B section 8.6.3 does not say the outcome of faults: a write
/// in the mode "Reserved for future use", and one along with a read.
#[test]
fn what_the_datasheet_does_not_say_of_writes_faults() {
    let cases = [
        ([0x34, 0x32, 0x30], "an EEPROM write with the reserved mode of EEPM"),
        ([0x04, 0x03, 0x00], "an EEPROM read and write at once"),
    ];
    for (eecr, what) in cases {
        let mut mcu = load_elf(ACCESSES);
        mcu.eeprom_mut().contents_mut()[0] = 0x3C;
        mcu.cpu.r[17..20].copy_from_slice(&eecr);
        let fault = in_peripheral("EEPROM", PeripheralFault::Undefined { what });
        assert_eq!(mcu.run(100), Err(in_atmega328p(fault)), "{eecr:02x?}");
    }
}

/// Start to erase and write 0x5A over 0x3C at 0x105, write r17 and r18 to EECR,
/// keep EEDR in r2, write r19 to EEDR, keep EEDR in r3, and wait until EEPE is
/// clear.
const DURING_A_WRITE: &[u8] = avr_asm!(
    "
        ldi r16, hi8(0x105)
        out EEARH, r16
        ldi r16, lo8(0x105)
        out EEARL, r16
        ldi r16, 0x5A
        out EEDR, r16
        ldi r16, 0
        out EECR, r16
        sbi EECR, EEMPE
        sbi EECR, EEPE
        out EECR, r17
        out EECR, r18
        in r2, EEDR
        out EEDR, r19
        in r3, EEDR
    wait:
        sbic EECR, EEPE
        rjmp wait
    done:
        rjmp done
    "
);

/// A chip at 16 MHz with [`DURING_A_WRITE`], 0x3C at 0x105, and the writes of
/// `eecr` and `eedr`.
fn during_a_write(eecr: [u8; 2], eedr: u8) -> Standalone {
    let board = crystal_for(atmega2560::device(), 16_000_000).fuse("CKSEL", 0b1111);
    let mut mcu = load_elf_for(board.fuse("SUT", 0b11), DURING_A_WRITE);
    mcu.eeprom_mut().contents_mut()[0x105] = 0x3C;
    (mcu.cpu.r[17], mcu.cpu.r[18], mcu.cpu.r[19]) = (eecr[0], eecr[1], eedr);
    mcu
}

/// DS40002061B section 8.6.3: during a write "it is neither possible to read
/// the EEPROM". What a read does then it does not say. On an ATmega2560 on an
/// Elegoo Mega 2560 board (`tests/firmware/eeprom.c`) EEDR keeps what it holds.
#[test]
fn a_read_during_a_write_leaves_eedr_as_it_was() {
    let mut mcu = during_a_write([EERE, 0], 0x5A);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[2], 0x5A);
    assert_eq!(mcu.eeprom().contents()[0x105], 0x5A);
}

/// The datasheet does not say whether a write of EEDR during a write changes
/// the byte. On an ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/eeprom.c`) it does not. EEDR itself is "R/W" (DS40002061B
/// section 8.6.2), and takes what is written.
#[test]
fn a_write_of_eedr_during_a_write_leaves_the_byte_as_the_write_started() {
    let mut mcu = during_a_write([0, 0], 0xCC);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[3], 0xCC);
    assert_eq!(mcu.eeprom().contents()[0x105], 0x5A);
}

/// The datasheet does not say what another start does during a write. On an
/// ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/eeprom.c`) it does
/// nothing: the write ends when it would have.
#[test]
fn another_start_during_a_write_does_nothing() {
    let mut mcu = during_a_write([EEMPE, EEPE], 0x5A);
    let cycles = run_to_halt(&mut mcu);
    assert!((tenths(34)..tenths(34) + 30).contains(&cycles), "{cycles}");
    assert_eq!(mcu.eeprom().contents()[0x105], 0x5A);
}

/// The datasheet does not say what a write only gives that would set a clear
/// bit. On an ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/eeprom.c`) 0xF0 over 0x0F gives 0x00: it clears bits and
/// sets none.
#[test]
fn a_write_only_ands_the_byte_with_eedr() {
    let mut mcu = writes(atmega2560::device(), 0x20, 0x0F, 0xF0);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.eeprom().contents()[0x105], 0x00);
}

/// DS40002061B section 8.6.1: "A proper value must be written before the EEPROM
/// may be accessed."
#[test]
fn a_write_before_eear_is_written_faults() {
    let mut mcu = load_elf(avr_asm!(
        "
            sbi EECR, EEMPE
            sbi EECR, EEPE
        done:
            rjmp done
        "
    ));
    let what = "an EEPROM write before EEARL and EEARH were written";
    let fault = in_peripheral("EEPROM", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(100), Err(in_atmega328p(fault)));
}

/// Start a write in the mode of EECR = 0x10 with the first start of the
/// program. If EEPE is set as it starts, keep EECR in r20 and wait until it is
/// clear.
const WRITE_ONCE: &[u8] = avr_asm!(
    "
        in r20, EECR
        sbic EECR, EEPE
        rjmp wait
        ldi r16, 0
        out EEARH, r16
        out EEARL, r16
        ldi r16, 0x10
        out EECR, r16
        sbi EECR, EEMPE
        sbi EECR, EEPE
    spin:
        rjmp spin
    wait:
        sbic EECR, EEPE
        rjmp wait
        in r21, EECR
    done:
        rjmp done
    "
);

/// DS40002061B section 8.4.2: "If a reset occurs while a write operation is in
/// progress, the write operation will be completed provided that the power
/// supply voltage is sufficient." Section 8.6.3: "During reset, the EEPMn bits
/// will be reset to 0b00 unless the EEPROM is busy programming."
#[test]
fn a_write_goes_on_through_a_reset() {
    for cause in [Reset::External, Reset::BrownOut] {
        let mut mcu = load_elf(WRITE_ONCE);
        mcu.eeprom_mut().contents_mut()[0] = 0x3C;
        mcu.advance_to(Time::from_ms(1)).unwrap();
        mcu.reset(cause).unwrap();
        assert_eq!(mcu.eeprom().contents()[0], 0x3C);
        mcu.run(tenths(20)).unwrap();
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x12, 0x10));
        assert_eq!(mcu.eeprom().contents()[0], 0xFF);
    }
}

/// DS40002061B section 8.4.2 completes a write only "provided that the power
/// supply voltage is sufficient". What the byte holds otherwise it does not
/// say.
#[test]
fn a_loss_of_the_supply_during_a_write_faults() {
    let mut mcu = load_elf(WRITE_ONCE);
    mcu.set_volts(5.0);
    mcu.sim.allow(FindingKind::Unpowered);
    mcu.advance_to(Time::from_us(500)).unwrap();
    mcu.set_volts(0.0);
    let what = "a loss of the supply during an EEPROM write";
    let fault = in_atmega328p(in_peripheral("EEPROM", PeripheralFault::Undefined { what }));
    let ran = mcu.advance_to(Time::from_ms(10)).and_then(|_| {
        mcu.set_volts(5.0);
        mcu.advance_to(Time::from_ms(100))
    });
    assert_eq!(ran, Err(fault));
}

/// Start a write with EERIE set, and sleep in the mode of SMCR = r17. The
/// handler of the EEPROM Ready interrupt keeps EECR and disables it.
const SLEEP: &[u8] = avr_asm!(
    "
        jmp main
        .org 4 * EE_READY_vect_num, 0xff
        jmp ready
        .org _VECTORS_SIZE, 0xff
    main:
        ldi r16, 0
        out EEARH, r16
        out EEARL, r16
        sbi EECR, EEMPE
        sbi EECR, EEPE
        sbi EECR, EERIE
        out SMCR, r17
        sei
        sleep
    done:
        rjmp done
    ready:
        in r20, EECR
        inc r21
        cbi EECR, EERIE
        reti
    "
);

/// DS40002061B section 8.6.3: the interrupt "will not be generated during
/// EEPROM write". Table 10-1: "SPM/EEPROM Ready" wakes the chip from idle and
/// ADC noise reduction mode.
#[test]
fn the_ready_interrupt_comes_once_a_write_is_over_and_wakes_the_chip() {
    for smcr in [0b0001, 0b0011] {
        let mut mcu = load_elf(SLEEP);
        mcu.cpu.r[17] = smcr;
        let cycles = run_to_halt(&mut mcu);
        assert!((tenths(34)..tenths(34) + 60).contains(&cycles), "{smcr:#06b}: {cycles}");
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (EERIE, 1), "{smcr:#06b}");
        assert_eq!(mcu.eeprom().contents()[0], 0, "{smcr:#06b}");
    }
}

/// DS40002061B chapter 10 does not say what becomes of a write in the modes
/// that stop the main clock, here power-down.
#[test]
fn a_sleep_mode_that_stops_the_main_clock_during_a_write_faults() {
    let mut mcu = load_elf(SLEEP);
    mcu.cpu.r[17] = 0b0101;
    let what = "a sleep mode that stops the main clock during an EEPROM write";
    let fault = in_peripheral("EEPROM", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(1000), Err(in_atmega328p(fault)));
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
    let mut mcu = crystal(16_000_000).build().unwrap();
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
    Box::leak(Box::new(Device::new(&chip, atmega328p::PART).unwrap()))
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
