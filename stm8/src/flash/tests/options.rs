//! The option bytes: programming them, and what the FLASH loads from them
//! at reset.

use microsim_asm::stm8_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, PeripheralFault};

use super::{
    DUL, EOP, FPR, HVOFF, IAPSR, NFPR, PUL, TPROG, WR_PG_DIS, about, chip_of, marks, read, run,
};
use crate::chip::Standalone;
use crate::halt::tests::{in_chip, named, of_u1};
use crate::{Description, stm8s103, stm8s105, stm8s207};

/// UBC and NUBC, OPT1 and NOPT1. DS6120 rev 15 table 11.
const UBC: u32 = 0x4801;
const NUBC: u32 = 0x4802;

/// OPT3 and NOPT3. DS6120 rev 15 table 11, DS5839 rev 13 table 12.
const OPT3: u32 = 0x4805;
const NOPT3: u32 = 0x4806;

/// A chip of `device` running `hex`, with the option bytes `options`, each
/// with its address, as a programmer writes them.
fn chip_with_options(device: &'static Description, hex: &str, options: &[(u32, u8)]) -> Standalone {
    let mut mcu = chip_of(device, hex);
    for &(addr, value) in options {
        mcu.write(addr, Size::Byte, value.into()).unwrap();
    }
    mcu
}

/// Unlocks the data EEPROM, sets OPT in FLASH_CR2 and clears NOPT in
/// FLASH_NCR2, marks a moment, writes 0x02 to UBC, marks one, writes 0xFD
/// to NUBC, marks one, and keeps FLASH_FPR at 0x0000.
const PROGRAM_UBC: &str = stm8_asm!(
    "
        mov 0x5011, #0x08
        mov 0x5012, #0x08
        mov 0x5064, #0xAE
        mov 0x5064, #0x56
        mov 0x505B, #0x80   ; FLASH_CR2: OPT
        mov 0x505C, #0x7F   ; FLASH_NCR2: NOPT clear
        bset 0x500F, #3
        mov 0x4801, #0x02
        bres 0x500F, #3
        mov 0x4802, #0xFD
        bset 0x500F, #3
        mov 0x0000, 0x505D
    loop:
        jra loop
    "
);

/// RM0016 rev 14 section 4.5.3: with OPT set in FLASH_CR2, NOPT clear in
/// FLASH_NCR2 and the data EEPROM unlocked, the option bytes can be
/// written, and section 4.6.5: "Option byte programming is very similar to
/// data EEPROM byte programming", here without read-while-write, so the
/// core stops. Each byte takes tprog. FLASH_FPR keeps what it loaded at
/// reset (section 4.8.4).
#[test]
fn an_option_byte_is_programmed_with_opt_and_dul() {
    let mut mcu = chip_of(stm8s103::device(), PROGRAM_UBC);
    run(&mut mcu, Time::from_ms(14));
    let marks = marks(&mcu);
    assert_eq!(marks.len(), 3, "{marks:?}");
    assert!(about(marks[1], TPROG) && about(marks[2], TPROG), "{marks:?}");
    assert_eq!((mcu.mem.peek(UBC), mcu.mem.peek(NUBC)), (Some(0x02), Some(0xFD)));
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | DUL | EOP);
    assert_eq!(mcu.mem.peek(0x0000), Some(0x00), "FLASH_FPR as loaded at reset");
}

/// RM0016 rev 14 table 6, note 5: "The option bytes are write protected
/// (locked) until the correct MASS key is written in the FLASH_DUKR (with
/// OPT set to 1)." A write to them then sets WR_PG_DIS and changes nothing,
/// as one to a protected page does (section 4.6.2).
#[test]
fn a_write_to_the_locked_option_bytes_sets_wr_pg_dis() {
    let mut mcu = chip_of(
        stm8s103::device(),
        stm8_asm!(
            "
            mov 0x505B, #0x80
            mov 0x505C, #0x7F
            mov 0x4801, #0x02
            jra .
            "
        ),
    );
    run(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.mem.peek(UBC), Some(0x00));
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | WR_PG_DIS);
}

/// RM0016 rev 14 section 4.4.6: the option bytes can be modified "with OPT
/// bit of the FLASH_CR2 register set to 1 and the NOPT bit of the
/// FLASH_NCR2 register set to 0". It does not say what a write without
/// them does, nor one to the flash or the data EEPROM with them. Section
/// 4.6.5 has the option bytes programmed a byte at a time. The datasheets
/// leave ROP to SWIM: DS6120 rev 15 section 8, "except the ROP option that
/// can only be modified in ICP mode (via SWIM)".
#[test]
fn option_bytes_written_other_than_as_documented_fault() {
    let unmodelled = |what| Err(named("FLASH", PeripheralFault::Unmodelled { what }));
    for (program, fault) in [
        (
            stm8_asm!("mov 0x5064, #0xAE\n mov 0x5064, #0x56\n mov 0x4801, #0x02\n jra ."),
            unmodelled("a write to the option bytes without OPT in FLASH_CR2"),
        ),
        (
            stm8_asm!(
                "
                mov 0x5064, #0xAE
                mov 0x5064, #0x56
                mov 0x505B, #0xC0   ; OPT and WPRG
                mov 0x505C, #0x3F
                mov 0x4801, #0x02
                jra .
                "
            ),
            unmodelled("programming the option bytes other than a byte at a time"),
        ),
        (
            stm8_asm!(
                "
                mov 0x5064, #0xAE
                mov 0x5064, #0x56
                mov 0x505B, #0x80
                mov 0x505C, #0x7F
                mov 0x4800, #0xAA
                jra .
                "
            ),
            unmodelled("a write to ROP by the program, which the datasheets leave to SWIM"),
        ),
        (
            stm8_asm!(
                "
                mov 0x5064, #0xAE
                mov 0x5064, #0x56
                mov 0x505B, #0x80
                mov 0x505C, #0x7F
                mov 0x4000, #0x55
                jra .
                "
            ),
            unmodelled("a write to the flash or the data EEPROM with OPT in FLASH_CR2"),
        ),
    ] {
        let mut mcu = chip_of(stm8s103::device(), program);
        assert_eq!(mcu.advance_to(Time::from_ms(1)).map_err(of_u1), fault);
    }
}

/// RM0016 rev 14 section 4.8.4: FLASH_FPR is "loaded at startup with the
/// content of the UBC option byte", and section 4.8.5: FLASH_NFPR reflects
/// NUBC, from the first instruction.
#[test]
fn fpr_and_nfpr_hold_ubc_and_nubc_from_reset() {
    let program = stm8_asm!("mov 0x0000, 0x505D\n mov 0x0001, 0x505E\n jra .");
    let mut mcu = chip_with_options(stm8s103::device(), program, &[(UBC, 0x05), (NUBC, 0xFA)]);
    run(&mut mcu, Time::from_ms(1));
    assert_eq!((mcu.mem.peek(0x0000), mcu.mem.peek(0x0001)), (Some(0x05), Some(0xFA)));
    assert_eq!((read(&mut mcu, FPR), read(&mut mcu, NFPR)), (0x05, 0xFA));
}

/// RM0016 rev 14 section 4.4.3: the user boot code area "is always write
/// protected and the write protection cannot be unlocked using the MASS
/// keys". On a low density chip it is the first UBC pages of 64 bytes
/// (figure 9, and DS6120 rev 15 table 12), so with 0x02 up to 0x807F. A
/// write there sets WR_PG_DIS, as to a protected page (section 4.6.2).
#[test]
fn the_user_boot_code_area_is_write_protected() {
    // Unlocks the program memory, writes 0x55 to 0x807F, keeps FLASH_IAPSR
    // at 0x0000, writes 0x66 to 0x8080, and keeps FLASH_IAPSR at 0x0001.
    let program = stm8_asm!(
        "
        mov 0x5062, #0x56
        mov 0x5062, #0xAE
        mov 0x807F, #0x55
        mov 0x0000, 0x505F
        mov 0x8080, #0x66
        mov 0x0001, 0x505F
        jra .
        "
    );
    let mut mcu = chip_with_options(stm8s103::device(), program, &[(UBC, 0x02), (NUBC, 0xFD)]);
    run(&mut mcu, Time::from_ms(10));
    assert_eq!((mcu.mem.peek(0x807F), mcu.mem.peek(0x8080)), (Some(0x00), Some(0x66)));
    let iapsr = |addr| mcu.mem.peek(addr).map(u32::from);
    assert_eq!(iapsr(0x0000), Some(HVOFF | PUL | WR_PG_DIS));
    assert_eq!(iapsr(0x0001), Some(HVOFF | PUL | EOP));
}

/// RM0016 rev 14 figure 10: on a medium density chip the user boot code
/// area has UBC + 2 pages, and a page is four blocks of 128 bytes (section
/// 4.4.1). DS5855 rev 16 table 12: "0x03: Page 0 to 4 defined as UBC", up
/// to 0x89FF.
#[test]
fn the_stm8s105s_user_boot_code_area_counts_pages_of_512_bytes() {
    // As for the STM8S103, at 0x89FF and 0x8A00.
    let program = stm8_asm!(
        "
        mov 0x5062, #0x56
        mov 0x5062, #0xAE
        mov 0x89FF, #0x55
        mov 0x0000, 0x505F
        mov 0x8A00, #0x66
        mov 0x0001, 0x505F
        jra .
        "
    );
    let mut mcu = chip_with_options(stm8s105::device(), program, &[(UBC, 0x03), (NUBC, 0xFC)]);
    run(&mut mcu, Time::from_ms(10));
    assert_eq!((mcu.mem.peek(0x89FF), mcu.mem.peek(0x8A00)), (Some(0x00), Some(0x66)));
    assert_eq!(mcu.mem.peek(0x0000).map(u32::from), Some(HVOFF | PUL | WR_PG_DIS));
}

/// RM0016 rev 14 section 8.3.6: complementary values that do not match
/// cause an EMC reset, which is not modelled. DS5855 rev 16 table 12
/// reserves UBC past 0x3E. An option byte from OPT4 on other than as
/// shipped faults too, as what it selects is not modelled, such as
/// CKAWUSEL in OPT4 (DS6120 rev 15 table 12).
#[test]
fn option_bytes_the_model_does_not_cover_fault_at_reset() {
    let flash = |fault| Err(ComponentFault::Peripheral { peripheral: "FLASH".into(), fault });
    let unmodelled = |what| flash(PeripheralFault::Unmodelled { what });
    let program = stm8_asm!("jra .");
    for (device, options, fault) in [
        (
            stm8s103::device(),
            [(UBC, 0x02), (NUBC, 0xFF)],
            unmodelled(
                "an option byte and its complement not complementary, which RM0016 rev 14 \
                 section 8.3.6 says causes an EMC reset",
            ),
        ),
        (
            stm8s105::device(),
            [(UBC, 0x3F), (NUBC, 0xC0)],
            flash(PeripheralFault::Undefined {
                what: "a value of UBC that the datasheet reserves",
            }),
        ),
        (
            stm8s103::device(),
            [(0x4807, 0x04), (0x4808, 0xFB)],
            unmodelled("OPT4 or NOPT4 other than as shipped, but for EXTCLK"),
        ),
        (
            stm8s105::device(),
            [(0x487E, 0x55), (0x487F, 0xAA)],
            unmodelled("the bootloader, which OPTBL and NOPTBL other than as shipped can enable"),
        ),
    ] {
        let mut mcu = chip_with_options(device, program, &options);
        assert_eq!(mcu.advance_to(Time::from_ms(1)).map_err(of_u1), fault);
    }
}

/// DS6120 rev 15 table 12: OPT3 holds HSITRIM, LSI_EN, IWDG_HW, WWDG_HW and
/// WWDG_HALT, and NOPT3 their complements. What LSI_EN and HSITRIM select,
/// the LSI as the master clock and trimming the HSI with 4 bits, faults
/// whatever they are, and WWDG_HALT acts only on HALT, so the program runs
/// with them set. OPT0, ROP, keeps SWIM out and not the program (RM0016 rev
/// 14 section 4.5.1), and OPT2 holds the AFR bits (see [`crate::remap`]).
#[test]
fn opt0_to_opt3_load_with_any_documented_value() {
    let program = stm8_asm!("jra .");
    let options = [(0x4800, 0xAA), (OPT3, 0x19), (NOPT3, 0xE6)];
    let mut mcu = chip_with_options(stm8s103::device(), program, &options);
    run(&mut mcu, Time::from_ms(1));
}

/// DS6120 rev 15 table 11 gives OPT3 bits 4:0, and DS5839 rev 13 table 12
/// bits 3:0, as the STM8S207 has no HSITRIM: the others are reserved. RM0016
/// rev 14 section 8.3.6: OPT3 and NOPT3 not complementary cause an EMC
/// reset, which is not modelled.
#[test]
fn opt3_with_a_reserved_bit_or_not_complementary_faults() {
    let reserved = Err(named(
        "FLASH",
        PeripheralFault::Undefined { what: "an option bit that the datasheet reserves" },
    ));
    let complement = Err(ComponentFault::Peripheral {
        peripheral: "FLASH".into(),
        fault: PeripheralFault::Unmodelled {
            what: "an option byte and its complement not complementary, which RM0016 rev 14 \
                   section 8.3.6 says causes an EMC reset",
        },
    });
    let program = stm8_asm!("jra .");
    for (device, options, fault) in [
        (stm8s103::device(), [(OPT3, 0x20), (NOPT3, 0xDF)], reserved.clone()),
        (stm8s207::device(), [(OPT3, 0x10), (NOPT3, 0xEF)], reserved),
        (stm8s103::device(), [(OPT3, 0x04), (NOPT3, 0xFF)], complement),
    ] {
        let mut mcu = chip_with_options(device, program, &options);
        assert_eq!(mcu.advance_to(Time::from_ms(1)).map_err(of_u1), fault);
    }
}

/// Unless FLASH_FPR is 0x02, unlocks the data EEPROM, writes UBC 0x02 and
/// NUBC 0xFD, each once EOP says the last is done, and resets the chip with
/// an illegal opcode. If it is, drives PD3 high.
const UBC_AND_RESET: &str = stm8_asm!(
    "
        ld a, 0x505D
        cp a, #0x02
        jreq loaded
        mov 0x5064, #0xAE
        mov 0x5064, #0x56
        mov 0x505B, #0x80
        mov 0x505C, #0x7F
        mov 0x4801, #0x02
    first:
        btjf 0x505F, #2, first
        mov 0x4802, #0xFD
    second:
        btjf 0x505F, #2, second
        .db 0x75            ; illegal: resets the chip
    loaded:
        mov 0x5011, #0x08
        mov 0x5012, #0x08
        bset 0x500F, #3
    loop:
        jra loop
    "
);

/// RM0016 rev 14 section 4.8.4: FLASH_FPR is loaded from UBC "at startup",
/// so an option byte the firmware programs takes effect at the next reset.
/// Programming runs on while the core does, with read-while-write (section
/// 4.6.5), on the STM8S105 (DS5855 rev 16 section 4.5).
#[test]
fn firmware_programs_ubc_which_takes_effect_after_a_reset() {
    let mut mcu = chip_of(stm8s105::device(), UBC_AND_RESET);
    run(&mut mcu, Time::from_ms(14));
    assert_eq!(mcu.nets().level(mcu.pin("PD3").unwrap()), Level::High);
    assert_eq!((read(&mut mcu, FPR), read(&mut mcu, NFPR)), (0x02, 0xFD));
}

/// RM0016 rev 14 section 4.4.1: the option bytes are a block of the data
/// EEPROM's array, which the core cannot read while a memory is programmed
/// (section 4.6.1). Not settled: the manual says nothing of reading it
/// while the data EEPROM is programmed with read-while-write.
#[test]
fn an_option_byte_cannot_be_read_while_one_is_programmed() {
    let mut mcu = chip_of(
        stm8s105::device(),
        stm8_asm!(
            "
            mov 0x5064, #0xAE
            mov 0x5064, #0x56
            mov 0x505B, #0x80
            mov 0x505C, #0x7F
            mov 0x4801, #0x02
            ld a, 0x4803
            jra .
            "
        ),
    );
    let what = "a read of the data EEPROM or the option bytes while a memory is being programmed";
    let fault = ComponentFault::Unmodelled { what };
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Err(in_chip(stm8s105::PART, fault)));
}
