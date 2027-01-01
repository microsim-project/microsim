//! The ATtiny817's parts, and what it has less of than the ATtiny1617. The
//! test bench writes the registers, as the program would. Section numbers are
//! DS40002288A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::param::Param;
use microsim_core::sim::net::Drive::{High, Low};

use super::*;
use crate::xt::testing::{Bench, assert_fault};

const VREF_CTRLA: u32 = 0xA0;
const VREF_CTRLB: u32 = 0xA1;
const VREF_CTRLC: u32 = 0xA2;
const ASYNCCH0: u32 = 0x182;
const ASYNCCH1: u32 = 0x183;
const ASYNCCH2: u32 = 0x184;
const ASYNCCH3: u32 = 0x185;
const SYNCCH0: u32 = 0x18A;
const SYNCCH1: u32 = 0x18B;
const ASYNCUSER10: u32 = 0x19C;
const SYNCUSER0: u32 = 0x1A2;
const CCL_LUT0CTRLB: u32 = 0x1C6;
const PORTMUX_CTRLC: u32 = 0x202;
const PORTMUX_CTRLD: u32 = 0x203;
const ADC0_CTRLA: u32 = 0x600;
const ADC0_CTRLC: u32 = 0x602;
const ADC0_COMMAND: u32 = 0x608;
const AC0_CTRLA: u32 = 0x670;
const AC0_MUXCTRLA: u32 = 0x672;
const AC0_STATUS: u32 = 0x677;
const DAC0_CTRLA: u32 = 0x680;
const DAC0_DATA: u32 = 0x681;

/// `rjmp .-2`.
const IDLE: &[u8] = avr_asm!(mcu = "attiny817", "rjmp .-2");

fn config() -> Config {
    Config::new(device()).params(Param::Typical).skip_start_up()
}

fn bench(elf: &[u8]) -> Bench {
    Bench::with(config(), elf)
}

/// Section 38.1. Table 5-1: it has PB0 to PB7 and PC0 to PC5.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny817-MN", "ATtiny817-MF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB7", "PC5"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny817-SN").is_err());
}

/// Tables 6-1 to 6-3: 8 KB of flash, 512 bytes of SRAM from 0x3E00 and 128 of
/// EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny817",
        "
            ldi r16, 0x12
            sts 0x3E00, r16
            lds r17, 0x3E00
            lds r18, 0x147F
            lds r19, 0x9FFF
            rjmp .-2
        "
    );
    let mut mcu = bench(program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny817", "lds r16, 0x3DFF"),
        avr_asm!(mcu = "attiny817", "lds r16, 0x1480"),
        avr_asm!(mcu = "attiny817", "lds r16, 0xA000"),
    ] {
        assert!(matches!(bench(load).fault(), ComponentFault::BadDataAddress { .. }));
    }
}

/// Table 7-2: a vector is one word, and that of RTC_CNT is word 6. DS40002198B
/// table 7-3: the chip has neither JMP nor CALL.
#[test]
fn the_vectors_are_one_word_each() {
    let program = avr_asm!(
        mcu = "attiny817",
        "
            rjmp 1f
        .org 2 * 6
            rjmp 2f
        1:
            ldi r16, 1
            sts 0x142, r16      ; RTC.INTCTRL: OVF
            sts 0x14A, r16      ; RTC.PERL
            sts 0x14B, r1
            sts 0x140, r16      ; RTC.CTRLA: RTCEN
            sei
            rjmp .-2
        2:
            inc r20
            cli
            rjmp .-2
        "
    );
    let mut mcu = bench(program);
    mcu.cpu.cpu.r[20] = 0;
    mcu.cpu.cpu.r[1] = 0;
    mcu.run_for(20_000);
    assert_eq!(mcu.r(20), 1);
}

/// DS40002198B table 7-3.
#[test]
fn jmp_and_call_are_no_instructions() {
    for program in [
        avr_asm!(mcu = "attiny817", ".word 0x940C, 0"),
        avr_asm!(mcu = "attiny817", ".word 0x940E, 0"),
    ] {
        let fault = bench(program).fault();
        assert!(matches!(fault, ComponentFault::InvalidOpcode { .. }), "{fault:?}");
    }
}

/// Sections 14.4, 18.4 and 7.1: there is no register for a second ADC, DAC or
/// TCB.
#[test]
fn a_register_that_only_larger_chips_have_faults() {
    for addr in [VREF_CTRLC, 0xA3, 0x19D, 0x19E, 0x640, 0x688, 0x6A0, 0xA50] {
        let fault = bench(IDLE).put(addr, 0).unwrap_err();
        assert_eq!(fault, ComponentFault::BadDataAddress { addr });
    }
    let mut mcu = bench(IDLE);
    for addr in [VREF_CTRLB, ASYNCUSER10, SYNCUSER0] {
        mcu.put(addr, 1).unwrap();
        assert_eq!(mcu.get(addr), 1);
    }
}

/// Sections 15.3.3, 15.3.4, 18.5.1 and 18.5.2.
#[test]
fn the_registers_keep_the_bits_that_they_have() {
    let mut mcu = bench(IDLE);
    for (register, value, kept) in [
        (PORTMUX_CTRLC, 0xFF, 0x3F),
        (PORTMUX_CTRLD, 0xFF, 0x01),
        (VREF_CTRLA, 0xCB, 0x43),
        (VREF_CTRLB, 0xFF, 0x03),
    ] {
        mcu.put(register, value).unwrap();
        assert_eq!(mcu.get(register), kept, "{register:#x}");
    }
}

/// Sections 14.5.3 and 14.5.4: the settings of the ATtiny1617 for AC1, AC2 and
/// TCB1 are reserved.
#[test]
fn an_event_of_a_peripheral_that_the_chip_does_not_have_faults() {
    for (channel, generator) in [
        (ASYNCCH0, 0x13),
        (ASYNCCH0, 0x14),
        (ASYNCCH1, 0x12),
        (ASYNCCH2, 0x11),
        (ASYNCCH3, 0x13),
        (SYNCCH0, 0x15),
        (SYNCCH1, 0x10),
    ] {
        let fault = bench(IDLE).put(channel, generator).unwrap_err();
        assert_fault(&fault, "EVSYS", "the event of a peripheral that the chip does not have");
    }
    let fault = bench(IDLE).put(ASYNCCH0, 0x12).unwrap_err();
    assert_fault(&fault, "EVSYS", "the event of UPDI");
}

/// Sections 28.5.4 and 28.5.5: 0xC to 0xE, which are AC1, TCB1 and AC2 on the
/// ATtiny1617, are reserved.
#[test]
fn an_output_of_a_peripheral_that_the_chip_does_not_have_is_no_input_of_a_lut() {
    for insel in [0xC, 0xD, 0xE] {
        let fault = bench(IDLE).put(CCL_LUT0CTRLB, insel).unwrap_err();
        assert_fault(&fault, "CCL", "a reserved input of a LUT");
    }
    bench(IDLE).put(CCL_LUT0CTRLB, 0x6).unwrap();
}

/// DS80000934B section 3.2.1: the chip does "not have a VREFA pin".
#[test]
fn the_adc_has_no_external_reference() {
    let mut mcu = bench(IDLE);
    mcu.put(ADC0_CTRLC, 0x21).unwrap();
    mcu.put(ADC0_CTRLA, 1).unwrap();
    let fault = match mcu.put(ADC0_COMMAND, 1) {
        Err(fault) => fault,
        Ok(()) => mcu.fault(),
    };
    assert_fault(&fault, "ADC0", "VREFA");
}

/// Table 5-1: AC0 has the positive inputs PA7 and PB5. Here the negative one is
/// DAC0, at half of its reference of 0.55 V, which both share.
#[test]
fn the_comparator_has_its_pins_and_the_dac() {
    let mut mcu = bench(IDLE);
    mcu.pin("PA7", High);
    mcu.pin("PB5", Low);
    mcu.put(DAC0_DATA, 0x80).unwrap();
    mcu.put(DAC0_CTRLA, 0x01).unwrap();
    mcu.run_for(1000);
    mcu.put(AC0_MUXCTRLA, 0x03).unwrap();
    mcu.put(AC0_CTRLA, 0x01).unwrap();
    mcu.run_for(1000);
    assert_eq!(mcu.get(AC0_STATUS) & 0x10, 0x10);
    mcu.put(AC0_MUXCTRLA, 0x0B).unwrap();
    mcu.run_for(1000);
    assert_eq!(mcu.get(AC0_STATUS) & 0x10, 0);
}

/// Table 9-1: BOOTEND at 0 makes all of flash the boot section, whatever APPEND
/// is. Note 2 to section 9.3.1.1: a setting past the flash is ignored.
#[test]
fn any_setting_of_the_flash_sections_runs() {
    for (bootend, append) in [(0, 8), (4, 2), (4, 0x21), (0x21, 0), (0x20, 0)] {
        let config = config().fuse("BOOTEND", bootend).fuse("APPEND", append);
        Bench::with(config, IDLE).halt();
    }
}
