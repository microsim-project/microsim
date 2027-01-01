//! The ATtiny807's parts, and what the chips of the 0-series have less of than
//! the ATtiny817. The test bench writes the registers, as the program would.
//! Section numbers are DS40002312A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::param::Param;
use microsim_core::sim::net::Drive::{High, Low};

use super::*;
use crate::xt::testing::{Bench, assert_fault};

const CLKCTRL_MCLKCTRLA: u32 = 0x60;
const VREF_CTRLA: u32 = 0xA0;
const VREF_CTRLB: u32 = 0xA1;
const RTC_CLKSEL: u32 = 0x147;
const ASYNCSTROBE: u32 = 0x180;
const ASYNCCH0: u32 = 0x182;
const ASYNCCH1: u32 = 0x183;
const SYNCCH0: u32 = 0x18A;
const ASYNCUSER0: u32 = 0x192;
const ASYNCUSER6: u32 = 0x198;
const ASYNCUSER7: u32 = 0x199;
const ASYNCUSER10: u32 = 0x19C;
const SYNCUSER0: u32 = 0x1A2;
const SYNCUSER1: u32 = 0x1A3;
const CCL_LUT0CTRLB: u32 = 0x1C6;
const PORTMUX_CTRLA: u32 = 0x200;
const PORTMUX_CTRLB: u32 = 0x201;
const PORTMUX_CTRLC: u32 = 0x202;
const PORTMUX_CTRLD: u32 = 0x203;
const PORTC_DIR: u32 = 0x440;
const ADC0_CTRLA: u32 = 0x600;
const ADC0_CTRLC: u32 = 0x602;
const ADC0_COMMAND: u32 = 0x608;
const AC0_CTRLA: u32 = 0x680;
const AC0_MUXCTRLA: u32 = 0x682;
const AC0_STATUS: u32 = 0x687;
const USART0_CTRLD: u32 = 0x80A;
const SYSCFG_REVID: u32 = 0xF01;

/// `rjmp .-2`.
const IDLE: &[u8] = avr_asm!(mcu = "attiny807", "rjmp .-2");

fn bench() -> Bench {
    Bench::with(Config::new(device()).params(Param::Typical).skip_start_up(), IDLE)
}

/// The fault of writing `value` to `addr`, or soon after it.
fn fault_of(mcu: &mut Bench, addr: u32, value: u8) -> ComponentFault {
    match mcu.put(addr, value) {
        Err(fault) => fault,
        Ok(()) => mcu.fault(),
    }
}

/// Section 35.1. Table 5-1: it has PB0 to PB7 and PC0 to PC5.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny807-MN", "ATtiny807-MF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB7", "PC5"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny807-SN").is_err());
}

/// Tables 6-1 to 6-3: 8 KB of flash, 512 bytes of SRAM from
/// 0x3E00 and 128 of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny807",
        "
            ldi r16, 0x12
            sts 0x3E00, r16
            lds r17, 0x3E00
            lds r18, 0x147F
            lds r19, 0x9FFF
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny807", "lds r16, 0x3DFF"),
        avr_asm!(mcu = "attiny807", "lds r16, 0x1480"),
        avr_asm!(mcu = "attiny807", "lds r16, 0xA000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}

/// Table 7-2: a vector is one word, and that of USART0_DRE is number 28. The
/// table gives 0x17 as its program address for the chips with 8 KB of flash.
/// The ATDF, Microchip's header and its simulator have the vector at the
/// number.
#[test]
fn the_vectors_go_by_their_numbers() {
    let program = avr_asm!(
        mcu = "attiny807",
        "
            rjmp 1f
        .org 2 * 28
            rjmp 2f
        1:
            clr r20
            ldi r16, 0x20
            sts 0x805, r16      ; USART0.CTRLA: DREIE
            sei
            rjmp .-2
        2:
            inc r20
            rjmp .-2
        "
    );
    let mut mcu = Bench::with(Config::new(device()).skip_start_up(), program);
    mcu.run_for(100);
    assert_eq!(mcu.r(20), 1);
}

/// DS80000951A chapter 1: revision A. Section 7.3.2.1: that reads as 0x00.
#[test]
fn the_silicon_is_revision_a() {
    assert_eq!(bench().get(SYSCFG_REVID), 0);
}

/// Sections 10.4, 14.4, 18.4 and 7.1: there is no register for a crystal, for
/// the other event channels and users, or for a TCD, a DAC or a second
/// comparator, ADC or TCB.
#[test]
fn a_register_that_only_the_1_series_has_faults() {
    for addr in [
        0x7C, 0xA2, 0xA3, 0x184, 0x185, 0x18B, 0x19D, 0x19E, 0x640, 0x670, 0x688, 0x6A0, 0xA50,
        0xA80,
    ] {
        let fault = bench().put(addr, 0).unwrap_err();
        assert_eq!(fault, ComponentFault::BadDataAddress { addr });
    }
}

/// Sections 15.3.2 to 15.3.4, 18.5.1, 18.5.2, 23.5.11 and 28.5.1. CTRLB has no
/// bit for the TWI, and the comparator none for a low-power mode.
#[test]
fn the_registers_keep_the_bits_that_they_have() {
    let mut mcu = bench();
    for (register, value, kept) in [
        (PORTMUX_CTRLB, 0xFF, 0x05),
        (PORTMUX_CTRLC, 0xFF, 0x3F),
        (PORTMUX_CTRLD, 0xFF, 0x01),
        (VREF_CTRLA, 0xCB, 0x43),
        (VREF_CTRLB, 0xFF, 0x03),
        (USART0_CTRLD, 0xFF, 0xC0),
        (AC0_CTRLA, 0x0E, 0x06),
    ] {
        mcu.put(register, value).unwrap();
        assert_eq!(mcu.get(register), kept, "{register:#x}");
    }
}

/// Sections 10.5.1 and 22.12.7: 0x2 is reserved, which is the crystal on the
/// 1-series.
#[test]
fn a_crystal_is_no_source_of_a_clock() {
    let fault = fault_of(&mut bench(), CLKCTRL_MCLKCTRLA, 2);
    assert_fault(&fault, "CLKCTRL", "a reserved source of the main clock");
    let fault = fault_of(&mut bench(), RTC_CLKSEL, 2);
    assert_fault(&fault, "RTC", "a reserved source of the RTC's clock");
}

/// Sections 14.5.3 and 14.5.4.
#[test]
fn an_event_of_a_peripheral_that_the_chip_does_not_have_faults() {
    for (channel, generator) in [
        (ASYNCCH0, 0x04),
        (ASYNCCH0, 0x07),
        (ASYNCCH0, 0x13),
        (ASYNCCH1, 0x05),
        (ASYNCCH1, 0x12),
        (SYNCCH0, 0x15),
    ] {
        let fault = bench().put(channel, generator).unwrap_err();
        assert_fault(&fault, "EVSYS", "the event of a peripheral that the chip does not have");
    }
    let fault = bench().put(ASYNCCH0, 0x12).unwrap_err();
    assert_fault(&fault, "EVSYS", "the event of UPDI");
}

/// Sections 14.5.5 and 14.5.6: the values of SYNCCH1, ASYNCCH2 and ASYNCCH3 are
/// not listed.
#[test]
fn a_user_can_only_have_a_channel_that_the_chip_has() {
    for (user, channel) in [
        (ASYNCUSER0, 2),
        (ASYNCUSER0, 5),
        (ASYNCUSER0, 6),
        (ASYNCUSER10, 5),
        (SYNCUSER0, 2),
        (SYNCUSER1, 2),
    ] {
        let fault = bench().put(user, channel).unwrap_err();
        assert_fault(&fault, "EVSYS", "a reserved event channel");
    }
    for (user, channel) in [(ASYNCUSER10, 1), (ASYNCUSER10, 3), (ASYNCUSER10, 4), (SYNCUSER0, 1)] {
        let mut mcu = bench();
        mcu.put(user, channel).unwrap();
        assert_eq!(mcu.get(user), channel);
    }
}

/// Section 14.5.5: ASYNCUSER6 and ASYNCUSER7, which are TCD0's on the 1-series,
/// are reserved.
#[test]
fn a_user_of_a_peripheral_that_the_chip_does_not_have_faults() {
    for user in [ASYNCUSER6, ASYNCUSER7] {
        let mut mcu = bench();
        mcu.put(user, 0).unwrap();
        let fault = mcu.put(user, 3).unwrap_err();
        assert_fault(&fault, "EVSYS", "a channel for a peripheral that the chip does not have");
    }
}

/// Sections 14.5.1, 14.5.3 and 14.5.5: EVOUT2, which is PC2, has the level of
/// PA4 by way of ASYNCCH0.
#[test]
fn an_event_goes_from_a_pin_to_an_output() {
    let mut mcu = bench();
    mcu.pin("PA4", Low);
    mcu.put(PORTC_DIR, 0x04).unwrap();
    mcu.put(PORTMUX_CTRLA, 0x04).unwrap();
    mcu.put(ASYNCCH0, 0x0E).unwrap();
    mcu.put(ASYNCUSER10, 3).unwrap();
    mcu.run_for(10);
    assert_eq!(mcu.level("PC2").bit(), Some(false));
    mcu.pin("PA4", High);
    mcu.run_for(10);
    assert_eq!(mcu.level("PC2").bit(), Some(true));
    // A strobe of a channel that the chip does not have reaches nothing.
    mcu.put(ASYNCSTROBE, 0xFC).unwrap();
    mcu.run_for(10);
    assert_eq!(mcu.edges("PC2").len(), 1);
}

/// Sections 27.5.4 and 27.5.5: 0x9, which is TCD0 on the 1-series, and 0xC to
/// 0xE are reserved.
#[test]
fn an_output_of_a_peripheral_that_the_chip_does_not_have_is_no_input_of_a_lut() {
    for insel in [0x9, 0xC, 0xD, 0xE] {
        let fault = bench().put(CCL_LUT0CTRLB, insel).unwrap_err();
        assert_fault(&fault, "CCL", "a reserved input of a LUT");
    }
    bench().put(CCL_LUT0CTRLB, 0x6).unwrap();
}

/// Table 5-1 has no VREFA.
#[test]
fn the_adc_has_no_external_reference() {
    let mut mcu = bench();
    mcu.put(ADC0_CTRLC, 0x21).unwrap();
    mcu.put(ADC0_CTRLA, 1).unwrap();
    assert_fault(&fault_of(&mut mcu, ADC0_COMMAND, 1), "ADC0", "VREFA");
}

/// Table 5-1: AC0 has the positive inputs PA7 and PB5. Here the negative one is
/// its reference of 0.55 V.
#[test]
fn the_comparator_has_its_pins_and_the_reference() {
    let mut mcu = bench();
    mcu.pin("PA7", High);
    mcu.pin("PB5", Low);
    mcu.put(AC0_MUXCTRLA, 0x02).unwrap();
    mcu.put(AC0_CTRLA, 0x01).unwrap();
    mcu.run_for(1000);
    assert_eq!(mcu.get(AC0_STATUS) & 0x10, 0x10);
    mcu.put(AC0_MUXCTRLA, 0x0A).unwrap();
    mcu.run_for(1000);
    assert_eq!(mcu.get(AC0_STATUS) & 0x10, 0);
}

/// Section 28.5.2: 0x3, which is the DAC on the 1-series, is not listed for
/// MUXNEG.
#[test]
fn the_comparator_has_no_dac() {
    let mut mcu = bench();
    mcu.pin("PA7", High);
    mcu.put(AC0_MUXCTRLA, 0x03).unwrap();
    let fault = fault_of(&mut mcu, AC0_CTRLA, 0x01);
    assert_fault(&fault, "AC0", "a DAC that the chip does not have");
}
