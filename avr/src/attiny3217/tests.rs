//! The ATtiny3217's parts, and what it has that the ATtiny1617 has not. The
//! test bench writes the registers, as the program would. Section numbers are
//! DS40002205A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::param::Param;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;

use super::*;
use crate::xt::testing::{Bench, assert_fault};

const FLASH_END: u16 = 0xFFFF;
const CTRLA: u32 = 0x1000;
const STATUS: u32 = 0x1002;
const INTFLAGS: u32 = 0x1004;
const USART0_CTRLD: u32 = 0x80A;

/// `rjmp .-2`.
const IDLE: &[u8] = avr_asm!(mcu = "attiny3217", "rjmp .-2");

fn config() -> Config {
    Config::new(device()).params(Param::Typical).skip_start_up()
}

/// Section 38.1. Table 5-1: it has PB0 to PB7 and PC0 to PC5.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny3217-MN", "ATtiny3217-MF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB7", "PC5"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny3217-SN").is_err());
}

/// Table 6-1: 32 KB of flash, which the data space has up to its last address.
/// The program jumps to the last word, whose RJMP wraps to the first.
#[test]
fn the_flash_goes_up_to_the_end_of_the_data_space() {
    let program = avr_asm!(
        mcu = "attiny3217",
        "
            lds r17, 0xFFFF
            inc r16
            sbrs r16, 1
            jmp 0x7FFE
            rjmp .-2
        .org 0x7FFE
            rjmp .
        "
    );
    let mut mcu = Bench::with(config(), program);
    mcu.cpu.cpu.r[16] = 0;
    mcu.halt();
    assert_eq!((mcu.r(16), mcu.r(17)), (2, 0xC0));
    assert_eq!(mcu.mem.peek(FLASH_END), Some(0xC0));
}

/// Tables 6-1 and 9-2: a page of flash has 128 bytes, of which ERWP writes all.
#[test]
fn a_page_of_flash_has_128_bytes() {
    let program = avr_asm!(
        mcu = "attiny3217",
        "
            ldi r16, 0x12
            sts 0xC080, r16
            ldi r16, 0x34
            sts 0xC0FF, r16
            ldi r17, 0x9D
            ldi r16, 3
            out 0x34, r17
            sts 0x1000, r16
            rjmp .-2
        .org 0x407E
            .byte 1, 2, 3
        "
    );
    let mut mcu = Bench::with(config().fuse("BOOTEND", 4), program);
    mcu.halt();
    let page: Vec<u8> = (0xC080..0xC100).map(|addr| mcu.mem.peek(addr).unwrap()).collect();
    let mut expected = [0xFF; 128];
    (expected[0], expected[127]) = (0x12, 0x34);
    assert_eq!(page, expected);
    assert_eq!([0xC07E, 0xC07F].map(|addr| mcu.mem.peek(addr)), [Some(1), Some(2)]);
}

/// Table 6-3: a page of the EEPROM has 64 bytes, and so has the user row, "one
/// extra page of EEPROM" (section 9.3.1.3). WP writes the bytes that were
/// stored to one.
#[test]
fn a_page_of_the_eeprom_and_the_user_row_have_64_bytes() {
    let program = avr_asm!(
        mcu = "attiny3217",
        "
            ldi r16, 0x12
            sts 0x1480, r16
            ldi r16, 0x34
            sts 0x14BF, r16
            ldi r17, 0x9D
            ldi r18, 1
            out 0x34, r17
            sts 0x1000, r18
        busy:
            lds r20, 0x1002
            sbrc r20, 1
            rjmp busy
            sts 0x1300, r17
            sts 0x133F, r16
            out 0x34, r17
            sts 0x1000, r18
            lds r20, 0x133F
            rjmp .-2
        "
    );
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    let bytes = [0x1480, 0x14A0, 0x14BF, 0x1300, 0x133F].map(|addr| mcu.mem.peek(addr).unwrap());
    assert_eq!(bytes, [0x12, 0xFF, 0x34, 0x9D, 0x34]);
}

// ---- TOUTDIS ----

/// The chip with TOUTDIS and RSTPINCFG, whose program does nothing.
fn blocking(toutdis: u8, rstpincfg: u8) -> Bench {
    Bench::with(config().fuse("TOUTDIS", toutdis).fuse("RSTPINCFG", rstpincfg), IDLE)
}

/// Section 6.10.4.5: with TOUTDIS at 0 and PA0 as GPIO or RESET, "the NVM write
/// block will last for 768 OSC32K cycles after POR", in which EEBUSY and FBUSY
/// read 1.
///
/// Section 9.3.2.5 has it the other way round, that writing TOUTDIS to 0
/// disables the time-out. The model follows the description of the fuse, which
/// has a table of its values.
// TODO: test on an ATtiny3217 which of the two it is.
#[test]
fn nvmctrl_is_busy_for_768_cycles_of_the_slow_oscillator_after_a_power_on_reset() {
    // 768 cycles of 32768 Hz.
    let over = Time::from_ps(23_437_500_000);
    for pin in [0, 2] {
        let mut mcu = blocking(0, pin);
        mcu.advance_to(over - Time::from_us(1)).unwrap();
        assert_eq!((mcu.get(STATUS), mcu.get(INTFLAGS)), (0b11, 0), "{pin}");
        mcu.advance_to(over + Time::from_us(1)).unwrap();
        assert_eq!((mcu.get(STATUS), mcu.get(INTFLAGS)), (0, 1), "{pin}");
    }
}

/// Section 6.10.4.5: TOUTDIS at 1 disables the block, and so does PA0 as the
/// UPDI pin. It comes after a power-on reset alone.
#[test]
fn nvmctrl_is_not_busy_with_toutdis_or_the_updi_pin_or_after_another_reset() {
    for (toutdis, pin) in [(1, 0), (1, 2), (0, 1), (1, 1)] {
        let mut mcu = blocking(toutdis, pin);
        mcu.run_for(10);
        assert_eq!(mcu.get(STATUS), 0, "{toutdis}, {pin}");
    }
    let mut mcu = blocking(0, 2);
    mcu.run_for(10);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    mcu.run_for(10);
    assert_eq!(mcu.get(STATUS), 0);
    assert_eq!(mcu.reset(Reset::PowerOn), Ok(()));
    mcu.run_for(10);
    assert_eq!(mcu.get(STATUS), 0b11);
}

/// Section 9.3.2.5: "EEBUSY and FBUSY must read '0' before the page buffer can
/// be filled, or NVM commands can be issued."
#[test]
fn a_store_or_a_command_while_writes_are_blocked_faults() {
    let store = avr_asm!(mcu = "attiny3217", "st Z, r16\n rjmp .-2");
    let config = || config().fuse("TOUTDIS", 0).fuse("RSTPINCFG", 2);
    for [low, high] in [[0x00, 0x14], [0x00, 0x13], [0x00, 0xC0]] {
        let mut mcu = Bench::with(config(), store);
        (mcu.cpu.cpu.r[30], mcu.cpu.cpu.r[31]) = (low, high);
        assert_fault(&mcu.fault(), "NVMCTRL", "blocks writes");
    }
    let clear = blocking(0, 2).put(CTRLA, 4);
    assert_fault(&clear.unwrap_err(), "NVMCTRL", "blocks writes");
    // A program that waits is let through.
    let program = avr_asm!(
        mcu = "attiny3217",
        "
        busy:
            lds r20, 0x1002
            andi r20, 3
            brne busy
            sts 0x1400, r20
            rjmp .-2
        "
    );
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert!(mcu.now() > Time::from_ms(23));
}

// ---- USART.CTRLD ----

/// Section 24.5.11: ABW is CTRLD's bits 7 and 6. The ATtiny1617 has no CTRLD.
///
/// Microchip's ATDF has no CTRLD for the ATtiny3217 either, and its simulator
/// reads 0 from it after a write. No test on hardware settles it.
#[test]
fn the_usart_has_the_window_of_the_auto_baud_modes() {
    let mut mcu = Bench::with(config(), IDLE);
    assert_eq!(mcu.get(USART0_CTRLD), 0);
    mcu.put(USART0_CTRLD, 0xFF).unwrap();
    assert_eq!(mcu.get(USART0_CTRLD), 0xC0);
    let without = Config::new(crate::attiny1617::device()).skip_start_up();
    let fault = Bench::with(without, IDLE).put(USART0_CTRLD, 0xC0);
    assert_eq!(fault, Err(ComponentFault::BadDataAddress { addr: USART0_CTRLD }));
}
