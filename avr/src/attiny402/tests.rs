//! The ATtiny402's parts and memories, and what it has on its 8 pins. The test
//! bench writes the registers, as the program would. Section numbers are
//! DS40002318A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::param::Param;

use super::*;
use crate::xt::testing::{Bench, assert_fault};

const ASYNCCH1: u32 = 0x183;
const SYNCCH0: u32 = 0x18A;
const CCL_CTRLA: u32 = 0x1C0;
const CCL_LUT0CTRLA: u32 = 0x1C5;
const CCL_TRUTH0: u32 = 0x1C8;
const CCL_LUT1CTRLA: u32 = 0x1C9;
const CCL_TRUTH1: u32 = 0x1CC;
const PORTMUX_CTRLB: u32 = 0x201;
const PORTMUX_CTRLC: u32 = 0x202;
const PORTA_DIR: u32 = 0x400;
const USART0_CTRLA: u32 = 0x805;
const USART0_CTRLB: u32 = 0x806;
const SPI0_CTRLA: u32 = 0x820;
const TCA0_CTRLB: u32 = 0xA01;
const TCA0_CTRLC: u32 = 0xA02;
const TCA0_CTRLD: u32 = 0xA03;

/// USART0.CTRLB.TXEN.
const TXEN: u8 = 0x40;

/// `rjmp .-2`.
const IDLE: &[u8] = avr_asm!(mcu = "attiny402", "rjmp .-2");

/// An idle chip after `writes`.
fn bench(writes: &[(u32, u8)]) -> Bench {
    let mut mcu = Bench::with(Config::new(device()).params(Param::Typical).skip_start_up(), IDLE);
    for &(addr, value) in writes {
        mcu.put(addr, value).unwrap();
    }
    mcu.run_for(4);
    mcu
}

/// The levels of `pins`, whether high.
fn levels<const N: usize>(mcu: &Bench, pins: [&str; N]) -> [bool; N] {
    pins.map(|pin| mcu.level(pin).bit().unwrap())
}

/// The fault of writing `value` to `addr`, or soon after it.
fn fault_of(mcu: &mut Bench, addr: u32, value: u8) -> ComponentFault {
    match mcu.put(addr, value) {
        Err(fault) => fault,
        Ok(()) => mcu.fault(),
    }
}

/// DS40002318A section 35.1. Table 5-2: it has PA0 to PA3, PA6 and PA7.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny402-SSN", "ATtiny402-SSF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA0", "PA3", "PA6", "PA7"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PA4", "PA5", "PB0", "PC0"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny402-MN").is_err());
}

/// DS40002318A tables 6-1 to 6-3: 4 KB of flash, 256 bytes of SRAM from
/// 0x3F00 and 128 of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny402",
        "
            ldi r16, 0x12
            sts 0x3F00, r16
            lds r17, 0x3F00
            lds r18, 0x147F
            lds r19, 0x8FFF
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny402", "lds r16, 0x3EFF"),
        avr_asm!(mcu = "attiny402", "lds r16, 0x1480"),
        avr_asm!(mcu = "attiny402", "lds r16, 0x9000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}

/// Tables 5-2 and 7-1: there is no port B or C.
#[test]
fn the_registers_of_the_ports_that_it_does_not_have_fault() {
    for addr in [0x04, 0x08, 0x420, 0x440] {
        let fault = bench(&[]).put(addr, 1).unwrap_err();
        assert_eq!(fault, ComponentFault::BadDataAddress { addr });
    }
}

/// Table 5-2: WO0 is on PA3, or on PA7 by PORTMUX, WO1 on PA1 and WO2 on PA2.
/// Section 20.5.3: TCA0.CTRLC sets the outputs of a timer that stands still.
#[test]
fn the_waveforms_of_tca0_are_on_port_a() {
    const PINS: [&str; 4] = ["PA3", "PA1", "PA2", "PA7"];
    let mut mcu = bench(&[(PORTA_DIR, 0x8E), (TCA0_CTRLB, 0x73), (TCA0_CTRLC, 0b001)]);
    assert_eq!(levels(&mcu, PINS), [true, false, false, false]);
    mcu.put(TCA0_CTRLC, 0b110).unwrap();
    mcu.run_for(4);
    assert_eq!(levels(&mcu, PINS), [false, true, true, false]);
    mcu.put(TCA0_CTRLC, 0b001).unwrap();
    mcu.put(PORTMUX_CTRLC, 0b001).unwrap();
    mcu.run_for(4);
    assert_eq!(levels(&mcu, PINS), [false, false, false, true]);
}

/// DS80000956C section 2.6.1: in split mode the bit of WO0 moves WO3 too. Table
/// 5-2 has an alternative pin for WO0 alone, and none for WO3.
#[test]
fn the_bit_of_wo0_moves_wo3_to_no_known_pin() {
    let split = [(PORTA_DIR, 0x88), (TCA0_CTRLD, 1)];
    let fault = fault_of(&mut bench(&split), TCA0_CTRLB, 0x11);
    assert_fault(&fault, "PORTA", "two peripherals that drive the same pin");
    let mut mcu = bench(&split);
    mcu.put(PORTMUX_CTRLC, 1).unwrap();
    let fault = fault_of(&mut mcu, TCA0_CTRLB, 0x10);
    assert_fault(
        &fault,
        "PORTA",
        "an output on an alternative pin that the datasheet does not give",
    );
}

/// Table 5-2: LUT0-OUT is on PA6 and LUT1-OUT on PA7.
#[test]
fn the_outputs_of_the_luts_are_on_pa6_and_pa7() {
    let mut mcu =
        bench(&[(PORTA_DIR, 0xC0), (CCL_TRUTH0, 0xFF), (CCL_LUT0CTRLA, 0x09), (CCL_CTRLA, 1)]);
    assert_eq!(levels(&mcu, ["PA6", "PA7"]), [true, false]);
    mcu = bench(&[(PORTA_DIR, 0xC0), (CCL_TRUTH1, 0xFF), (CCL_LUT1CTRLA, 0x09), (CCL_CTRLA, 1)]);
    assert_eq!(levels(&mcu, ["PA6", "PA7"]), [false, true]);
}

/// Table 5-2: TxD is on PA6, or on PA1 by PORTMUX. An enabled transmitter holds
/// it high.
#[test]
fn txd_is_on_pa6_or_pa1() {
    let mut mcu = bench(&[(PORTA_DIR, 0x42), (USART0_CTRLB, TXEN)]);
    assert_eq!(levels(&mcu, ["PA6", "PA1"]), [true, false]);
    mcu.put(PORTMUX_CTRLB, 1).unwrap();
    mcu.run_for(4);
    assert_eq!(levels(&mcu, ["PA6", "PA1"]), [false, true]);
}

/// Table 5-2 gives alternative pins for TxD and RxD but none for XDIR, and for
/// MOSI and MISO but none for SCK.
#[test]
fn an_output_without_an_alternative_pin_faults_once_portmux_moves_it() {
    let astray = "an output on an alternative pin that the datasheet does not give";
    let mut mcu = bench(&[(PORTMUX_CTRLB, 0x01), (USART0_CTRLB, TXEN)]);
    assert_fault(&fault_of(&mut mcu, USART0_CTRLA, 0x01), "PORTA", astray);
    let mut mcu = bench(&[(PORTMUX_CTRLB, 0x04)]);
    assert_fault(&fault_of(&mut mcu, SPI0_CTRLA, 0x21), "PORTA", astray);
}

/// Sections 14.5.3 and 14.5.4: pins of the ports B and C are events that the
/// package does not have.
#[test]
fn an_event_of_a_pin_of_another_port_faults() {
    for (channel, generator) in [(ASYNCCH1, 0x0A), (SYNCCH0, 0x07)] {
        let fault = fault_of(&mut bench(&[]), channel, generator);
        assert_fault(&fault, "EVSYS", "pin");
    }
}
