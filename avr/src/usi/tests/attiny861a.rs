//! USIPP, which has the USI of the ATtiny861A on one of two sets of pins:
//! doc8197C section 13.5.5, at 8 MHz.
//!
//! Tables 10-3 and 10-6 have the pins: PB0 or PA0 is DI and SDA, PB1 or PA1 DO,
//! and PB2 or PA2 USCK and SCL. The formulas of tables 10-5 and 10-8 have DDRB
//! and PORTB for port A's pins too, where section 10.2.1 has "data direction
//! bit DDA1" and "PORTA1". The model has each port its own.

use super::*;
use crate::attiny861a::{PART, device};

const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;

/// A chip that runs NOPs.
fn idle() -> Standalone {
    build_for(Board::new(device()).unprogram("CKDIV8").skip_start_up(), |a: &mut Asm| {
        (0..1000).for_each(|_| _ = a.nop());
        a.rjmp(0);
    })
}

/// One byte in three-wire mode over the pins of `port`, the USI as a slave that
/// sends 0x35 and gets 0xC6. DDRx has DO as an output, at `ddr`.
fn exchange(mcu: &mut Standalone, port: char, ddr: u16) {
    let [di, usck] = [0, 2].map(|bit| driver(mcu, &format!("P{port}{bit}"), Drive::Low));
    run_for(mcu, SETTLED);
    set(mcu, ddr, 1 << 1);
    set(mcu, USIDR, 0x35);
    set(mcu, USICR, THREE_WIRE | USICS1);
    set(mcu, USISR, FLAGS);
    let mut sent = 0;
    for index in (0..8).rev() {
        drive(mcu, di, bit(0xC6 & 1 << index != 0));
        sent = sent << 1 | u8::from(level(mcu, &format!("P{port}1")) == Level::High);
        drive(mcu, usck, Drive::High);
        drive(mcu, usck, Drive::Low);
    }
    assert_eq!((sent, get(mcu, USIDR)), (0x35, 0xC6), "port {port}");
    assert_eq!(get(mcu, USISR) & USIOIF, USIOIF);
    set(mcu, USICR, 0);
    set(mcu, USISR, FLAGS);
}

/// "As default pins PB[2:0] are used for the USI pin functions, but when
/// writing this bit to one the USIPOS bit is set the USI pin functions are on
/// pins PA[2:0]."
#[test]
fn usipos_moves_the_usi_to_port_a() {
    let mut mcu = idle();
    exchange(&mut mcu, 'B', DDRB);
    set(&mut mcu, USIPP, 1);
    exchange(&mut mcu, 'A', DDRA);
    set(&mut mcu, USIPP, 0);
    exchange_again(&mut mcu);
}

/// The first set works again after the second: DO alone, as the drivers of the
/// bench are on the pins already.
fn exchange_again(mcu: &mut Standalone) {
    set(mcu, USIDR, 0x80);
    set(mcu, USICR, THREE_WIRE);
    run_for(mcu, SETTLED);
    assert_eq!(level(mcu, "PB1"), Level::High);
    set(mcu, USIDR, 0);
    run_for(mcu, SETTLED);
    assert_eq!(level(mcu, "PB1"), Level::Low);
}

/// The pins that USIPOS does not select are their ports': DO is PORTx's.
#[test]
fn the_other_pins_are_their_ports() {
    let mut mcu = idle();
    set(&mut mcu, DDRA, 1 << 1);
    set(&mut mcu, DDRB, 1 << 1);
    set(&mut mcu, USIDR, 0x80);
    set(&mut mcu, USICR, THREE_WIRE);
    for (usipos, levels) in [
        (0, [Level::High, Level::Low]),
        (1, [Level::Low, Level::High]),
        (0, [Level::High, Level::Low]),
    ] {
        set(&mut mcu, USIPP, usipos);
        run_for(&mut mcu, SETTLED);
        assert_eq!(["PB1", "PA1"].map(|pin| level(&mcu, pin)), levels, "USIPOS {usipos}");
    }
}

/// USITC toggles the PORT bit of the USCK that USIPOS selects: tables 10-5 and
/// 10-8 have PTOE be USITC with it.
#[test]
fn usitc_toggles_the_port_bit_of_the_selected_usck() {
    let mut mcu = idle();
    set(&mut mcu, USIPP, 1);
    set(&mut mcu, USICR, THREE_WIRE | USITC);
    run_for(&mut mcu, SETTLED);
    assert_eq!((get(&mut mcu, PORTA), get(&mut mcu, PORTB)), (1 << 2, 0));
    set(&mut mcu, USIPP, 0);
    set(&mut mcu, USICR, THREE_WIRE | USITC);
    run_for(&mut mcu, SETTLED);
    assert_eq!((get(&mut mcu, PORTA), get(&mut mcu, PORTB)), (1 << 2, 1 << 2));
}

/// In two-wire mode SDA and SCL only pull low, on port A as on port B.
#[test]
fn the_two_wire_pins_of_port_a_only_pull_low() {
    let mut mcu = idle();
    for pin in ["PA0", "PA2"] {
        driver(&mut mcu, pin, Drive::PullUp);
    }
    run_for(&mut mcu, SETTLED);
    set(&mut mcu, USIPP, 1);
    set(&mut mcu, USIDR, 0xFF);
    set(&mut mcu, USICR, TWO_WIRE);
    set(&mut mcu, PORTA, 0b101);
    set(&mut mcu, DDRA, 0b101);
    run_for(&mut mcu, SETTLED);
    assert_eq!(["PA0", "PA2"].map(|pin| level(&mcu, pin)), [Level::High; 2]);
    set(&mut mcu, USIDR, 0);
    set(&mut mcu, PORTA, 0b001);
    run_for(&mut mcu, SETTLED);
    assert_eq!(["PA0", "PA2"].map(|pin| level(&mcu, pin)), [Level::Low; 2]);
}

/// USIPP has one bit, and the others "will always read as zero".
#[test]
fn usipp_has_one_bit() {
    let mut mcu = idle();
    set(&mut mcu, USIPP, 0xFF);
    assert_eq!(get(&mut mcu, USIPP), 1);
    set(&mut mcu, USIPP, 0xFE);
    assert_eq!(get(&mut mcu, USIPP), 0);
}

/// The section does not say what the USI makes of the levels on its new pins
/// while it follows them.
#[test]
fn a_change_of_usipos_while_the_usi_follows_its_pins_faults() {
    let what = "a change of USIPOS (USIPP) in a two-wire mode, with USISIE set or with USCK as the \
                clock";
    let fault = in_u1(PART, in_peripheral("USI", PeripheralFault::Undefined { what }));
    for usicr in [TWO_WIRE, THREE_WIRE | USISIE, THREE_WIRE | USICS1] {
        let mut mcu = idle();
        for pin in ["PA0", "PA2", "PB0", "PB2"] {
            driver(&mut mcu, pin, Drive::High);
        }
        run_for(&mut mcu, SETTLED);
        set(&mut mcu, USICR, usicr);
        let written = mcu.write(u32::from(USIPP), Size::Byte, 1);
        assert_eq!(written, Err(fault.clone()), "{usicr:#010b}");
        // The same value changes nothing.
        let mut mcu = idle();
        for pin in ["PB0", "PB2"] {
            driver(&mut mcu, pin, Drive::High);
        }
        set(&mut mcu, USICR, usicr);
        set(&mut mcu, USIPP, 0);
    }
}
