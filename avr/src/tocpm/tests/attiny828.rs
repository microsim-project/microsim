//! The multiplexer on the ATtiny828, against doc8371A.

use microsim_core::PeripheralFault;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;

use super::{SYNCHRONOUS, TOGGLE, TXEN, get, last_toggle, level, run_for, set};
use crate::attiny828::{PART, device};
use crate::chip::{Standalone, Stop};
use crate::testing::{Board, build_for, in_peripheral, in_u1};
use crate::tocpm::CHANNELS;

// The registers' addresses in data memory, chapter 26.
const DDRC: u16 = 0x29;
const TCCR0A: u16 = 0x44;
const TCCR0B: u16 = 0x45;
const OCR0A: u16 = 0x47;
const OCR0B: u16 = 0x48;
const TCCR1A: u16 = 0x80;
const TCCR1B: u16 = 0x81;
const OCR1A: u16 = 0x88;
const OCR1B: u16 = 0x8A;
const UCSRB: u16 = 0xC1;
const UCSRC: u16 = 0xC2;
const TOCPMCOE: u16 = 0xE2;
const TOCPMSA0: u16 = 0xE8;
const TOCPMSA1: u16 = 0xE9;

/// The pins of TOCC0 to TOCC7, table 25.
const PINS: [&str; CHANNELS] = ["PC0", "PC1", "PC2", "PC3", "PC4", "PC5", "PC6", "PC7"];

/// A chip that runs NOPs, with port C all outputs that PORTC has low.
fn idle() -> Standalone {
    let board = Board::new(device()).unprogram("CKDIV8").skip_start_up();
    let mut mcu = build_for(board, |a| {
        a.nop().rjmp(0);
    });
    set(&mut mcu, DDRC, 0xFF);
    mcu
}

/// One whose timers count to a TOP of their own in OCRnA, so that OCnA and OCnB
/// toggle every 10 cycles for Timer/Counter0 and 20 for 1. OCnB does so 3
/// cycles before OCnA.
fn toggling() -> Standalone {
    let mut mcu = idle();
    for (ocra, ocrb, top) in [(OCR0A, OCR0B, 9), (OCR1A, OCR1B, 19)] {
        set(&mut mcu, ocra, top);
        set(&mut mcu, ocrb, top - 3);
    }
    set(&mut mcu, TCCR0A, TOGGLE | 1 << 1);
    set(&mut mcu, TCCR0B, 1);
    set(&mut mcu, TCCR1A, TOGGLE);
    set(&mut mcu, TCCR1B, 1 << 3 | 1);
    mcu
}

/// Sections 12.11.4 and 12.11.5: every bit is R/W and starts as 0.
#[test]
fn the_registers_keep_what_is_written() {
    let mut mcu = idle();
    set(&mut mcu, DDRC, 0);
    for (register, value) in [(TOCPMCOE, 0xA5), (TOCPMSA0, 0x3C), (TOCPMSA1, 0x96)] {
        assert_eq!(get(&mut mcu, register), 0);
        set(&mut mcu, register, value);
        assert_eq!(get(&mut mcu, register), value);
    }
}

/// Table 44: TOCCnS of 00 selects OC0A, 01 OC0B, 10 OC1A and 11 OC1B, on any
/// of the pins.
#[test]
fn toccns_selects_one_of_four_outputs_for_each_pin() {
    for (select0, select1) in [(0xE4, 0xE4), (0x39, 0x39), (0x4E, 0x4E), (0x93, 0x93)] {
        let mut mcu = toggling();
        set(&mut mcu, TOCPMSA0, select0);
        set(&mut mcu, TOCPMSA1, select1);
        set(&mut mcu, TOCPMCOE, 0xFF);
        assert_eq!(run_for(&mut mcu, 500), Ok(Stop::Deadline));
        let cycles = |n| mcu.time_of_cycle(n) - mcu.time_of_cycle(0);
        // When each of the outputs last toggled, by the two pins that have it.
        let mut toggled = [None; 4];
        for (channel, name) in PINS.into_iter().enumerate() {
            let select = u16::from_le_bytes([select0, select1]) >> (2 * channel) & 0b11;
            let (at, half) = last_toggle(&mcu, name);
            let expected = if select < 2 { 10 } else { 20 };
            assert_eq!(half, cycles(expected), "TOCC{channel} with {select:02b}");
            let first = *toggled[usize::from(select)].get_or_insert(at);
            assert_eq!(at, first, "TOCC{channel} with {select:02b}");
        }
        // OCnB is ahead of OCnA.
        let [oc0a, oc0b, oc1a, oc1b] = toggled.map(Option::unwrap);
        for (a, b, half) in [(oc0a, oc0b, cycles(10)), (oc1a, oc1b, cycles(20))] {
            let ahead = if a > b { a - b } else { a + half - b };
            assert_eq!(ahead, cycles(3));
        }
    }
}

/// Section 12.11.5: "These bits enable the selected output compare channel on
/// the corresponding TOCCn pin". The others are the port's.
#[test]
fn toccnoe_enables_each_pin_alone() {
    for channel in 0..CHANNELS {
        let mut mcu = toggling();
        set(&mut mcu, TOCPMCOE, 1 << channel);
        run_for(&mut mcu, 100).unwrap();
        for (n, pin) in PINS.iter().enumerate() {
            let changes = mcu.nets().history(mcu.pad(pin).unwrap()).len();
            assert_eq!(changes > 5, n == channel, "{pin} with TOCC{channel}OE");
        }
    }
}

/// Section 12.11.5 enables the channel "regardless if the output compare mode
/// is selected, or not", which is not modelled.
#[test]
fn an_enabled_pin_without_a_compare_output_faults() {
    let mut mcu = idle();
    set(&mut mcu, TOCPMCOE, 1 << 4);
    let what = "a pin with TOCCnOE set in TOCPMCOE while COMnx of its compare output is 0";
    let fault = in_peripheral("TOCPM", PeripheralFault::Undefined { what });
    assert_eq!(run_for(&mut mcu, 10), Err(in_u1(PART, fault)));
}

/// Table 26: PVOV of PC3 has TXD while TXEN is set, and that of PC0 XCK while
/// the USART is a master, and the compare outputs only without them.
#[test]
fn the_usart_comes_before_a_compare_output() {
    let half = |mcu: &Standalone, pin: &str| last_toggle(mcu, pin).1;
    let cycles = |mcu: &Standalone, n| mcu.time_of_cycle(n) - mcu.time_of_cycle(0);
    let mut mcu = toggling();
    set(&mut mcu, TOCPMCOE, 1 << 3 | 1);
    run_for(&mut mcu, 100).unwrap();
    for pin in ["PC0", "PC3"] {
        assert_eq!(half(&mcu, pin), cycles(&mcu, 10), "{pin}");
    }
    set(&mut mcu, UCSRB, TXEN);
    run_for(&mut mcu, 5).unwrap();
    assert_eq!(level(&mcu, "PC3"), Level::High);
    let at: Time = last_toggle(&mcu, "PC3").0;
    run_for(&mut mcu, 100).unwrap();
    assert_eq!(last_toggle(&mcu, "PC3").0, at, "TXD idles");
    // PC0 is the timer's until the USART is synchronous. A bit then takes 2
    // cycles, with UBRR at 0.
    assert_eq!(half(&mcu, "PC0"), cycles(&mcu, 10));
    set(&mut mcu, UCSRC, SYNCHRONOUS);
    run_for(&mut mcu, 40).unwrap();
    assert_eq!(half(&mcu, "PC0"), cycles(&mcu, 1));
}
