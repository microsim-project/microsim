//! Timer/Counter0 on the ATtiny104's pins, chapter 17, and REMAP, which moves
//! it.

use super::*;

const ICR0L: u16 = 0x22;
const OCR0BL: u16 = 0x24;
const OCR0AL: u16 = 0x26;
const TCNT0L: u16 = 0x28;
const TCNT0H: u16 = 0x29;
const TIFR0: u16 = 0x2A;
const TCCR0C: u16 = 0x2C;
const TCCR0A: u16 = 0x2E;
const GTCCR: u16 = 0x2F;

// GTCCR's, section 17.14.10.
const TSM: u8 = 1 << 7;
const REMAP: u8 = 1 << 1;
const PSR: u8 = 1 << 0;

/// FOC0A and FOC0B of TCCR0C, section 17.14.3.
const FORCES: u8 = 0b11 << 6;

/// Section 17.2: the timer has 16 bits, whose high byte goes through a
/// temporary register: it is written first, and read last.
#[test]
fn timer_0_has_16_bits() {
    let mut mcu = idle(board());
    set(&mut mcu, TCNT0H, 0x12);
    set(&mut mcu, TCNT0L, 0xFE);
    set(&mut mcu, TCCR0B, 1);
    mcu.run(10).unwrap();
    let count = u16::from_le_bytes([TCNT0L, TCNT0H].map(|addr| get(&mut mcu, addr)));
    assert!((0x1304..0x1318).contains(&count), "{count:#x}");
}

/// Table 6-1: OC0A is PB1 and OC0B PA1, and with REMAP they are PA3 and PA5.
/// Table 17-3: COM of 11 sets the pin on a compare match.
#[test]
fn the_compare_matches_drive_the_pins_that_remap_selects() {
    for (remap, pins) in [(0, ["PB1", "PA1"]), (REMAP, ["PA3", "PA5"])] {
        let mut mcu = idle(board());
        set(&mut mcu, GTCCR, remap);
        assert_eq!(get(&mut mcu, GTCCR), remap);
        set(&mut mcu, DDRA, 0b0010_1010);
        set(&mut mcu, DDRB, 0b0010);
        set(&mut mcu, OCR0AL, 50);
        set(&mut mcu, OCR0BL, 80);
        set(&mut mcu, TCCR0A, 0b1111_0000);
        set(&mut mcu, TCCR0B, 1);
        for expected in [&pins[..0], &pins[..1], &pins] {
            mcu.run(30).unwrap();
            let all = ["PB1", "PA3", "PA1", "PA5"];
            let high: Vec<_> =
                all.into_iter().filter(|pin| level(&mcu, pin) == Level::High).collect();
            assert_eq!(high, expected, "REMAP {remap:#x}");
        }
    }
}

/// Tables 14-5 to 14-10: REMAP is in PVOE of each pin, so that an output that
/// is connected moves at once and the port has the pin it leaves.
#[test]
fn remap_moves_a_connected_output_and_leaves_the_pin_to_the_port() {
    let mut mcu = idle(board());
    set(&mut mcu, DDRA, 1 << 3);
    set(&mut mcu, DDRB, 1 << 1);
    set(&mut mcu, TCCR0A, 0b11 << 6);
    set(&mut mcu, TCCR0C, FORCES);
    let mut levels = |gtccr| {
        set(&mut mcu, GTCCR, gtccr);
        mcu.run(4).unwrap();
        ["PB1", "PA3"].map(|pin| level(&mcu, pin))
    };
    assert_eq!(levels(0), [Level::High, Level::Low]);
    assert_eq!(levels(REMAP), [Level::Low, Level::High]);
    assert_eq!(levels(0), [Level::High, Level::Low]);
}

/// Section 17.14.10: REMAP is 0 after a reset.
#[test]
fn a_reset_moves_the_pins_back() {
    let mut mcu = idle(board());
    set(&mut mcu, GTCCR, REMAP);
    set(&mut mcu, WDTCSR, WDE);
    mcu.advance_to(mcu.now() + Time::from_ms(160)).unwrap();
    assert_eq!(get(&mut mcu, RSTFLR) & WDRF, WDRF);
    assert_eq!(get(&mut mcu, GTCCR), 0);
    set(&mut mcu, DDRB, 1 << 1);
    set(&mut mcu, TCCR0A, 0b11 << 6);
    set(&mut mcu, TCCR0C, FORCES);
    mcu.run(4).unwrap();
    assert_eq!(level(&mcu, "PB1"), Level::High);
}

/// Table 6-1: T0 is PA0, and with REMAP PB3. Table 17-7: CS of 110 counts the
/// falling edges.
#[test]
fn the_timer_counts_the_edges_on_the_pin_that_remap_selects() {
    for (remap, pin, other) in [(0, "PA0", "PB3"), (REMAP, "PB3", "PA0")] {
        let mut mcu = idle(board());
        set(&mut mcu, GTCCR, remap);
        let clocks = [pin, other].map(|pin| driver(&mut mcu, pin, Drive::High));
        mcu.run(10).unwrap();
        set(&mut mcu, TCCR0B, 0b110);
        mcu.run(10).unwrap();
        for (clock, pulses) in clocks.into_iter().zip([4, 3]) {
            for _ in 0..pulses {
                for drive in [Drive::Low, Drive::High] {
                    mcu.drive(clock, drive);
                    mcu.run(10).unwrap();
                }
            }
        }
        assert_eq!(get(&mut mcu, TCNT0L), 4, "{pin}");
    }
}

/// The datasheet does not say whether a move of T0 is an edge that counts.
#[test]
fn moving_t0_while_the_timer_counts_it_faults() {
    let mut mcu = idle(board());
    for pin in ["PA0", "PB3"] {
        driver(&mut mcu, pin, Drive::High);
    }
    set(&mut mcu, TCCR0B, 0b110);
    let what = "moving Tn of a timer that counts it (GTCCR REMAP, TCCRnB CSn)";
    let result = write(&mut mcu, GTCCR, REMAP).and_then(|()| mcu.run(4));
    assert_eq!(result.err(), Some(undefined("TC0", what)));
}

/// Table 6-1: ICP0 is PB2, and with REMAP PA4, whose falling edge captures the
/// timer. Table 13-1: it takes vector 5.
#[test]
fn an_edge_on_the_pin_that_remap_selects_captures_the_timer() {
    for (remap, pin, other) in [(0, "PB2", "PA4"), (REMAP, "PA4", "PB2")] {
        let mut mcu = interrupted(board(), |a| {
            store(a, GTCCR, remap);
            store(a, TIMSK0, 1 << 5);
            store(a, TCCR0B, 1);
            a.sei();
            forever(a);
        });
        let [icp0, other] = [pin, other].map(|pin| driver(&mut mcu, pin, Drive::High));
        mcu.run(60).unwrap();
        mcu.drive(other, Drive::Low);
        mcu.run(20).unwrap();
        assert_eq!(mcu.cpu.r[20], 0, "{pin}");
        mcu.drive(icp0, Drive::Low);
        step_to(&mut mcu, 4);
        let low = get(&mut mcu, ICR0L);
        assert!((40..140).contains(&low), "{low}");
        assert_eq!(get(&mut mcu, TIFR0) & 1 << 5, 0);
    }
}

/// Section 17.14.10: with TSM the prescaler's reset, PSR, is held, and with it
/// the timer.
#[test]
fn tsm_in_gtccr_halts_the_timer() {
    let mut mcu = idle(board());
    set(&mut mcu, GTCCR, TSM | PSR);
    set(&mut mcu, TCCR0B, 0b010);
    mcu.run(80).unwrap();
    assert_eq!(get(&mut mcu, TCNT0L), 0);
    assert_eq!(get(&mut mcu, GTCCR), TSM | PSR);
    set(&mut mcu, GTCCR, 0);
    mcu.run(80).unwrap();
    assert!(get(&mut mcu, TCNT0L) >= 9);
}

/// Table 13-1: the overflow takes vector 6, and the compare matches 7 and 8.
#[test]
fn the_overflow_and_the_matches_take_their_vectors() {
    for (enable, vector) in [(0b001, 5), (0b010, 6), (0b100, 7)] {
        let mut mcu = interrupted(board(), |a| {
            store(a, TCNT0H, 0xFF);
            store(a, TCNT0L, 0xF0);
            store(a, TIMSK0, enable);
            store(a, TCCR0B, 1);
            a.sei();
            forever(a);
        });
        step_to(&mut mcu, vector);
    }
}

/// Section 11.3: a peripheral whose clock PRR stops has registers that "can not
/// be read or written". Section 11.6.2: PRTIM0 is bit 0, PRADC bit 1
/// and PRUSART0 bit 2.
#[test]
fn prr_shuts_the_timer_the_adc_and_the_usart_down() {
    // ADMUX.
    let registers = [(0, TCNT0L), (1, 0x1B), (2, serial::UCSR0A)];
    for (bit, _) in registers {
        for (other, addr) in registers {
            let mut mcu = reduced_build_for(board(), |a| {
                store(a, PRR, 1 << bit);
                a.input(20, addr).halt();
            });
            assert_eq!(mcu.run(100).is_err(), bit == other, "PRR bit {bit}, {addr:#x}");
        }
    }
}
