//! The USART on the ATtiny104's pins, chapters 15 and 16.

use super::*;

const UDR0: u16 = 0x08;
const UBRR0L: u16 = 0x09;
const UBRR0H: u16 = 0x0A;
const UCSR0D: u16 = 0x0B;
const UCSR0C: u16 = 0x0C;
const UCSR0B: u16 = 0x0D;
pub const UCSR0A: u16 = 0x0E;
const TCCR0A: u16 = 0x2E;
const TCCR0C: u16 = 0x2C;
const GTCCR: u16 = 0x2F;

// UCSR0B's, section 15.12.3.
const RXCIE: u8 = 1 << 7;
const RXEN: u8 = 1 << 4;
const TXEN: u8 = 1 << 3;

/// UMSEL of UCSR0C, table 15-10.
const SYNCHRONOUS: u8 = 0b01 << 6;
const MASTER_SPI: u8 = 0b11 << 6;

/// 8 data bits, table 15-13.
const EIGHT_BITS: u8 = 0b11 << 1;

/// How often `pin` rose.
fn rises(mcu: &Standalone, pin: &str) -> usize {
    let history = mcu.nets().history(mcu.pad(pin).unwrap());
    history.windows(2).filter(|w| w[0].1 == Level::Low && w[1].1 == Level::High).count()
}

/// Table 6-1: the USART sends on PB2 and receives on PB3. Table 13-1: a frame
/// received takes vector 14, an empty UDR0 15 and a transmission done 16. Table
/// 15-1: a bit takes 16 (UBRR0 + 1) cycles.
#[test]
fn the_usart_sends_on_pb2_and_receives_on_pb3() {
    for (enable, vector, cycles) in
        [(RXCIE, 13, 32 * 9..32 * 11), (1 << 6, 15, 32 * 10..32 * 12), (1 << 5, 14, 0..48)]
    {
        let mut mcu = interrupted(board(), |a| {
            a.sei();
            forever(a);
        });
        wire(&mut mcu, ["PB2", "PB3"]);
        mcu.run(4).unwrap();
        set(&mut mcu, UBRR0L, 1);
        set(&mut mcu, UCSR0B, RXEN | TXEN | enable);
        let at = mcu.now();
        set(&mut mcu, UDR0, 0xC5);
        step_to(&mut mcu, vector);
        let took = (mcu.now() - at).as_ps() / US.as_ps();
        assert!(cycles.contains(&took), "{enable:#x}: {took}");
        if enable == RXCIE {
            assert_eq!(get(&mut mcu, UDR0), 0xC5);
        }
    }
}

/// The ATtiny102 has the same pins for it, figure 5-1.
#[test]
fn the_attiny102_has_the_same_usart() {
    let mut mcu = idle(attiny102_board());
    wire(&mut mcu, ["PB2", "PB3"]);
    set(&mut mcu, UCSR0B, RXEN | TXEN);
    set(&mut mcu, UDR0, 0x3A);
    mcu.run(200).unwrap();
    assert_eq!(get(&mut mcu, UCSR0A) & 1 << 7, 1 << 7);
    assert_eq!(get(&mut mcu, UDR0), 0x3A);
}

/// Section 15.12.6: UBRR0 has 12 bits.
#[test]
fn ubrr0_has_12_bits() {
    let mut mcu = idle(board());
    set(&mut mcu, UBRR0H, 0xFF);
    set(&mut mcu, UBRR0L, 0xFF);
    assert_eq!([UBRR0L, UBRR0H].map(|addr| get(&mut mcu, addr)), [0xFF, 0x0F]);
}

/// Table 14-9: TXEN0 has PB2 from PORTB, and RXEN0 makes PB3 an input.
#[test]
fn the_usart_has_its_pins_before_portb() {
    let mut mcu = idle(board());
    set(&mut mcu, DDRB, 0b1100);
    mcu.run(4).unwrap();
    assert_eq!(["PB2", "PB3"].map(|pin| level(&mcu, pin)), [Level::Low; 2]);
    set(&mut mcu, UCSR0B, RXEN | TXEN);
    mcu.run(4).unwrap();
    let levels = ["PB2", "PB3"].map(|pin| level(&mcu, pin));
    assert_eq!(levels, [Level::High, Level::Floating]);
}

/// Section 15.4.4: in synchronous mode XCK0, PB1, is the clock. Table 15-1: a
/// bit takes 2 (UBRR0 + 1) cycles.
#[test]
fn a_synchronous_master_has_its_clock_on_pb1() {
    let mut mcu = idle(board());
    wire(&mut mcu, ["PB2", "PB3"]);
    set(&mut mcu, DDRB, 1 << 1);
    set(&mut mcu, UBRR0L, 3);
    set(&mut mcu, UCSR0C, SYNCHRONOUS | EIGHT_BITS);
    set(&mut mcu, UCSR0B, RXEN | TXEN);
    set(&mut mcu, UDR0, 0x96);
    mcu.run(120).unwrap();
    assert_eq!(get(&mut mcu, UCSR0A) & 1 << 7, 1 << 7);
    assert_eq!(get(&mut mcu, UDR0), 0x96);
    let history = mcu.nets().history(mcu.pad("PB1").unwrap());
    let edges: Vec<_> = history.iter().rev().take(4).map(|(time, _)| *time).collect();
    assert!(edges.windows(2).all(|pair| pair[0] - pair[1] == US * 4), "{edges:?}");
}

/// Sections 16.1 and 16.5: in master SPI mode a frame is 8 bits, without start
/// and stop bits, on 8 clocks of XCK0.
#[test]
fn a_master_spi_frame_has_8_clocks_on_pb1() {
    let mut mcu = idle(board());
    wire(&mut mcu, ["PB2", "PB3"]);
    set(&mut mcu, DDRB, 1 << 1);
    set(&mut mcu, UCSR0C, MASTER_SPI);
    set(&mut mcu, UCSR0B, RXEN | TXEN);
    set(&mut mcu, UBRR0L, 1);
    mcu.run(10).unwrap();
    let before = rises(&mcu, "PB1");
    set(&mut mcu, UDR0, 0x96);
    mcu.run(80).unwrap();
    assert_eq!(rises(&mcu, "PB1") - before, 8);
    assert_eq!(get(&mut mcu, UDR0), 0x96);
}

/// Table 14-10: XCK0 has PB1 only where OC0A is not enabled, or REMAP has it on
/// another pin.
#[test]
fn oc0a_has_pb1_before_xck0() {
    for (gtccr, clocks) in [(0, 0), (1 << 1, 8)] {
        let mut mcu = idle(board());
        set(&mut mcu, DDRB, 1 << 1);
        set(&mut mcu, GTCCR, gtccr);
        // FOC0A sets OC0A.
        set(&mut mcu, TCCR0A, 0b11 << 6);
        set(&mut mcu, TCCR0C, 1 << 7);
        set(&mut mcu, UCSR0C, MASTER_SPI);
        set(&mut mcu, UCSR0B, TXEN);
        set(&mut mcu, UBRR0L, 1);
        mcu.run(10).unwrap();
        let before = rises(&mcu, "PB1");
        set(&mut mcu, UDR0, 0x96);
        mcu.run(80).unwrap();
        assert_eq!(rises(&mcu, "PB1") - before, clocks, "GTCCR {gtccr:#x}");
        let expected = if gtccr == 0 { Level::High } else { Level::Low };
        assert_eq!(level(&mcu, "PB1"), expected, "GTCCR {gtccr:#x}");
        assert_eq!(mcu.sim.findings().len(), 0);
    }
}

/// Section 15.12.5 and table 15-15: with SFDE and RXSIE set a start bit wakes
/// the chip from every sleep mode, with vector 13 of table 13-1. Table 11-1
/// does not have the USART among its wake-up sources.
#[test]
fn a_start_frame_wakes_the_chip_from_every_sleep_mode() {
    for mode in MODES {
        let (mut mcu, rxd) = asleep(SE | mode, "PB3", |a| {
            store(a, UBRR0L, 51);
            store(a, UCSR0D, 1 << 7 | 1 << 5);
            store(a, UCSR0B, RXEN);
        });
        mcu.drive(rxd, Drive::Low);
        step_to(&mut mcu, 12);
    }
}

/// Section 15.12: "All of USART registers are NOT accessible using SBI and CBI
/// instructions." Microchip's simulator core replaces the whole byte with the
/// bit.
#[test]
fn sbi_and_cbi_on_the_usarts_registers_fault() {
    let what = "SBI or CBI on a register of the USART, which neither can access";
    for register in UDR0..=UCSR0A {
        for sets in [false, true] {
            let mut mcu = reduced_build_for(board(), |a| {
                if sets {
                    a.sbi(register, 3);
                } else {
                    a.cbi(register, 3);
                }
                a.halt();
            });
            assert_eq!(mcu.run(10), Err(undefined("USART0", what)), "{register:#x}");
        }
    }
}
