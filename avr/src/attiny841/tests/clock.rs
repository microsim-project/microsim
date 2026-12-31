//! CLKCR changes the clock to and from the sources on XTAL1, section 6.6.1.
//! `attiny1634/tests/clock.rs` has more, as CLKSR does the same.

use super::*;

/// CKSEL of the low-frequency crystal oscillator, table 6-1.
const LOW_FREQUENCY: u8 = 0b0110;
const SUT: u8 = 1 << 4;

fn after(mcu: &mut Standalone, time: Time) {
    let end = mcu.now() + time;
    mcu.advance_to(end).unwrap();
}

/// Section 6.6.1: SUT is written with CKSEL. Table 6-5 has the low-frequency
/// crystal oscillator start in 1K CK or 32K CK by it, which are 31.25 ms and
/// 1 s of 32,768 Hz.
#[test]
fn clkcr_changes_to_a_watch_crystal_after_the_cycles_of_table_6_5() {
    for (sut, us) in [(0, 31_250), (SUT, 1_000_000)] {
        let mut mcu = idle(board().crystal(32_768));
        unlock_set(&mut mcu, CLKCR, sut | LOW_FREQUENCY).unwrap();
        after(&mut mcu, Time::from_us(us - 5));
        assert_eq!(get(&mut mcu, CLKCR), sut | LOW_FREQUENCY);
        after(&mut mcu, Time::from_us(10));
        assert_eq!(get(&mut mcu, CLKCR), OSCRDY | sut | LOW_FREQUENCY);
        unlock_set(&mut mcu, CLKCR, CSTR | sut | LOW_FREQUENCY).unwrap();
        after(&mut mcu, Time::from_ms(1));
        assert_eq!(mcu.chip.clock().hz(), 32_768);
    }
}

/// Table 10-7: PB0 and PB1 are "disconnected" from the port with a crystal, and
/// the port has them again after.
#[test]
fn the_port_has_pb0_and_pb1_while_no_clock_does() {
    let mut mcu = idle(board().crystal(8_000_000));
    unlock_set(&mut mcu, CLKCR, 0b1101).unwrap();
    set(&mut mcu, PORTB, 0b0011);
    assert_eq!(get(&mut mcu, PORTB), 0);
    after(&mut mcu, Time::from_ms(3));
    unlock_set(&mut mcu, CLKCR, CSTR | 0b1101).unwrap();
    after(&mut mcu, Time::from_us(5));
    unlock_set(&mut mcu, CLKCR, RC).unwrap();
    after(&mut mcu, Time::from_us(5));
    unlock_set(&mut mcu, CLKCR, CSTR | RC).unwrap();
    after(&mut mcu, Time::from_us(5));
    assert_eq!(get(&mut mcu, PORTB), 0b0011);
}
