//! The one-time programmable area: RM section 7.3.2, "512 bytes OTP" at
//! 0x0BFA_0000 (table 51).

use super::*;

const LAST: u32 = OTP_START + OTP_SIZE - QUAD;

/// RM section 7.3.2: "The OTP data cannot be erased and can be written only
/// once." Section 7.3.7: it is programmed as the main flash is.
#[test]
fn a_quad_word_of_the_otp_area_is_programmed_once() {
    let mut b = bench(PG);
    assert_eq!((b.quad(OTP_START), b.quad(LAST)), (ERASED, ERASED));
    for at in [OTP_START, LAST] {
        b.program(at, QUAD_WORD);
        assert_eq!(b.sr(), BSY);
        b.pass_us(120);
        assert_eq!((b.sr(), b.quad(at)), (0, QUAD_WORD));
    }
    assert_eq!(b.quad(OTP_START + QUAD), ERASED);
    b.mcu.reset(Reset::PowerOn).unwrap();
    b.pass_us(2_000).unlock();
    b.erase(MER1 | MER2);
    assert_eq!((b.quad(OTP_START), b.quad(LAST)), (QUAD_WORD, QUAD_WORD));
}

/// RM table 71: a write to the OTP area that is "not virgin" has no effect and
/// sets PROGERR. The main flash takes 0 there.
#[test]
fn a_quad_word_of_the_otp_area_that_is_not_erased_takes_nothing() {
    let mut b = bench(PG);
    b.program(OTP_START, QUAD_WORD).pass_us(120).program(OTP_START, [0; 4]);
    assert_eq!((b.sr(), b.quad(OTP_START)), (PROGERR, QUAD_WORD));
}

/// RM section 7.3.7: a burst goes "at the desired flash memory address, or in
/// the OTP area".
#[test]
fn a_burst_programs_the_otp_area() {
    let mut b = bench(PG | BWR);
    b.program_from(IN_RAM, OTP_START + BURST, QUAD_WORD, 8).pass_us(500);
    assert_eq!(b.sr(), 0);
    assert_eq!(b.quad(OTP_START + BURST - QUAD), ERASED);
    assert_eq!(b.quad(OTP_START + 2 * BURST - QUAD), QUAD_WORD);
}

/// A read of the area while it is programmed waits. Both banks read on.
#[test]
fn a_read_of_the_otp_area_while_it_is_programmed_waits() {
    let mut b = bench(PG);
    b.program(OTP_START, QUAD_WORD);
    for bank in [FLASH, BANK_2] {
        let there = b.word(bank);
        b.go(IN_RAM, LOAD, bank, 0).pass_us(2);
        assert_eq!(b.mcu.cpu.r[2], there);
    }
    b.go(IN_RAM, LOAD, OTP_START, 0).pass_us(20);
    assert_eq!((b.sr(), b.mcu.cpu.r[2]), (BSY, 0));
    b.pass_us(100);
    assert_eq!((b.sr(), b.mcu.cpu.r[2]), (0, QUAD_WORD[0]));
}

/// A test can give the chip an area that is programmed already.
#[test]
fn the_otp_area_can_be_loaded() {
    let mut b = bench(PG);
    b.mcu.load(&[Segment { addr: OTP_START, data: vec![1, 2, 3, 4] }]).unwrap();
    assert_eq!(b.word(OTP_START), 0x0403_0201);
    b.program(OTP_START, QUAD_WORD);
    assert_eq!(b.sr(), PROGERR);
}
