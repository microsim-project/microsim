//! Double-buffered bulk endpoints: section 71.5.3.

use super::*;

const DOUBLE: u32 = BULK | EPKIND;

/// Table 735: with DTOG at 0 the USB uses the first buffer of a transmission,
/// and SW_BUF, DTOGRX, is the application's. As long as they differ the USB
/// goes on without STATTX changing.
#[test]
fn an_in_takes_the_buffer_that_the_application_has_not() {
    let mut b = Bench::ready();
    b.load(1, 0, &[1]).load(1, 1, &[2, 2]);
    // SW_BUF at 1: the application has filled both, and the USB starts at 0.
    b.chep_set(1, DOUBLE | DTOGRX | tx(VALID) | 1);
    let mut pipe = Pipe::new(0, 1);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![1]));
    assert_eq!(b.chep(1), VTTX | DOUBLE | DTOGTX | DTOGRX | tx(NAK) | 1);
    // The first transaction still ends in NAK. From here on the flow control
    // is the toggles'.
    b.chep_set(1, DOUBLE | DTOGTX | tx(VALID) | 1);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![2, 2]));
    assert_eq!(b.chep(1), VTTX | DOUBLE | tx(VALID) | 1);
    // Both are at 0: "a buffer conflict".
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    assert_eq!(b.chep(1) & STATTX, tx(VALID));
    b.load(1, 0, &[3; 3]).chep_set(1, DOUBLE | DTOGRX | tx(VALID) | 1);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![3; 3]));
}

/// The same for a reception: "the relationship between the buffer flag value
/// and the used packet buffer is the same in both cases". Table 735 has the
/// buffers the other way around, but RM0316 rev 10 table 180 and ST's HAL do
/// not.
#[test]
fn an_out_takes_the_buffer_that_the_application_has_not() {
    let mut b = Bench::ready();
    b.describe(1, 0, 0).describe(1, 1, 0).chep_set(1, DOUBLE | DTOGTX | rx(VALID) | 1);
    let mut pipe = Pipe::new(0, 1);
    let mut taken = Vec::new();
    assert_eq!(b.out(&mut pipe, &[1]), Ok(()));
    assert_eq!(b.chep(1), VTRX | DOUBLE | DTOGRX | DTOGTX | rx(NAK) | 1);
    taken.push([0, 1].map(|which| b.count(1, which)));
    b.chep_set(1, DOUBLE | DTOGRX | rx(VALID) | 1);
    assert_eq!(b.out(&mut pipe, &[2; 2]), Ok(()));
    taken.push([0, 1].map(|which| b.count(1, which)));
    assert_eq!(taken, [[1, 0], [1, 2]]);
    assert_eq!(b.chep(1), VTRX | DOUBLE | rx(VALID) | 1);
    assert_eq!(b.out(&mut pipe, &[3; 3]), Err(Failure::Nak));
    b.chep_set(1, DOUBLE | DTOGTX | rx(VALID) | 1);
    assert_eq!(b.out(&mut pipe, &[3; 3]), Ok(()));
    assert_eq!(b.unload(1, 0), [3; 3]);
}

/// Section 71.5.3: "only one STAT bit pair must be set at a value different
/// from 00 (DISABLED)".
#[test]
fn a_double_buffered_endpoint_enabled_both_ways_is_a_fault() {
    let mut b = Bench::ready();
    b.chep_set(1, DOUBLE | rx(NAK) | tx(NAK) | 1);
    let fault = b.try_in(&mut Pipe::new(0, 1)).unwrap_err();
    assert!(fault.contains("enabled in both directions"), "{fault}");
}

/// Section 71.6.2: "isochronous and double-buffered bulk channels/endpoints are
/// considered first and then the others are examined."
#[test]
fn a_double_buffered_endpoint_is_told_of_first() {
    let mut b = Bench::ready();
    b.load(1, 0, &[1]).chep_set(1, BULK | tx(VALID) | 1);
    b.load(2, 0, &[1]).chep_set(2, DOUBLE | DTOGRX | tx(VALID) | 2);
    for number in [1, 2] {
        assert_eq!(b.r#in(&mut Pipe::new(0, number)), Ok(vec![1]));
    }
    assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), CTR | 2);
}
