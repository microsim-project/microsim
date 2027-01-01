//! Timer/Counter1 of the ATtiny40 where it is not as Timer/Counter0 of the
//! ATtiny861A, from doc8263B chapter 12.

use super::*;

/// ICES1 in TCCR1A, section 12.10.1.
const RISING: u8 = 1 << 4;

fn bench() -> Bench {
    bench_of(Kind::Attiny40)
}

/// Section 12.10.1: all of TCCR1A's bits read as written.
#[test]
fn tccr1a_has_eight_bits() {
    let mut bench = bench();
    for (value, cycle) in [(0xFF, 0), (0xA5, 1), (0x5A, 2), (0, 3)] {
        bench.write(TCCR0A, value, cycle);
        assert_eq!(bench.read(TCCR0A, cycle), value);
    }
}

/// Table 12-4.
#[test]
fn the_clock_select_is_in_tccr1a() {
    for (cs, division) in [(1, 1), (2, 8), (3, 64), (4, 256), (5, 1024)] {
        let mut bench = bench();
        bench.write(TCCR0A, cs, 0);
        assert_eq!(bench.read(TCNT0L, 10 * division), 10, "CS1 = {cs}");
        assert_eq!(bench.read(TCNT0L, 11 * division - 1), 10, "CS1 = {cs}");
        bench.write(TCCR0A, 0, 11 * division - 1);
        assert_eq!(bench.read(TCNT0L, 20 * division), 10, "CS1 = 0 stops it");
    }
}

/// Table 12-4: CS1 = 6 counts the falling edges of T1, and 7 the rising ones.
#[test]
fn cs1_6_and_7_count_the_edges_of_t1() {
    for (cs, rising, falling) in [(6, 0, 1), (7, 1, 1)] {
        let mut bench = bench();
        bench.write(TCCR0A, cs, 0);
        bench.drive(bench.t0, Drive::High, 10);
        assert_eq!(bench.read(TCNT0L, 14), rising, "CS1 = {cs}");
        bench.drive(bench.t0, Drive::Low, 20);
        assert_eq!(bench.read(TCNT0L, 24), falling, "CS1 = {cs}");
    }
}

/// Section 12.7.2 and table 12-3: with CTC1, which is bit 3, "the counter is
/// cleared to zero when the counter value (TCNT1) matches the OCR1A".
#[test]
fn ctc1_clears_the_counter_at_ocr1a() {
    let mut bench = bench();
    bench.write(OCR0A, 9, 0);
    bench.write(TCCR0A, CTC_40 | 1, 0);
    assert_eq!((bench.read(TCNT0L, 9), bench.read(TIFR, 9)), (9, 0));
    assert_eq!((bench.read(TCNT0L, 10), bench.read(TIFR, 10) & OCF0A), (0, OCF0A));
}

/// Table 12-3: CTC1 is "X" in the 16-bit modes and the input capture modes.
#[test]
fn ctc1_does_nothing_in_the_other_modes() {
    for mode in [TCW, ICEN, TCW | ICEN] {
        let mut bench = bench();
        bench.write(TCCR0A, mode, 0);
        bench.write16(OCR0, 9, 0);
        bench.write(TCCR0A, mode | CTC_40 | 1, 0);
        assert_eq!(bench.read(TCNT0L, 20), 20, "{mode:#x}");
    }
}

/// Section 12.7.3: with TCW1 the counter "is a incrementing until it overruns
/// when it passes its maximum 16-bit value".
#[test]
fn tcw1_makes_the_counter_one_of_16_bits() {
    let mut bench = bench();
    bench.write(TCCR0A, TCW | 1, 0);
    assert_eq!((bench.read16(TCNT0, 0xFFFF), bench.read(TIFR, 0xFFFF) & TOV0), (0xFFFF, 0));
    assert_eq!((bench.read16(TCNT0, 0x1_0000), bench.read(TIFR, 0x1_0000) & TOV0), (0, TOV0));
}

/// Section 12.5: an edge on ICP1 copies the counter to OCR1A and sets ICF1.
#[test]
fn an_edge_on_icp1_captures_the_counter() {
    let mut bench = bench();
    bench.write(TCCR0A, ICEN | RISING | 1, 0);
    bench.drive(bench.icp, Drive::High, 100);
    assert_eq!(bench.read(TIFR, 120) & ICF0, ICF0);
    let captured = bench.read(OCR0A, 120);
    assert!((100..=102).contains(&captured), "{captured}");
}

/// Section 14.2.1: ACIC has "the input capture function in Timer/Counter1 to be
/// triggered by the analog comparator". ICP1 has no say then.
#[test]
fn with_acic_set_the_comparator_captures_and_icp1_does_not() {
    let mut bench = bench();
    bench.write(TCCR0A, ICEN | RISING | 1, 0);
    bench.drive(bench.aco, Drive::High, 20);
    bench.drive(bench.aco, Drive::Low, 30);
    assert_eq!(bench.read(TIFR, 40) & ICF0, 0, "ACIC is clear");
    bench.drive(bench.acic, Drive::High, 50);
    bench.drive(bench.icp, Drive::High, 60);
    assert_eq!(bench.read(TIFR, 80) & ICF0, 0);
    bench.drive(bench.aco, Drive::High, 100);
    assert_eq!(bench.read(TIFR, 120) & ICF0, ICF0);
    let captured = bench.read(OCR0A, 120);
    assert!((100..=102).contains(&captured), "{captured}");
}

/// The timer wakes for the edge of ACO that requests the interrupt.
#[test]
fn a_capture_of_aco_wakes_the_timer() {
    let mut bench = bench();
    bench.write(TIMSK, ICF0, 0);
    bench.write(TCCR0A, ICEN | RISING, 0);
    bench.drive(bench.acic, Drive::High, 50);
    bench.at(60, |timer, cx| timer.catch_up(60, cx)).unwrap();
    assert_eq!(bench.next_wake(60), None);
    bench.drive(bench.aco, Drive::High, 100);
    bench.at(100, |timer, cx| timer.catch_up(100, cx)).unwrap();
    let wake = bench.next_wake(100).expect("an edge is on its way");
    assert!((100..=102).contains(&wake), "{wake}");
}
