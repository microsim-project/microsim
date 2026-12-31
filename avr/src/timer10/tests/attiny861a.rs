//! What the ATtiny861A's Timer/Counter1 has otherwise than the ATmega32U4's
//! Timer/Counter4, from doc8197C chapter 12.

use super::*;
use crate::fast_pll::{CpuSource, FastPll};

const FAULT_VECTOR: u32 = 18;

/// The flags in TIFR and their enable bits in TIMSK, sections 12.12.13 and
/// 12.12.14.
const OCF1D: u8 = 1 << 7;
const TOV1: u8 = 1 << 2;

/// Timer/Counter1 as on the ATtiny861A.
fn tiny() -> Bench {
    let flags = [(OCF1D, OCFD), (1 << 6, OCFA), (1 << 5, OCFB), (TOV1, TOV)];
    let vectors = Vectors { compa: 3, compb: 4, compd: 17, ovf: 5 };
    bench_of(Layout::default().with_flags(flags), vectors, |source| {
        Kind::Attiny261(Protection { vector: FAULT_VECTOR, source })
    })
}

/// The timer in fast PWM mode with all of its outputs on pins, and TCCR1D set
/// to `tccrd`.
fn protected(tccrd: u8) -> Bench {
    let mut bench = tiny();
    let com = com(A, COM_TOGGLE) | com(B, COM_TOGGLE);
    bench.write(TCCR4A, com | TCCR4A_PWM_A | TCCR4A_PWM_B, 0).unwrap();
    bench.write(TCCR4C, com | com_d(COM_TOGGLE) | TCCR4C_PWM, 0).unwrap();
    bench.write10(OCR4A, 100, 0).unwrap();
    bench.write(TCCR4D, tccrd, 0).unwrap();
    bench.start(1, 0);
    bench
}

/// Drive INT0, or ACO, at the clock edge `cycle`.
fn drive(bench: &mut Bench, source: usize, drive: Drive, cycle: u64) {
    let time = bench.clock.time_of_edge(cycle);
    bench.sim.nets_mut().drive(bench.sources[source], drive, time);
}

fn has_outputs(bench: &Bench) -> bool {
    (0..6).any(|i| last(bench, i, 1)[0].1 != Level::Floating)
}

const INT0: usize = 0;
const ACO: usize = 1;

/// Section 12.10: "When Fault Protection is triggered, the COM1x bits are
/// cleared, Output Comparators are disconnected from the PWM output pins", and
/// "FPEN1 is automatically cleared at the same system clock". The edge is the
/// one FPES1 selects.
#[test]
fn a_fault_disconnects_the_outputs() {
    for (fpes, edge) in [(TCCR4D_FPES, 50), (0, 70)] {
        let mut bench = protected(TCCR4D_FPEN | fpes);
        drive(&mut bench, INT0, Drive::High, 50);
        drive(&mut bench, INT0, Drive::Low, 70);
        bench.run_to(edge).unwrap();
        assert!(has_outputs(&bench));
        assert_eq!(bench.read(TCCR4D, edge), TCCR4D_FPEN | fpes);
        bench.run_to(edge + 3).unwrap();
        assert!(!has_outputs(&bench));
        assert_eq!(bench.read(TCCR4D, edge + 3), TCCR4D_FPF | fpes);
        assert_eq!(bench.read(TCCR4A, edge + 3), TCCR4A_PWM_A | TCCR4A_PWM_B);
        assert_eq!(bench.read(TCCR4C, edge + 3), TCCR4C_PWM);
        assert_eq!(bench.read10(TCNT4, edge + 3), edge as u16 + 3, "the counter goes on");
    }
}

/// Section 12.12.4: FPEN1 "activates the Fault Protection Mode". Figure 12-19
/// has it between the edge detector and the flag.
#[test]
fn an_edge_without_fpen1_does_nothing() {
    let mut bench = protected(TCCR4D_FPES | TCCR4D_FPIE);
    drive(&mut bench, INT0, Drive::High, 50);
    bench.run_to(60).unwrap();
    assert!(has_outputs(&bench));
    assert_eq!(bench.read(TCCR4D, 60), TCCR4D_FPES | TCCR4D_FPIE);
}

/// Section 12.10.1: FPAC1 selects ACO as the source.
#[test]
fn fpac1_takes_the_fault_from_the_comparator() {
    for (fpac, source, other) in [(0, INT0, ACO), (TCCR4D_FPAC, ACO, INT0)] {
        let mut bench = protected(TCCR4D_FPEN | TCCR4D_FPES | fpac);
        drive(&mut bench, other, Drive::High, 50);
        bench.run_to(60).unwrap();
        assert!(has_outputs(&bench));
        drive(&mut bench, source, Drive::High, 70);
        bench.run_to(80).unwrap();
        assert!(!has_outputs(&bench));
    }
}

/// Section 12.10.2: the noise canceler "introduces an additional delay of four
/// system clock cycles", and drops what is shorter.
#[test]
fn fpnc1_delays_the_fault_by_four_cycles() {
    let disconnected_at = |fpnc: u8, width: u64| {
        let mut bench = protected(TCCR4D_FPEN | TCCR4D_FPES | fpnc);
        drive(&mut bench, INT0, Drive::High, 50);
        drive(&mut bench, INT0, Drive::Low, 50 + width);
        // The chip has the timer look at INT0 as it changes.
        (0..=90).for_each(|cycle| bench.run_to(cycle).unwrap());
        (!has_outputs(&bench)).then(|| last(&bench, OC_A, 1)[0].0)
    };
    let at = disconnected_at(0, 20).unwrap();
    assert_eq!(disconnected_at(TCCR4D_FPNC, 20), Some(at + 4));
    assert_eq!(disconnected_at(TCCR4D_FPNC, 3), None);
}

/// Section 12.12.4: FPF1 requests the interrupt with FPIE1 set, and "is cleared
/// by hardware when executing the corresponding interrupt handling vector" or
/// by "writing a logical one to the flag".
#[test]
fn fpf1_requests_its_vector_until_it_is_cleared() {
    let faulted = |fpie: u8| {
        let mut bench = protected(TCCR4D_FPEN | TCCR4D_FPES | fpie);
        drive(&mut bench, INT0, Drive::High, 50);
        bench.run_to(60).unwrap();
        bench
    };
    let requested = |bench: &Bench| bench.timer.interrupts(61) & 1 << FAULT_VECTOR != 0;
    assert!(!requested(&faulted(0)));
    let mut bench = faulted(TCCR4D_FPIE);
    assert!(requested(&bench));
    bench.timer.acknowledge(FAULT_VECTOR);
    assert!(!requested(&bench));
    let mut bench = faulted(TCCR4D_FPIE);
    bench.write(TCCR4D, TCCR4D_FPIE, 61).unwrap();
    assert!(requested(&bench), "a zero leaves the flag");
    bench.write(TCCR4D, TCCR4D_FPIE | TCCR4D_FPF, 61).unwrap();
    assert!(!requested(&bench));
    bench.write(TCCR4D, TCCR4D_FPF, 61).unwrap();
    assert_eq!(bench.read(TCCR4D, 61), 0, "a one does not set it");
}

/// Section 12.12.3: "Writing to bits COM1A1S and COM1A0S will also change bits
/// COM1A1 and COM1A0 in TCCR1A", and the other way round.
#[test]
fn the_shadow_bits_in_tccr1c_change_tccr1a() {
    let mut bench = tiny();
    let com = com(A, COM_CLEAR) | com(B, COM_SET);
    bench.write(TCCR4C, com, 0).unwrap();
    assert_eq!((bench.read(TCCR4A, 0), bench.read(TCCR4C, 0)), (com, com));
    assert!([OC_A, OC_B].iter().all(|&i| last(&bench, i, 1)[0].1 != Level::Floating));
    bench.write(TCCR4A, 0, 0).unwrap();
    assert_eq!(bench.read(TCCR4C, 0), 0);
}

/// Sections 12.12.5 and 12.12.8: bits 7 and 6 of TCCR1E, and 7 to 2 of TC1H,
/// "are reserved and always read zero".
#[test]
fn the_bits_of_the_update_lock_and_the_enhanced_mode_are_reserved() {
    let mut bench = tiny();
    bench.write(TCCR4E, 0xFF, 0).unwrap();
    bench.write(TC4H, 0xFF, 0).unwrap();
    assert_eq!((bench.read(TCCR4E, 0), bench.read(TC4H, 0)), (0x3F, 0x03));
}

/// Sections 12.12.13 and 12.12.14: the timer's flags in the registers that
/// Timer/Counter0 has too.
#[test]
fn tifr_and_timsk_have_the_timers_flags_in_their_places() {
    let mut bench = tiny();
    bench.write(TIMSK4, 0xFF, 0).unwrap();
    assert_eq!(bench.read(TIMSK4, 0), 0b1110_0100);
    bench.write10(OCR4D, 5, 0).unwrap();
    bench.write10(OCR4A, 0x3FF, 0).unwrap();
    bench.write10(OCR4B, 0x3FF, 0).unwrap();
    bench.start(1, 0);
    assert_eq!(bench.read(TIFR4, 6), OCF1D);
    assert_eq!(bench.read(TIFR4, 256), OCF1D | TOV1);
    bench.write(TIFR4, !OCF1D, 256).unwrap();
    assert_eq!(bench.read(TIFR4, 256), OCF1D);
}

/// Section 12.3.1 and table 12-17: with PCKE set the timer counts on PCK, eight
/// times as fast as an RC oscillator that clocks the CPU too. Section 12.2.4:
/// "The system clock frequency must be lower than half of the PCK frequency",
/// which is one third for the ATtiny85.
#[test]
fn the_timer_counts_on_a_pck_faster_than_twice_the_system_clock() {
    let counted = |lsm: u8, source: CpuSource, clkps: u8| {
        let mut bench = tiny();
        let rate = if source == CpuSource::Pll { 16_000_000 } else { 8_000_000 };
        bench.clock = Clock::new(rate >> clkps);
        let mut pll = FastPll::new(8_000_000.into(), source, clkps);
        pll.write(lsm | 1 << 1, 0, &bench.clock, Some(5.0)).unwrap();
        pll.write(lsm | 1 << 1 | 1 << 2, 10_000, &bench.clock, Some(5.0)).unwrap();
        bench.shared.fast_clock = pll.timer_clock();
        bench.at(10_000, |timer, cx| timer.catch_up(10_000, cx)).unwrap();
        bench.start(1, 10_000);
        bench.run_to(10_010).map(|()| bench.read10(TCNT4, 10_010))
    };
    assert_eq!(counted(0, CpuSource::Rc, 0), Ok(80));
    assert_eq!(counted(1 << 7, CpuSource::Rc, 0), Ok(40));
    assert_eq!(counted(0, CpuSource::Pll, 0), Ok(40));
}

/// The timer looks at its source only while a fault would do something.
#[test]
fn the_timer_wakes_for_a_fault_only_while_fpen1_is_set() {
    for (fpen, wakes) in [(0, false), (TCCR4D_FPEN, true)] {
        let mut bench = tiny();
        bench.write(TCCR4D, fpen | TCCR4D_FPES, 0).unwrap();
        bench.at(10, |timer, cx| timer.catch_up(10, cx)).unwrap();
        drive(&mut bench, INT0, Drive::High, 10);
        assert_eq!(bench.next_wake(10), wakes.then_some(11));
    }
}
