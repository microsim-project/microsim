//! The analog comparator as Timer/Counter1's input capture source, with ACIC
//! (DS40002211A sections 17.6.1 and 25.2.2).

use super::*;

/// TCCR1B's ICES1 and CS10 (section 17.11.2).
const ICES1: u8 = 1 << 6;
const CS10: u8 = 1;
/// TIFR1's ICF1 (section 17.11.36).
const ICF1: u8 = 1 << 5;
/// The data-space addresses of TIFR1 and ICR1.
const TIFR1: u32 = 0x36;
const ICR1L: u32 = 0x86;

/// Write TCCR1B from r16 and ACSR from r19, then read ACSR into r24, and run
/// on.
const CAPTURE: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts TCCR1B, r16
        out ACSR, r19
        in r24, ACSR
    ready:
        .rept 400
        nop
        .endr
    halt:
        rjmp halt
    "
);

/// A chip that runs [`CAPTURE`] with `tccr1b` and `acsr`, AIN0 at `ain0` volts,
/// AIN1 at 2 V and ICP1 at `icp1`, with the source of AIN0 and of ICP1.
fn capturing(tccr1b: u8, acsr: u8, ain0: f64, icp1: f64) -> (Standalone, SourceId, SourceId) {
    let mut mcu = chip(board(), CAPTURE, tccr1b, 0, 0);
    mcu.cpu.r[19] = acsr;
    let ain0 = hold(&mut mcu, "PE2", ain0);
    hold(&mut mcu, "PE3", 2.0);
    let icp1 = hold(&mut mcu, "PD4", icp1);
    (mcu, ain0, icp1)
}

/// Step an instruction at a time, and return the cycle at which each of
/// `flags`, a register's address and a bit, first reads as set.
fn until_set<const N: usize>(mcu: &mut Standalone, flags: [(u32, u8); N]) -> [Option<u64>; N] {
    let mut set = [None; N];
    for _ in 0..300 {
        for ((addr, flag), set) in flags.iter().zip(&mut set) {
            if set.is_none() && mcu.read(*addr, Size::Byte).unwrap() as u8 & flag != 0 {
                *set = Some(mcu.cycles());
            }
        }
        mcu.step().unwrap();
    }
    set
}

/// Section 25.2.2: ACIC reads as written.
#[test]
fn acic_reads_as_written() {
    let (mut mcu, ..) = capturing(0, ACIC, 1.0, 0.0);
    step_to(&mut mcu, CAPTURE, "ready");
    assert_eq!(mcu.cpu.r[24] & ACIC, ACIC);
}

/// Section 25.2.2: with ACIC set, "the input capture function in
/// Timer/Counter1 [is] triggered by the Analog Comparator". Section 17.6.1 has
/// ACO "sampled using the same technique as for the Tn pin", as ICP1 is. An
/// ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/analog-edges.c`)
/// captures it in the cycle in which ACSR first reads it changed, as it
/// captures ICP1 in the cycle in which PINx would. ACI is set at the edge
/// after ACO changes. So ICF1 is set with ACO, a cycle before ACI, with TCNT1
/// in ICR1.
#[test]
fn acic_has_timer_counter1_capture_aco() {
    let (mut mcu, ain0, _) = capturing(ICES1 | CS10, ACIC, 1.0, 0.0);
    step_to(&mut mcu, CAPTURE, "ready");
    assert_eq!(mcu.read(TIFR1, Size::Byte), Ok(0), "no capture before ACO rises");
    mcu.sim.set_source(ain0, 3.0);
    let flags = [(ACSR.into(), ACO), (TIFR1, ICF1), (ACSR.into(), ACI)];
    let [aco, icf1, aci] = until_set(&mut mcu, flags).map(|set| set.expect("set"));
    assert_eq!((icf1, aci), (aco, aco + 1));
    let icr1 = mcu.read(ICR1L, Size::Byte).unwrap() | mcu.read(ICR1L + 1, Size::Byte).unwrap() << 8;
    assert_ne!(icr1, 0, "ICR1 holds a count");
}

/// Section 17.6.1: with ACIC set, the edge detector looks at ACO, and not at
/// ICP1.
#[test]
fn with_acic_set_an_edge_of_icp1_captures_nothing() {
    let (mut mcu, _, icp1) = capturing(ICES1 | CS10, ACIC, 1.0, 0.0);
    step_to(&mut mcu, CAPTURE, "ready");
    mcu.sim.set_source(icp1, VCC);
    assert_eq!(until_set(&mut mcu, [(TIFR1, ICF1)]), [None]);
}

/// Section 17.6.1: "Be aware that changing trigger source can trigger a
/// capture." With ICP1 high and ACO low, setting ACIC makes a falling edge.
#[test]
fn setting_acic_with_aco_and_icp1_apart_captures_their_difference() {
    for (tccr1b, captured) in [(0, true), (ICES1, false)] {
        let (mut mcu, ..) = capturing(tccr1b, ACIC, 1.0, VCC);
        step_to(&mut mcu, CAPTURE, "ready");
        let [captures] = until_set(&mut mcu, [(TIFR1, ICF1)]).map(|set| set.is_some());
        assert_eq!(captures, captured, "TCCR1B {tccr1b:#04b}");
    }
}
