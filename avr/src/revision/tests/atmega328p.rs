//! The silicon revisions of the ATmega328P, A, B and D, from DS80000855C, whose
//! sections are cited. The erratum of the TWI is tested with its slave.

use microsim_core::FindingKind;
use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::part::SetupError;
use microsim_core::sim::net::Crystal;
use microsim_core::units::{Capacitance, Frequency};

use crate::adc::{ADCH, ADCL, ADCSRA, ADCSRB, ADMUX};
use crate::asm::Asm;
use crate::atmega328p;
use crate::chip::{Config, Standalone, Stop};
use crate::comparator::ACSR;
use crate::testing::{Board, build_for};
use crate::timer8::ASSR;

const WATCH_HZ: u64 = 32_768;

/// ADCSRA's ADEN, ADSC and ADIF with a division by 128, ADCSRB's ACME, ADMUX's
/// MUX3 and its REFS for AVCC, and ACSR's ACO.
const START: u8 = 0b1100_0111;
const ADIF: u16 = 1 << 4;
const ACME: u8 = 1 << 6;
const MUX3: u8 = 1 << 3;
const AVCC: u8 = 1 << 6;
const ACO: u8 = 1 << 5;

/// The ATmega328P as `revision`, on its RC oscillator at 8 MHz.
fn board(revision: &str) -> Board {
    let config = Config::new(atmega328p::device()).revision(revision).unwrap();
    Board::from(config).unprogram("CKDIV8").skip_start_up()
}

/// The kinds of the findings so far.
fn kinds(mcu: &Standalone) -> Vec<FindingKind> {
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

/// Chapter 1: revision D is the newest, and "were never released to production:
/// [...] Rev. C".
#[test]
fn the_revisions_are_a_b_and_d() {
    let config = || Config::new(atmega328p::device());
    assert_eq!(atmega328p::device().revision.as_deref(), Some("D"));
    for name in ["A", "B", "D"] {
        assert!(config().revision(name).is_ok(), "{name}");
    }
    let error = config().revision("C").unwrap_err();
    assert!(matches!(error, SetupError::Unknown { .. }), "{error}");
}

/// Section 2.2.1, of revisions A and B: "The 32 kHz oscillator does not work as
/// a system clock".
#[test]
fn the_low_frequency_crystal_oscillator_clocks_the_chip_from_revision_d_on() {
    let built = |revision, cksel| {
        let board = board(revision).crystal(WATCH_HZ).fuse("CKSEL", cksel);
        board.build().map(|_| ()).map_err(|error| error.to_string())
    };
    for cksel in [0b0100, 0b0101] {
        for revision in ["A", "B"] {
            let error = built(revision, cksel).unwrap_err();
            let why = format!("does not work as system clock in silicon revision {revision}");
            assert!(error.contains(&why), "{error}");
        }
        assert_eq!(built("D", cksel), Ok(()));
    }
}

/// Section 2.2.1, of revisions A and B: "if it used as an asynchronous timer,
/// it is inaccurate".
#[test]
fn a_watch_crystal_of_timer2_is_a_finding_before_revision_d() {
    let found = |revision| {
        let mut mcu = build_for(board(revision), |a| {
            // AS2.
            a.ldi(16, 1 << 5).sts(ASSR, 16).halt();
        });
        mcu.sim.allow(FindingKind::Erratum);
        let (input, output) = (mcu.pad("PB6").unwrap(), mcu.pad("PB7").unwrap());
        let pins = Pins { input, output, ground: mcu.rails.gnd };
        let mut y2 = mcu.sim.component_build("Y2", None);
        let crystal = Crystal::new(Frequency::from_hz(WATCH_HZ));
        crystal_add(&mut y2, pins, crystal, Capacitance::from_pf(12));
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        kinds(&mcu)
    };
    assert_eq!(found("A"), [FindingKind::Erratum]);
    assert_eq!(found("B"), [FindingKind::Erratum]);
    assert_eq!(found("D"), []);
}

/// The ATmega328P as `revision` on 5 V with AIN0 on 2 V, AIN1 on 3 V and ADC0
/// on 1 V, which runs `program`. What an erratum leads to does not stop it.
fn compared(revision: &str, program: impl FnOnce(&mut Asm)) -> Standalone {
    let mut mcu = build_for(board(revision), |a| {
        program(a);
        a.halt();
    });
    for kind in [
        FindingKind::Erratum,
        FindingKind::UndefinedRegister,
        FindingKind::UnknownInput,
        FindingKind::SetupTime,
    ] {
        mcu.sim.allow(kind);
    }
    mcu.volts_set(5.0);
    for (pin, volts) in [("PD6", 2.0), ("PD7", 3.0), ("PC0", 1.0)] {
        let net = mcu.pad(pin).unwrap();
        mcu.sim.source_add(net, mcu.rails.gnd, volts);
    }
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    mcu
}

/// Wait for longer than the comparator takes, and read ACSR into r20.
fn aco_read(a: &mut Asm) {
    for _ in 0..40 {
        a.nop();
    }
    a.lds(20, ACSR);
}

/// Section 2.4.1, of every revision: "If the ACME [...] bit in ADCSRB is set
/// while MUX3 in ADMUX is '1' [...], all MUXs are turned off until the ACME bit
/// is cleared." Clearing MUX3 does not turn them on again.
#[test]
fn acme_with_mux3_set_turns_the_multiplexer_off_until_acme_is_cleared() {
    for revision in ["A", "B", "D"] {
        // ADC0 is on the comparator's negative input but for the erratum.
        let off = compared(revision, |a| {
            a.ldi(16, MUX3).ldi(17, ACME).ldi(18, 0);
            a.sts(ADMUX, 16).sts(ADCSRB, 17).sts(ADMUX, 18);
            aco_read(a);
        });
        let findings = kinds(&off);
        assert_eq!(findings[0], FindingKind::Erratum, "{revision}");
        assert!(findings.len() > 1, "{revision}: ACSR has no defined value");
        let again = compared(revision, |a| {
            a.ldi(16, MUX3).ldi(17, ACME).ldi(18, 0);
            a.sts(ADMUX, 16).sts(ADCSRB, 17).sts(ADMUX, 18);
            a.sts(ADCSRB, 18).sts(ADCSRB, 17);
            aco_read(a);
        });
        assert_eq!(kinds(&again), [FindingKind::Erratum], "{revision}");
        assert_eq!(again.cpu.r[20] & ACO, ACO, "{revision}");
    }
}

/// The same section: "Clear the MUX3 bit before setting the ACME bit."
#[test]
fn acme_set_after_mux3_is_cleared_leaves_the_multiplexer_on() {
    let mcu = compared("D", |a| {
        a.ldi(16, MUX3).ldi(17, ACME).ldi(18, 0);
        a.sts(ADMUX, 16).sts(ADMUX, 18).sts(ADCSRB, 17);
        aco_read(a);
    });
    assert_eq!(kinds(&mcu), []);
    assert_eq!(mcu.cpu.r[20] & ACO, ACO);
}

/// The same section does not say whether MUX3 set after ACME turns the
/// multiplexer off as well. The model has it do so.
#[test]
fn mux3_set_after_acme_turns_the_multiplexer_off_too() {
    let mcu = compared("D", |a| {
        a.ldi(16, MUX3).ldi(17, ACME);
        a.sts(ADCSRB, 17).sts(ADMUX, 16);
    });
    assert_eq!(kinds(&mcu), [FindingKind::Erratum]);
}

/// The same section: "all MUXs are turned off", the ADC's too, so that a
/// conversion has no defined result.
#[test]
fn a_conversion_with_the_multiplexer_off_has_no_defined_result() {
    let converted = |mux: u8| {
        let mcu = compared("D", |a| {
            a.ldi(16, AVCC | mux).ldi(17, ACME).ldi(18, AVCC).ldi(19, START);
            a.sts(ADMUX, 16).sts(ADCSRB, 17).sts(ADMUX, 18).sts(ADCSRA, 19);
            let wait = a.here();
            // SBRS r20, ADIF.
            a.lds(20, ADCSRA).word(0xFF40 | ADIF.trailing_zeros() as u16).rjmp(wait);
            a.lds(21, ADCL).lds(22, ADCH);
        });
        (kinds(&mcu), u16::from_le_bytes([mcu.cpu.r[21], mcu.cpu.r[22]]))
    };
    let undefined = FindingKind::UndefinedRegister;
    assert_eq!(converted(MUX3).0, [FindingKind::Erratum, undefined, undefined]);
    // 1 V of 5 V.
    assert_eq!(converted(0), (vec![], 204));
}
