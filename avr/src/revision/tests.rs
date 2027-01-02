//! The silicon revisions of the ATtiny25, ATtiny45 and ATtiny85, from doc2586Q,
//! and of the ATmega328P, from DS80000855C.

mod atmega328p;

use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_core::part::SetupError;
use microsim_core::sim::Time;

use crate::chip::{Config, Stop};
use crate::device::Device;
use crate::testing::build_for;
use crate::{atmega168p, attiny25, attiny45, attiny85};

type Revision = (&'static str, bool, bool);
type Chip = (fn() -> &'static Device, &'static [Revision]);

/// Each chip and its revisions, the newest last, with whether each has BODS and
/// the enhanced power-on reset.
const REVISIONS: [Chip; 3] = [
    (attiny25::device, &[("D", false, false), ("E", true, true), ("F", true, true)]),
    (attiny45::device, &[("F", true, false), ("G", true, true)]),
    (attiny85::device, &[("B", false, false), ("C", true, true)]),
];

fn config(device: &'static Device) -> Config {
    Config::new(device).unprogram("CKDIV8").skip_start_up()
}

/// Section 7.2.1: BODS and BODSE are in the ATtiny25 from revision E, the
/// ATtiny45 from D and the ATtiny85 from C. Section 7.5.1: they read as zero in
/// the others.
#[test]
fn bods_is_there_from_the_revision_of_section_7_2_1() {
    let bods = |config: Config| {
        let mut mcu = build_for(config, |a| {
            // MCUCR is I/O address 0x35, with BODS bit 7 and BODSE bit 2.
            a.ldi(16, 0x84).ldi(17, 0x80).out(0x35, 16).input(19, 0x35);
            a.out(0x35, 17).input(20, 0x35).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        [mcu.cpu.r[19], mcu.cpu.r[20]]
    };
    for (device, revisions) in REVISIONS {
        for &(name, has_bods, _) in revisions {
            let expected = if has_bods { [0x04, 0x80] } else { [0, 0] };
            let revision = config(device()).revision(name).unwrap();
            assert_eq!(bods(revision), expected, "{} {name}", device().name);
        }
        assert_eq!(bods(config(device())), [0x04, 0x80], "the newest");
    }
}

/// Sections 21.5.1 and 21.5.2: the ATtiny25 has the enhanced power-on reset
/// from revision E, the ATtiny45 from G and the ATtiny85 from C. Table 21-6: as
/// VCC rises it releases the chip at 1.4 V. Table 21-5: the standard one does
/// at 1.0 V.
#[test]
fn the_power_on_reset_is_that_of_the_revision() {
    let held_at = |config: Config, volts: f64| {
        let mut mcu = build_for(config.params(Param::Typical), |a| {
            a.rjmp(0);
        });
        for kind in [
            FindingKind::SupplyRange,
            FindingKind::UnknownInput,
            FindingKind::Unpowered,
            FindingKind::SpeedGrade,
        ] {
            mcu.sim.allow(kind);
        }
        mcu.volts_set(volts);
        assert_eq!(mcu.advance_to(Time::from_us(50)), Ok(Stop::Deadline));
        mcu.chip.held_in_reset()
    };
    for (device, revisions) in REVISIONS {
        for &(name, _, enhanced) in revisions {
            let revision = || config(device()).revision(name).unwrap();
            let held = [0.99, 1.01, 1.39, 1.41].map(|volts| held_at(revision(), volts));
            assert_eq!(held, [true, enhanced, enhanced, false], "{} {name}", device().name);
        }
    }
}

/// The parameters have the limits of the revision: tables 21-5 and 21-6.
#[test]
fn the_parameters_are_those_of_the_revision() {
    let set = |revision: &str, volts: &str| {
        config(attiny85::device()).revision(revision).unwrap().param("VPOT(rising)", volts).is_ok()
    };
    assert_eq!([set("B", "0.8 V"), set("C", "0.8 V")], [true, false]);
    assert_eq!([set("B", "1.5 V"), set("C", "1.5 V")], [false, true]);
    let standard = config(attiny85::device()).param("VPOT(rising),standard", Param::Typical);
    assert!(standard.is_err());
}

/// A later choice counts, and one that the description does not list is
/// refused: section 27.3.2 has revision A with an erratum that is not modelled.
#[test]
fn a_revision_that_is_not_listed_is_refused() {
    let config = config(attiny85::device());
    let newest = config.clone().revision("B").unwrap().revision("C").unwrap();
    assert!(std::ptr::eq(newest.device, attiny85::device()));
    let error = config.revision("A").unwrap_err();
    assert!(matches!(error, SetupError::Unknown { .. }), "{error}");
    let error = Config::new(atmega168p::device()).revision("A").unwrap_err();
    assert!(error.to_string().contains("lists no silicon revisions"), "{error}");
}
