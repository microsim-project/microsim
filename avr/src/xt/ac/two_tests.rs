//! What the comparator of an ATtiny1627 does that those of the tinyAVR
//! 1-series do not. The test bench writes its registers, as the program would,
//! and drives the pins. The supply is 5 V. Section numbers are DS40002234B's.

use microsim_core::sim::net::Level;

use crate::xt::testing::{Bench, SLEEPER, assert_fault, volts};

const CTRLA: u32 = 0x680;
const MUXCTRLA: u32 = 0x682;
const DACREF: u32 = 0x684;
const STATUS: u32 = 0x687;
const VREF_CTRLA: u32 = 0xA0;
const PORTA_DIR: u32 = 0x400;

const ENABLE: u8 = 1 << 0;
const OUTEN: u8 = 1 << 6;
const STATE: u8 = 1 << 4;
/// Of MUXNEG.
const REFERENCE: u8 = 3;
/// Of VREF.CTRLA.
const VDD: u8 = 7;

/// An idle chip whose AC0 is on with `muxctrla`, with 1 V at P0.
fn bench(muxctrla: u8) -> Bench {
    let mut mcu = Bench::two(SLEEPER);
    mcu.volts_set(5.0);
    mcu.pin("PA7", volts(1.0));
    mcu.run_for(10);
    mcu.set(&[(MUXCTRLA, muxctrla), (CTRLA, ENABLE)]);
    mcu
}

/// Whether the output is high `cycles` from now.
fn is_high(mcu: &mut Bench, cycles: u64) -> bool {
    mcu.run_for(cycles);
    mcu.get(STATUS) & STATE != 0
}

/// Section 29.5.3: VDACREF = DACREF * VREF / 256, and DACREF is 0xFF after a
/// reset. Section 19.5.1 has the voltages.
#[test]
fn the_reference_is_divided() {
    for (level, reference) in [(0, 1.024), (1, 2.048), (2, 2.5), (3, 4.096), (VDD, 5.0)] {
        for dacref in [0xFF, 0x80, 1] {
            let mut mcu = Bench::two(SLEEPER);
            mcu.volts_set(5.0);
            assert_eq!(mcu.get(DACREF), 0xFF);
            let divided = reference * f64::from(dacref) / 256.0;
            mcu.pin("PA7", volts(divided - 0.002));
            mcu.set(&[(VREF_CTRLA, level), (MUXCTRLA, REFERENCE)]);
            if dacref != 0xFF {
                mcu.put(DACREF, dacref).unwrap();
            }
            mcu.put(CTRLA, ENABLE).unwrap();
            assert!(!is_high(&mut mcu, 2000), "{reference} V, {dacref}");
            mcu.pin("PA7", volts(divided + 0.002));
            assert!(is_high(&mut mcu, 20), "{reference} V, {dacref}");
        }
    }
}

/// Section 29.5.3: another DACREF or another supply is another voltage.
#[test]
fn the_output_follows_the_divider_and_the_supply() {
    let mut mcu = bench(REFERENCE);
    mcu.put(VREF_CTRLA, VDD).unwrap();
    assert!(!is_high(&mut mcu, 2000));
    mcu.put(DACREF, 48).unwrap();
    assert!(is_high(&mut mcu, 20));
    mcu.put(DACREF, 64).unwrap();
    assert!(!is_high(&mut mcu, 20));
    mcu.volts_set(3.6);
    assert!(is_high(&mut mcu, 20));
}

/// Table 3-1 and section 29.5.2: the four positive and three negative pins, and
/// the output.
#[test]
fn the_comparator_has_its_pins() {
    for (muxpos, positive) in ["PA7", "PB5", "PB1", "PB6"].into_iter().enumerate() {
        for (muxneg, negative) in ["PA6", "PB4", "PB0"].into_iter().enumerate() {
            let mut mcu = Bench::two(SLEEPER);
            mcu.volts_set(5.0);
            mcu.pin(positive, volts(2.0));
            mcu.pin(negative, volts(1.0));
            mcu.run_for(10);
            let muxctrla = (muxpos << 3 | muxneg) as u8;
            mcu.set(&[(PORTA_DIR, 1 << 5), (MUXCTRLA, muxctrla), (CTRLA, OUTEN | ENABLE)]);
            assert!(is_high(&mut mcu, 20), "{positive} and {negative}");
            assert_eq!(mcu.level("PA5"), Level::High);
            mcu.pin(negative, volts(3.0));
            assert!(!is_high(&mut mcu, 20), "{positive} and {negative}");
        }
    }
}

/// Table 33-21: the reference of 4.096 V needs a supply of 4.6 V.
#[test]
fn a_reference_that_the_supply_is_too_low_for_faults() {
    let mut mcu = Bench::two(SLEEPER);
    mcu.volts_set(3.3);
    mcu.set(&[(VREF_CTRLA, 3), (MUXCTRLA, REFERENCE)]);
    mcu.put(CTRLA, ENABLE).unwrap();
    assert_fault(&mcu.fault(), "AC0", "a voltage reference that VDD is too low for");
}
