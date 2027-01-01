//! What the registers of VREF do on an ATtiny1627. What its reference is used
//! for is in the tests of the comparator. Section numbers are DS40002234B's.

use crate::xt::testing::{Bench, SLEEPER, assert_fault};

const CTRLA: u32 = 0xA0;
const CTRLB: u32 = 0xA1;

/// Sections 19.5.1 and 19.5.2: CTRLA has the reference of the comparator alone,
/// and CTRLB a bit for that and one for the ADC's.
#[test]
fn the_registers_keep_their_bits() {
    let mut mcu = Bench::two(SLEEPER);
    for (register, value, kept) in [(CTRLA, 0xFB, 3), (CTRLA, 0xFF, 7), (CTRLB, 0xFF, 7)] {
        mcu.put(register, value).unwrap();
        assert_eq!(mcu.get(register), kept, "{register:#x}");
    }
}

/// Section 19.5.1: 4 to 6 are reserved.
#[test]
fn a_reserved_voltage_faults() {
    for value in 4..=6 {
        let fault = Bench::two(SLEEPER).put(CTRLA, value).unwrap_err();
        assert_fault(&fault, "VREF", "a reserved voltage of a reference");
    }
}
