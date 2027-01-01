//! What the RTC of an ATtiny1627 does that that of the tinyAVR 1-series does
//! not. Section numbers are DS40002234B's.

use crate::xt::testing::{Bench, SLEEPER, assert_fault};

const CTRLA: u32 = 0x140;
const STATUS: u32 = 0x141;
const CALIB: u32 = 0x146;
const CNT: u32 = 0x148;

const CORREN: u8 = 1 << 2;
const RTCEN: u8 = 1 << 0;
const CTRLABUSY: u8 = 1 << 0;

/// Sections 23.13.1 and 23.13.7: the 2-series has CORREN in CTRLA, and CALIB
/// with SIGN and ERROR. With no error to correct, the counter counts as
/// without it.
#[test]
fn the_correction_of_the_crystal_has_its_registers() {
    let mut mcu = Bench::two(SLEEPER);
    for value in [0xFF, 0x80, 0x2A, 0] {
        mcu.put(CALIB, value).unwrap();
        assert_eq!(mcu.get(CALIB), value);
    }
    mcu.put(CTRLA, CORREN | RTCEN).unwrap();
    assert_eq!(mcu.get(STATUS) & CTRLABUSY, CTRLABUSY);
    // 20 cycles of 32768 Hz, at 20 MHz / 6.
    mcu.run_for(20 * 102);
    assert_eq!(mcu.get(CTRLA), CORREN | RTCEN);
    let count = mcu.get(CNT);
    assert!((16..=19).contains(&count), "{count}");
}

/// Section 23.6: the prescaler adds or leaves out ERROR of a million cycles,
/// "spread throughout a million-cycle interval". It does not say which.
#[test]
fn a_correction_of_the_crystal_faults() {
    for (first, then) in [((CALIB, 0x81), (CTRLA, CORREN)), ((CTRLA, CORREN), (CALIB, 1))] {
        let mut mcu = Bench::two(SLEEPER);
        mcu.put(first.0, first.1).unwrap();
        let fault = mcu.put(then.0, then.1).unwrap_err();
        assert_fault(&fault, "RTC", "the correction of the crystal's error");
    }
}
