//! Tests of the DCMI and the PSSI over Stop mode.

use super::*;
use crate::dcmi::reg as dcmi;

/// RM0456 rev 7 table 6.
const DCMI: u32 = 0x4202_C000;
const PSSI: u32 = 0x4202_C400;
/// ENABLE of both (sections 41.5.1 and 42.5.1).
const ENABLE: u32 = 1 << 14;

/// The DCMI and the PSSI work in Run and Sleep mode only, and keep their
/// registers in Stop 1 (RM0456 rev 7 table 100).
#[test]
fn the_dcmi_and_the_pssi_have_to_be_disabled_in_stop_mode() {
    for (base, name) in [(DCMI, "DCMI"), (PSSI, "PSSI")] {
        let bench = || {
            let mut b = bench();
            b.modify(RCC + rcc::AHB2ENR1, 0, 1 << 12).modify(base + dcmi::IER, 0, 1 << 1);
            b
        };
        let mut b = bench();
        b.stop(1).press();
        assert_eq!(b.read(base + dcmi::IER), 1 << 1);
        let mut b = bench();
        b.modify(base + dcmi::CR, 0, ENABLE);
        let what = match name {
            "DCMI" => "Stop mode with a DCMI enabled",
            _ => "Stop mode with a PSSI enabled",
        };
        assert_eq!(b.sleep(1), refusal_of(name, what));
    }
}
