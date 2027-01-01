//! What the ports of an ATtiny1627 do that those of the tinyAVR 1-series do
//! not. Section numbers are DS40002234B's.

use microsim_core::sim::net::Drive::High;

use crate::xt::testing::{Bench, SLEEPER, assert_fault, config_two};

/// Section 17.5.11: PORTCTRL has the limit of the slew rate, SRL, for each
/// port. The simulation has no slew rate, so that it does nothing.
#[test]
fn portctrl_holds_the_limit_of_the_slew_rate() {
    let mut mcu = Bench::two(SLEEPER);
    for port in [0x400, 0x420, 0x440] {
        mcu.put(port + 0xA, 0xFF).unwrap();
        assert_eq!(mcu.get(port + 0xA), 1);
    }
}

/// Table 3-1 and section 7.8.2.4: with RSTPINCFG = 3, PB4 is the RESET pin, so
/// that its interrupt is not one of a pin's any more.
#[test]
fn an_interrupt_of_the_other_reset_pin_faults() {
    for (rstpincfg, is_taken) in [(1, false), (3, true)] {
        let mut mcu = Bench::with(config_two().fuse("RSTPINCFG", rstpincfg), SLEEPER);
        mcu.pin("PB4", High);
        mcu.run_for(10);
        // PB4CTRL, with ISC = BOTHEDGES.
        let result = mcu.put(0x434, 1);
        assert_eq!(result.is_err(), is_taken, "{result:?}");
        if let Err(fault) = result {
            assert_fault(&fault, "PORTB", "while it is the UPDI or RESET pin");
        }
    }
}
