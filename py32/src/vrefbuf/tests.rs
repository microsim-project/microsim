//! Tests of VREFBUF against the PY32F032 Reference Manual (Chinese) V0.3
//! ("RM"). What the ADC makes of it is tested there.

use microsim_core::sim::net::Level;

use super::*;
use crate::py32f032::{Config, device};
use crate::testing::Bench;

const RCC_APBENR2: u32 = 0x4002_1040;
/// VREFBUFEN in RCC_APBENR2. RM section 8.7.15.
const ENABLE: u32 = 1 << 26;

fn bench() -> Bench {
    let mut b = Bench::with(Config::new(device()), 0x4001_0800).enable(RCC_APBENR2, ENABLE);
    b.at(100);
    b
}

/// RM section 31.1.1.
#[test]
fn cr_selects_the_voltage_and_switches_it_on() {
    let mut b = bench();
    assert_eq!(b.read(reg::CR), 0);
    for value in [EN, EN | 1, EN | 2, 2, 0] {
        b.set(reg::CR, value);
        assert_eq!(b.read(reg::CR), value);
        let now = b.mcu.cycles();
        b.at(now + 1);
        let levels = SIGNALS.map(|signal| {
            let net = b.mcu.nets().find(signal).unwrap();
            b.mcu.nets().level(net) == Level::High
        });
        assert_eq!(levels, [value & EN != 0, value & 1 != 0, value & 2 != 0]);
    }
}

/// The same: 11 has no voltage, and the other bits are reserved.
#[test]
fn reserved_values_are_refused() {
    let mut b = bench();
    for value in [0b11, 1 << 2, 1 << 4, 1 << 31] {
        assert!(b.refused(reg::CR, value).contains("reserved"), "{value:#x}");
    }
}

/// RM section 8.7.15 has its clock enable. No document says what stopping it
/// does while VREFBUF is on.
#[test]
fn the_clock_stays_while_it_is_on() {
    let mut b = bench();
    b.set(reg::CR, EN);
    let off = b.mcu.write(RCC_APBENR2, Size::Word, 0);
    assert!(off.unwrap_err().to_string().contains("clock of VREFBUF"));
    b.set(reg::CR, 0);
    b.mcu.write(RCC_APBENR2, Size::Word, 0).unwrap();
    assert!(b.unreadable(reg::CR).contains("clock disabled"));
}
