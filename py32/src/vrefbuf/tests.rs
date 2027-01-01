//! Tests of VREFBUF against the PY32F032 Reference Manual (Chinese) V0.3
//! ("RM"). What the ADC makes of it is tested there.

use microsim_core::FindingKind;
use microsim_core::sim::net::Level;
use microsim_core::units::Capacitance;

use super::*;
use crate::py32f032::{Config, device};
use crate::py32l090;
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
        assert_eq!(levels, [value & EN != 0, value & 1 != 0, value & 2 != 0, false]);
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

/// The PY32L090 with `load` µF between PA0 and ground.
fn l090_bench(load: u64) -> Bench {
    let mut b =
        Bench::with(Config::new(py32l090::device()), 0x4001_0800).enable(RCC_APBENR2, ENABLE);
    let ends = [b.mcu.pad("PA0").unwrap(), b.mcu.rails.gnd];
    if load > 0 {
        let capacitance = Capacitance::from_pf(load * 1_000_000);
        b.mcu.sim.component_build("C1", None).element_add(Element::Capacitor { ends, capacitance });
    }
    b.at(100);
    b
}

/// PY32L090 Reference Manual (Chinese) V0.2 section 34.2.1, and PY32L090
/// Datasheet V1.4 table 5-46 for the typical voltages.
#[test]
fn the_py32l090_has_five_voltages_on_pa0() {
    let mut b = l090_bench(0);
    b.mcu.sim.allow(FindingKind::LoadCapacitor);
    for (select, volts) in [(0, 1.024), (1, 1.5), (2, 2.048), (3, 2.5), (4, 0.6)] {
        b.set(reg::CR, EN | select);
        assert_eq!(b.read(reg::CR), EN | select);
        let now = b.mcu.cycles();
        b.at(now + 1);
        let (pad, gnd) = (b.mcu.pad("PA0").unwrap(), b.mcu.rails.gnd);
        let at = b.mcu.nets().voltage(pad, gnd).unwrap();
        assert!((at - volts).abs() < 1e-3, "{at} V for {select}");
        let levels = SIGNALS.map(|signal| {
            let net = b.mcu.nets().find(signal).unwrap();
            u32::from(b.mcu.nets().level(net) == Level::High)
        });
        assert_eq!(levels, [1, select & 1, select >> 1 & 1, select >> 2]);
    }
    for value in [5, 6, 7, 1 << 4] {
        assert!(b.refused(reg::CR, value).contains("reserved"), "{value:#x}");
    }
}

/// Section 34.1 of the same: "PA0 needs an external capacitor of 1 µF, and has
/// to be in analog mode then. If PA0 is a GPIO, VREFBUF cannot be used."
#[test]
fn the_py32l090_needs_pa0_for_it() {
    let mut b = l090_bench(0);
    b.mcu.sim.allow(FindingKind::LoadCapacitor);
    b.set(reg::CR, EN);
    let found: Vec<_> = b.mcu.sim.findings().iter().map(|finding| finding.kind).collect();
    assert_eq!(found, [FindingKind::LoadCapacitor]);

    let mut b = l090_bench(1);
    b.set(reg::CR, EN).set(reg::CR, 0);
    b.or(0x4002_1034, 1); // RCC_IOPENR
    b.mcu.write(0x5000_0000, Size::Word, 0xEBFF_FFFC).unwrap(); // GPIOA_MODER
    let now = b.mcu.cycles();
    b.at(now + 2);
    assert!(b.refused(reg::CR, EN).contains("not in analog mode"));
}
