//! Tests of OPAMP1 in Stop mode: RM0456 rev 7 section 38.4.

use microsim_core::sim::net::SourceId;

use super::*;
use crate::pwr::u5::reg::SVMCR;

const OPAMP: u32 = 0x4600_5000;
const SYSCFG_CFGR1: u32 = 0x4600_0404;
/// A follower.
const CSR: u32 = 1 << 31 | 0b11 << 2 | 1;

/// The bench with OPAMP1 following a source.
fn following() -> (Bench, SourceId) {
    let mut b = bench();
    b.mcu.volts_set(3.3);
    // PA0 is not for EXTI here, but in analog mode.
    b.set(EXTI, 0).set(EXTI_IMR1, 0).modify(GPIOA, 0, 0b11);
    let pa0 = b.pa0;
    b.mcu.drive(pa0, Drive::HighZ);
    let (net, gnd) = (b.mcu.pad("PA0").unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.sim.source_add(net, gnd, 1.0);
    b.modify(RCC + APB3ENR, 0, 1 << 14 | 1 << 1);
    b.set(PWR + SVMCR, 1 << 30).set(SYSCFG_CFGR1, 1 << 9);
    b.set(OPAMP, CSR).after(Time::from_us(20));
    (b, source)
}

fn output(b: &Bench) -> Option<f64> {
    let volts = b.mcu.nets().voltage(b.mcu.pad("PA3").unwrap(), b.mcu.rails.gnd);
    volts.map(|volts| (volts * 1000.0).round() / 1000.0)
}

/// Table 365: "No effect, OPAMP registers content is kept."
#[test]
fn opamp1_works_in_stop_0_to_stop_2() {
    for lpms in 0..3 {
        let (mut b, source) = following();
        b.stop(lpms).after(Time::from_ms(1));
        assert!(b.stopped());
        assert_eq!(output(&b), Some(1.0));
        let now = b.mcu.now();
        b.mcu.nets_mut().source_set(source, 2.0, now);
        b.after(Time::from_us(20));
        assert!(b.stopped());
        assert_eq!(output(&b), Some(2.0), "Stop {lpms}");
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

/// Table 365: in Stop 3, "The OPAMP is disabled".
#[test]
fn stop_3_with_opamp1_on_is_refused() {
    let (mut b, _) = following();
    assert_eq!(b.sleep(3), refusal_of("OPAMP", "Stop 3 mode with an OPAMP on, which it disables"));
    let (mut b, _) = following();
    b.set(OPAMP, 0).stop(3);
}

/// Table 365: "The OPAMP registers are powered down and must be re-initialized
/// after exiting Standby mode."
#[test]
fn standby_switches_opamp1_off() {
    let (mut b, _) = following();
    b.sleep(4).unwrap();
    assert_eq!(output(&b), None);
}
