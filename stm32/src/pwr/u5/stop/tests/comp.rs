//! Tests of COMP1 in Stop mode: RM0456 rev 7 section 37.5 and table 100.

use super::*;
use crate::pwr::u5::reg::SVMCR;

const COMP: u32 = 0x4600_5400;
const SYSCFG_CFGR1: u32 = 0x4600_0404;
/// Table 186: IRQ 72.
const COMP_IRQ: u32 = 1 << 8;
/// Table 189.
const LINE: u32 = 1 << 17;
/// PB2 against VREFINT, in ultra-low-power mode, with EN.
const CSR: u32 = 0b11 << 18 | 0b001 << 8 | 0b0011 << 4 | 1;

/// The bench with COMP1 started, and its rising edge under EXTI.
fn comparing() -> (Bench, DriverId) {
    comparing_on(bench(), "PB2", COMP, CSR, LINE)
}

/// The same with a comparator whose register is at `csr`, whose positive input
/// `value` has on `pad`, and whose line is `line`.
fn comparing_on(mut b: Bench, pad: &str, csr: u32, value: u32, line: u32) -> (Bench, DriverId) {
    b.mcu.volts_set(3.3);
    let net = b.mcu.pad(pad).unwrap();
    let part = b.mcu.sim.component_add("sensor", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let input = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(input, Drive::Low);
    b.modify(RCC + APB3ENR, 0, 1 << 15 | 1 << 1);
    b.set(PWR + SVMCR, 1 << 30).set(SYSCFG_CFGR1, 1 << 9);
    b.set(csr, value).after(Time::from_us(300));
    b.modify(EXTI, 0, line).modify(EXTI_IMR1, 0, line).set(ISER2, COMP_IRQ);
    (b, input)
}

/// Table 360: "Comparator interrupts cause the device to exit Stop mode."
#[test]
fn comp1_wakes_the_chip_from_stop_0_to_stop_2() {
    for lpms in 0..3 {
        let (mut b, pb2) = comparing();
        b.stop(lpms).after(Time::from_ms(1));
        assert!(b.stopped());
        b.mcu.drive(pb2, Drive::High);
        b.after(Time::from_ms(1));
        assert!(!b.stopped(), "Stop {lpms}");
        assert_eq!(b.read(EXTI_RPR1) & LINE, LINE);
        assert_eq!(b.read(COMP), CSR | 1 << 30);
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

/// The same of COMP2, with PB6 against VREFINT and line 18.
#[test]
fn comp2_wakes_the_chip_from_stop_0_to_stop_2() {
    const LINE: u32 = 1 << 18;
    let csr = 0b11 << 18 | 0b01 << 8 | 0b0011 << 4 | 1;
    for lpms in 0..3 {
        let b = running_on(Config::new(crate::stm32u585::device()));
        let (mut b, pb6) = comparing_on(b, "PB6", COMP + 4, csr, LINE);
        b.stop(lpms).after(Time::from_ms(1));
        assert!(b.stopped());
        b.mcu.drive(pb6, Drive::High);
        b.after(Time::from_ms(1));
        assert!(!b.stopped(), "Stop {lpms}");
        assert_eq!(b.read(EXTI_RPR1) & LINE, LINE);
        assert_eq!(b.read(COMP + 4), csr | 1 << 30);
    }
}

/// Table 100: the comparators have no function in Stop 3.
#[test]
fn stop_3_with_comp1_on_is_refused() {
    let what = "Stop 3 mode, in which the comparators have no function, with EN of COMPx_CSR set";
    let (mut b, _) = comparing();
    assert_eq!(b.sleep(3), refusal_of("COMP", what));
    let (mut b, _) = comparing();
    b.set(COMP, 0).stop(3);
}

/// Section 37.5: the registers "must be reinitialized after exiting Standby
/// mode".
#[test]
fn standby_resets_comp1() {
    let (mut b, _) = comparing();
    b.sleep(4).unwrap();
    let output = b.mcu.nets().find(crate::comp::COMP1).unwrap();
    assert_eq!(b.mcu.nets().level(output), Level::Low);
}
