//! Tests of OPAMP2 and of the dedicated inverting inputs on the STM32U585:
//! RM0456 rev 7 chapter 38 and DS13086 rev 10.

use super::*;
use crate::{Config, stm32u585};

/// OPAMP2_CSR, OPAMP2_OTR and OPAMP2_LPOTR.
const CSR2: u32 = 0x10;
const OTR2: u32 = 0x14;
const LPOTR2: u32 = 0x18;

fn bench_on(part: &str) -> Bench {
    let part = Box::leak(Box::new(stm32u585::part(part).unwrap()));
    let config = Config::new(part).params(Param::Typical).skip_start_up();
    let mut b = Bench::of(of(config));
    b.or(APB3ENR, OPAMPEN).us(1);
    b
}

fn bench() -> Bench {
    bench_on("STM32U585RITQ")
}

#[track_caller]
fn assert_at(b: &Bench, pin: &str, expected: f64) {
    let volts = b.at(pin).expect("the output has a voltage");
    assert!((volts - expected).abs() < 2e-4, "{volts} V, not {expected} V");
}

/// Table 363: OPAMP2 is on PA6, PA7 and PB0. "Before utilization, the OPA_RANGE
/// bit in OPAMP1_CSR must be set to 1" (section 38.3.2).
#[test]
fn opamp2_amplifies_on_its_own_pins() {
    let mut b = bench();
    b.volts("PA0", 1.0).volts("PA6", 0.5);
    b.set(reg::CSR, OPA_RANGE).set(CSR2, FOLLOWER & !OPA_RANGE).us(10);
    assert_at(&b, "PB0", 0.5);
    assert_eq!(b.at("PA3"), None, "OPAMP1 is off");
    b.set(CSR2, 0).set(CSR2, PGA & !OPA_RANGE | 1 << 4).us(40);
    assert_at(&b, "PB0", 2.0);
    b.set(reg::CSR, FOLLOWER).us(10);
    assert_at(&b, "PA3", 1.0);
    assert_at(&b, "PB0", 2.0);
    assert_eq!(b.kinds(), []);
    let gnd = b.mcu.rails.gnd;
    // PGA with PA7: 40 kΩ more to ground than its own at a gain of 4.
    let ends = [b.net("PA7"), gnd];
    b.resistor(ends, 40_000).volts("PA6", 0.3);
    b.set(CSR2, 0).set(CSR2, PGA & !OPA_RANGE & !VM_SEL | 1 << 4).us(40);
    assert_at(&b, "PB0", 2.1);
}

/// Table 363: VP_SEL has DAC1's second channel on OPAMP2.
#[test]
fn opamp2_has_the_second_channel_of_the_dac() {
    let mut b = bench();
    // DAC1EN is bit 6 of RCC_AHB3ENR. MODE2 011 is channel 2 on the peripherals
    // alone, without its buffer.
    b.or(AHB3ENR, 1 << 6).us(1);
    b.put(DAC + 0x3C, 0b011 << 16).put(DAC + 0x14, 2048);
    b.put(DAC, 1 << 16).us(8);
    b.set(reg::CSR, OPA_RANGE).set(CSR2, FOLLOWER & !OPA_RANGE | VP_SEL).us(100);
    assert_at(&b, "PB0", VDDA * 2048.0 / 4096.0);
}

/// Section 38.5.1: OPA_RANGE "must be set before enabling the OPAMP", and is
/// only in OPAMP1_CSR.
#[test]
fn opamp2_needs_opa_range_of_opamp1() {
    let mut b = bench();
    let clear = "an OPAMP on with OPA_RANGE clear, which is reserved";
    assert_eq!(b.refused(CSR2, FOLLOWER & !OPA_RANGE), clear);
    let reserved = "setting a reserved bit of an OPAMP register";
    assert_eq!(b.refused(CSR2, OPA_RANGE), reserved);
    b.set(reg::CSR, OPA_RANGE).set(CSR2, FOLLOWER & !OPA_RANGE);
    assert_eq!(b.refused(reg::CSR, 0), clear);
}

/// Section 38.5: each amplifier has the factory's trimming of its own, with
/// which its registers start.
#[test]
fn each_amplifier_is_trimmed_by_itself() {
    let mut b = bench();
    let (first, second) = (b.get(reg::OTR), b.get(OTR2));
    b.set(OTR2, 0x0101).set(LPOTR2, 0x0202);
    assert_eq!([b.get(reg::OTR), b.get(OTR2), b.get(LPOTR2)], [first, 0x0101, 0x0202]);
    b.set(OTR2, second).set(reg::CSR, OPA_RANGE);
    b.set(CSR2, (FOLLOWER | USERTRIM) & !OPA_RANGE);
    let what = "an OPAMP with a user trimming that is not its calibration's";
    assert_eq!(b.refused(OTR2, second ^ 0x1F), what);
}

/// DS13086 rev 10 table 27: OPAMPx_VINM is a ball of its own on some packages,
/// and VM_SEL 01 selects it (section 38.5.1).
#[test]
fn vm_sel_01_has_the_dedicated_input() {
    for (csr, [plus, out], minus) in
        [(reg::CSR, ["PA0", "PA3"], "OPAMP1_VINM"), (CSR2, ["PA6", "PB0"], "OPAMP2_VINM")]
    {
        let mut b = bench_on("STM32U585AII");
        let ends = [b.net(minus), b.mcu.rails.gnd];
        b.resistor(ends, 40_000).volts(plus, 0.3).set(reg::CSR, OPA_RANGE);
        let range = if csr == reg::CSR { OPA_RANGE } else { 0 };
        b.set(csr, PGA & !OPA_RANGE & !VM_SEL | range | 0b01 << 8 | 1 << 4).us(40);
        assert_at(&b, out, 2.1);
        // The pins PA1 and PA7 are not part of it.
        assert_eq!([b.at("PA1"), b.at("PA7")], [None, None]);
    }
    let what = "the dedicated input of an OPAMP, for which the package has no pin";
    let mut b = bench();
    b.set(reg::CSR, OPA_RANGE);
    assert_eq!(b.refused(CSR2, OPAEN | 0b01 << 8), what);
}

/// RM0456 rev 7 table 132: the switches need VDD or the booster with VDDA below
/// 2.4 V. ES0499 rev 12 and ES0553 rev 6 do not have the erratum of ES0587 rev
/// 6 section 2.9.1.
#[test]
fn the_analog_switches_need_a_supply_at_a_low_vdda_only() {
    for (vdda, cfgr1, is_finding) in
        [(3.3, 0, false), (2.0, 0, true), (2.0, ON_VDD, false), (2.0, BOOSTER, false)]
    {
        let mut b = bench();
        b.mcu.volts_set(vdda);
        b.allow(FindingKind::SetupTime).put(SYSCFG_CFGR1, cfgr1).us(1);
        b.volts("PA0", 0.5).set(reg::CSR, FOLLOWER).us(20);
        let found = b.mcu.sim.findings().iter().any(|finding| finding.by.contains("2.4 V"));
        assert_eq!(found, is_finding, "{vdda} V {cfgr1:#x}: {:?}", b.kinds());
    }
}
