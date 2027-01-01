//! What the clocks and the supply have to be.

use microsim_core::units::Frequency;

use super::*;

#[test]
fn the_registers_need_hclk_alone() {
    let mut b = Bench::new();
    b.modify(RCC + rcc::CR, HSI48ON, 0).pass(Time::from_us(1));
    assert_eq!(b.set(reg::DAINTMSK, 5).read(reg::DAINTMSK), 5);
    b.modify(RCC + rcc::AHB2ENR1, OTG_BIT, 0);
    let refused = b.mcu.read(OTG, Size::Word).unwrap_err().to_string();
    assert!(refused.contains("clock disabled in RCC_AHB2ENR1"), "{refused}");
}

/// USB 2.0 section 7.1.11 has a full-speed device within 0.25%.
#[test]
fn an_answer_with_a_clock_more_than_a_quarter_of_a_percent_off_is_a_fault() {
    for (khz, answers) in [(47_870, false), (47_900, true), (48_100, true), (48_130, false)] {
        let hsi48 = Frequency::from_khz(khz);
        let mut b = Bench::of(config().param("fHSI48", hsi48).unwrap());
        b.attach().host_reset();
        b.set_up().set(ins(0, 0), CNAK);
        let answer = b.try_in(&mut Pipe::new(0, 0));
        assert_eq!(answer.is_ok(), answers, "{khz} {answer:?}");
        assert!(answers || answer.unwrap_err().contains("0.25%"));
    }
}

/// Section 72.4.3: "the AHB frequency must be higher than 14.2 MHz".
#[test]
fn an_answer_with_a_slow_hclk_is_a_fault() {
    let mut b = Bench::ready();
    // HPRE for a division by 2.
    b.modify(RCC + rcc::CFGR2, 0b1111, 0b1000);
    let fault = b.try_in(&mut Pipe::new(0, 0)).unwrap_err();
    assert!(fault.contains("HCLK below 14.2 MHz"), "{fault}");
}

/// Section 10.7.1, table 100: "OTG_FS and USB are functional in voltage scaling
/// range 1, 2, and 3."
#[test]
fn an_answer_in_range_4_is_a_fault() {
    let mut b = Bench::ready();
    b.modify(PWR + VOSR, 0b11 << 16, 0);
    let fault = b.try_in(&mut Pipe::new(0, 0)).unwrap_err();
    assert!(fault.contains("in voltage range 4"), "{fault}");
}

/// Table 758.
#[test]
fn trdt_has_a_least_value_for_hclk() {
    for (mhz, least) in [
        (14.2, 0xF),
        (14.9, 0xF),
        (15.0, 0xE),
        (16.0, 0xD),
        (17.2, 0xC),
        (18.5, 0xB),
        (20.0, 0xA),
        (21.8, 9),
        (24.0, 8),
        (27.5, 7),
        (31.9, 7),
        (32.0, 6),
        (160.0, 6),
    ] {
        assert_eq!(turnaround_least((mhz * 1e6) as u64), least, "{mhz}");
    }
}

/// The reset value of TRDT is 5, below every least value.
#[test]
fn a_trdt_below_the_least_is_a_finding_once_for_each_reset() {
    for trdt in [5, 0xC, 0xD] {
        let mut b = Bench::ready();
        b.mcu.sim.allow(FindingKind::UndefinedRegister);
        b.set(reg::GUSBCFG, FDMOD | trdt << 10).host_reset();
        for _ in 0..2 {
            assert_eq!(b.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
        }
        let findings = b.mcu.sim.findings();
        assert_eq!(findings.len(), usize::from(trdt < 0xD), "{trdt} {findings:?}");
        assert!(findings.iter().all(|finding| finding.by.contains("table 758")));
    }
}

#[test]
fn stopping_the_clock_in_rcc_while_it_is_attached_is_a_fault() {
    let mut b = Bench::attached();
    let value = b.mcu.read(RCC + rcc::AHB2ENR1, Size::Word).unwrap();
    let refused = b.mcu.write(RCC + rcc::AHB2ENR1, Size::Word, value & !OTG_BIT).unwrap_err();
    assert!(refused.to_string().contains("the OTG_FS while it is attached"), "{refused}");
    let mut b = Bench::attached();
    b.set(reg::DCTL, SDIS).modify(RCC + rcc::AHB2ENR1, OTG_BIT, 0);
}

/// Without the 48 MHz clock the device misses what the host says.
#[test]
fn signalling_without_the_clock_is_a_fault() {
    let mut b = Bench::attached();
    b.modify(RCC + rcc::CR, HSI48ON, 0).pass(Time::from_ms(1));
    let fault = b.try_run(async |mut host| host.reset().await).unwrap_err();
    assert!(fault.contains("without USB_ker_ck"), "{fault}");
}

/// OTGRST of RCC_AHB2RSTR1 detaches the device and resets its registers.
#[test]
fn a_reset_in_rcc_detaches_the_device() {
    let mut b = Bench::ready();
    b.modify(RCC + rcc::AHB2RSTR1, 0, OTG_BIT).modify(RCC + rcc::AHB2RSTR1, OTG_BIT, 0);
    b.pass(Time::from_us(1));
    assert!(!b.is_pulled_up());
    assert_eq!([reg::GCCFG, reg::DCTL, reg::GRXFSIZ].map(|at| b.read(at)), [0, SDIS, 0x200]);
    b.attach().host_reset();
    b.set_up().set(ins(0, 0), CNAK);
    assert_eq!(b.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
    b.mcu.reset(Reset::External).unwrap();
    b.pass(Time::from_us(1));
    assert!(!b.is_pulled_up());
}
