//! Sessions, attaching and detaching: sections 72.6.1 and 72.6.2.

use microsim_core::sim::net::SourceId;

use super::*;

/// The same as [`Bench::attach`], but for the session.
fn without_session() -> Bench {
    let mut b = Bench::new();
    b.set(reg::GUSBCFG, FDMOD | 0xD << 10 | PHYSEL).set(reg::DCFG, RSVD_DCFG | 0b11);
    b.set(reg::GINTSTS, u32::MAX).set(reg::DCTL, 0);
    b
}

/// A source at `volts` on PA9, which is VBUS.
fn vbus(b: &mut Bench, volts: f64) -> SourceId {
    let (pad, gnd) = (b.mcu.pad("PA9").unwrap(), b.mcu.rails.gnd);
    b.modify(GPIOA, 0, 0b11 << 18);
    b.mcu.sim.source_add(pad, gnd, volts)
}

/// Section 72.6.2: with VBUS the OTG_FS "automatically connects the DP pull-up
/// resistor [...] and generates the session request interrupt". Below B-session
/// valid it "automatically disconnects and the session end detected [...]
/// interrupt is generated". VBDEN enables the comparators.
#[test]
fn vbus_starts_and_ends_the_session() {
    let mut b = without_session();
    let source = vbus(&mut b, 0.0);
    b.set(reg::GCCFG, PWRDWN | VBDEN).pass(Time::from_us(1));
    // The thresholds are those of VBUS valid and of SEDET.
    for (volts, is_valid) in [(4.3, false), (4.5, true), (0.9, true), (0.7, false), (4.3, false)] {
        b.mcu.sim.source_set(source, volts);
        b.pass(Time::from_us(2));
        assert_eq!(b.is_pulled_up(), is_valid, "{volts}");
        assert_eq!(b.read(reg::GOTGCTL) & BSVLD != 0, is_valid, "{volts}");
    }
    assert_eq!(b.read(reg::GOTGINT), SEDET);
    assert_eq!(b.read(reg::GINTSTS) & (SRQINT | OTGINT), SRQINT | OTGINT);
    b.set(reg::GOTGINT, SEDET).set(reg::GINTSTS, SRQINT);
    assert_eq!(b.read(reg::GINTSTS) & (SRQINT | OTGINT), 0);
    // Without VBDEN nothing looks at VBUS.
    b.set(reg::GCCFG, PWRDWN);
    b.mcu.sim.source_set(source, 5.0);
    b.pass(Time::from_us(2));
    assert!(!b.is_pulled_up());
}

/// Section 72.15.1: BVALOEN has BVALOVAL override the session.
#[test]
fn bvaloval_overrides_vbus() {
    let mut b = without_session();
    b.set(reg::GCCFG, PWRDWN).pass(Time::from_us(1));
    assert!(!b.is_pulled_up());
    b.set(reg::GOTGCTL, BVALOVAL).pass(Time::from_us(1));
    assert!(!b.is_pulled_up());
    b.set(reg::GOTGCTL, BVALOVAL | BVALOEN).pass(Time::from_us(1));
    assert!(b.is_pulled_up());
    assert_eq!(b.read(reg::GOTGCTL), BVALOVAL | BVALOEN | BSVLD | CIDSTS);
    b.set(reg::GOTGCTL, BVALOEN).pass(Time::from_us(1));
    assert!(!b.is_pulled_up());
}

/// Sections 72.15.15 and 72.15.34: PWRDWN activates the transceiver, and SDIS
/// disconnects the device.
#[test]
fn the_pull_up_needs_pwrdwn_and_no_sdis() {
    let mut b = Bench::attached();
    assert!(b.is_pulled_up());
    b.set(reg::DCTL, SDIS).pass(Time::from_us(1));
    assert!(!b.is_pulled_up());
    b.set(reg::DCTL, 0).pass(Time::from_us(1));
    assert!(b.is_pulled_up());
    b.set(reg::GCCFG, 0).pass(Time::from_us(1));
    assert!(!b.is_pulled_up());
}

/// Section 72.15.1: CIDSTS is 0 for an A-device, whose cable has ID on ground.
#[test]
fn a_low_id_is_host_mode() {
    let mut b = without_session();
    b.modify(GPIOA, 0b11 << 20, 0b10 << 20).modify(GPIOA + 0x24, 0xF << 8, 10 << 8);
    b.pass(Time::from_us(1));
    assert_eq!(b.read(reg::GINTSTS) & CIDSCHG, 0);
    let pad = b.mcu.pad("PA10").unwrap();
    let mut part = b.mcu.sim.component_build("a cable", None).on(b.mcu.rails);
    let driver = part.driver_add(pad, Electrical::PLACEHOLDER);
    part.drive(driver, Drive::Low);
    b.pass(Time::from_us(1));
    assert_eq!(b.read(reg::GINTSTS) & CIDSCHG, CIDSCHG);
    assert_eq!(b.read(reg::GOTGCTL) & CIDSTS, 0);
    // FDMOD has it as a device all the same.
    assert_eq!(b.read(reg::GINTSTS) & CMOD, 0);
    b.set(reg::GUSBCFG, 0).pass(Time::from_ms(26));
    assert_eq!(b.read(reg::GINTSTS) & CMOD, CMOD);
    assert_eq!(b.read(reg::GOTGCTL) >> 21 & 1, 1);
    b.mcu.sim.drive(driver, Drive::HighZ);
    b.pass(Time::from_us(10));
    assert_eq!(b.read(reg::GINTSTS) & CMOD, 0);
}

/// What a case does to the bench.
type Change = fn(&mut Bench);

#[test]
fn attaching_without_what_the_transceiver_needs_is_a_fault() {
    let cases: [(Change, &str); 6] = [
        (|b| _ = b.modify(RCC + rcc::CR, HSI48ON, 0), "without USB_ker_ck"),
        (|b| _ = b.modify(PWR + SVMCR, USV, 0), "USV"),
        (|b| b.mcu.volts_set(Voltage::from_mv(2_690)), "below 2.7 V"),
        (|b| _ = b.set(reg::PCGCCTL, STPPCLK), "STPPCLK"),
        (|b| _ = b.set(reg::DCFG, RSVD_DCFG), "DSPD"),
        // The MSIK, at 4 MHz after a reset.
        (
            |b| {
                b.modify(RCC + rcc::CR, 0, 1 << 4).modify(RCC + rcc::CCIPR1, 0, 0b11 << 26);
            },
            "not at 48 MHz",
        ),
    ];
    for (change, why) in cases {
        let mut b = without_session();
        b.set(reg::GCCFG, PWRDWN);
        change(&mut b);
        b.pass(Time::from_us(10));
        let refused = b.refused(reg::GOTGCTL, BVALOEN | BVALOVAL);
        assert!(refused.contains(why), "{refused}");
    }
}

/// Section 72.6.2: USBRST as the host's reset starts, and ENUMDNE as it ends.
/// ENUMSPD has full speed (section 72.15.35).
#[test]
fn a_reset_by_the_host_ends_with_the_enumeration_done() {
    let mut b = Bench::attached();
    b.in_open(1, BULK).out_open(2, BULK);
    let host = b.host.clone();
    let mut part = b.mcu.sim.component_build("a script", None);
    let _ = part.spawn(async move |_| {
        let mut host = host;
        host.reset().await;
    });
    b.pass(Time::from_ms(5));
    assert_eq!(b.read(reg::GINTSTS) & (USBRST | ENUMDNE), USBRST);
    b.pass(Time::from_ms(60));
    assert_eq!(b.read(reg::GINTSTS) & (USBRST | ENUMDNE), USBRST | ENUMDNE);
    assert_eq!(b.read(reg::DSTS) & 0b111, 0b110);
    // "The core clears this bit for all endpoints (other than EP 0) after
    // detecting a USB reset", of USBAEP.
    assert_eq!(
        [ins(0, 0), ins(1, 0), outs(0, 0), outs(2, 0)].map(|at| b.read(at) & USBAEP),
        [USBAEP, 0, USBAEP, 0]
    );
}
