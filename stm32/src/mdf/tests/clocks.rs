//! Tests of the clock generator.

use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;
use crate::rcc::u5::tests::chip;

/// The frequency of the clock on a pad, and how far it is divided.
fn frequency(b: &Bench, pad: &str) -> Option<f64> {
    match b.mcu.nets().wave(b.mcu.pad(pad).unwrap()) {
        Wave::Clock { clock, .. } => {
            Some(clock.frequency().as_hz() as f64 / f64::from(clock.divider()))
        }
        _ => None,
    }
}

/// RM0456 rev 7 section 40.8.2: PROCDIV and CCKDIV divide by one more than
/// their value.
#[test]
fn the_dividers_make_the_clock_of_the_pins() {
    for (procdiv, cckdiv) in [(0, 0), (0, 15), (2, 1), (127, 0), (6, 4)] {
        let mut b = bench();
        let both = CCK0DIR | CCK0EN | CCK1DIR | CCK1EN;
        b.set(reg::CKGCR, procdiv << 24 | cckdiv << 16 | both | CKGDEN).pass(1_000);
        let expected = 4_000_000.0 / f64::from((procdiv + 1) * (cckdiv + 1));
        for pad in ["PB3", "PC10"] {
            let measured = frequency(&b, pad).unwrap();
            assert!((measured - expected).abs() < 0.01 * expected, "{measured} {expected}");
        }
    }
}

/// RM0456 rev 7 table 392.
#[test]
fn the_direction_bits_make_outputs() {
    let mut b = bench();
    assert_eq!([b.pad_level("PB3"), b.pad_level("PC10")], [Level::Floating; 2]);
    b.set(reg::CKGCR, CCK0DIR).pass(1);
    assert_eq!([b.pad_level("PB3"), b.pad_level("PC10")], [Level::Low, Level::Floating]);
    b.set(reg::CKGCR, CCK0DIR | CCK1DIR | CCK1EN | CKGDEN).pass(5);
    assert_eq!(b.pad_level("PB3"), Level::Low);
    assert!(frequency(&b, "PC10").is_some());
    let input = "the clock of an MDF or ADF on a pin that is an input (CCKyDIR)";
    assert_eq!(bench().refused(reg::CKGCR, CCK0EN), input);
    assert_eq!(bench().refused(reg::CKGCR, CCK1EN | CCK0DIR), input);
}

/// "When needed, at any moment, CCK[1:0]EN bitfield value can be changed
/// without disabling the clock generator" (RM0456 rev 7 section 40.4.5). Both
/// clocks are then in phase.
#[test]
fn the_clock_of_a_pin_has_whole_periods() {
    let mut b = bench();
    let on = CCK0DIR | CCK1DIR | CCK1EN | CKGDEN | 7 << 16;
    b.set(reg::CKGCR, on);
    for wait in [0, 300, 700, 1_100, 1_900] {
        b.set(reg::CKGCR, on | CCK0EN);
        pass(&mut b.mcu, Time::from_ns(9_000 + wait));
        b.set(reg::CKGCR, on).pass(3);
    }
    let (first, second) = (b.edges("PB3", Time::ZERO), b.edges("PC10", Time::ZERO));
    assert!(first.len() > 40);
    for edge in &first {
        assert!(second.contains(edge) || edge.0 < first[1].0, "{edge:?}");
    }
    for pair in first.windows(2).filter(|pair| pair[0].1 == Level::High) {
        assert_eq!((pair[1].0 - pair[0].0).as_ps().div_ceil(1_000), 1_000);
    }
    assert_eq!(b.pad_level("PB3"), Level::Low);
    assert!(frequency(&b, "PC10").is_some());
}

/// The same as it ends with CKGDEN, with CCK0 at a half and a third of the
/// processing clock.
#[test]
fn the_clock_of_a_pin_ends_without_a_spur() {
    for ckgcr in [HALF, HALF + (1 << 16)] {
        for wait in 0..12 {
            let mut b = bench();
            let pad = b.mcu.pad("PB3").unwrap();
            spurs_refuse(b.part(), pad);
            b.set(reg::CKGCR, ckgcr);
            pass(&mut b.mcu, Time::from_ns(5_000 + 130 * wait));
            b.set(reg::CKGCR, ckgcr & !CKGDEN).pass(3);
            assert_eq!(b.pad_level("PB3"), Level::Low);
        }
    }
}

/// RM0456 rev 7 section 40.4.5: with CKGMOD set, "the CCKDIV divider is started
/// when CKGDEN is set to 1 and the programmed trigger condition occurred".
#[test]
fn a_trigger_can_start_the_clock_of_the_pins() {
    let mut b = bench();
    b.set(reg::CKGCR, HALF | CKGMOD).pass(20);
    assert_eq!(b.pad_level("PB3"), Level::Low);
    assert_eq!(frequency(&b, "PB3"), None);
    b.set(reg::GCR, 1).pass(10);
    assert!(frequency(&b, "PB3").is_some());
    // "The TRG_CK logic is reset when CKGDEN is set to 0."
    b.set(reg::CKGCR, 0).pass(10).set(reg::CKGCR, HALF | CKGMOD).pass(10);
    assert_eq!(frequency(&b, "PB3"), None);
}

/// RM0456 rev 7 table 391 has line 15 of EXTI as the trigger 2, here PA15.
#[test]
fn an_exti_line_can_start_the_clock_of_the_pins() {
    for (sense, [idle, active]) in
        [(0, [Drive::Low, Drive::High]), (TRGSENS, [Drive::High, Drive::Low])]
    {
        let (mut b, trigger) = with_trigger(bench(), idle);
        b.set(reg::CKGCR, HALF | CKGMOD | 2 << 12 | sense).pass(10);
        assert_eq!(frequency(&b, "PB3"), None);
        b.mcu.drive(trigger, active);
        b.pass(10);
        assert!(frequency(&b, "PB3").is_some());
    }
}

/// RM0456 rev 7 section 40.8.1: TRGO "is set by software and reset by
/// hardware".
#[test]
fn trgo_clears_itself() {
    let mut b = bench();
    b.set(reg::CKGCR, 99 << 24 | CKGDEN).pass(100).set(reg::GCR, 1).pass(48);
    assert_eq!(b.get(reg::GCR), 1);
    b.set(reg::GCR, 0).pass(30);
    assert_eq!(b.get(reg::GCR), 0);
}

/// DS14216 rev 5 table 120: CCK0 has 25 MHz at most, and 5 MHz for the
/// LF_MASTER SPI mode. HCLK is at 160 MHz.
#[test]
fn a_clock_above_the_limit_is_a_finding() {
    let fast = || {
        let mut mcu = to_160_mhz(chip());
        let ahb3enr = read(&mut mcu, rcc::AHB3ENR);
        write(&mut mcu, rcc::AHB3ENR, ahb3enr | ADF1EN).unwrap();
        Bench { mcu, parts: 0, base: ADF1 }
    };
    let divided = |by: u32| CCK0DIR | CCK0EN | CKGDEN | (by - 1) << 16;
    let expected = (FindingKind::ClockFrequency, BY.to_owned());
    let fault = fast().write(reg::CKGCR, divided(6)).unwrap_err();
    assert_eq!(finding(fault), expected);
    fast().set(reg::CKGCR, divided(7)).pass(5);
    // A clock that no pin has is not limited.
    fast().set(reg::CKGCR, CKGDEN).pass(5);
    for (procdiv, is_too_fast) in [(3, true), (4, false)] {
        let mut b = fast();
        b.set(reg::CKGCR, (procdiv - 1) << 24 | divided(10)).pass(5);
        match b.write(reg::SITFCR, LF) {
            Ok(()) => assert!(!is_too_fast),
            Err(fault) => assert_eq!((finding(fault), is_too_fast), (expected.clone(), true)),
        }
    }
}

/// RM0456 rev 7 table 393: HCLK is as fast as the processing clock at least.
#[test]
fn the_processing_clock_is_not_faster_than_hclk() {
    let mut b = bench();
    // HPRE at 2.
    write(&mut b.mcu, rcc::CFGR2, 0b1000).unwrap();
    let faster = "an MDF or ADF with a processing clock faster than HCLK (RM0456 rev 7 table 393)";
    assert_eq!(b.refused(reg::CKGCR, CKGDEN), faster);
    let mut b = bench();
    write(&mut b.mcu, rcc::CFGR2, 0b1000).unwrap();
    b.set(reg::CKGCR, 1 << 24 | CKGDEN).pass(10);
}
