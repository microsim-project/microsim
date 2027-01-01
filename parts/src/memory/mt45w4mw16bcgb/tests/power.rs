//! Power-up, partial-array refresh and deep power-down.

use super::*;

/// Page 11: "the device will require 150 µs to complete its self-initialization
/// process".
#[test]
fn an_access_during_power_up_is_a_finding() {
    for (span, findings) in
        [(151, vec![]), (149, vec![(FindingKind::SetupTime, "an access after power-up (tPU)")])]
    {
        let mut rig = Rig::cold(Timing::MT45W4MW16BCGB_7013).lenient();
        rig.wait(Time::from_us(span));
        rig.read(0);
        assert_eq!(rig.findings(), findings);
    }
}

/// Pages 11, 25 and 31: the registers have their defaults again. The memory
/// needs its power.
#[test]
fn the_chip_forgets_all_without_power() {
    let mut rig = Rig::new();
    rig.write(0, 1);
    rig.register_write(RCR, 0x0090);
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(Time::from_us(1));
    rig.sim.source_set(rig.supply, 1.8);
    rig.wait(Time::from_us(151));
    assert_eq!(rig.register_read(RCR), Some(0x0010));
    assert_eq!(rig.memory(0, 1), [None]);
}

/// Table 8, and page 18: "Data stored in addresses not receiving refresh will
/// become corrupted."
#[test]
fn a_part_that_is_not_refreshed_loses_its_data() {
    let eighth = WORDS / 8;
    // The first and the last word of the section.
    let cases = [
        (0b001, 0, WORDS / 2 - 1),
        (0b010, 0, WORDS / 4 - 1),
        (0b011, 0, eighth - 1),
        (0b101, WORDS / 2, LAST),
        (0b110, WORDS - WORDS / 4, LAST),
        (0b111, WORDS - eighth, LAST),
    ];
    for (code, first, last) in cases {
        let mut rig = Rig::new();
        let words = [first, last, first.wrapping_sub(1) % WORDS, (last + 1) % WORDS];
        for (data, word) in (0..).zip(words) {
            rig.write(word, data);
        }
        rig.register_write(RCR, 0x0010 | code);
        let kept = words.map(|word| rig.memory(word, 1)[0]);
        assert_eq!(kept, [Some(0), Some(1), None, None], "{code:#b}");
        rig.write(words[2], 5);
        assert_eq!(rig.memory(words[2], 1), [None]);
    }
    let mut rig = Rig::new();
    rig.write(0, 1);
    rig.register_write(RCR, 0x0014);
    assert_eq!(rig.memory(0, 1), [None]);
}

/// Page 32: deep power-down starts as CE# rises with RCR\[4\] clear, and loses
/// the data. "Taking CE# LOW for at least 10 µs disables DPD and sets RCR[4] =
/// 1". The other bits are preserved, and 150 µs pass until the first access.
#[test]
fn deep_power_down_loses_the_data() {
    let mut rig = Rig::new();
    rig.write(0, 1);
    rig.register_write(RCR, 0x0080);
    assert_eq!(rig.memory(0, 1), [None]);
    rig.wait(Time::from_us(10));
    rig.set(rig.ce, false);
    rig.wait(Time::from_us(10));
    rig.set(rig.ce, true);
    rig.wait(Time::from_us(150));
    assert_eq!(rig.register_read(RCR), Some(0x0090));
    assert_eq!(rig.findings(), []);
}

/// Table 20: tDPD and tDPDX of 10 µs, and tPU.
#[test]
fn deep_power_down_reports_the_times_that_it_misses() {
    let tpu = (FindingKind::SetupTime, "an access after power-up (tPU)");
    let wake = (FindingKind::PulseDuration, "CE# low to end deep power-down (tDPDX)");
    let sleep = (FindingKind::PulseDuration, "deep power-down (tDPD)");
    for (asleep, low, after, findings) in [
        (10, 10, 150, vec![]),
        (9, 10, 150, vec![sleep]),
        (10, 9, 0, vec![wake]),
        (10, 10, 149, vec![tpu]),
    ] {
        let mut rig = Rig::new().lenient();
        rig.register_write(RCR, 0x0000);
        rig.wait(Time::from_us(asleep));
        rig.set(rig.ce, false);
        rig.wait(Time::from_us(low));
        rig.set(rig.ce, true);
        if after > 0 {
            rig.wait(Time::from_us(after));
            rig.read(0);
        }
        rig.wait(ns(1));
        assert_eq!(rig.findings(), findings);
    }
}
