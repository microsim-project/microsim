//! Tests of the sound activity detector, on the ADF.

use std::f64::consts::PI;

use super::*;

/// RM0456 rev 7 table 405 with MSIK at 4 MHz in place of 1.536 MHz: a Sinc4
/// that decimates by 48, without the reshape filter. The microphone has a sine
/// of 1 kHz from the sample `from` on, and until `to`.
fn example(from: u32, to: u32) -> Bench {
    let signal = move |n: u32| {
        // A high bit in each pair is silence.
        let angle = 2.0 * PI * f64::from(n) / 2_000.0;
        if (from..to).contains(&n) { 0.05 * angle.sin() } else { 0.0 }
    };
    let bits = modulated(signal, 200_000);
    let mut b = bench();
    b.microphone("PB3", move |n| [bits[n as usize], false]);
    b.start(HALF, LF).set(reg::BSMXCR, 0);
    b.set(reg::DFLTCICR, 0x0040_2F40).set(reg::DFLTRSFR, 0x301).set(reg::DFLTIER, filter::SDDETF);
    b
}

const DETECT: u32 = 0b11 << 4;
const MONITOR: u32 = 0b01 << 4;

/// "Interrupt generated when the SAD enters in DETECT state", and no samples
/// for the memory.
#[test]
fn a_sound_wakes_the_firmware() {
    let mut b = example(60_000, 100_000);
    b.set(reg::SADCR, 0x1400).set(reg::SADCFGR, 0x0025_0001).set(reg::SADCR, 0x1401).pass(5);
    assert_eq!(b.get(reg::SADCR), ACTIVE | 0x1401);
    b.set(reg::DFLTCR, 1).pass(20_000);
    assert_eq!(b.get(reg::SADCR), ACTIVE | 0x1401 | MONITOR);
    assert!(!b.interrupt());
    // The sound starts after 30 ms.
    b.pass(18_000);
    assert!(b.interrupt());
    assert_eq!(b.get(reg::SADCR), ACTIVE | 0x1401 | DETECT);
    assert_eq!(b.flags(), filter::SDDETF | filter::SDLVLF);
    b.set(reg::DFLTISR, filter::SDDETF);
    assert!(!b.interrupt());
    // It ends after 50 ms, and DETECT four frames of 3 ms later.
    b.pass(21_000);
    assert_eq!(b.get(reg::SADCR), ACTIVE | 0x1401 | DETECT);
    b.pass(12_000);
    assert_eq!(b.get(reg::SADCR), ACTIVE | 0x1401 | MONITOR);
    assert!(!b.interrupt());
}

/// RM0456 rev 7 section 40.4.10: "if the SDLVLF flag is set, the values are not
/// refreshed", and the level of a sine is 0.9 of its RMS value (section
/// 40.7.6).
#[test]
fn the_level_is_that_of_the_last_frame_since_sdlvlf_was_clear() {
    let mut b = example(20_000, 200_000);
    b.set(reg::SADCR, 1 << 12 | 4 << 8 | 1).pass(5).set(reg::DFLTCR, 1).pass(4_000);
    let quiet = b.get(reg::SADSDLVR);
    b.pass(20_000);
    assert_eq!(b.get(reg::SADSDLVR), quiet);
    b.set(reg::DFLTISR, filter::SDLVLF).pass(4_000);
    let loud = f64::from(b.get(reg::SADSDLVR));
    // 48 to the power of 4, times 4, over 256, times 0.05.
    let amplitude = 48f64.powi(4) * 4.0 / 256.0 * 0.05;
    let expected = amplitude / 2f64.sqrt() * 0.9;
    assert!((loud / expected - 1.0).abs() < 0.1, "{loud} {expected}");
}

/// RM0456 rev 7 section 40.4.10: DATCAP, with the samples of a sound alone in
/// the FIFO.
#[test]
fn datcap_has_the_samples_of_a_sound_kept() {
    for (datcap, [quiet, loud]) in [(0, [false, false]), (1, [false, true]), (2, [true, true])] {
        let mut b = example(20_000, 200_000);
        b.set(reg::SADCFGR, 0x0025_0001);
        b.set(reg::SADCR, 0x1401 | datcap << 1).pass(5).set(reg::DFLTCR, 1).pass(8_000);
        assert_eq!(b.flags() & filter::RXNEF != 0, quiet);
        b.pass(12_000);
        assert_eq!(b.flags() & filter::RXNEF != 0, loud);
    }
}

/// The signal adf_sad_det "remains high as long as the SAD is in DETECT state".
#[test]
fn the_signal_of_a_detection_follows_the_state() {
    let mut b = example(20_000, 50_000);
    let net = b.mcu.nets().find(DETECTION_SIGNAL).unwrap();
    let level = |b: &Bench| b.mcu.nets().level(net);
    b.set(reg::SADCFGR, 0x0025_0001).set(reg::SADCR, 0x1401).pass(5).set(reg::DFLTCR, 1);
    b.pass(8_000);
    assert_eq!(level(&b), Level::Low);
    b.pass(12_000);
    assert_eq!(level(&b), Level::High);
    b.pass(25_000);
    assert_eq!(level(&b), Level::Low);
}
