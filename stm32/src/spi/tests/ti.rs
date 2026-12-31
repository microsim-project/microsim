//! Tests of TI mode, with SPI1 as a controller, and as a target of a controller
//! that the test bench plays on NSS, SCK and MOSI.
//!
//! RM0490 rev 6 section 27.5.13 and its figure 294 have the times: SCK shifts
//! at rising edges, marked "trigger", and samples at falling ones. NSS is high
//! for the period before a frame's first bit, which is that of the last bit of
//! the frame before in "FRAME 2".

#[cfg(feature = "stm32g0")]
use super::target::two_spis;
use super::target::{Pair, levels, pair};
use super::*;

/// CR2 for TI mode with 8-bit frames, with RXNE at a byte.
const TI: u32 = BYTES | FRF;
const PERIOD: u64 = 2 * HALF;

/// The controller holds NSS high for the period before the first bit of a
/// frame, and shares it with the last bit of the frame before. The settings of
/// Motorola mode do nothing.
///
/// RM0490 rev 6 section 27.5.13: "The clock polarity and phase are forced to
/// conform to the TI protocol requirements whatever the values set in the
/// SPIx_CR1 register", and NSS's settings are "impossible in this case".
/// Section 27.9.1, LSBFIRST: "This bit is not used in I2S mode and SPI TI
/// mode."
#[test]
fn a_ti_controller_pulses_nss_before_each_frame() {
    for ignored in [0, CPOL | CPHA | LSBFIRST | SSM | SSI, SSM] {
        let mut b = bench();
        b.set(reg::CR2, TI).set(reg::CR1, MSTR | 2 << 3 | ignored | SPE);
        let settled = b.now() + 2;
        b.at(settled);
        assert_eq!((b.level(b.nss), b.level(b.sck)), (Level::Low, Level::Low));
        let written = b.now();
        b.send(0xA5).send(0x3C);
        let start = written + 1;
        let first = start + PERIOD;
        let end = first + 16 * PERIOD;
        assert_eq!(b.until(BSY, false), end);
        let nss = [
            (start, Level::High),
            (first, Level::Low),
            (first + 7 * PERIOD, Level::High),
            (first + 8 * PERIOD, Level::Low),
        ];
        assert_eq!(b.edges(b.nss, written), nss);
        let sck = (0..17).flat_map(|n| {
            let rising = start + n * PERIOD;
            [(rising, Level::High), (rising + HALF, Level::Low)]
        });
        assert_eq!(b.edges(b.sck, written), sck.collect::<Vec<_>>());
        let samples = (0..16).map(|bit| first + bit * PERIOD + HALF);
        assert_eq!(b.mosi_at(samples), [bits(0xA5), bits(0x3C)].concat());
        let mosi = b.edges(b.mosi, written);
        assert_eq!(mosi[0].0, first, "the first bit at a rising edge");
        assert_eq!((b.receive(), b.receive()), (0xA5, 0x3C));
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}

/// Data that comes once the last bit of a frame has started goes in a frame
/// with a period of its own for the pulse.
///
/// RM0490 rev 6 figure 294, as "FRAME 1".
#[test]
fn a_ti_frame_that_comes_late_has_a_pulse_of_its_own() {
    let mut b = bench();
    b.set(reg::CR2, TI).set(reg::CR1, MSTR | 2 << 3 | SPE);
    let written = b.now();
    let first = written + 1 + PERIOD;
    b.send(0x11).at(first + 7 * PERIOD + 1).send(0x22);
    let end = first + 8 * PERIOD;
    assert_eq!(b.until(BSY, false), end + 9 * PERIOD);
    let nss = [
        (first - PERIOD, Level::High),
        (first, Level::Low),
        (end, Level::High),
        (end + PERIOD, Level::Low),
    ];
    assert_eq!(b.edges(b.nss, written), nss);
    assert_eq!((b.receive(), b.receive()), (0x11, 0x22));
}

/// In a receive-only mode, frames follow each other until SPE is cleared before
/// the last bit of one.
///
/// RM0490 rev 6 section 27.5.9: "the only way to stop the continuous clock is
/// to disable the peripheral by SPE=0", "before its last bit transfer starts".
#[test]
fn a_ti_controller_that_only_receives_clocks_until_spe_is_cleared() {
    let mut b = board(on_c031(), SLEEP);
    b.set_up();
    b.set(reg::CR2, TI);
    let start = b.now() + 1;
    let first = start + PERIOD;
    b.answer(b.miso, first, &[0x96, 0x5A]);
    b.set(reg::CR1, MSTR | 2 << 3 | RXONLY | SPE);
    b.at(first + 14 * PERIOD).set(reg::CR1, MSTR | 2 << 3 | RXONLY);
    let end = first + 16 * PERIOD;
    assert_eq!(b.until(BSY, false), end + 1);
    b.at(end + 20 * PERIOD);
    let rising = b.edges(b.sck, start - 1).iter().filter(|&&(_, to)| to == Level::High).count();
    assert_eq!(rising, 17);
    assert_eq!((b.receive(), b.receive()), (0x96, 0x5A));
}

/// SPI1 as a target in TI mode, with SCK and NSS low.
fn target(cr1: u32, cr2: u32) -> Pair {
    let mut p = pair(cr1, cr2 | TI);
    p.b.mcu.sim.drive(p.nss, Drive::Low);
    p.b.mcu.sim.drive(p.mosi, Drive::Low);
    p
}

/// Have the controller send `data` in frames that follow each other, whose
/// first starts at `start` after its pulse. Returns when SCK samples each bit.
fn send(p: &mut Pair, start: u64, data: &[u8]) -> Vec<u64> {
    let count = 8 * data.len() as u64;
    for cycle in (0..=count).map(|bit| start - PERIOD + bit * PERIOD) {
        p.drive(p.sck, true, cycle);
        p.drive(p.sck, false, cycle + HALF);
    }
    for frame in (0..count).step_by(8) {
        p.drive(p.nss, true, start + frame * PERIOD - PERIOD);
        p.drive(p.nss, false, start + frame * PERIOD);
    }
    let mut samples = Vec::new();
    for (bit, cycle) in data.iter().copied().flat_map(bits).zip((start..).step_by(8)) {
        p.drive(p.mosi, bit == 1, cycle);
        samples.push(cycle + HALF);
    }
    samples
}

/// A target takes a frame after each NSS pulse and answers it. It keeps MISO
/// for tRELEASE after the last sample.
///
/// RM0490 rev 6 section 27.5.13: "In slave mode, the SPI baud rate prescaler is
/// used to control the moment when the MISO pin state changes to HiZ when the
/// current transaction finishes", which is between tbaud_rate / 2 + 4 tpclk and
/// tbaud_rate / 2 + 6 tpclk. Figure 294 measures it from the last falling edge
/// of SCK, and has MISO at "1 or 0" before the first bit.
#[test]
fn a_ti_target_exchanges_frames_and_releases_miso() {
    for br in [0, 2] {
        let mut p = target(br << 3, 0);
        p.b.send(0xA5).send(0x0F);
        let start = p.b.now() + 2 + PERIOD;
        let samples = send(&mut p, start, &[0x3C, 0xC5]);
        p.b.at(start - 1);
        assert_eq!(p.b.level(p.b.miso), Level::Unknown);
        assert_eq!(p.b.read(reg::SR) & BSY, 0);
        assert_eq!(p.b.at(start).read(reg::SR) & BSY, BSY);
        assert_eq!(p.b.until(RXNE, true), samples[7]);
        assert_eq!(p.b.read(reg::SR) & BSY, 0, "low for half a period");
        assert_eq!(p.b.until(BSY, true), start + 8 * PERIOD);
        assert_eq!(p.b.until(BSY, false), samples[15]);
        let release = samples[15] + (1 << br) + 5;
        p.b.at(release + 10);
        assert_eq!(p.b.edges(p.b.miso, samples[14]).last(), Some(&(release, Level::Floating)));
        assert_eq!(p.miso(&samples), levels(&[bits(0xA5), bits(0x0F)].concat()));
        assert_eq!((p.b.receive(), p.b.receive()), (0x3C, 0xC5));
        assert_eq!(p.b.read(reg::SR) & FRE, 0);
        p.clean();
    }
}

/// A target ignores an SCK without an NSS pulse.
///
/// RM0490 rev 6 section 27.5.11: "the SPI waits for the next NSS pulse before
/// starting a new transfer".
#[test]
fn a_ti_target_waits_for_an_nss_pulse() {
    let mut p = target(0, 0);
    p.b.send(0x55);
    let start = p.b.now() + 2;
    for bit in 0..8 {
        p.drive(p.sck, true, start + bit * PERIOD);
        p.drive(p.sck, false, start + bit * PERIOD + HALF);
    }
    p.b.at(start + 9 * PERIOD);
    assert_eq!(p.b.read(reg::SR) & (RXNE | BSY | FTLVL), 1 << 11);
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
}

/// An NSS pulse within a frame sets FRE, which requests the interrupt with
/// ERRIE, and which a read of SPIx_SR clears. The frame goes on.
///
/// RM0490 rev 6 section 27.5.11: "A TI mode frame format error is detected when
/// an NSS pulse occurs during an ongoing communication", "The SPI is not
/// disabled when an error occurs, the NSS pulse is ignored", and "The FRE flag
/// is cleared when SPIx_SR register is read. If the ERRIE bit is set, an
/// interrupt is generated on the NSS error detection."
#[test]
fn an_nss_pulse_within_a_ti_frame_sets_fre() {
    let mut p = target(RXONLY, ERRIE);
    let start = p.b.now() + 2 + PERIOD;
    let samples = send(&mut p, start, &[0x69]);
    p.drive(p.nss, true, start + 3 * PERIOD);
    p.drive(p.nss, false, start + 4 * PERIOD);
    p.b.at(samples[3]);
    assert!(!p.b.requested(samples[3]) && p.b.requested(samples[3] + 1));
    assert_eq!(p.b.read(reg::SR) & FRE, FRE);
    assert_eq!(p.b.read(reg::SR) & FRE, 0);
    assert_eq!(p.b.until(RXNE, true), samples[7]);
    assert_eq!(p.b.receive(), 0x69);
}

/// SPI1 as the controller and SPI2 as the target of a G071 exchange frames of
/// 12 bits in TI mode.
///
/// RM0444 rev 6 section 35.5.13.
#[cfg(feature = "stm32g0")]
#[test]
fn spi1_and_spi2_talk_to_each_other_in_ti_mode() {
    const TWELVE: u32 = 11 << 8 | FRF;
    let (mut b, spi2) = two_spis();
    b.mcu.write(spi2 + reg::CR2, Size::Half, TWELVE).unwrap();
    b.mcu.write(spi2 + reg::CR1, Size::Half, 2 << 3 | SPE).unwrap();
    for word in [0x9F1, 0x01E] {
        b.mcu.write(spi2 + reg::DR, Size::Half, word).unwrap();
    }
    b.set(reg::CR2, TWELVE).set(reg::CR1, MSTR | 2 << 3 | SPE);
    let settled = b.now() + 8;
    b.at(settled).set(reg::DR, 0x123).set(reg::DR, 0xFED).until(BSY, false);
    assert_eq!((b.read(reg::DR), b.read(reg::DR)), (0x9F1, 0x01E));
    let mut target = || b.mcu.read(spi2 + reg::DR, Size::Half).unwrap();
    assert_eq!((target(), target()), (0x123, 0xFED));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}
