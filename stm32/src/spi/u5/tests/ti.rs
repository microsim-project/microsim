//! Tests of TI mode, with SPI1 as a controller, and as a target of a controller
//! that the test bench plays on NSS, SCK and MOSI.
//!
//! RM0456 rev 7 section 68.5.1 and its figure 857 have the times: data change
//! at the rising edges of SCK and are captured at the falling ones, and NSS is
//! high for the period before a frame's first bit, which is that of the last
//! bit of the frame before if they follow each other.

use super::target::{Pair, levels, pair};
use super::*;

/// SP for TI mode: section 68.8.4.
const TI: u32 = 0b001 << 19;
const PERIOD: u64 = 2 * HALF;

/// The controller holds NSS high for the period before the first bit of a
/// frame, and shares it with the last bit of the frame before. The settings of
/// Motorola mode do nothing.
///
/// Section 68.5.1: "the setting of CPOL, CPHA, LSBFRST, SSOM, SSOE, SSIOP, SSM,
/// RDIOP, RDIOM, MSSI, and MIDI is not required when the SPI is in TI mode
/// configuration".
#[test]
fn a_ti_controller_pulses_nss_before_each_frame() {
    let all = CPOL | CPHA | LSBFRST | SSOM | SSOE | SSIOP | SSM | RDIOP | RDIOM | MSSI | MIDI;
    for ignored in [0, all, SSM, CPOL | SSIOP, SSM | SSIOP] {
        let mut b = bench();
        b.configure(BYTES, TI | MASTER | ignored, 2).enable(0).wait(2);
        assert_eq!((b.level(b.nss), b.level(b.sck)), (Level::Low, Level::Low));
        b.send(Size::Half, 0x3C_A5);
        let start = b.start();
        let first = start + PERIOD;
        let last = first + 15 * PERIOD + HALF;
        assert_eq!(b.until(EOT), last + 1);
        b.at(last + 2 * PERIOD);
        let nss = [
            (start, Level::High),
            (first, Level::Low),
            (first + 7 * PERIOD, Level::High),
            (first + 8 * PERIOD, Level::Low),
        ];
        assert_eq!(b.edges(b.nss, start - 1), nss, "{ignored:#x}");
        let sck = (0..17).flat_map(|n| {
            let rising = start + n * PERIOD;
            [(rising, Level::High), (rising + HALF, Level::Low)]
        });
        assert_eq!(b.edges(b.sck, start - 1), sck.collect::<Vec<_>>());
        let sent = b.sampled(b.mosi, Level::Low, first);
        assert_eq!(sent, [bits(0xA5, 8), bits(0x3C, 8)].concat());
        assert_eq!(b.edges(b.mosi, start - 1)[0].0, first, "the first bit at a rising edge");
        assert_eq!(b.receive(Size::Half), 0x3C_A5);
        b.disable().wait(2);
        assert_eq!(b.level(b.nss), Level::Floating);
        b.clean();
    }
}

/// Data that come once the last bit of a frame has started go in a frame with a
/// period of its own for the pulse, and those that come before follow it.
#[test]
fn a_ti_frame_that_comes_late_has_a_pulse_of_its_own() {
    for (late, gap) in [(0, 0), (1, 1)] {
        let mut b = bench();
        b.configure(BYTES, TI | MASTER, 0).enable(0).send(Size::Byte, 0x11);
        let first = b.start() + PERIOD;
        let last = first + 7 * PERIOD;
        b.at(last - 1 + late).send(Size::Byte, 0x22);
        let second = last + PERIOD + gap * PERIOD;
        b.at(second + 9 * PERIOD);
        let nss = b.edges(b.nss, first + 1);
        assert_eq!(nss, [(second - PERIOD, Level::High), (second, Level::Low)]);
        assert_eq!(b.edges(b.sck, first - 1).len() as u64, 2 * (16 + gap));
        assert_eq!(b.receive(Size::Half), 0x22_11);
    }
}

/// The board with a target that sends zeros.
fn receiver() -> Bench {
    let mut b = board(asleep());
    let miso = b.driver(b.miso);
    b.mcu.sim.drive(miso, Drive::Low);
    b
}

/// NSS stays low while a transfer waits for its data.
#[test]
fn a_ti_controller_without_data_does_not_pulse() {
    let mut b = bench();
    b.configure(BYTES, TI | MASTER, 1).enable(0);
    let start = b.start();
    b.wait(20);
    assert_eq!(b.edges(b.nss, start - 1), []);
    b.send(Size::Byte, 0x96).until(EOT);
    assert_eq!(b.edges(b.nss, start - 1).len(), 2);
}

/// CSUSP ends the transfer after the frame, or after the one whose pulse NSS
/// already has.
///
/// Section 68.8.1: "the CSTART bit is reset at the end of the current frame and
/// communication is suspended".
#[test]
fn csusp_ends_a_ti_transfer_after_the_frame() {
    for (at, frames) in [(6 * PERIOD, 1), (7 * PERIOD + 1, 2)] {
        let mut b = receiver();
        b.configure(BYTES, TI | MASTER | comm(0b10), 0).enable(0);
        let first = b.start() + PERIOD;
        b.at(first + at);
        let cr1 = b.get(reg::CR1);
        b.set(reg::CR1, cr1 | CSUSP).until(SUSP);
        b.wait(10 * PERIOD);
        assert_eq!(b.edges(b.sck, first - 1).len() as u64, 2 * 8 * frames);
        assert_eq!(b.edges(b.nss, first).len() as u64, 2 * (frames - 1));
        assert_eq!(b.level(b.nss), Level::Low);
        assert_eq!(b.get(reg::CR1), SSI | SPE);
    }
}

/// A pulse of the last transfer does not keep the next from its suspension.
#[test]
fn a_ti_pulse_ends_with_its_transfer() {
    let mut b = receiver();
    b.configure(BYTES, TI | MASTER, 0).enable(0).send(Size::Half, 0);
    let first = b.start() + PERIOD;
    b.at(first + 10 * PERIOD).disable().enable(0);
    b.start();
    b.wait(PERIOD).set(reg::CR1, SSI | SPE | CSTART | CSUSP).wait(PERIOD);
    assert!(b.has(SUSP));
    assert_eq!(b.get(reg::CR1), SSI | SPE);
}

/// With MASRX a frame follows only if RxFIFO has room for it after the one that
/// is under way, so that SCK stops with the FIFO full.
///
/// Section 68.8.1: MASRX "suspends the communication automatically" once
/// RxFIFO is full.
#[test]
fn masrx_stops_a_ti_receiver_that_is_full() {
    let mut b = receiver();
    b.configure(BYTES, TI | MASTER | comm(0b10), 20).enable(MASRX);
    let first = b.start() + PERIOD;
    b.until(SUSP);
    b.wait(4 * PERIOD);
    assert_eq!(b.edges(b.sck, first - 1).len(), 2 * 8 * 16);
    assert_eq!((b.level(b.nss), b.has(OVR)), (Level::Low, false));
    for _ in 0..4 {
        b.receive(Size::Word);
    }
    b.set(reg::IFCR, SUSP).until(EOT);
    assert_eq!(b.edges(b.sck, first - 1).len(), 2 * (8 * 20 + 1), "with a pulse of its own");
    assert!(!b.has(OVR));
    b.wait(2 * PERIOD);
    assert_eq!(b.level(b.nss), Level::Low, "no pulse with the last frame");
}

/// SPI1 as a target in TI mode, with SCK and NSS low.
fn target(cfg1: u32, cfg2: u32, tsize: u32) -> Pair {
    let mut p = pair(cfg1, cfg2 | TI, tsize);
    p.b.mcu.sim.drive(p.nss, Drive::Low);
    p.b.mcu.sim.drive(p.mosi, Drive::Low);
    p
}

/// Have the controller send `data` in frames that follow each other, whose
/// first starts at `start` after its pulse. Returns when SCK captures each bit.
fn send(p: &mut Pair, start: u64, data: &[u32]) -> Vec<u64> {
    let count = 8 * data.len() as u64;
    for cycle in (0..=count).map(|bit| start - PERIOD + bit * PERIOD) {
        p.b.drive_at(p.sck, true, cycle);
        p.b.drive_at(p.sck, false, cycle + HALF);
    }
    for frame in (0..count).step_by(8) {
        p.b.drive_at(p.nss, true, start + frame * PERIOD - PERIOD);
        p.b.drive_at(p.nss, false, start + frame * PERIOD);
    }
    let mut captures = Vec::new();
    for (bit, cycle) in data.iter().flat_map(|&byte| bits(byte, 8)).zip((start..).step_by(8)) {
        p.b.drive_at(p.mosi, bit == 1, cycle);
        captures.push(cycle + HALF);
    }
    captures
}

/// A target takes a frame after each NSS pulse and answers it. It keeps MISO
/// for TRELEASE after the last capture.
///
/// Section 68.5.1: Tbaud / 2 + 2 × Tspi_ker_ck ≤ TRELEASE ≤ Tbaud / 2 + 4 ×
/// Tspi_ker_ck, with "The master baud rate setting (MBR[2:0] of SPI_CFG1)".
/// Figure 857 measures it from the last falling edge of SCK, and has MISO at X
/// before the first bit.
#[test]
fn a_ti_target_exchanges_frames_and_releases_miso() {
    for (mbr, ignored) in [(0, 0), (2, CPOL | CPHA | LSBFRST | SSM | SSIOP)] {
        let mut p = target(mbr << 28 | frames(8) & !MBR, ignored, 2);
        p.b.mcu.sim.drive(p.sck, Drive::Low);
        p.b.wait(8).send(Size::Half, 0x0F_A5);
        let start = p.b.now() + 2 + PERIOD;
        let captures = send(&mut p, start, &[0x3C, 0xC5]);
        p.b.at(start - HALF - 1);
        assert_eq!(p.b.level(p.b.miso), Level::Floating);
        p.b.at(start - 1);
        assert_eq!(p.b.level(p.b.miso), Level::Unknown);
        let end = p.b.until(EOT);
        assert!((captures[15]..=captures[15] + 2).contains(&end), "{end}");
        p.b.at(end + 40);
        let &(release, level) = p.b.edges(p.b.miso, captures[14]).last().unwrap();
        assert_eq!(level, Level::Floating);
        let half = 1 << mbr;
        let after = release - captures[15];
        assert!((half + 2..=half + 4).contains(&after), "{after}");
        assert_eq!(p.miso(&captures), levels(&[0xA5, 0x0F]));
        assert_eq!(p.b.receive(Size::Half), 0xC5_3C);
        assert!(!p.b.has(TIFRE));
        p.b.clean();
    }
}

/// Between frames that do not follow each other, MISO has the last bit up to
/// TRELEASE, and nobody knows its level from the next pulse on.
///
/// Figure 857.
#[test]
fn a_ti_target_keeps_its_last_bit_up_to_its_release() {
    // With MBR at 2, TRELEASE is 7 cycles, and with 3 it is 11.
    for (mbr, at_the_pulse) in [(2, Level::Unknown), (3, Level::High)] {
        let mut p = target(mbr << 28 | frames(8) & !MBR, 0, 2);
        p.b.send(Size::Half, 0xFF_FF);
        let start = p.b.now() + 2 + PERIOD;
        let last = send(&mut p, start, &[0x3C])[7];
        let second = last + HALF + PERIOD;
        send(&mut p, second, &[0x3C]);
        p.b.at(last + HALF + 1);
        assert_eq!(p.b.level(p.b.miso), Level::High);
        // The pulse is captured 8 cycles after the last bit.
        p.b.at(last + 2 * HALF + 2);
        assert_eq!(p.b.level(p.b.miso), at_the_pulse, "{mbr}");
        p.b.at(second + 1);
        assert_eq!(p.b.level(p.b.miso), Level::High);
        p.b.until(EOT);
        p.b.clean();
    }
}

/// The model cannot follow an SCK faster than a quarter of its clock.
#[test]
fn a_ti_target_refuses_a_fast_sck() {
    let mut p = target(BYTES, 0, 0);
    p.b.send(Size::Byte, 0);
    let start = p.b.now() + 2;
    p.b.drive_at(p.nss, true, start);
    p.b.drive_at(p.nss, false, start + 2);
    for bit in 0..9 {
        p.b.drive_at(p.sck, true, start + 2 * bit);
        p.b.drive_at(p.sck, false, start + 2 * bit + 1);
    }
    let what_fast = "an SPI target with an SCK faster than a quarter of the clock it runs on";
    assert_eq!(what(p.b.stops(start + 30)), what_fast);
}

/// A target ignores an SCK without an NSS pulse.
///
/// Section 68.5.2: "the SPI waits for the next NSS pulse before starting a new
/// transfer".
#[test]
fn a_ti_target_waits_for_an_nss_pulse() {
    let mut p = target(BYTES, 0, 1);
    p.b.send(Size::Byte, 0x55);
    let start = p.b.now() + 2;
    for bit in 0..8 {
        p.b.drive_at(p.sck, true, start + bit * PERIOD);
        p.b.drive_at(p.sck, false, start + bit * PERIOD + HALF);
    }
    p.b.at(start + 9 * PERIOD);
    assert_eq!(p.b.get(reg::SR), TXTF | 1 << 16, "a frame still to come");
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
}

/// An NSS pulse within a frame sets TIFRE, which requests the interrupt with
/// TIFREIE, until TIFREC. The frame goes on.
///
/// Section 68.5.2: "A TI mode frame format error is detected when an NSS pulse
/// occurs during an ongoing communication", "The SPI is not disabled when an
/// error occurs, the NSS pulse is ignored". Section 68.8.7: TIFREC is bit 8.
#[test]
fn an_nss_pulse_within_a_ti_frame_sets_tifre() {
    let mut p = target(BYTES, comm(0b10), 0);
    p.b.set(reg::IER, 1 << 8);
    let start = p.b.now() + 2 + PERIOD;
    let captures = send(&mut p, start, &[0x69]);
    p.b.drive_at(p.nss, true, start + 3 * PERIOD);
    p.b.drive_at(p.nss, false, start + 4 * PERIOD);
    p.b.at(captures[3] - 1);
    assert!(!p.b.has(TIFRE));
    p.b.at(captures[3] + 3);
    assert!(p.b.has(TIFRE) && p.b.interrupt());
    p.b.set(reg::IFCR, 1 << 8).wait(1);
    assert!(!p.b.has(TIFRE) && !p.b.interrupt());
    let end = p.b.until(RXP);
    assert!((captures[7]..=captures[7] + 2).contains(&end));
    assert_eq!(p.b.receive(Size::Byte), 0x69);
    assert_eq!(p.b.level(p.b.miso), Level::Floating, "it does not send");
}

/// A target with nothing to send underruns in TI mode too, and a floating NSS
/// is a finding as SCK captures it.
///
/// Section 68.5.2 for UDR.
#[test]
fn a_ti_target_underruns_and_needs_its_nss() {
    let mut p = target(BYTES, 0, 0);
    let start = p.b.now() + 2 + PERIOD;
    let captures = send(&mut p, start, &[0x69]);
    p.b.at(captures[7] + 2);
    assert!(p.b.has(UDR));
    assert_eq!(p.miso(&captures), [Level::Unknown; 8]);
    p.b.mcu.sim.drive(p.nss, Drive::HighZ);
    let start = p.b.now() + 20;
    p.b.drive_at(p.sck, true, start);
    p.b.drive_at(p.sck, false, start + HALF);
    let (kind, by) = finding(p.b.stops(start + PERIOD));
    assert_eq!((kind, &*by), (FindingKind::FloatingInput, BY_TARGET));
}

/// No document says whether NSS has a pulse for the CRC.
#[test]
fn a_crc_in_ti_mode_is_refused() {
    let mut b = bench();
    b.configure(BYTES | CRCEN, TI | MASTER, 1);
    assert_eq!(b.refused(reg::CR1, SSI | SPE), "an SPI's CRC (CRCEN) in TI mode");
}
