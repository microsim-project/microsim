//! Tests of the DCMI with HSYNC and VSYNC.

use super::capture::{
    BSM, CM, CROP, EDM, FCRC, FLAGS, FRAME, JPEG, LINE, LSM, OEBS, OELS, OVR, VSYNC,
};
use super::*;
use crate::dma::u5::DINC;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};

/// A bench with the camera between two frames.
fn blanking() -> Bench {
    between_frames(bench())
}

fn between_frames(mut b: Bench) -> Bench {
    b.drive(Line::Vsync, true).drive(Line::Hsync, true).pass(HALF);
    b
}

/// The same, which captures with `cr` besides [`CAMERA`].
fn capturing(cr: u32) -> Bench {
    capturing_on(blanking(), cr)
}

fn capturing_on(mut b: Bench, cr: u32) -> Bench {
    b.set(DCMI + reg::CR, CAMERA | cr).set(DCMI + reg::CR, CAMERA | cr | CAPTURE);
    b
}

/// RM0456 rev 7 section 41.3.5: "The first captured data byte is placed in the
/// LSB position in the 32-bit word and the 4th captured data byte is placed in
/// the MSB position", and the wider data in half-words, whose "remaining most
/// significant bits are cleared to zero" (tables 411 to 414).
#[test]
fn data_are_packed_into_words() {
    let mut b = capturing(CM);
    b.blank().line(&[0x11, 0x22, 0x33, 0x44]).line(&[0x3F55, 0x66, 0x77, 0x88]);
    assert_eq!(b.words(), [0x4433_2211, 0x8877_6655]);
    for (edm, mask) in [(1, 0x3FF), (2, 0xFFF), (3, 0x3FFF)] {
        let mut b = capturing(CM | edm << 10);
        b.blank().line(&[0x3FFF, 0x2A55]);
        assert_eq!(b.words(), [(0x2A55 & mask) << 16 | mask], "{edm}");
    }
}

/// RM0456 rev 7 sections 41.3.6 and 41.3.7: a snapshot starts with the next
/// frame, and with its end CAPTURE is cleared and FRAME_RIS set.
#[test]
fn a_snapshot_takes_one_whole_frame() {
    let mut b = blanking();
    b.set(DCMI + reg::CR, CAMERA | CM);
    // CAPTURE is set in the middle of a frame.
    b.blank().line(&[1, 2, 3, 4]);
    b.set(DCMI + reg::CR, CAMERA | CM | CAPTURE);
    b.line(&[5, 6, 7, 8]).pixel(true, true, 0);
    assert!(b.captures());
    assert_eq!(b.flags() & FRAME, 0);
    b.blank().line(&[9, 10, 11, 12]).line(&[13, 14, 15, 16]);
    assert!(b.captures());
    assert_eq!(b.flags() & FRAME, 0);
    b.pixel(true, true, 0);
    assert!(!b.captures());
    assert_eq!(b.flags() & FRAME, FRAME);
    b.blank().line(&[17, 18, 19, 20]).blank();
    assert_eq!(b.words(), [0x0C0B_0A09, 0x100F_0E0D]);
    assert_eq!(b.flags() & FRAME, 0);
}

/// Section 41.3.7: in the continuous mode, "Once the CAPTURE bit has been
/// cleared, the grabbing process continues until the end of the current frame."
#[test]
fn the_continuous_mode_goes_on_until_the_frame_after_capture_is_over() {
    let mut b = capturing(0);
    for n in 0..2 {
        b.blank().line(&[n; 4]);
        assert_eq!(b.words(), [0x0101_0101 * n]);
    }
    b.set(DCMI + reg::CR, CAMERA);
    assert!(b.captures());
    b.line(&[7; 4]).pixel(true, true, 0);
    assert!(!b.captures());
    b.blank().line(&[8; 4]).blank();
    assert_eq!(b.words(), [0x0707_0707]);
}

/// Between two frames nothing is "ongoing".
#[test]
fn capture_is_cleared_at_once_between_two_frames() {
    let mut b = capturing(0);
    b.blank().line(&[1; 4]).pixel(true, true, 0);
    b.set(DCMI + reg::CR, CAMERA);
    assert!(!b.captures());
}

/// Section 41.3.6: "all the data received during DCMI_HSYNC/DCMI_VSYNC active
/// periods are ignored". VSPOL and HSPOL have "the level on the [...] pin when
/// the data are not valid", and PCKPOL "the capture edge".
#[test]
fn the_polarities_are_programmable() {
    for bits in 0..8 {
        let has = |bit: u32| bits >> bit & 1 != 0;
        let polarities = if has(0) { VSPOL } else { 0 }
            | if has(1) { HSPOL } else { 0 }
            | if has(2) { PCKPOL } else { 0 };
        let mut b = bench();
        b.drive(Line::Clock, !has(2))
            .drive(Line::Vsync, has(0))
            .drive(Line::Hsync, has(1))
            .pass(HALF);
        b.set(DCMI + reg::CR, ENABLE | CM | polarities | CAPTURE);
        let pixels = [(true, true, 9), (false, true, 9), (false, false, 1), (false, false, 2)];
        let more = [(false, true, 9), (false, false, 3), (false, false, 4), (true, false, 9)];
        for (vsync, hsync, value) in pixels.into_iter().chain(more) {
            b.drive(Line::Clock, !has(2)).drive(Line::Vsync, vsync == has(0));
            b.drive(Line::Hsync, hsync == has(1)).data_drive(value, 8).pass(HALF);
            b.drive(Line::Clock, has(2)).pass(HALF);
        }
        assert_eq!(b.get(DCMI + reg::SR), FNE | super::super::VSYNC, "{bits:#b}");
        assert_eq!(b.words(), [0x0403_0201], "{bits:#b}");
    }
}

/// Section 41.5.2: VSYNC and HSYNC give the state of the pins, and FNE that of
/// the FIFO.
#[test]
fn the_status_shows_the_pins() {
    let mut b = capturing(0);
    assert_eq!(b.get(DCMI + reg::SR), 0b011);
    b.drive(Line::Vsync, false).pass(HALF);
    assert_eq!(b.get(DCMI + reg::SR), 0b001);
    b.drive(Line::Hsync, false).pass(HALF);
    assert_eq!(b.get(DCMI + reg::SR), 0b000);
}

/// Section 41.5.3: LINE_RIS "gets set when the DCMI_HSYNC signal changes from
/// the inactive state to the active state. It goes high even if the line is not
/// valid". VSYNC_RIS does so for VSYNC, and section 41.3.7 has it "even when
/// CAPTURE = 0".
#[test]
fn the_sync_signals_have_flags_without_a_capture() {
    let mut b = blanking();
    b.set(DCMI + reg::CR, CAMERA).pixel(true, true, 0);
    assert_eq!(b.flags(), 0);
    b.pixel(false, true, 0).pixel(false, false, 0);
    assert_eq!(b.flags(), 0);
    b.pixel(false, true, 0);
    assert_eq!(b.flags(), LINE);
    b.pixel(true, true, 0);
    assert_eq!(b.flags(), VSYNC);
    assert_eq!(b.words(), []);
}

/// Section 41.5.1, FCRC: all frames, "Every alternate frame", and "One frame
/// out of four". They are ignored in the snapshot mode.
#[test]
fn the_capture_rate_leaves_frames_out() {
    for (cr, taken) in [
        (0, vec![1, 2, 3, 4, 5]),
        (1 << 8, vec![1, 3, 5]),
        (2 << 8, vec![1, 5]),
        (2 << 8 | CM, vec![1]),
    ] {
        let mut b = capturing(cr);
        let mut frames = 0;
        for n in 1..=5 {
            b.blank().line(&[n; 4]).pixel(true, true, 0);
            frames += b.flags() & FRAME;
        }
        let words: Vec<_> = taken.iter().map(|n| n * 0x0101_0101).collect();
        assert_eq!(b.words(), words, "{cr:#x}");
        assert_eq!(frames as usize, words.len(), "{cr:#x}");
    }
}

/// Section 41.3.8: the window starts at a line and a pixel clock, and has a
/// number of both. Section 41.5.3: FRAME_RIS "is set at the end of line of the
/// last line in the crop".
#[test]
fn a_window_is_cropped() {
    let mut b = blanking();
    b.set(DCMI + reg::CWSTRT, 1 << 16 | 2).set(DCMI + reg::CWSIZE, 1 << 16 | 3);
    b.set(DCMI + reg::CR, CAMERA | CM | CROP | CAPTURE);
    b.blank();
    for line in 0..4 {
        let pixels: Vec<_> = (0..8).map(|pixel| line << 4 | pixel).collect();
        b.line(&pixels);
        let is_over = line >= 2;
        assert_eq!(b.get(DCMI + reg::RIS) & FRAME != 0, is_over, "{line}");
        assert_eq!(b.captures(), !is_over, "{line}");
    }
    b.flags();
    b.pixel(true, true, 0);
    assert_eq!(b.flags(), VSYNC, "the frame has ended before");
    assert_eq!(b.words(), [0x1514_1312, 0x2524_2322]);
}

/// Section 41.5.1, CROP: "If the size of the crop window exceeds the picture
/// size, then only the picture size is captured." Section 41.5.3: FRAME_RIS "is
/// set even if the captured frame is empty".
#[test]
fn a_window_ends_with_the_frame() {
    for (start, words) in [(0, vec![0x0403_0201]), (9 << 16, vec![])] {
        let mut b = blanking();
        b.set(DCMI + reg::CWSTRT, start).set(DCMI + reg::CWSIZE, 7 << 16 | 15);
        b.set(DCMI + reg::CR, CAMERA | CM | CROP | CAPTURE);
        b.blank().line(&[1, 2, 3, 4]);
        assert_eq!(b.flags() & FRAME, 0);
        b.pixel(true, true, 0);
        assert_eq!(b.flags() & FRAME, FRAME);
        assert_eq!(b.words(), words);
    }
}

/// Section 41.5.10 has 0x0000 in CAPCNT as one pixel and 0x0001 as two, while
/// section 41.3.8 has it that "The CAPCNT value can only be a multiple of 4
/// (two least significant bits are forced to 0)". The model has the former, as
/// the examples of ST do, and refuses what is no whole number of words then.
#[test]
fn a_line_of_a_window_is_whole_words() {
    let refusal = "a crop window of a DCMI whose lines are no whole words (DCMI_CWSIZE CAPCNT, \
                   one less than the pixel clocks)";
    for (edm, size, is_whole) in
        [(0, 3, true), (0, 4, false), (0, 5, false), (0, 7, true), (1, 1, true), (1, 2, false)]
    {
        let mut b = bench();
        b.set(DCMI + reg::CWSIZE, size);
        let cr = CAMERA | CROP | CAPTURE | edm << 10;
        match is_whole {
            true => _ = b.set(DCMI + reg::CR, cr),
            false => assert_eq!(b.refused(DCMI + reg::CR, cr), refusal, "{edm} {size}"),
        }
    }
}

/// Section 41.5.1, LSM and OELS: "Interface captures one line out of two", the
/// first or the second after the frame start.
#[test]
fn every_other_line_is_taken() {
    for (cr, words) in [(LSM, [0x0101_0101, 0x0303_0303]), (LSM | OELS, [0x0202_0202, 0x0404_0404])]
    {
        let mut b = capturing(CM | cr);
        b.blank().line(&[1; 4]).line(&[2; 4]).line(&[3; 4]).line(&[4; 4]);
        assert_eq!(b.words(), words);
    }
}

/// Section 41.5.1, BSM and OEBS: every other byte, one byte out of four, or two
/// out of four, from the first or the second on. They count from the start of
/// each line.
#[test]
fn some_bytes_of_a_line_are_taken() {
    for (bsm, oebs, words) in [
        (1, 0, vec![0x0604_0200, 0x1412_1008]),
        (1, OEBS, vec![0x0705_0301, 0x1513_1109]),
        (2, 0, vec![0x1008_0400]),
        (2, OEBS, vec![0x1109_0501]),
        (3, 0, vec![0x0504_0100, 0x1110_0908]),
        (3, OEBS, vec![0x0706_0302, 0x2020_1312]),
    ] {
        let mut b = capturing(CM | bsm << 16 | oebs);
        b.blank().line(&(0..10).collect::<Vec<_>>()).line(&(0x10..0x16).collect::<Vec<_>>());
        b.line(&[0x20; 8]);
        let mut taken = b.words();
        taken.truncate(words.len());
        assert_eq!(taken, words, "{bsm} {oebs:#x}");
    }
}

/// Section 41.3.9: with JPEG, "DCMI_HSYNC serves as a data enable signal", and
/// "When an end of frame is detected and the 32-bit word to be transferred has
/// not been completely received, the remaining data are padded with zeros".
#[test]
fn a_jpeg_image_is_padded() {
    let mut b = capturing(CM | JPEG);
    b.blank().line(&[0xFF, 0xD8, 0x01]).line(&[0x00, 0xD9]);
    assert_eq!(b.words(), [0x0001_D8FF]);
    b.pixel(true, true, 0);
    assert_eq!(b.flags() & FRAME, FRAME);
    assert_eq!(b.words(), [0xD9]);
}

/// Section 41.5.1, CROP: "the total number of bytes in an image frame must be a
/// multiple of four."
#[test]
fn a_frame_is_whole_words() {
    let mut b = capturing(CM);
    b.blank().line(&[1, 2, 3, 4, 5]).drive(Line::Clock, false).drive(Line::Vsync, true).pass(HALF);
    b.drive(Line::Clock, true);
    assert_eq!(b.faults(HALF), "a frame for a DCMI that is no whole number of words");
}

/// Section 41.3.10: "A 8-word FIFO is implemented", and "In case of overrun
/// [...], the FIFO is reset and the DCMI interface waits for a new start of
/// frame." Section 41.3.7: in the snapshot mode, "the frame is lost and the
/// CAPTURE bit is cleared".
#[test]
fn a_full_fifo_is_an_overrun() {
    for cm in [0, CM] {
        let mut b = capturing(cm);
        b.blank().line(&[1; 32]);
        assert_eq!(b.flags() & OVR, 0);
        b.line(&[2; 4]);
        assert_eq!(b.flags() & OVR, OVR);
        assert_eq!(b.captures(), cm == 0);
        b.line(&[3; 4]).pixel(true, true, 0);
        assert_eq!(b.flags() & FRAME, 0);
        b.blank().line(&[4; 4]).pixel(true, true, 0);
        let (words, frame) = if cm == 0 { (vec![0x0404_0404], FRAME) } else { (vec![], 0) };
        assert_eq!(b.words(), words);
        assert_eq!(b.flags() & FRAME, frame);
    }
}

/// An overrun ends a capture that waits for the end of the frame too.
#[test]
fn an_overrun_ends_a_capture_that_was_to_end() {
    let mut b = capturing(0);
    b.blank().line(&[1; 32]).set(DCMI + reg::CR, CAMERA);
    assert!(b.captures());
    b.line(&[2; 4]);
    assert!(!b.captures());
}

/// RM0456 rev 7 table 137: request 86. Section 41.3.4: one "is generated each
/// time the camera interface receives a complete 32-bit data block".
#[test]
fn the_gpdma_takes_a_frame() {
    let mut b = blanking();
    let to = 0x2000_0000;
    let words = FIXED_WORDS | DINC;
    channel(&mut b.mcu, GPDMA, 0, [words, 86, 96, DCMI + reg::DR, to]).unwrap();
    b.set(DCMI + reg::CR, CAMERA | CM).set(DCMI + reg::CR, CAMERA | CM | CAPTURE);
    b.blank();
    let image: Vec<u32> = (0..96).map(|pixel| pixel * 7 % 251).collect();
    for line in image.chunks(16) {
        b.line(line);
    }
    b.pixel(true, true, 0);
    assert_eq!(b.flags() & (FRAME | OVR), FRAME);
    let bytes = (0..96).map(|n| b.mcu.read(to + n, Size::Byte).unwrap());
    assert_eq!(bytes.collect::<Vec<_>>(), image);
    assert_eq!(b.mcu.sim.findings(), []);
}

/// Sections 41.4 and 41.5.5: each flag requests the interrupt while its bit in
/// DCMI_IER is set.
#[test]
fn the_flags_request_the_interrupt() {
    for flag in [LINE, VSYNC, FRAME] {
        let mut b = capturing(CM);
        b.set(DCMI + reg::IER, FLAGS & !flag).blank().line(&[1; 4]).pixel(true, true, 0);
        b.set(DCMI + reg::ICR, FLAGS & !flag);
        assert_eq!(b.get(DCMI + reg::RIS), flag);
        assert_eq!(b.get(DCMI + reg::MIS), 0);
        assert!(!b.interrupt());
        b.set(DCMI + reg::IER, flag);
        assert_eq!(b.get(DCMI + reg::MIS), flag);
        assert!(b.interrupt());
        b.set(DCMI + reg::ICR, flag);
        assert!(!b.interrupt());
    }
}

/// DS14216 rev 5 table 122: the frequency of PIXCLK is at most 0.4 times that
/// of HCLK, 1.6 MHz here, and its high and low times at least 30 % of that.
#[test]
fn a_clock_that_is_too_fast_is_a_finding() {
    use FindingKind::{ClockFrequency, PulseDuration};
    for (times, kind) in [
        ([312_500, 312_500, 312_500], None),
        ([312_500, 312_500, 312_498], Some(ClockFrequency)),
        ([500_000, 187_500, 500_000], None),
        ([500_000, 187_498, 500_000], Some(PulseDuration)),
        ([187_498, 500_000, 500_000], Some(PulseDuration)),
    ] {
        let mut b = capturing(0);
        let mut at = b.mcu.now() + HALF;
        b.schedule(Line::Clock, Drive::High, at);
        for (time, drive) in times.into_iter().zip([Drive::Low, Drive::High, Drive::Low]) {
            at += Time::from_ps(time);
            b.schedule(Line::Clock, drive, at);
        }
        match kind {
            Some(kind) => assert_eq!(b.stops(Time::from_us(2)), (kind, BY.into()), "{times:?}"),
            None => _ = b.pass(Time::from_us(2)),
        }
    }
}

/// DS14216 rev 5 table 122: the data are there 2.5 ns before the edge of PIXCLK
/// and 1.5 ns after it, and HSYNC and VSYNC 2 ns and 1 ns. DS13086 rev 10 table
/// 122 has 2 ns and 1 ns for the data too, and DS13633 rev 3 table 112 2.5 ns
/// and 1 ns.
#[test]
fn the_lines_have_set_up_and_hold_times() {
    use FindingKind::{HoldTime, SetupTime};
    let after = Time::from_us(1);
    for (chip, is_data, offset, kind) in [
        (u5::Line::U545, true, -2_500, None),
        (u5::Line::U545, true, -2_499, Some(SetupTime)),
        (u5::Line::U545, true, 1_499, Some(HoldTime)),
        (u5::Line::U545, true, 1_500, None),
        (u5::Line::U545, false, -2_000, None),
        (u5::Line::U545, false, -1_999, Some(SetupTime)),
        (u5::Line::U545, false, 999, Some(HoldTime)),
        (u5::Line::U545, false, 1_000, None),
        (u5::Line::U585, true, -2_000, None),
        (u5::Line::U585, true, -1_999, Some(SetupTime)),
        (u5::Line::U585, true, 999, Some(HoldTime)),
        (u5::Line::U585, true, 1_000, None),
        (u5::Line::U595, true, -2_500, None),
        (u5::Line::U595, true, -2_499, Some(SetupTime)),
        (u5::Line::U595, true, 999, Some(HoldTime)),
        (u5::Line::U595, true, 1_000, None),
    ] {
        let mut b = capturing_on(between_frames(bench_of(config_of(chip))), 0);
        b.blank().pixel(false, false, 0);
        let edge = b.mcu.now() + after;
        let line = if is_data { Line::Data(3) } else { Line::Hsync };
        b.drive(Line::Clock, false);
        let at = Time::from_ps(edge.as_ps().checked_add_signed(offset).unwrap());
        b.schedule(line, Drive::High, at);
        b.schedule(Line::Clock, Drive::High, edge);
        b.schedule(Line::Clock, Drive::Low, edge + after);
        let time = after + after + after;
        match kind {
            Some(kind) => assert_eq!(b.stops(time), (kind, BY.into()), "{is_data} {offset}"),
            None => _ = b.pass(time),
        }
    }
}

/// A camera may stop PIXCLK in the blanking, but the DCMI sees no pulse of a
/// line that is over before the next edge.
#[test]
fn a_pulse_of_vsync_without_a_clock_is_a_finding() {
    let mut b = capturing(0);
    b.blank().line(&[1; 4]).drive(Line::Clock, false).pass(HALF);
    b.drive(Line::Vsync, true).pass(HALF).drive(Line::Vsync, false).pass(HALF);
    assert_eq!(b.get(DCMI + reg::RIS) & FRAME, 0);
    b.drive(Line::Clock, true);
    assert_eq!(b.stops(HALF), (FindingKind::PulseDuration, BY.into()));
}

/// "If less than 14 bits are used, the unused input pins must be connected to
/// ground" (section 41.3.5), but a pin that the DCMI does not read does no
/// harm.
#[test]
fn a_floating_data_line_is_a_finding_if_it_is_read() {
    let mut b = capturing(CM);
    b.blank();
    b.put_drive(Line::Data(8), Drive::HighZ);
    b.drive(Line::Clock, false).drive(Line::Hsync, false).pass(HALF);
    b.drive(Line::Clock, true).pass(HALF).drive(Line::Clock, false);
    b.put_drive(Line::Data(7), Drive::HighZ);
    b.pass(HALF).drive(Line::Clock, true);
    assert_eq!(b.stops(HALF), (FindingKind::FloatingInput, BY.into()));
}

#[test]
fn settings_that_exclude_each_other_are_refused() {
    let refusal = |cr| bench().refused(DCMI + reg::CR, CAMERA | CAPTURE | cr);
    for cr in [JPEG | ESS, JPEG | CROP] {
        assert_eq!(refusal(cr), "JPEG in a DCMI with ESS or CROP (DCMI_CR)");
    }
    for cr in [JPEG | LSM, JPEG | BSM] {
        assert_eq!(refusal(cr), "JPEG in a DCMI with BSM or LSM (DCMI_CR)");
    }
    for cr in [EDM | ESS, 1 << 10 | 1 << 16] {
        let what = "ESS or BSM in a DCMI with more than 8 data lines (DCMI_CR EDM)";
        assert_eq!(refusal(cr), what);
    }
    assert_eq!(refusal(FCRC), "the reserved capture rate of a DCMI (DCMI_CR FCRC)");
}
