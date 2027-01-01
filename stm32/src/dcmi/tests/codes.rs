//! Tests of the DCMI with embedded synchronisation codes: RM0456 rev 7 section
//! 41.3.6.

use super::capture::{CM, ERR, FRAME, LINE, VSYNC};
use super::*;

const EMBEDDED: u32 = CAMERA | ESS;
/// The codes of the tests in mode 2.
const FS: u32 = 0xA1;
const LS: u32 = 0xA2;
const LE: u32 = 0xA3;
const FE: u32 = 0xA4;
const MODE_2: u32 = FE << 24 | LE << 16 | LS << 8 | FS;
/// The codes of mode 1 as in ITU-R BT.656 for the first field: SAV and EAV of
/// the active video are 0x80 and 0x9D, and those of the blanking 0xAB and 0xB6.
const MODE_1: u32 = 0xFF9D_80FF;

/// A bench that captures with `cr` and the codes `escr`, all bits of which
/// count.
fn capturing(cr: u32, escr: u32) -> Bench {
    let mut b = bench();
    b.drive(Line::Clock, true).pass(HALF);
    b.set(DCMI + reg::ESCR, escr).set(DCMI + reg::ESUR, u32::MAX);
    b.set(DCMI + reg::CR, EMBEDDED | cr).set(DCMI + reg::CR, EMBEDDED | cr | CAPTURE);
    b
}

impl Bench {
    #[track_caller]
    fn code(&mut self, code: u32) -> &mut Self {
        self.bytes(&[0xFF, 0, 0, code])
    }

    /// Have the last byte of a code fault.
    #[track_caller]
    fn code_faults(&mut self, code: u32) -> String {
        self.bytes(&[0xFF, 0, 0]).drive(Line::Clock, false).data_drive(code, 8).pass(HALF);
        self.drive(Line::Clock, true).faults(HALF)
    }
}

/// "In this mode, once the camera interface has been enabled, the frame capture
/// starts after the first occurrence of the frame end (FE) code followed by a
/// frame start (FS) code."
#[test]
fn mode_2_has_four_codes() {
    let mut b = capturing(CM, MODE_2);
    // The end of a frame, whose start nobody has seen.
    b.code(LS).bytes(&[1; 4]).code(LE).code(FS).bytes(&[2; 4]).code(FE).bytes(&[0x10, 0x80]);
    assert_eq!(b.flags(), 0);
    assert_eq!(b.words(), []);
    assert_eq!(b.get(DCMI + reg::SR), 0b011);
    b.code(FS);
    assert_eq!(b.get(DCMI + reg::SR), 0b000);
    b.bytes(&[1, 2, 3, 4]).code(LE);
    assert_eq!(b.get(DCMI + reg::SR), 0b101);
    assert_eq!(b.flags(), LINE);
    b.bytes(&[0x10, 0x80, 0xFF, 0x80]).code(LS).bytes(&[5, 6, 7, 8]);
    assert!(b.captures());
    b.code(FE);
    assert_eq!(b.flags(), LINE | VSYNC | FRAME);
    assert!(!b.captures());
    assert_eq!(b.words(), [0x0403_0201, 0x0807_0605]);
}

/// A camera may send a line start after the frame start, and a line end before
/// the frame end.
#[test]
fn a_frame_may_have_a_code_for_every_line() {
    let mut b = capturing(0, MODE_2);
    b.code(FE);
    for n in 1..3 {
        b.code(FS).code(LS).bytes(&[n; 4]).code(LE).code(LS).bytes(&[n + 4; 4]).code(LE).code(FE);
        assert_eq!(b.flags(), LINE | VSYNC | FRAME);
        assert_eq!(b.words(), [0x0101_0101 * n, 0x0101_0101 * (n + 4)]);
    }
}

/// Mode 1, with FS and FE at 0xFF: "all the unused codes are interpreted as
/// valid frame end codes", and "the first occurrence of LSC after an FEC code
/// is interpreted as a start of frame delimiter" (section 41.5.7).
#[test]
fn mode_1_has_the_codes_of_bt_656() {
    let mut b = capturing(CM, MODE_1);
    b.code(0x80).bytes(&[9; 4]).code(0x9D);
    for _ in 0..2 {
        b.code(0xAB).bytes(&[0x80, 0x10]).code(0xB6);
    }
    assert_eq!(b.flags(), 0);
    b.code(0x80).bytes(&[1, 2, 3, 4]).code(0x9D).code(0x80).bytes(&[5, 6, 7, 8]).code(0x9D);
    assert_eq!(b.flags(), LINE);
    b.code(0xAB);
    assert_eq!(b.flags(), VSYNC | FRAME);
    b.code(0xB6);
    assert_eq!(b.flags(), 0);
    assert_eq!(b.words(), [0x0403_0201, 0x0807_0605]);
}

/// Section 41.3.6 has this example: "FS = 0xA5, Unmask code for FS = 0x10. In
/// this case the frame start code is embedded in the bit 4".
#[test]
fn a_mask_leaves_bits_of_a_code_out() {
    let codes = |fs: u32, ls: u32, le: u32, fe: u32| fe << 24 | le << 16 | ls << 8 | fs;
    let mut b = bench();
    b.drive(Line::Clock, true).pass(HALF);
    // FS has bit 4 alone. The others have it at the other level.
    b.set(DCMI + reg::ESCR, codes(0xB5, 0x01, 0x02, 0x03));
    b.set(DCMI + reg::ESUR, codes(0x10, 0x13, 0x13, 0x13));
    b.set(DCMI + reg::CR, EMBEDDED | CM | CAPTURE);
    b.code(0xE3).code(0x1F).bytes(&[1; 4]).code(0x02).code(0xC1).bytes(&[2; 4]).code(0x43);
    assert_eq!(b.words(), [0x0101_0101, 0x0202_0202]);
    assert_eq!(b.flags(), LINE | VSYNC | FRAME);
}

/// DCMI_ESUR is 0 after a reset, with which every code is all four.
#[test]
fn a_code_that_is_several_is_refused() {
    let mut b = bench();
    b.drive(Line::Clock, true).pass(HALF);
    b.set(DCMI + reg::ESCR, MODE_2).set(DCMI + reg::CR, EMBEDDED | CAPTURE);
    let what = "a synchronisation code that is several of those of a DCMI (DCMI_ESCR and \
                DCMI_ESUR)";
    assert_eq!(b.code_faults(FE), what);
}

/// A code that is none of the four is no frame end if FEC is another.
#[test]
fn a_code_of_something_else_is_ignored() {
    let mut b = capturing(CM, MODE_2);
    b.code(FE).code(0x55).code(FS).code(0x55).bytes(&[1; 4]).code(FE);
    assert_eq!(b.words(), [0x0101_0101]);
}

/// Section 41.5.3: ERR_RIS is set as "Embedded synchronization characters are
/// not received in the correct order". Section 41.3.10: "the FIFO is reset and
/// the DCMI interface waits for a new start of frame."
#[test]
fn codes_out_of_order_are_an_error() {
    let orders: [&[u32]; 6] =
        [&[LS], &[LE], &[FS, FS], &[FS, LE, LE], &[FS, LE, FS], &[FS, LE, LS, FS]];
    for order in orders {
        let mut b = capturing(CM, MODE_2);
        b.code(FE);
        let (last, before) = order.split_last().unwrap();
        for &code in before {
            b.code(code);
            if code == FS || code == LS {
                b.bytes(&[3; 4]);
            }
        }
        assert_eq!(b.flags() & ERR, 0, "{order:x?}");
        b.code(*last);
        assert_eq!(b.flags() & ERR, ERR, "{order:x?}");
        assert_eq!(b.words(), [], "{order:x?}");
        assert!(b.captures());
        // The next frame is whole again.
        b.code(LE).code(FE).code(FS).bytes(&[1; 4]).code(FE);
        assert_eq!(b.flags(), LINE | VSYNC | FRAME, "{order:x?}");
        assert_eq!(b.words(), [0x0101_0101], "{order:x?}");
    }
    // A line start among the pixels of a line.
    let mut b = capturing(CM, MODE_2);
    b.code(FE).code(FS).bytes(&[3; 4]).code(LS);
    assert_eq!(b.flags() & ERR, ERR);
}

/// An error ends a capture that was to end with the frame.
#[test]
fn an_error_ends_a_capture_that_was_to_end() {
    let mut b = capturing(0, MODE_2);
    b.code(FE).code(FS).bytes(&[1; 4]).set(DCMI + reg::CR, EMBEDDED);
    assert!(b.captures());
    b.code(FS);
    assert!(!b.captures());
}

/// "it is up to the digital camera module to make sure that the 0x00 and 0xFF
/// values are used ONLY for synchronization (not in data)".
#[test]
fn data_without_the_values_of_the_codes() {
    let what = "0xFF or 0x00 in the data for a DCMI with embedded synchronisation";
    for bytes in [&[1, 0][..], &[1, 0xFF, 1], &[1, 0xFF, 0, 1]] {
        let mut b = capturing(CM, MODE_2);
        let (&last, before) = bytes.split_last().unwrap();
        b.code(FE).code(FS).bytes(before);
        b.drive(Line::Clock, false).data_drive(last, 8).pass(HALF).drive(Line::Clock, true);
        assert_eq!(b.faults(HALF), what, "{bytes:x?}");
    }
}

/// "In the case of embedded synchronization, this bit is set only if the
/// CAPTURE bit in DCMI_CR is set" (section 41.5.3).
#[test]
fn codes_have_no_flags_without_a_capture() {
    let mut b = bench();
    b.drive(Line::Clock, true).pass(HALF);
    b.set(DCMI + reg::ESCR, MODE_2).set(DCMI + reg::ESUR, u32::MAX);
    b.set(DCMI + reg::CR, EMBEDDED);
    b.code(FE).code(FS).bytes(&[1; 4]).code(LE).code(FE);
    assert_eq!(b.flags(), 0);
}
