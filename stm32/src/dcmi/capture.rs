//! What the DCMI makes of its inputs: frames, lines and words, without the
//! lines' timing.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;

use super::{RESERVED, WHILE_CAPTURING, field, refused, undefined};

// DCMI_CR, section 41.5.1.
pub const OELS: u32 = 1 << 20;
pub const LSM: u32 = 1 << 19;
pub const OEBS: u32 = 1 << 18;
pub const BSM: u32 = 0b11 << 16;
pub const ENABLE: u32 = 1 << 14;
pub const EDM: u32 = 0b11 << 10;
pub const FCRC: u32 = 0b11 << 8;
pub const VSPOL: u32 = 1 << 7;
pub const HSPOL: u32 = 1 << 6;
pub const PCKPOL: u32 = 1 << 5;
pub const ESS: u32 = 1 << 4;
pub const JPEG: u32 = 1 << 3;
pub const CROP: u32 = 1 << 2;
pub const CM: u32 = 1 << 1;
pub const CAPTURE: u32 = 1 << 0;
const CR_BITS: u32 = 0x001F_4FFF;

// DCMI_RIS and the registers that have the same bits: section 41.5.3.
pub const LINE: u32 = 1 << 4;
pub const VSYNC: u32 = 1 << 3;
pub const ERR: u32 = 1 << 2;
pub const OVR: u32 = 1 << 1;
pub const FRAME: u32 = 1 << 0;
pub const FLAGS: u32 = LINE | VSYNC | ERR | OVR | FRAME;

/// The words that the FIFO holds: section 41.3.10.
const FIFO: usize = 8;

/// Where the synchronisation codes have the data.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Codes {
    /// Nobody knows, until a frame end code comes.
    #[default]
    Lost,
    BetweenFrames,
    InLine,
    BetweenLines,
}

/// A frame that is being captured.
#[derive(Clone, Copy, Debug, Default)]
struct Frame {
    /// Of the line, and the number of pixel clocks that it has had.
    line: u32,
    pixel: u32,
    /// The word under way, and the bits that it has.
    word: u32,
    bits: u32,
}

/// The configuration, and how far the capture is.
#[derive(Clone, Debug, Default)]
pub struct Capture {
    pub cr: u32,
    pub escr: u32,
    pub esur: u32,
    pub cwstrt: u32,
    pub cwsize: u32,
    /// DCMI_RIS.
    pub flags: u32,
    pub fifo: VecDeque<u32>,
    /// CAPTURE was cleared during a frame, and reads as set until its end.
    ends: bool,
    /// Whether VSYNC and HSYNC were active at the last edge.
    was: Option<[bool; 2]>,
    codes: Codes,
    /// Whether a pixel has come since the line started.
    has_pixel: bool,
    /// The bytes of a code that have come, up to its last one.
    prefix: u32,
    /// The frames that have started since CAPTURE was set.
    frames: u32,
    frame: Option<Frame>,
}

impl Capture {
    /// Whether it is enabled, and captures or waits for a frame.
    pub fn runs(&self) -> bool {
        self.cr & (CAPTURE | ENABLE) == CAPTURE | ENABLE
    }

    /// The data lines that it reads.
    pub fn bits(&self) -> u32 {
        8 + 2 * field(self.cr, EDM)
    }

    // ---- DCMI_CR ----

    pub fn cr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !CR_BITS != 0 {
            return refused(RESERVED);
        }
        let ran = self.runs();
        if ran && (self.cr ^ value) & !(CAPTURE | ENABLE) != 0 {
            return undefined(WHILE_CAPTURING);
        }
        if self.cr & !value & ENABLE != 0 {
            if self.frame.is_some() {
                return refused("clearing ENABLE of a DCMI during a frame (DCMI_CR)");
            }
            self.fifo.clear();
            self.was = None;
            self.cr = value & !CAPTURE;
            return Ok(());
        }
        // "if the software clears this bit while a capture is ongoing, the bit
        // is effectively cleared after the frame end".
        self.ends = value & CAPTURE == 0 && self.frame.is_some();
        self.cr = if self.ends { value | CAPTURE } else { value };
        if self.runs() && !ran {
            self.check()?;
            (self.codes, self.prefix, self.frames) = (Codes::Lost, 0, 0);
        }
        Ok(())
    }

    /// Check the configuration as a capture starts.
    fn check(&self) -> Result<(), PeripheralFault> {
        let has = |bits| self.cr & bits != 0;
        if has(JPEG) && has(ESS | CROP) {
            return undefined("JPEG in a DCMI with ESS or CROP (DCMI_CR)");
        }
        if has(JPEG) && has(BSM | LSM) {
            return refused("JPEG in a DCMI with BSM or LSM (DCMI_CR)");
        }
        if has(EDM) && has(ESS | BSM) {
            return undefined("ESS or BSM in a DCMI with more than 8 data lines (DCMI_CR EDM)");
        }
        if field(self.cr, FCRC) == 3 {
            return undefined("the reserved capture rate of a DCMI (DCMI_CR FCRC)");
        }
        let clocks = (self.cwsize & 0x3FFF) + 1;
        if has(CROP) && !clocks.is_multiple_of(if has(EDM) { 2 } else { 4 }) {
            return undefined(
                "a crop window of a DCMI whose lines are no whole words (DCMI_CWSIZE CAPCNT, one \
                 less than the pixel clocks)",
            );
        }
        Ok(())
    }

    // ---- frames and lines ----

    /// A frame starts. In the continuous mode, FCRC leaves some out.
    fn frame_start(&mut self) {
        let every = if self.cr & CM == 0 { 1 << field(self.cr, FCRC) } else { 1 };
        let is_taken = self.frames.is_multiple_of(every);
        self.frames += 1;
        self.frame = is_taken.then(Frame::default);
    }

    /// The line under way is over, if it has had data.
    fn line_end(&mut self) -> Result<(), PeripheralFault> {
        let Some(frame) = self.frame.as_mut().filter(|frame| frame.pixel > 0) else {
            return Ok(());
        };
        if self.cr & JPEG != 0 {
            return Ok(());
        }
        frame.pixel = 0;
        frame.line += 1;
        let after = (self.cwstrt >> 16) + (self.cwsize >> 16) + 1;
        // FRAME "is set at the end of line of the last line in the crop".
        if self.cr & CROP != 0 && frame.line == after {
            return self.frame_end();
        }
        Ok(())
    }

    /// The frame or the crop window is over.
    fn frame_end(&mut self) -> Result<(), PeripheralFault> {
        let Some(frame) = self.frame.take() else { return Ok(()) };
        if frame.bits > 0 {
            if self.cr & JPEG == 0 {
                return undefined("a frame for a DCMI that is no whole number of words");
            }
            // "the remaining data are padded with zeros".
            if !self.word_take(frame.word) {
                return Ok(());
            }
        }
        self.flags |= FRAME;
        self.capture_end();
        Ok(())
    }

    /// Clear CAPTURE after a frame, if it does not stay for the next.
    fn capture_end(&mut self) {
        if self.cr & CM != 0 || self.ends {
            self.cr &= !CAPTURE;
        }
        self.ends = false;
    }

    /// Put a word in the FIFO. Returns whether there was room.
    ///
    /// Section 41.3.10: "In case of overrun or errors in the synchronization
    /// signals, the FIFO is reset and the DCMI interface waits for a new start
    /// of frame."
    fn word_take(&mut self, word: u32) -> bool {
        if self.fifo.len() < FIFO {
            self.fifo.push_back(word);
            return true;
        }
        self.flags |= OVR;
        self.fifo.clear();
        self.frame = None;
        // Section 41.3.7: in the snapshot mode, "the frame is lost and the
        // CAPTURE bit is cleared".
        self.capture_end();
        false
    }

    // ---- pixels ----

    /// Whether the next pixel goes into a word.
    pub fn takes(&self) -> bool {
        self.frame.is_some_and(|frame| self.selects(frame.line, frame.pixel))
    }

    /// Whether the crop window, LSM and BSM have the `pixel` of a `line`.
    fn selects(&self, line: u32, pixel: u32) -> bool {
        let within = |at: u32, start: u32, size: u32| (start..=start + size).contains(&at);
        let low = |register: u32| register & 0x3FFF;
        if self.cr & CROP != 0
            && !(within(line, self.cwstrt >> 16, self.cwsize >> 16)
                && within(pixel, low(self.cwstrt), low(self.cwsize)))
        {
            return false;
        }
        if self.cr & LSM != 0 && line % 2 != field(self.cr, OELS) {
            return false;
        }
        let first = field(self.cr, OEBS);
        match field(self.cr, BSM) {
            0 => true,
            1 => pixel % 2 == first,
            2 => pixel % 4 == first,
            _ => pixel % 4 / 2 == first,
        }
    }

    /// Take the pixel `value` of a line, if a frame is being captured.
    pub fn datum(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let (takes, width) = (self.takes(), if self.cr & EDM == 0 { 8 } else { 16 });
        let Some(frame) = &mut self.frame else { return Ok(()) };
        frame.pixel += 1;
        if takes {
            frame.word |= value << frame.bits;
            frame.bits += width;
            if frame.bits == 32 {
                let word = frame.word;
                (frame.word, frame.bits) = (0, 0);
                self.word_take(word);
            }
        }
        Ok(())
    }

    // ---- hardware synchronisation ----

    /// Take VSYNC and HSYNC, which are active or not, at an edge of PIXCLK.
    pub fn sync(&mut self, vsync: bool, hsync: bool) -> Result<(), PeripheralFault> {
        let [was_vsync, was_hsync] = self.was.replace([vsync, hsync]).unwrap_or([vsync, hsync]);
        if hsync && !was_hsync {
            self.flags |= LINE;
        }
        if hsync || vsync {
            self.line_end()?;
        }
        if vsync && !was_vsync {
            self.flags |= VSYNC;
            self.frame_end()?;
        }
        if was_vsync && !vsync && self.runs() {
            self.frame_start();
        }
        Ok(())
    }

    // ---- embedded synchronisation ----

    /// Whether the codes have the data between two frames, and between two
    /// lines.
    pub fn is_between(&self) -> [bool; 2] {
        let frames = matches!(self.codes, Codes::Lost | Codes::BetweenFrames);
        [frames, self.codes != Codes::InLine]
    }

    /// Take a byte, of a line or of a code: 0xFF, 0x00, 0x00 and that of the
    /// code.
    pub fn byte(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let prefix = std::mem::take(&mut self.prefix);
        let in_line = self.codes == Codes::InLine;
        match (prefix, value) {
            (3, _) => self.code(value),
            (1 | 2, 0) => {
                self.prefix = prefix + 1;
                Ok(())
            }
            (_, 0xFF) if prefix == 0 || !in_line => {
                self.prefix = 1;
                Ok(())
            }
            (1 | 2, _) | (_, 0) if in_line => {
                undefined("0xFF or 0x00 in the data for a DCMI with embedded synchronisation")
            }
            _ if in_line => {
                self.has_pixel = true;
                self.datum(value)
            }
            _ => Ok(()),
        }
    }

    /// Take a code with the last byte `value`.
    fn code(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let of = |register: u32, n: u32| register >> (8 * n) & 0xFF;
        // "The corresponding bit [...] is masked" where ESUR has a 0.
        let is = |n| (of(self.escr, n) ^ value) & of(self.esur, n) == 0;
        // At 0xFF, "no frame start delimiter is detected", and "all the unused
        // codes" are frame end delimiters.
        let (has_start, all_end) = (of(self.escr, 0) != 0xFF, of(self.escr, 3) == 0xFF);
        let matches = [has_start && is(0), is(1), is(2), !all_end && is(3)];
        let code = match matches {
            [false, false, false, false] if all_end => 3,
            [false, false, false, false] => return Ok(()),
            [true, false, false, false] => 0,
            [false, true, false, false] => 1,
            [false, false, true, false] => 2,
            [false, false, false, true] => 3,
            _ => {
                return undefined(
                    "a synchronisation code that is several of those of a DCMI (DCMI_ESCR and \
                     DCMI_ESUR)",
                );
            }
        };
        match (self.codes, code) {
            (Codes::Lost, 3) => self.codes = Codes::BetweenFrames,
            (Codes::Lost, _) | (Codes::BetweenFrames, 3) => {}
            (Codes::BetweenFrames, 0) => self.codes_start(),
            (Codes::BetweenFrames, 1) if !has_start => self.codes_start(),
            (Codes::BetweenLines, 1) => (self.codes, self.has_pixel) = (Codes::InLine, false),
            (Codes::InLine, 1) if !self.has_pixel => {}
            (Codes::InLine, 2) => {
                self.codes = Codes::BetweenLines;
                self.flags |= LINE;
                self.line_end()?;
            }
            (Codes::InLine | Codes::BetweenLines, 3) => {
                if self.codes == Codes::InLine {
                    self.flags |= LINE;
                }
                self.codes = Codes::BetweenFrames;
                self.flags |= VSYNC;
                self.line_end()?;
                self.frame_end()?;
            }
            _ => self.codes_fail(),
        }
        Ok(())
    }

    /// A code starts a frame, with its first line.
    fn codes_start(&mut self) {
        (self.codes, self.has_pixel) = (Codes::InLine, false);
        self.frame_start();
    }

    /// A code has come out of order.
    fn codes_fail(&mut self) {
        self.flags |= ERR;
        self.codes = Codes::Lost;
        self.fifo.clear();
        self.frame = None;
        if std::mem::take(&mut self.ends) {
            self.cr &= !CAPTURE;
        }
    }
}
