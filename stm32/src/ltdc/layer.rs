//! A layer of the LTDC: its registers, its FIFO, and the colours of its pixels.
//! Sections and tables are those of RM0456 rev 7.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;

use super::{refused, undefined};
use crate::dma2d::pixel::{Colour, alignment, channels, expanded, output_bits};

/// The registers of a layer, from LTDC_L1CR on.
pub mod reg {
    pub const CR: usize = 0;
    pub const WHPCR: usize = 1;
    pub const WVPCR: usize = 2;
    pub const CKCR: usize = 3;
    pub const PFCR: usize = 4;
    pub const CACR: usize = 5;
    pub const DCCR: usize = 6;
    pub const BFCR: usize = 7;
    pub const CFBAR: usize = 10;
    pub const CFBLR: usize = 11;
    pub const CFBLNR: usize = 12;
    pub const CLUTWR: usize = 16;
}
/// The registers up to LTDC_LxCFBLNR, which are all shadowed.
pub(super) const SHADOWED: usize = reg::CFBLNR + 1;
pub(super) type Values = [u32; SHADOWED];

// LTDC_LxCR, section 43.7.14.
pub const LEN: u32 = 1 << 0;
pub const COLKEN: u32 = 1 << 1;
pub const CLUTEN: u32 = 1 << 4;

// LTDC_LxPFCR, section 43.7.18. The formats before L8 are the direct ones, with
// the numbers that the DMA2D has for them.
const L8: u32 = 5;
const AL44: u32 = 6;

// LTDC_LxBFCR, section 43.7.21.
const BF1_CA: u32 = 0b100 << 8;
const BF1_PAXCA: u32 = 0b110 << 8;
const BF2_CA: u32 = 0b101;
const BF2_PAXCA: u32 = 0b111;

/// The values after a reset: section 43.7.
pub(super) const RESET: Values = {
    let mut values = [0; SHADOWED];
    values[reg::CACR] = 0xFF;
    values[reg::BFCR] = BF1_PAXCA | BF2_PAXCA;
    values
};

/// The bits of the register `index`, or `None` if there is none.
pub(super) fn bits(index: usize) -> Option<u32> {
    Some(match index {
        reg::CR => LEN | COLKEN | CLUTEN,
        reg::WHPCR => 0x0FFF_0FFF,
        reg::WVPCR => 0x07FF_07FF,
        reg::CKCR => 0x00FF_FFFF,
        reg::PFCR => 0b111,
        reg::CACR => 0xFF,
        reg::DCCR | reg::CFBAR | reg::CLUTWR => u32::MAX,
        reg::BFCR => 0x0707,
        reg::CFBLR => 0x1FFF_1FFF,
        reg::CFBLNR => 0x7FF,
        _ => return None,
    })
}

/// The words of a FIFO, and of a burst: section 43.2.
const FIFO: usize = 64;
const BURST: u32 = 16;

/// The first and the last of the pixels or lines in a register with both.
type Span = (u32, u32);

fn span(value: u32) -> Span {
    (value & 0xFFFF, value >> 16)
}

fn is_in((first, last): Span, position: u32) -> bool {
    (first..=last).contains(&position)
}

/// The picture of a layer in one frame, as the registers had it at its start.
#[derive(Clone)]
struct Picture {
    format: u32,
    /// The bytes of a pixel.
    bytes: u32,
    columns: Span,
    rows: Span,
    /// Where the first line is, the bytes of a line and 3 more, and the bytes
    /// from one line to the next.
    address: u32,
    length: u32,
    pitch: u32,
    lines: u32,
    /// What is fetched next: the line, and the word in it.
    next: (u32, u32),
    /// The words that were fetched, or `None` for one that the bus did not
    /// give.
    fifo: VecDeque<Option<u32>>,
    /// The words that come too late.
    late: u32,
    /// The words that the line being shown has taken, and the last two.
    taken: u32,
    last: [Option<u32>; 2],
}

/// Words to fetch for a layer.
#[derive(Clone, Copy, Debug)]
pub(super) struct Burst {
    pub address: u32,
    pub words: u32,
}

#[derive(Clone)]
pub(super) struct Layer {
    /// What the registers were written to, and what the LTDC uses.
    pub shadow: Values,
    pub active: Values,
    clut: Box<[Option<u32>; 256]>,
    picture: Option<Picture>,
}

impl Layer {
    pub fn new() -> Layer {
        let clut = Box::new([None; 256]);
        Layer { shadow: RESET, active: RESET, clut, picture: None }
    }

    /// Whether a frame shows it.
    pub fn is_shown(&self) -> bool {
        self.picture.is_some()
    }

    /// Know none of the colours of the CLUT any more.
    pub fn clut_lose(&mut self) {
        self.clut.fill(None);
    }

    pub fn clut_set(&mut self, value: u32) {
        self.clut[(value >> 24) as usize] = Some(value & 0x00FF_FFFF);
    }

    /// Begin a frame, whose active pixels and lines are in `columns` and
    /// `rows`.
    pub fn frame_start(&mut self, columns: Span, rows: Span) -> Result<(), PeripheralFault> {
        self.picture = None;
        let active = &self.active;
        if active[reg::CR] & LEN == 0 {
            return Ok(());
        }
        let window = [span(active[reg::WHPCR]), span(active[reg::WVPCR])];
        let fits = |(first, last): Span, active: Span| {
            first <= last && is_in(active, first) && is_in(active, last)
        };
        if !fits(window[0], columns) || !fits(window[1], rows) {
            return undefined("a layer of the LTDC whose window is not in the active display area");
        }
        let format = active[reg::PFCR];
        let bits = match format {
            L8 | AL44 => 8,
            _ => output_bits(format).unwrap_or(16),
        };
        let address = active[reg::CFBAR];
        let (length, pitch) = span(active[reg::CFBLR]);
        if !address.is_multiple_of(alignment(bits)) || !pitch.is_multiple_of(alignment(bits)) {
            return undefined("a frame buffer of the LTDC that is not aligned with its pixels");
        }
        self.picture = Some(Picture {
            format,
            bytes: bits / 8,
            columns: window[0],
            rows: window[1],
            address,
            length,
            pitch,
            lines: active[reg::CFBLNR],
            next: (0, 0),
            fifo: VecDeque::with_capacity(FIFO),
            late: 0,
            taken: 0,
            last: [None; 2],
        });
        Ok(())
    }

    /// Show nothing until the next frame.
    pub fn stop(&mut self) {
        self.picture = None;
    }

    /// The words in the FIFO, if there is room for the next burst.
    pub fn room(&self) -> Option<usize> {
        let picture = self.picture.as_ref()?;
        let has_more = picture.next.0 < picture.lines && picture.words(0) != 0;
        (has_more && picture.fifo.len() + BURST as usize <= FIFO).then_some(picture.fifo.len())
    }

    /// Take the next burst, if there is one.
    pub fn burst(&mut self) -> Option<Burst> {
        self.room()?;
        let picture = self.picture.as_mut()?;
        let (line, word) = picture.next;
        let of_line = picture.words(line);
        let words = (of_line - word).min(BURST);
        let start = picture.address.wrapping_add(line * picture.pitch);
        picture.next = if word + words == of_line { (line + 1, 0) } else { (line, word + words) };
        Some(Burst { address: (start & !3).wrapping_add(4 * word), words })
    }

    /// Take a word of a burst.
    pub fn word(&mut self, word: Option<u32>) {
        let Some(picture) = &mut self.picture else { return };
        if picture.late > 0 {
            picture.late -= 1;
        } else {
            picture.fifo.push_back(word);
        }
    }

    /// The colour at a position of the active area, before it is blended, or
    /// `None` if nobody knows it. Sets `underruns` if the FIFO has no data for
    /// it.
    fn colour(
        &mut self,
        (x, y): (u32, u32),
        underruns: &mut bool,
    ) -> Result<Option<Colour>, PeripheralFault> {
        let active = &self.active;
        let fallback = || Some(channels(active[reg::DCCR], 0));
        let Some(picture) = &mut self.picture else { return Ok(fallback()) };
        if !is_in(picture.rows, y) || !is_in(picture.columns, x) {
            return Ok(fallback());
        }
        let raw = picture.pixel(x - picture.columns.0, y - picture.rows.0);
        if x == picture.columns.1 {
            picture.line_end(y - picture.rows.0);
        }
        let raw = match raw {
            Ok(raw) => raw,
            Err(Underrun) => {
                *underruns = true;
                None
            }
        };
        let Some(raw) = raw else { return Ok(None) };
        let colour = match (picture.format, active[reg::CR] & CLUTEN != 0) {
            (format @ 0..L8, _) => channels(raw, format),
            (format, has_clut) => {
                // Section 43.4.2: the address of an entry for AL44 is "filled
                // by replicating the 4-bit L channel to 8-bit".
                let (alpha, index) = match format {
                    L8 => (0xFF, raw),
                    AL44 => (expanded(raw >> 4, 4), expanded(raw & 0xF, 4)),
                    _ => (raw >> 8, raw & 0xFF),
                };
                let [red, green, blue] = if !has_clut {
                    [index; 3]
                } else if let Some(entry) = self.clut[index as usize] {
                    [entry >> 16, entry >> 8 & 0xFF, entry & 0xFF]
                } else {
                    return undefined(
                        "an entry of a CLUT of the LTDC that was not written, or that a Stop mode lost",
                    );
                };
                [alpha, red, green, blue]
            }
        };
        // "If they match for the programmed RGB value, all channels (ARGB) of
        // that pixel are set to 0."
        let [_, red, green, blue] = colour;
        let is_key =
            active[reg::CR] & COLKEN != 0 && red << 16 | green << 8 | blue == active[reg::CKCR];
        Ok(Some(if is_key { [0; 4] } else { colour }))
    }

    /// How many pixels after the one at a position of the active area have the
    /// same colour for sure.
    pub fn run(&self, (x, y): (u32, u32)) -> u32 {
        match &self.picture {
            Some(picture) if is_in(picture.rows, y) => match picture.columns {
                (first, _) if x < first => first - x - 1,
                (_, last) if x >= last => {
                    if x == last {
                        0
                    } else {
                        u32::MAX
                    }
                }
                (first, _) => picture.run(x - first, y - picture.rows.0),
            },
            _ => u32::MAX,
        }
    }

    /// What the layer makes of the colour `under` it at a position of the
    /// active area: section 43.7.21.
    pub fn blend(
        &mut self,
        under: Option<Colour>,
        position: (u32, u32),
        underruns: &mut bool,
    ) -> Result<Option<Colour>, PeripheralFault> {
        let colour = self.colour(position, underruns)?;
        let (bfcr, constant) = (self.active[reg::BFCR], self.active[reg::CACR]);
        let (Some(colour), Some(under)) = (colour, under) else { return Ok(None) };
        let both = colour[0] * constant / 255;
        let factor1 = if bfcr & 0x700 == BF1_CA { constant } else { both };
        let factor2 = 255 - if bfcr & 0x7 == BF2_CA { constant } else { both };
        Ok(Some(std::array::from_fn(|channel| {
            ((factor1 * colour[channel] + factor2 * under[channel]) / 255).min(255)
        })))
    }

    /// Check a value for LTDC_LxBFCR.
    pub fn factors_check(value: u32) -> Result<(), PeripheralFault> {
        match (value & 0x700, value & 0x7) {
            (BF1_CA | BF1_PAXCA, BF2_CA | BF2_PAXCA) => Ok(()),
            _ => refused("a reserved blending factor of the LTDC (LTDC_LxBFCR)"),
        }
    }
}

/// A pixel was asked for that the FIFO does not have.
struct Underrun;

impl Picture {
    /// The words that the line `row` of the frame buffer is in: "active high
    /// width * number of bytes per pixel + 3" (section 43.7.23), and what is
    /// before it in its first word.
    fn words(&self, row: u32) -> u32 {
        let before = self.address.wrapping_add(row * self.pitch) % 4;
        if self.length < 4 { 0 } else { (before + self.length) / 4 }
    }

    /// The first and the last word that the pixel in `column` has bits of, in
    /// the line of `row`, and the lowest of them. The lines of the window take
    /// one of the frame buffer each.
    fn place(&self, column: u32, row: u32) -> (u32, u32, u32) {
        let start = self.address.wrapping_add(row * self.pitch) % 4 + column * self.bytes;
        (start / 4, (start + self.bytes - 1) / 4, 8 * (start % 4))
    }

    /// The bits of the pixel in `column` and `row` of the window, or `None` if
    /// the bus did not give them.
    fn pixel(&mut self, column: u32, row: u32) -> Result<Option<u32>, Underrun> {
        let (_, last, _) = self.place(column, row);
        // A line of the frame buffer that is shorter than one of the window, or
        // that it does not have at all.
        let mut underrun = last >= self.words(row) || row >= self.lines;
        while !underrun && self.taken <= last {
            let word = self.fifo.pop_front();
            self.late += u32::from(word.is_none());
            self.taken += 1;
            self.last = [self.last[1], word.flatten()];
            underrun = word.is_none();
        }
        if underrun { Err(Underrun) } else { Ok(self.raw(column, row)) }
    }

    /// The same of a pixel whose words are there, without taking them.
    fn raw(&self, column: u32, row: u32) -> Option<u32> {
        let (first, last, shift) = self.place(column, row);
        let word = |word: u32| match self.taken.checked_sub(word + 1) {
            None => self.fifo.get((word - self.taken) as usize).copied().flatten(),
            Some(before @ 0..2) => self.last[1 - before as usize],
            Some(_) => None,
        };
        let both = u64::from(word(last)?) << 32 | u64::from(word(first)?);
        Some((both >> shift & (u64::MAX >> (64 - 8 * self.bytes))) as u32)
    }

    /// How many pixels after the one in `column` are like it, and leave the
    /// FIFO without room for another burst. The last one of a line is not among
    /// them, as the line ends with it.
    fn run(&self, column: u32, row: u32) -> u32 {
        let left = self.columns.1 - self.columns.0 - column;
        let pixel = self.raw(column, row);
        if left == 0 || pixel.is_none() {
            return 0;
        }
        let spare = match self.next.0 < self.lines {
            true => self.fifo.len() as u32 - (FIFO as u32 - BURST).min(self.fifo.len() as u32),
            false => u32::MAX,
        };
        let is_alike = |&after: &u32| {
            let last = self.place(column + after, row).1;
            last < self.words(row)
                && (last + 1).saturating_sub(self.taken) < spare
                && self.raw(column + after, row) == pixel
        };
        (1..left).take_while(is_alike).count() as u32
    }

    /// Discard what the line has more than was shown.
    fn line_end(&mut self, row: u32) {
        while row < self.lines && self.taken < self.words(row) {
            self.late += u32::from(self.fifo.pop_front().is_none());
            self.taken += 1;
        }
        self.taken = 0;
    }
}
