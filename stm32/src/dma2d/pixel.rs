//! The pixels of the DMA2D: what the format converters, the CLUTs and the
//! blender make of them. Sections and tables are those of RM0456 rev 7.

use microsim_core::PeripheralFault;

use super::{AI, ALPHA, AM, CM, OUTPUT_CM, RBS, field, refused, undefined};

/// The entries of a CLUT.
pub(super) const ENTRIES: usize = 256;

// The colour modes of table 158. The first five are those of table 163 too.
const ARGB8888: u32 = 0;
const RGB888: u32 = 1;
const RGB565: u32 = 2;
const ARGB1555: u32 = 3;
const ARGB4444: u32 = 4;
const L8: u32 = 5;
const AL44: u32 = 6;
const AL88: u32 = 7;
const L4: u32 = 8;
const A8: u32 = 9;
const A4: u32 = 10;

/// The bits of a pixel in the input format `mode`, or `None` if it is reserved.
pub(super) fn input_bits(mode: u32) -> Option<u32> {
    match mode {
        ARGB8888..=ARGB4444 => output_bits(mode),
        L8 | AL44 | A8 => Some(8),
        AL88 => Some(16),
        L4 | A4 => Some(4),
        _ => None,
    }
}

/// The same of an output format.
pub(crate) fn output_bits(mode: u32) -> Option<u32> {
    match mode {
        ARGB8888 => Some(32),
        RGB888 => Some(24),
        RGB565 | ARGB1555 | ARGB4444 => Some(16),
        _ => None,
    }
}

/// What an address has to be a multiple of for pixels of `bits`: "a 32-bit per
/// pixel format must be 32-bit aligned, a 16-bit per pixel format must be
/// 16-bit aligned" (section 19.5.4).
pub(crate) fn alignment(bits: u32) -> u32 {
    match bits {
        32 => 4,
        16 => 2,
        _ => 1,
    }
}

/// The places of the alpha, red, green and blue bits in a format.
type Places = [(u32, u32); 4];

/// Those of table 159, as the lowest bit and the number of bits.
fn places(mode: u32) -> Places {
    match mode {
        ARGB8888 => [(24, 8), (16, 8), (8, 8), (0, 8)],
        RGB888 => [(0, 0), (16, 8), (8, 8), (0, 8)],
        RGB565 => [(0, 0), (11, 5), (5, 6), (0, 5)],
        ARGB1555 => [(15, 1), (10, 5), (5, 5), (0, 5)],
        _ => [(12, 4), (8, 4), (4, 4), (0, 4)],
    }
}

/// A channel of `bits` in eight: "performed by copying the MSBs into the LSBs".
/// One without bits is an alpha value that is not there, "automatically set to
/// 0xFF".
pub(crate) fn expanded(value: u32, bits: u32) -> u32 {
    match bits {
        0 => 0xFF,
        1 => value * 0xFF,
        4 => value * 0x11,
        _ => value << (8 - bits) | value >> (2 * bits - 8),
    }
}

/// Alpha, red, green and blue, each of eight bits.
pub(crate) type Colour = [u32; 4];

/// A CLUT, whose entries are unknown until they are written.
#[derive(Clone)]
pub(super) struct Clut(Box<[Option<u32>; ENTRIES]>);

impl Default for Clut {
    fn default() -> Self {
        Clut(Box::new([None; ENTRIES]))
    }
}

impl Clut {
    pub fn get(&self, entry: usize) -> Result<u32, PeripheralFault> {
        match self.0[entry] {
            Some(value) => Ok(value),
            None => undefined("an entry of a CLUT of the DMA2D that was not written"),
        }
    }

    pub fn set(&mut self, entry: usize, value: u32) {
        self.0[entry] = Some(value);
    }
}

/// An input with its format converter: section 19.3.5.
#[derive(Clone)]
pub(super) struct Input {
    pfccr: u32,
    colour: u32,
    /// The colour is fixed, and there is no image.
    is_fixed: bool,
    clut: Clut,
}

impl Input {
    pub fn new(pfccr: u32, colour: u32, is_fixed: bool, clut: Clut) -> Input {
        Input { pfccr, colour, is_fixed, clut }
    }

    /// Refuse the settings that the manual does not cover.
    pub fn check(pfccr: u32, is_fixed: bool) -> Result<(), PeripheralFault> {
        let has_alpha = !is_fixed && !matches!(pfccr & CM, RGB888 | RGB565);
        match field(pfccr, AM) {
            3 => undefined("a reserved alpha mode of the DMA2D (AM)"),
            1 => Ok(()),
            _ if pfccr & AI != 0 && !has_alpha => {
                refused("inverting the alpha value of a colour without one in the DMA2D (AI)")
            }
            _ => Ok(()),
        }
    }

    /// Whether its pixels are indices of its CLUT.
    pub fn uses_clut(&self) -> bool {
        !self.is_fixed && matches!(self.pfccr & CM, L8 | AL44 | AL88 | L4)
    }

    /// The colour of a pixel, which is `raw` in memory.
    pub fn convert(&self, raw: u32) -> Result<Colour, PeripheralFault> {
        let entry = |index: u32| {
            let value = self.clut.get(index as usize);
            value.map(|value| channels(value, ARGB8888))
        };
        let fixed = |alpha: u32| {
            let [_, red, green, blue] = channels(self.colour, RGB888);
            [alpha, red, green, blue]
        };
        let with_alpha = |[_, red, green, blue]: Colour, alpha: u32| [alpha, red, green, blue];
        let colour = match self.pfccr & CM {
            // "the alpha value is set to 0xFF (opaque)".
            _ if self.is_fixed => fixed(0xFF),
            mode @ ARGB8888..=ARGB4444 => channels(raw, mode),
            L8 | L4 => entry(raw)?,
            AL44 => with_alpha(entry(raw & 0xF)?, expanded(raw >> 4, 4)),
            AL88 => with_alpha(entry(raw & 0xFF)?, raw >> 8),
            A8 => fixed(raw),
            _ => fixed(expanded(raw, 4)),
        };
        Ok(self.adjusted(colour))
    }

    /// Apply AI, AM and RBS. AI "applies also to the Alpha value stored in the
    /// DMA2D_FGPFCCR/DMA2D_BGPFCCR and in the CLUT".
    fn adjusted(&self, [alpha, red, green, blue]: Colour) -> Colour {
        let inverted = |alpha: u32| if self.pfccr & AI != 0 { 0xFF - alpha } else { alpha };
        let value = inverted(field(self.pfccr, ALPHA));
        let alpha = match field(self.pfccr, AM) {
            0 => inverted(alpha),
            1 => value,
            _ => inverted(alpha) * value / 255,
        };
        let (red, blue) = if self.pfccr & RBS != 0 { (blue, red) } else { (red, blue) };
        [alpha, red, green, blue]
    }
}

/// The channels of a pixel in one of the direct formats.
pub(crate) fn channels(raw: u32, mode: u32) -> Colour {
    places(mode).map(|(low, bits)| expanded(raw >> low & ((1 << bits) - 1), bits))
}

/// Blend two pixels: section 19.3.7. "Division is rounded to the nearest lower
/// integer".
pub(super) fn blended(foreground: Colour, background: Colour) -> Colour {
    let (front, back) = (foreground[0], background[0]);
    let both = front * back / 255;
    let alpha = front + back - both;
    let channel = |index: usize| {
        let (over, under) = (foreground[index], background[index]);
        (over * front + under * back - under * both).checked_div(alpha).unwrap_or(0)
    };
    [alpha, channel(1), channel(2), channel(3)]
}

/// The output format converter: section 19.3.8.
#[derive(Clone, Copy, Debug)]
pub(super) struct Output {
    opfccr: u32,
}

impl Output {
    pub fn new(opfccr: u32) -> Output {
        Output { opfccr }
    }

    /// A colour as it is in memory.
    pub fn convert(self, colour: Colour) -> u32 {
        let places = places(self.opfccr & OUTPUT_CM);
        let channels = std::array::from_fn(|index| colour[index] >> (8 - places[index].1));
        self.packed(places, channels)
    }

    /// The same of DMA2D_OCOLR, which has the output format already. AI
    /// "applies also to the alpha value used in DMA2D_OCOLR", and RBS "to the
    /// RGB order".
    pub fn fixed(self, ocolr: u32) -> u32 {
        let places = places(self.opfccr & OUTPUT_CM);
        self.packed(places, places.map(|(low, bits)| ocolr >> low & ((1 << bits) - 1)))
    }

    /// Apply AI and RBS, and put the channels in their places.
    fn packed(self, places: Places, channels: [u32; 4]) -> u32 {
        let [mut alpha, mut red, green, mut blue] = channels;
        if self.opfccr & AI != 0 {
            alpha = ((1 << places[0].1) - 1) - alpha;
        }
        if self.opfccr & RBS != 0 {
            (red, blue) = (blue, red);
        }
        let channels = [alpha, red, green, blue];
        channels.iter().zip(places).fold(0, |pixel, (channel, (low, _))| pixel | channel << low)
    }
}
