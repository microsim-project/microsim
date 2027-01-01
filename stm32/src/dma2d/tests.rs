//! Tests of the DMA2D on a whole STM32U585: RM0456 rev 7 chapter 19.
//!
//! The core sleeps while the test reads and writes registers as a debugger
//! would.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::sim::Stop;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32u585::{Config, Param, Standalone, device};

mod control;
mod errors;

/// RM0456 rev 7 table 6.
const DMA2D: u32 = 0x4002_B000;
/// RCC_AHB1ENR and RCC_AHB1RSTR, sections 11.8.30 and 11.8.21.
const RCC_AHB1ENR: u32 = 0x4602_0C88;
const RCC_AHB1RSTR: u32 = 0x4602_0C60;
const DMA2DEN: u32 = 1 << 18;

// MODE, section 19.5.1.
const COPY: u32 = 0b000 << 16;
const CONVERT: u32 = 0b001 << 16;
const BLEND: u32 = 0b010 << 16;
const FILL: u32 = 0b011 << 16;
const FIXED_FG: u32 = 0b100 << 16;
const FIXED_BG: u32 = 0b101 << 16;

// The colour modes of table 158.
const ARGB8888: u32 = 0b0000;
const RGB888: u32 = 0b0001;
const RGB565: u32 = 0b0010;
const ARGB1555: u32 = 0b0011;
const ARGB4444: u32 = 0b0100;
const L8: u32 = 0b0101;
const AL44: u32 = 0b0110;
const AL88: u32 = 0b0111;
const L4: u32 = 0b1000;
const A8: u32 = 0b1001;
const A4: u32 = 0b1010;

/// The images of the foreground and the background, and the output.
const FRONT: u32 = 0x2000_1000;
const BACK: u32 = 0x2000_2000;
const OUT: u32 = 0x2000_3000;
/// What the output has before a transfer.
const BLANK: u8 = 0xEE;

/// The core sleeps.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

struct Bench {
    mcu: Standalone,
}

/// The chip with its core asleep, the DMA2D clocked and its addresses set.
fn bench() -> Bench {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.clocked(true).pass(100);
    b.store(OUT, &[BLANK; 0x400]);
    b.set(reg::FGMAR, FRONT).set(reg::BGMAR, BACK).set(reg::OMAR, OUT);
    b
}

/// DMA2D_NLR.
fn nlr(pixels: u32, lines: u32) -> u32 {
    pixels << 16 | lines
}

impl Bench {
    fn clocked(&mut self, is_on: bool) -> &mut Self {
        let old = self.mcu.read(RCC_AHB1ENR, Size::Word).unwrap() & !DMA2DEN;
        let new = old | if is_on { DMA2DEN } else { 0 };
        self.mcu.write(RCC_AHB1ENR, Size::Word, new).unwrap();
        self
    }

    fn pass(&mut self, cycles: u64) -> &mut Self {
        assert_eq!(self.run(cycles), Ok(Stop::Deadline));
        self
    }

    fn run(&mut self, cycles: u64) -> Result<Stop, Fault> {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        self.mcu.advance_to(end)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(DMA2D + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    #[track_caller]
    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(DMA2D + offset, Size::Word).unwrap()
    }

    fn store(&mut self, addr: u32, bytes: &[u8]) -> &mut Self {
        for (addr, &byte) in (addr..).zip(bytes) {
            self.mcu.write(addr, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    fn load(&mut self, addr: u32, count: u32) -> Vec<u8> {
        let byte = |addr| self.mcu.read(addr, Size::Byte).unwrap() as u8;
        (addr..addr + count).map(byte).collect()
    }

    /// The word at `index` of the output.
    fn out(&mut self, index: u32) -> u32 {
        self.mcu.read(OUT + 4 * index, Size::Word).unwrap()
    }

    /// Set the entries of a CLUT from `first` on.
    fn clut(&mut self, layer: u32, first: u32, entries: &[u32]) -> &mut Self {
        for (entry, &value) in (first..).zip(entries) {
            self.set(reg::CLUTS + 0x400 * layer + 4 * entry, value);
        }
        self
    }

    /// Wait until `start` in the register at `offset` is clear, and return the
    /// cycles.
    #[track_caller]
    fn wait(&mut self, offset: u32, start: u32) -> u64 {
        for cycles in 0..20_000 {
            if self.read(offset) & start == 0 {
                return cycles;
            }
            self.pass(1);
        }
        panic!("still at work");
    }

    /// Do a transfer with `cr`, and expect it to complete.
    #[track_caller]
    fn transfer(&mut self, cr: u32) -> &mut Self {
        self.set(reg::IFCR, FLAGS).set(reg::CR, cr | START).wait(reg::CR, START);
        assert_eq!(self.read(reg::ISR) & !TWIF, TCIF);
        self
    }

    /// The same for the loading of a CLUT, with `pfccr`.
    #[track_caller]
    fn clut_load(&mut self, layer: u32, pfccr: u32) -> u64 {
        let offset = [reg::FGPFCCR, reg::BGPFCCR][layer as usize];
        self.set(reg::IFCR, FLAGS).set(offset, pfccr | CLUT_START);
        let cycles = self.wait(offset, CLUT_START);
        assert_eq!(self.read(reg::ISR), CTCIF);
        cycles
    }

    fn requested(&mut self) -> bool {
        // RM0456 rev 7 table 186.
        self.mcu.chip.io.interrupts(self.mcu.cycles()).contains(118)
    }
}

/// RM0456 rev 7 sections 19.5.1 to 19.5.23.
#[test]
fn the_registers_keep_what_they_have() {
    let mut b = bench();
    for offset in [reg::FGMAR, reg::BGMAR, reg::OMAR] {
        b.set(offset, 0);
    }
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    for (offset, value, expected) in [
        (reg::CR, MODE | ENABLES | LOM, 0x0007_3F40),
        // With nothing to suspend or abort.
        (reg::CR, SUSP | ABORT, 0),
        (reg::ISR, 0x3F, 0),
        (reg::IFCR, 0x3F, 0),
        (reg::FGMAR, 0xFFFF_FFFF, 0xFFFF_FFFF),
        (reg::FGOR, 0xFFFF, 0xFFFF),
        (reg::BGMAR, 0xFFFF_FFFF, 0xFFFF_FFFF),
        (reg::BGOR, 0xFFFF, 0xFFFF),
        (reg::FGPFCCR, 0xFF33_FF1F, 0xFF33_FF1F),
        (reg::FGCOLR, 0xFF_FFFF, 0xFF_FFFF),
        (reg::BGPFCCR, 0xFF33_FF1F, 0xFF33_FF1F),
        (reg::BGCOLR, 0xFF_FFFF, 0xFF_FFFF),
        (reg::FGCMAR, 0xFFFF_FFFF, 0xFFFF_FFFF),
        (reg::BGCMAR, 0xFFFF_FFFF, 0xFFFF_FFFF),
        (reg::OPFCCR, 0x0030_0107, 0x0030_0107),
        (reg::OCOLR, 0xFFFF_FFFF, 0xFFFF_FFFF),
        (reg::OMAR, 0xFFFF_FFFF, 0xFFFF_FFFF),
        (reg::OOR, 0xFFFF, 0xFFFF),
        (reg::NLR, 0x3FFF_FFFF, 0x3FFF_FFFF),
        (reg::LWR, 0xFFFF, 0xFFFF),
        (reg::AMTCR, 0xFF01, 0xFF01),
    ] {
        assert_eq!(b.set(offset, value).read(offset), expected, "{offset:#x}");
    }
}

/// RM0456 rev 7 section 19.2: "AHB slave programming interface supporting
/// 8/16/32-bit accesses (except for CLUT accesses which are 32-bit)".
#[test]
fn the_registers_take_narrow_accesses_and_the_cluts_do_not() {
    let mut b = bench();
    let nlr = DMA2D + reg::NLR;
    b.mcu.write(nlr + 2, Size::Half, 0x1234).unwrap();
    b.mcu.write(nlr, Size::Byte, 0x56).unwrap();
    assert_eq!(b.read(reg::NLR), 0x1234_0056);
    assert_eq!(b.mcu.read(nlr + 3, Size::Byte), Ok(0x12));
    assert_eq!(b.mcu.read(nlr + 2, Size::Half), Ok(0x1234));
    b.clut(0, 0, &[0x1234_5678]);
    for size in [Size::Byte, Size::Half] {
        let clut = DMA2D + reg::CLUTS;
        for fault in [b.mcu.read(clut, size).map(|_| ()), b.mcu.write(clut, size, 0)] {
            let text = fault.unwrap_err().to_string();
            assert!(text.contains("an access to a CLUT of the DMA2D that is not of a word"));
        }
    }
}

/// A colour in each output format of table 163, as it is, with AI ("the
/// calculated alpha value is inverted") and with RBS ("the R and B fields can
/// also be swapped"), section 19.3.8: alpha 0x9A, red 0xC5, green 0x7E and blue
/// 0x3B.
const OUTPUTS: [(u32, usize, [u32; 3]); 5] = [
    (ARGB8888, 4, [0x9AC5_7E3B, 0x65C5_7E3B, 0x9A3B_7EC5]),
    (RGB888, 3, [0xC5_7E3B, 0xC5_7E3B, 0x3B_7EC5]),
    (RGB565, 2, [0xC3E7, 0xC3E7, 0x3BF8]),
    (ARGB1555, 2, [0xE1E7, 0x61E7, 0x9DF8]),
    (ARGB4444, 2, [0x9C73, 0x6C73, 0x937C]),
];

/// RM0456 rev 7 tables 163 and 164.
#[test]
fn each_output_format_has_its_bits() {
    for (format, bytes, expected) in OUTPUTS {
        for (flags, expected) in [0, AI, RBS].into_iter().zip(expected) {
            let mut b = bench();
            b.store(FRONT, &0x9AC5_7E3B_u32.to_le_bytes());
            b.set(reg::OPFCCR, format | flags).set(reg::NLR, nlr(1, 1)).transfer(CONVERT);
            let mut pixel = expected.to_le_bytes();
            pixel[bytes..].fill(BLANK);
            assert_eq!(b.load(OUT, 4), pixel, "{format} {flags:#x}");
        }
    }
}

/// RM0456 rev 7 sections 19.3.8 and 19.3.13: register-to-memory mode writes the
/// colour of DMA2D_OCOLR, which has the output format, and AI and RBS apply to
/// it. DMA2D_OOR leaves pixels out after each line, or bytes with LOM.
#[test]
fn a_fill_writes_a_rectangle() {
    for (format, bytes, colours) in OUTPUTS {
        for (flags, expected) in [0, AI, RBS].into_iter().zip(colours) {
            for (cr, lo) in [(FILL, 2), (FILL | LOM, 2 * bytes as u32)] {
                let mut b = bench();
                b.set(reg::OPFCCR, format | flags).set(reg::OCOLR, colours[0]);
                b.set(reg::NLR, nlr(3, 2)).set(reg::OOR, lo).transfer(cr);
                let pixel = &expected.to_le_bytes()[..bytes];
                let blank = [BLANK; 4];
                let line = [pixel, pixel, pixel, &blank[..bytes], &blank[..bytes]].concat();
                let expected = [&line[..], &line, &blank].concat();
                assert_eq!(b.load(OUT, expected.len() as u32), expected, "{format} {flags:#x}");
            }
        }
    }
}

/// RM0456 rev 7 section 19.5.5: "When expressed in pixels, only LO[13:0] is
/// considered".
#[test]
fn an_offset_in_pixels_has_fourteen_bits() {
    let mut b = bench();
    b.set(reg::OOR, 0xC001).set(reg::OCOLR, 5).set(reg::NLR, nlr(1, 2)).transfer(FILL);
    assert_eq!([b.out(0), b.out(1), b.out(2)], [5, 0xEEEE_EEEE, 5]);
}

/// RM0456 rev 7 section 19.3.13: in memory-to-memory mode "the DMA2D does not
/// perform any graphical data transformation", and DMA2D_FGPFCCR's CM "defines
/// the number of bits per pixel for both input and output".
#[test]
fn a_copy_takes_the_size_of_its_pixels_from_the_foreground() {
    let source: Vec<u8> = (1..=64).collect();
    for (format, line) in [
        (ARGB8888, 16),
        (RGB888, 12),
        (RGB565, 8),
        (ARGB1555, 8),
        (ARGB4444, 8),
        (L8, 4),
        (AL44, 4),
        (AL88, 8),
        (L4, 2),
        (A8, 4),
        (A4, 2),
    ] {
        let mut b = bench();
        // What is for a conversion has no part in it.
        b.store(FRONT, &source).set(reg::FGPFCCR, format | AI | RBS | 1 << 16 | 0x55 << 24);
        b.set(reg::OPFCCR, AI | RBS | ARGB4444).set(reg::NLR, nlr(4, 2));
        b.set(reg::FGOR, 4).transfer(COPY);
        let expected = [&source[..line], &source[2 * line..3 * line], &[BLANK]].concat();
        assert_eq!(b.load(OUT, 2 * line as u32 + 1), expected, "{format}");
    }
}

/// RM0456 rev 7 tables 158 and 159 and section 19.3.5: "the extension to 8 bits
/// per channel is performed by copying the MSBs into the LSBs", and without an
/// alpha channel "the alpha value is automatically set to 0xFF (opaque)". L8
/// and L4 have all from the CLUT, and AL44 and AL88 their own alpha value. A8
/// and A4 have the colour of DMA2D_FGCOLR or DMA2D_BGCOLR.
#[test]
fn each_input_format_has_its_bits() {
    const COLOUR: u32 = 0x12_3456;
    for (format, pixels, expected) in [
        (ARGB8888, 0x1234_5678_9ABC_DEF0_u64, [0x9ABC_DEF0, 0x1234_5678]),
        (RGB888, 0x9ABC_DE34_5678, [0xFF34_5678, 0xFF9A_BCDE]),
        (RGB565, 0x0821_A5C3, [0xFFA5_BA18, 0xFF08_0408]),
        (ARGB1555, 0x25C3_A5C3, [0xFF4A_7318, 0x004A_7318]),
        (ARGB4444, 0x1234_A5C3, [0xAA55_CC33, 0x1122_3344]),
        (L8, 0xFE05, [0x7755_5555, 0x77FE_FEFE]),
        (AL44, 0x3AC5, [0xCC55_5555, 0x33AA_AAAA]),
        (AL88, 0x12FE_9C05, [0x9C55_5555, 0x12FE_FEFE]),
        (L4, 0x5A, [0x77AA_AAAA, 0x7755_5555]),
        (A8, 0x129C, [0x9C12_3456, 0x1212_3456]),
        (A4, 0x5A, [0xAA12_3456, 0x5512_3456]),
    ] {
        let mut b = bench();
        for layer in [0, 1] {
            b.clut(layer, 5, &[0x7755_5555]).clut(layer, 10, &[0x77AA_AAAA]);
            b.clut(layer, 0xFE, &[0x77FE_FEFE]);
        }
        b.store(FRONT, &pixels.to_le_bytes()).store(BACK, &pixels.to_le_bytes());
        b.set(reg::FGPFCCR, format).set(reg::FGCOLR, COLOUR);
        b.set(reg::NLR, nlr(2, 1)).transfer(CONVERT);
        assert_eq!([b.out(0), b.out(1)], expected, "{format}");
        // The background is the same, here under a foreground without opacity.
        b.set(reg::FGPFCCR, 1 << 16).set(reg::FGCOLR, 0);
        b.set(reg::BGPFCCR, format).set(reg::BGCOLR, COLOUR).transfer(FIXED_FG);
        let expected = expected.map(|pixel| if pixel >> 24 == 0 { 0 } else { pixel });
        assert_eq!([b.out(0), b.out(1)], expected, "{format} in the background");
    }
}

/// RM0456 rev 7 table 160 and the note after it: AI inverts the incoming alpha
/// value, and the one of DMA2D_FGPFCCR. With AM 2, 0x80 times 0x40 by 255 is
/// 0x20, and 0x7F times 0xBF is 0x5F.
#[test]
fn the_alpha_modes_change_the_alpha_value() {
    for (am, flags, expected) in [
        (0, 0, 0x8011_2233),
        (1, 0, 0x4011_2233),
        (2, 0, 0x2011_2233),
        (0, AI, 0x7F11_2233),
        (1, AI, 0xBF11_2233),
        (2, AI, 0x5F11_2233),
        (0, RBS, 0x8033_2211),
    ] {
        for (format, pixel) in [(ARGB8888, 0x8011_2233_u32), (L8, 0)] {
            let mut b = bench();
            b.clut(0, 0, &[0x8011_2233]).store(FRONT, &pixel.to_le_bytes());
            b.set(reg::FGPFCCR, 0x40 << 24 | am << 16 | flags | format);
            b.set(reg::NLR, nlr(1, 1)).transfer(CONVERT);
            assert_eq!(b.out(0), expected, "{am} {flags:#x} {format}");
        }
    }
}

/// RM0456 rev 7 section 19.3.5: RBS "applies also to the RGB order used in the
/// CLUT and in the DMA2D_FGCOLR/DMA2D_BGCOLR registers".
#[test]
fn rbs_swaps_the_fixed_colour_too() {
    let mut b = bench();
    b.store(FRONT, &[0x9C]).set(reg::FGPFCCR, A8 | RBS).set(reg::FGCOLR, 0x12_3456);
    b.set(reg::NLR, nlr(1, 1)).transfer(CONVERT);
    assert_eq!(b.out(0), 0x9C56_3412);
}

/// RM0456 rev 7 section 19.3.7. For the second, 64 times 96 by 255 is 24, and
/// alpha is 64 + 96 - 24 = 136. Red is (200 * 64 + 48 * 96 - 48 * 24) / 136 =
/// 119.5, which "is rounded to the nearest lower integer".
#[test]
fn blending_goes_by_the_equation() {
    for (front, back, expected) in [
        (0x80FF_0000_u32, 0xFF00_00FF_u32, 0xFF80_007F),
        (0x40C8_1020, 0x6030_A0F0, 0x8877_5C8E),
        (0xFF12_3456, 0xFFFF_FFFF, 0xFF12_3456),
        (0x0012_3456, 0x789A_BCDE, 0x789A_BCDE),
        // The model's choice.
        (0x0012_3456, 0x009A_BCDE, 0),
    ] {
        let mut b = bench();
        b.store(FRONT, &front.to_le_bytes()).store(BACK, &back.to_le_bytes());
        b.set(reg::NLR, nlr(1, 1)).transfer(BLEND);
        assert_eq!(b.out(0), expected, "{front:#x} over {back:#x}");
    }
}

/// RM0456 rev 7 section 19.3.13: the fixed colour's "alpha value is set to 0xFF
/// (opaque)", and AM and ALPHA replace it. The other image alone is read.
#[test]
fn a_fixed_colour_takes_the_place_of_an_image() {
    for (mode, image, [pfccr, colr], [other_mar, other_or], rest) in [
        (FIXED_FG, BACK, [reg::FGPFCCR, reg::FGCOLR], [reg::FGMAR, reg::FGOR], 0xFF00_00FF),
        (FIXED_BG, FRONT, [reg::BGPFCCR, reg::BGCOLR], [reg::BGMAR, reg::BGOR], 0x80FF_0000),
    ] {
        let mut b = bench();
        b.store(image, &u32::to_le_bytes(rest)).set(reg::NLR, nlr(1, 1));
        // There is no memory there.
        b.set(other_mar, 0xFFFF_FFFF).set(other_or, 0xFFFF);
        let (colour, alone) =
            if mode == FIXED_FG { (0xFF_0000, 0xFFFF_0000) } else { (0x00_00FF, 0xFF80_007F) };
        b.set(colr, colour).transfer(mode);
        assert_eq!(b.out(0), alone);
        // CM of a fixed colour has no meaning.
        b.set(pfccr, 0x80 << 24 | 1 << 16 | 0xF).transfer(mode);
        // 128 of both by 255 is 64, and alpha 192. Blue is (255 * 128 - 255 *
        // 64) / 192 = 85, and red 255 * 128 / 192 = 170.
        let half = if mode == FIXED_FG { 0xFF80_007F } else { 0xC0AA_0055 };
        assert_eq!(b.out(0), half);
    }
}

/// RM0456 rev 7 section 19.3.13: each converter is "independent and has its own
/// CLUT memory".
#[test]
fn both_layers_have_a_clut_of_their_own() {
    let mut b = bench();
    b.clut(0, 0, &[0x80FF_0000]).clut(1, 0, &[0xFF00_00FF]);
    b.store(FRONT, &[0]).store(BACK, &[0]);
    b.set(reg::FGPFCCR, L8).set(reg::BGPFCCR, L8).set(reg::NLR, nlr(1, 1)).transfer(BLEND);
    assert_eq!(b.out(0), 0xFF80_007F);
}

/// Lines of images with offsets of their own, and formats that do not line up.
#[test]
fn each_image_has_a_line_offset_of_its_own() {
    let mut b = bench();
    b.store(FRONT, &[1, 2, 3, 0, 4, 5, 6, 0]);
    let back: Vec<u8> = (0..15).collect();
    b.store(BACK + 1, &back).set(reg::BGMAR, BACK + 1);
    b.set(reg::FGCOLR, 0).set(reg::FGPFCCR, A8 | 1 << 16).set(reg::FGOR, 1);
    b.set(reg::BGPFCCR, RGB888).set(reg::BGOR, 2).set(reg::OPFCCR, RGB888);
    b.set(reg::OMAR, OUT + 1).set(reg::OOR, 1).set(reg::NLR, nlr(3, 2));
    b.store(BACK + 16, &(15..24).collect::<Vec<u8>>()).transfer(BLEND);
    let (blank, second) = ([BLANK; 3], (15..24).collect::<Vec<u8>>());
    let expected = [&blank[..1], &back[..9], &blank, &second, &blank].concat();
    assert_eq!(b.load(OUT, expected.len() as u32), expected);
}

/// RM0456 rev 7 table 166: RGB888 for an Intel 8080 interface, with the "data
/// ordering after byte swapping".
#[test]
fn sb_swaps_the_bytes_two_by_two() {
    let mut b = bench();
    // Red is 0xA0 to 0xA3, green 0xB0 to 0xB3 and blue 0xC0 to 0xC3.
    for index in 0..4 {
        b.store(FRONT + 4 * index as u32, &[0xC0 + index, 0xB0 + index, 0xA0 + index, 0]);
    }
    b.set(reg::OPFCCR, RGB888 | RBS | SB).set(reg::NLR, nlr(4, 1)).transfer(CONVERT);
    assert_eq!([b.out(0), b.out(1), b.out(2)], [0xC0A1_A0B0, 0xA2B2_B1C1, 0xB3C3_C2A3]);
}

/// RM0456 rev 7 section 19.3.6 and tables 161 and 162: an automatic loading of
/// CS + 1 entries, of 32 or 24 bits.
#[test]
fn a_clut_loads_from_memory() {
    for layer in [0, 1] {
        for (ccm, expected) in [
            (0, [0x0403_0201, 0x0807_0605, 0x0C0B_0A09]),
            (CCM, [0xFF03_0201, 0xFF06_0504, 0xFF09_0807]),
        ] {
            let mut b = bench();
            b.store(FRONT, &(1..=12).collect::<Vec<u8>>());
            b.set([reg::FGCMAR, reg::BGCMAR][layer as usize], FRONT);
            b.clut(layer, 3, &[0xABCD]).clut_load(layer, ccm | 2 << 8);
            let clut = reg::CLUTS + 0x400 * layer;
            let entries = [0, 4, 8, 12].map(|offset| b.read(clut + offset));
            assert_eq!(entries[..3], expected);
            assert_eq!(entries[3], 0xABCD);
        }
    }
}

/// RM0456 rev 7 section 19.3.6: a 24-bit CLUT needs no alignment.
#[test]
fn a_clut_of_24_bits_loads_from_any_address() {
    let mut b = bench();
    b.store(FRONT + 1, &(1..=6).collect::<Vec<u8>>()).set(reg::FGCMAR, FRONT + 1);
    b.clut_load(0, CCM | 1 << 8);
    assert_eq!([b.read(0x400), b.read(0x404)], [0xFF03_0201, 0xFF06_0504]);
}
