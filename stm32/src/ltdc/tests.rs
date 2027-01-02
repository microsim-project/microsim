//! The LTDC on a whole STM32U599, with its lines on pins: RM0456 rev 7 chapter
//! 43 and DS13633 rev 3 section 5.3.32.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Level, NetId, Square};

use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;
use crate::stm32u545::Config;
use crate::trustzone::tests::Bench as Core;
use crate::{gfxmmu, stm32u599};

const LTDC: u32 = 0x4001_6800;
const RCC: u32 = 0x4602_0C00;
const GPIOB: u32 = 0x4202_0400;
const GPIOD: u32 = 0x4202_0C00;
const GPIOE: u32 = 0x4202_1000;
const PICTURE: u32 = 0x2000_8000;

/// The pins in the order of [`SIGNALS`].
const PINS: [&str; 28] = [
    "PE4", "PB2", "PD14", "PD15", "PD0", "PD1", "PE7", "PE8", "PE5", "PE6", "PE9", "PE10", "PE11",
    "PE12", "PE13", "PE14", "PE2", "PE3", "PE15", "PD8", "PD9", "PD10", "PD11", "PD12", "PE0",
    "PE1", "PD6", "PD3",
];

/// The smallest useful display: HSYNC and VSYNC of 2 pixels and a line, back
/// porches of 3 and 1, 8 by 4 active pixels, and front porches of 3 and 2.
const TIMINGS: [u32; 4] = [1 << 16, 4 << 16 | 1, 12 << 16 | 5, 15 << 16 | 7];
const LEFT: u32 = 5;
const TOP: u32 = 2;
/// Its pixels in a line, and its lines.
const WIDTH: u32 = 16;
const HEIGHT: u32 = 8;
/// Its whole active area as a window.
const COLUMNS: u32 = 12 << 16 | 5;
const ROWS: u32 = 5 << 16 | 2;

/// LTDC_LxPFCR, section 43.7.18.
const ARGB8888: u32 = 0;
const RGB888: u32 = 1;
const RGB565: u32 = 2;
const ARGB1555: u32 = 3;
const ARGB4444: u32 = 4;
const L8: u32 = 5;
const AL44: u32 = 6;
const AL88: u32 = 7;

/// LTDC in table 186.
const IRQ: u32 = 135;
const ERROR_IRQ: u32 = 136;

const SYNC_LINES: usize = 24;
const CLK: usize = 27;

struct Bench {
    core: Core,
    nets: [NetId; 28],
    /// Whether the lines change at the rising edge of LCD_CLK.
    rises: bool,
}

impl Bench {
    /// With LCD_CLK at about 10 MHz.
    fn new() -> Bench {
        Bench::clocked(Config::new(stm32u599::device()), 32)
    }

    /// PLL3 makes about 320 MHz of MSIS, and divides it by `divider` for R.
    fn clocked(config: Config, divider: u32) -> Bench {
        let Core { mcu, has_trustzone } = Core::of(config);
        let core = Core { mcu: to_160_mhz(mcu), has_trustzone };
        let nets = PINS.map(|pin| core.mcu.pad(pin).unwrap());
        let mut b = Bench { core, nets, rises: true };
        // PLL3CFGR, PLL3DIVR and PLL3ON.
        b.poke(RCC + 0x30, 1 << 18 | 1).poke(RCC + 0x44, (divider - 1) << 24 | 0x0001_0200 | 79);
        b.or(RCC, 1 << 28).pass(Time::from_us(100));
        b.or(RCC + 0xA4, 1 << 26).or(RCC + 0x8C, 1 << 1 | 1 << 3 | 1 << 4);
        for (port, pins) in [(GPIOB, 1u32 << 2), (GPIOD, 0xDF4B), (GPIOE, 0xFFFF)] {
            for pin in (0..16).filter(|pin| pins >> pin & 1 != 0) {
                let (afr, moder) = (port + 0x20 + 4 * (pin / 8), port);
                let value = b.peek(afr) | 8 << (4 * (pin % 8));
                b.poke(afr, value);
                let value = b.peek(moder) & !(3 << (2 * pin)) | 2 << (2 * pin);
                b.poke(moder, value).or(port + 8, 2 << (2 * pin));
            }
        }
        for (offset, value) in [reg::SSCR, reg::BPCR, reg::AWCR, reg::TWCR].into_iter().zip(TIMINGS)
        {
            b.set(offset, value);
        }
        b
    }

    /// A display that shows a layer 1 of `words`, in `format`, of 8 pixels a
    /// line.
    fn showing(format: u32, words: &[u32]) -> Bench {
        let mut b = Bench::new();
        b.layer(1, format, words).on();
        b
    }

    /// Have layer `layer` show `words` in all of the active area.
    fn layer(&mut self, layer: u32, format: u32, words: &[u32]) -> &mut Self {
        let place = PICTURE + layer * 0x1000;
        for (at, &word) in (place..).step_by(4).zip(words) {
            self.poke(at, word);
        }
        let line = 8 * [4, 3, 2, 2, 2, 1, 1, 2][format as usize];
        self.set_of(layer, layer::reg::CR, layer::LEN);
        self.set_of(layer, layer::reg::WHPCR, COLUMNS).set_of(layer, layer::reg::WVPCR, ROWS);
        self.set_of(layer, layer::reg::PFCR, format).set_of(layer, layer::reg::CFBAR, place);
        self.set_of(layer, layer::reg::CFBLR, line << 16 | (line + 3));
        self.set_of(layer, layer::reg::CFBLNR, 4)
    }

    /// Take the registers of the layers, and enable the LTDC.
    fn on(&mut self) -> &mut Self {
        self.set(reg::SRCR, IMR).on_with(PCPOL)
    }

    /// Enable the LTDC with these polarities, and go on to its first pixel.
    fn on_with(&mut self, polarities: u32) -> &mut Self {
        self.rises = polarities & PCPOL != 0;
        self.set(reg::GCR, polarities | LTDCEN).pass(Time::from_ns(200))
    }

    fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.core.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn peek(&mut self, addr: u32) -> u32 {
        self.core.mcu.read(addr, Size::Word).unwrap()
    }

    fn or(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.peek(addr);
        self.poke(addr, value | bits)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.poke(LTDC + offset, value)
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.peek(LTDC + offset)
    }

    /// Write to the register `index` of layer `layer`.
    fn set_of(&mut self, layer: u32, index: usize, value: u32) -> &mut Self {
        self.set(offset_of(layer, index), value)
    }

    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.core.mcu.write(LTDC + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn pass(&mut self, time: Time) -> &mut Self {
        let later = self.core.mcu.now() + time;
        self.core.mcu.advance_to(later).unwrap();
        self
    }

    /// LCD_CLK while it runs.
    fn clock(&self) -> Square {
        let wave = self.core.mcu.nets().wave(self.nets[CLK]);
        wave.clock().expect("LCD_CLK runs")
    }

    /// As long as `count` pixels take.
    fn pixels(&self, count: u64) -> Time {
        Time::from_ps(count * 1_000_000_000_000 / self.clock().hz().unwrap())
    }

    /// When the first pixel began.
    fn start(&self) -> Time {
        let clock = self.clock();
        if self.rises { clock.from() } else { clock.from() - clock.half_period() }
    }

    fn time_of(&self, frame: u32, (x, y): Position) -> Time {
        self.start() + self.pixels(u64::from((frame * HEIGHT + y) * WIDTH + x))
    }

    fn middle_of(&self, frame: u32, position: Position) -> Time {
        self.time_of(frame, position) + self.clock().half_period()
    }

    /// Go on to a pixel, right after its edge of LCD_CLK.
    fn go_to(&mut self, frame: u32, position: Position) -> &mut Self {
        let time = self.time_of(frame, position) + Time::from_ps(10);
        self.core.mcu.advance_to(time).unwrap();
        self
    }

    fn fault_by(&mut self, frame: u32, position: Position) -> String {
        let time = self.time_of(frame, position) + Time::from_ps(10);
        self.core.mcu.advance_to(time).unwrap_err().to_string()
    }

    /// The levels of HSYNC, VSYNC and DE in the middle of a pixel.
    fn sync(&self, frame: u32, position: Position) -> [Level; 3] {
        let time = self.middle_of(frame, position);
        [0, 1, 2].map(|line| self.level(SYNC_LINES + line, time))
    }

    fn level(&self, line: usize, time: Time) -> Level {
        self.core.mcu.nets().level_at(self.nets[line], time)
    }

    /// What the data lines are at in the middle of a pixel, if all are known.
    fn colour(&self, frame: u32, position: Position) -> Option<u32> {
        let time = self.middle_of(frame, position);
        (0..24).try_fold(0, |colour, line| match self.level(line, time) {
            Level::Low => Some(colour),
            Level::High => Some(colour | 1 << line),
            _ => None,
        })
    }

    /// The colours of an active line, once the frame is over.
    fn line(&mut self, frame: u32, row: u32) -> [Option<u32>; 8] {
        self.go_to(frame + 1, (0, 0));
        std::array::from_fn(|x| self.colour(frame, (LEFT + x as u32, TOP + row)))
    }
}

/// The offset of the register `index` of layer `layer`, which is 1 or 2.
fn offset_of(layer: u32, index: usize) -> u32 {
    reg::L1CR + (layer - 1) * reg::LAYER + 4 * index as u32
}

fn level_of(is_high: bool) -> Level {
    if is_high { Level::High } else { Level::Low }
}

fn known<const N: usize>(colours: [u32; N]) -> [Option<u32>; N] {
    colours.map(Some)
}

// ---- the timings and the pins ----

/// Section 43.4.1 and figure 408: HSYNC, the back porch, the active width and
/// the front porch follow each other, each of the accumulated value in its
/// register, less one, and so do those of the lines. HSYNC goes on in the lines
/// that have no active pixels. Section 43.7.5: the polarities are low after a
/// reset.
#[test]
fn the_synchronisation_has_the_programmed_timings() {
    let mut b = Bench::new();
    b.on().go_to(2, (0, 0));
    for frame in 0..2 {
        for (x, y) in (0..HEIGHT).flat_map(|y| (0..WIDTH).map(move |x| (x, y))) {
            let active = (5..=12).contains(&x) && (2..=5).contains(&y);
            let expected = [x >= 2, y >= 1, active].map(level_of);
            assert_eq!(b.sync(frame, (x, y)), expected, "{x}, {y}");
            assert_eq!(b.colour(frame, (x, y)).is_some(), active, "{x}, {y}");
        }
    }
}

/// Section 43.4.1's example, of a panel of 320 by 240.
#[test]
fn the_manuals_example_has_the_timings_that_it_names() {
    let mut b = Bench::new();
    b.set(reg::SSCR, 0x0009_0001).set(reg::BPCR, 0x001D_0003);
    b.set(reg::AWCR, 0x015D_00F3).set(reg::TWCR, 0x0167_00F7).on();
    let line = |lines: u64| lines * 360;
    let end = b.start() + b.pixels(line(2 * 248 + 1));
    b.core.mcu.advance_to(end).unwrap();
    // The pixels from which on a line is high.
    let rises = |line: usize| -> Vec<u64> {
        let changes = b.core.mcu.nets().changes_in(b.nets[line], b.start()..);
        let rises = changes.filter(|change| change.to == Level::High);
        let after = rises.map(|change| change.time - b.start());
        after.map(|time| time.as_ps() / b.pixels(1).as_ps()).collect()
    };
    // HSYNC ends after 0xA pixels, VSYNC after 2 lines, and DE begins after
    // another 0x14 pixels and 2 lines.
    let [hsync, vsync, de] = [24, 25, 26].map(rises);
    assert_eq!(hsync[..2], [10, line(1) + 10]);
    assert_eq!(vsync, [line(2), line(250)]);
    assert_eq!(de[..2], [line(4) + 30, line(5) + 30]);
    assert_eq!(de.iter().filter(|&&pixel| pixel < line(248)).count(), 240);
    assert_eq!(de[240], line(248 + 4) + 30);
}

/// Section 43.7.5: HSPOL, VSPOL and DEPOL. DE is a "Not data enable", and so
/// high in the active area without DEPOL: AN4861 rev 7 section 5.2.4 has "Only
/// the DE control signal must be inverted".
#[test]
fn each_signal_has_its_polarity() {
    for (bit, line) in [(HSPOL, 0), (VSPOL, 1), (DEPOL, 2)] {
        let mut b = Bench::new();
        b.on_with(bit).go_to(1, (0, 0));
        for (position, mut expected) in [
            ((0, 0), [false, false, false]),
            ((5, 2), [true, true, true]),
            ((15, 7), [true, true, false]),
        ] {
            expected[line] = !expected[line];
            assert_eq!(b.sync(0, position), expected.map(level_of), "{bit:#x} {position:?}");
        }
    }
}

/// Figure 52 of DS13633 rev 3, for an LCD_CLK with the polarity high: the lines
/// change at its rising edge. Section 43.7.5: with PCPOL clear it is inverted.
#[test]
fn pcpol_has_the_edge_at_which_the_lines_change() {
    for (gcr, edge) in [(PCPOL, Level::High), (0, Level::Low)] {
        let mut b = Bench::new();
        b.on_with(gcr).go_to(0, (4, 0));
        // HSYNC is over after 2 pixels: unknown from 1.5 ns on, and high from
        // 3.
        let over = b.time_of(0, (2, 0));
        let [before, after] = [1_490, 1_510].map(|time| b.level(24, over + Time::from_ps(time)));
        assert_eq!((before, after), (Level::Low, Level::Unknown));
        assert_eq!(b.level(CLK, over + Time::from_ns(10)), edge);
        assert_ne!(b.level(CLK, over - Time::from_ns(10)), edge);
    }
}

/// DS13633 rev 3 and DS13543 rev 3 table 117: the data are valid after at most
/// 2.5 ns, or 7.5 ns below 2.7 V, and hold for at least 0.5 ns. The others take
/// 3 ns and hold for 1.5.
#[test]
fn a_line_is_unknown_while_it_changes() {
    for (volts, data_valid) in [(3.3, 2_500), (1.8, 7_500)] {
        let mut b = Bench::new();
        b.core.mcu.volts_set(volts);
        b.layer(1, L8, &[0xFF00_FF00; 8]).on().go_to(1, (0, 0));
        for (line, position, hold, valid, levels) in [
            (0, (LEFT + 1, TOP), 500, data_valid, [Level::Low, Level::High]),
            (23, (LEFT + 2, TOP), 500, data_valid, [Level::High, Level::Low]),
            (24, (2, 0), 1_500, 3_000, [Level::Low, Level::High]),
            (25, (0, 1), 1_500, 3_000, [Level::Low, Level::High]),
            (26, (LEFT, TOP), 1_500, 3_000, [Level::Low, Level::High]),
        ] {
            let edge = b.time_of(0, position);
            let at = |time| b.level(line, edge + Time::from_ps(time));
            assert_eq!([0, hold - 5].map(at), [levels[0]; 2], "{line} at {volts} V");
            assert_eq!([hold + 5, valid - 5].map(at), [Level::Unknown; 2], "{line} at {volts} V");
            assert_eq!([valid + 5, 20_000].map(at), [levels[1]; 2], "{line} at {volts} V");
        }
    }
}

/// Table 117 again: 116 MHz with 20 pF, and 66.5 MHz below 2.7 V.
#[test]
fn a_faster_clock_than_the_pins_take_is_a_finding() {
    for (volts, divider, is_over) in
        [(3.3, 3, false), (3.3, 2, true), (1.8, 5, false), (1.8, 4, true)]
    {
        let mut b = Bench::clocked(Config::new(stm32u599::device()), divider);
        b.core.mcu.volts_set(volts);
        b.set(reg::GCR, LTDCEN);
        let later = b.core.mcu.now() + Time::from_us(1);
        let result = b.core.mcu.advance_to(later);
        assert_eq!(result.is_err(), is_over, "{volts} V, 320 MHz / {divider}: {result:?}");
    }
}

/// Section 43.4.1: with the LTDC disabled "only blanking data is output", and
/// it starts at the first pixel again.
#[test]
fn a_disabled_ltdc_stops_and_starts_again() {
    let mut b = Bench::new();
    b.on().go_to(0, (LEFT + 2, TOP)).set(reg::GCR, PCPOL);
    b.pass(Time::from_us(1));
    let now = b.core.mcu.now();
    assert_eq!([24, 25, 26].map(|line| b.level(line, now)), [Level::High, Level::High, Level::Low]);
    assert!(b.core.mcu.nets().wave(b.nets[CLK]).clock().is_none());
    assert_eq!(b.get(reg::CPSR), 15 << 16 | 7);
    b.on().go_to(0, (12, 0));
    assert_eq!(b.get(reg::CPSR), 12 << 16);
}

// ---- the pixels ----

/// Table 431 and section 43.4.2: each format's channels, expanded "by bit
/// replication", over a black background. The alpha channel scales them.
#[test]
fn each_format_has_its_channels() {
    for (format, words, expected) in [
        (ARGB8888, [0xFF12_3456, 0xFFAB_CDEF, 0x0000_0000], [0x12_3456, 0xAB_CDEF, 0]),
        (RGB888, [0xEF12_3456, 0x0000_ABCD, 0], [0x12_3456, 0xAB_CDEF, 0]),
        // 5 bits 43210 become 43210432, and 6 bits 543210 become 54321054.
        (RGB565, [0x0821 << 16 | 0xF800, 0x8410, 0], [0xFF_0000, 0x08_0408, 0x84_8284]),
        (ARGB1555, [0x8421 << 16 | 0xFC00, 0x7FFF, 0], [0xFF_0000, 0x08_0808, 0]),
        (ARGB4444, [0xF123 << 16 | 0xF0F0, 0x0FFF, 0], [0x00_FF00, 0x11_2233, 0]),
        (L8, [0x0080_5AFF, 0, 0], [0xFF_FFFF, 0x5A_5A5A, 0x80_8080]),
        (AL44, [0x000F_F8FA, 0, 0], [0xAA_AAAA, 0x88_8888, 0]),
        (AL88, [0xFF12_FF34, 0x00FF, 0], [0x34_3434, 0x12_1212, 0]),
    ] {
        let mut b = Bench::showing(format, &words);
        assert_eq!(b.line(0, 0)[..3], known(expected), "{format}");
        assert_eq!(b.get(reg::ISR) & !LINE, 0, "{format}");
    }
}

/// Section 43.4.2: "the distance between the start of one line and the
/// beginning of the next line in bytes", and the length, whose useless data "is
/// discarded". A format of 3 bytes has lines that do not begin with a word.
#[test]
fn each_line_begins_a_pitch_after_the_last() {
    let mut b = Bench::new();
    let words: Vec<u32> = (0..0x100).map(|n| 0x0101_0101 * n).collect();
    b.layer(1, L8, &words).set_of(1, layer::reg::CFBLR, 0x44 << 16 | (0x20 + 3)).on();
    for row in 0..4 {
        let word = row * 0x11;
        let (one, other) = (word * 0x01_0101, (word + 1) * 0x01_0101);
        let expected = [one, one, one, one, other, other, other, other];
        assert_eq!(b.line(1, row), known(expected), "{row}");
    }
    let bytes: Vec<u32> =
        (0..0x40).map(|n| u32::from_le_bytes([0, 1, 2, 3].map(|at| 4 * n + at))).collect();
    let mut b = Bench::new();
    let start = PICTURE + 0x1000 + 1;
    b.layer(1, RGB888, &bytes).set_of(1, layer::reg::CFBLR, 25 << 16 | 27);
    b.set_of(1, layer::reg::CFBAR, start).on();
    for row in 0..4u32 {
        let pixel = |x: u32| {
            let first = 1 + 25 * row + 3 * x;
            (first + 2) << 16 | (first + 1) << 8 | first
        };
        assert_eq!(b.line(0, row), known(std::array::from_fn(|x| pixel(x as u32))), "{row}");
    }
}

/// Section 43.4.2: the layer is where LTDC_LxWHPCR and LTDC_LxWVPCR have the
/// first and last pixel and line, which count from HSYNC and VSYNC on (sections
/// 43.7.15 and 43.7.16). The default colour is around it, and the background
/// where that is transparent.
#[test]
fn a_window_has_the_default_colour_around_it() {
    let mut b = Bench::showing(L8, &[0x0403_0201, 0, 0x0807_0605]);
    b.set_of(1, layer::reg::WHPCR, (LEFT + 4) << 16 | (LEFT + 2));
    b.set_of(1, layer::reg::WVPCR, (TOP + 2) << 16 | (TOP + 1)).set(reg::BCCR, 0x10_2030);
    b.set(reg::SRCR, VBR).go_to(1, (0, 0));
    let back = 0x10_2030;
    assert_eq!(b.line(1, 0), known([back; 8]));
    let expected = known([back, back, 0x01_0101, 0x02_0202, 0x03_0303, back, back, back]);
    assert_eq!(b.line(1, 1), expected);
    assert_eq!(b.line(1, 2)[2], Some(0x05_0505));
    assert_eq!(b.line(1, 3), known([back; 8]));
    b.set_of(1, layer::reg::DCCR, 0xFF44_5566).set(reg::SRCR, IMR);
    assert_eq!(b.line(3, 1)[1..3], known([0x44_5566, 0x01_0101]));
}

/// Section 43.4.2: a CLUT gives the colours of L8, AL88 and AL44, whose index
/// is "filled by replicating the 4-bit L channel to 8-bit".
#[test]
fn a_clut_gives_the_colours_of_an_index() {
    for (format, word, index) in
        [(L8, 0x0000_0012, 0x12), (AL88, 0x0000_FF12, 0x12), (AL44, 0x0000_00F3, 0x33)]
    {
        let mut b = Bench::new();
        b.layer(1, format, &[word]);
        for entry in 0..256 {
            b.set_of(1, layer::reg::CLUTWR, entry << 24 | 0x77_0000 | entry);
        }
        b.set_of(1, layer::reg::CR, layer::LEN | layer::CLUTEN).on();
        assert_eq!(b.line(0, 0)[0], Some(0x77_0000 | index), "{format}");
    }
}

/// An entry that was not written has a colour nobody knows.
#[test]
fn an_entry_of_a_clut_that_was_not_written_is_a_fault() {
    let mut b = Bench::new();
    b.layer(1, L8, &[0x0000_0201; 8]).set_of(1, layer::reg::CLUTWR, 1 << 24);
    b.set_of(1, layer::reg::CR, layer::LEN | layer::CLUTEN).on();
    b.go_to(0, (LEFT, TOP));
    let fault = b.fault_by(0, (LEFT + 2, TOP));
    assert!(fault.contains("CLUT"), "{fault}");
}

/// Section 43.4.2's examples of a mid-yellow as the key: in RGB565, in ARGB8888
/// and in a CLUT. "all channels (ARGB) of that pixel are set to 0", so that the
/// background shows.
#[test]
fn a_pixel_with_the_colour_key_is_transparent() {
    for (format, word, key, cr) in [
        (RGB565, 0x8400, 0x84_8200, 0),
        (ARGB8888, 0xFF80_8000, 0x80_8000, 0),
        (L8, 0x0000_0005, 0x80_8000, layer::CLUTEN),
    ] {
        for (key, expected) in [(key, 0x11_2233), (key ^ 1, key)] {
            let mut b = Bench::new();
            b.layer(1, format, &[word]).set_of(1, layer::reg::CLUTWR, 5 << 24 | 0x80_8000);
            b.set_of(1, layer::reg::CLUTWR, 0);
            b.set_of(1, layer::reg::CKCR, key).set(reg::BCCR, 0x11_2233);
            b.set_of(1, layer::reg::CR, layer::LEN | layer::COLKEN | cr).on();
            assert_eq!(b.line(0, 0)[0], Some(expected), "{format} with {key:#x}");
        }
    }
}

/// Section 43.7.21's example: a constant alpha of 240, with 128 over 48, gives
/// 123. The factors with the pixel's alpha multiply both.
#[test]
fn a_layer_is_blended_with_what_is_under_it() {
    for (bfcr, pixel, expected) in [
        (0x405, 0x0080_8080, 123),
        (0x405, 0xFF80_8080, 123),
        (0x607, 0xFF80_8080, 123),
        (0x607, 0x0080_8080, 48),
        // 240 of 255 times 127 of 255 is 119 of 255.
        (0x607, 0x7F80_8080, (119 * 128 + 136 * 48) / 255),
        (0x405, 0x00FF_FFFF, 242),
        // Factors that add up to more than one.
        (0x407, 0x00FF_FFFF, 0xFF),
    ] {
        let mut b = Bench::new();
        b.layer(1, ARGB8888, &[pixel]).set_of(1, layer::reg::CACR, 240);
        b.set_of(1, layer::reg::BFCR, bfcr).set(reg::BCCR, 0x30_3030).on();
        assert_eq!(b.line(0, 0)[0], Some(expected * 0x01_0101), "{bfcr:#x} {pixel:#x}");
    }
}

/// Section 43.4.2 and figure 410: layer 1 is blended with the background, and
/// layer 2 with the result of that.
#[test]
fn layer_2_is_over_layer_1() {
    let mut b = Bench::new();
    b.layer(1, L8, &[0x4040_4040; 8]);
    b.layer(2, ARGB8888, &[0xFF12_3456, 0, 0x80FF_0000]).on();
    let [red, other] = [0xFF, 0].map(|over| (128 * over + 127 * 0x40) / 255);
    let halves = red << 16 | other << 8 | other;
    assert_eq!(b.line(0, 0)[..3], known([0x12_3456, 0x40_4040, halves]));
}

/// A register that is no shadow register holds from the next pixel on.
#[test]
fn the_background_may_change_within_a_line() {
    let mut b = Bench::new();
    b.on().go_to(0, (LEFT + 3, TOP)).set(reg::BCCR, 0xFF_FFFF);
    let line = b.line(0, 0);
    assert_eq!(line[..4], [Some(0); 4]);
    assert_eq!(line[4..], [Some(0xFF_FFFF); 4]);
}

// ---- the memory ----

/// Section 43.4.2: a line that "is set to less bytes than required" is a "FIFO
/// underrun", and so are lines that the frame buffer does not have.
#[test]
fn a_frame_buffer_that_is_too_short_is_an_underrun() {
    for (index, value, row, shown) in
        [(layer::reg::CFBLR, 8 << 16 | (4 + 3), 0, 4), (layer::reg::CFBLNR, 2, 2, 0)]
    {
        let mut b = Bench::new();
        b.layer(1, L8, &[0x2222_2222; 8]).set_of(1, index, value).on();
        b.go_to(0, (LEFT + shown - 1, TOP + row));
        assert_eq!(b.get(reg::ISR) & UNDERRUN, 0);
        b.go_to(0, (LEFT + shown, TOP + row));
        assert_eq!(b.get(reg::ISR) & UNDERRUN, UNDERRUN);
        let line = b.line(0, row);
        for (x, colour) in line.into_iter().enumerate() {
            assert_eq!(colour, (x < shown as usize).then_some(0x22_2222), "{x}");
        }
        // The next frame begins at the start of the frame buffer again.
        assert_eq!(b.line(1, 0)[0], Some(0x22_2222));
    }
}

/// Section 43.5: TERRIF is "generated when an AHB bus error occurs during data
/// transfer". Section 2.1.7 has what the LTDC reaches: no peripherals.
#[test]
fn a_bus_error_sets_terrif() {
    let mut b = Bench::new();
    b.layer(1, L8, &[]).set_of(1, layer::reg::CFBAR, 0x4000_0000).on();
    assert_eq!(b.line(0, 0), [None; 8]);
    assert_eq!(b.get(reg::ISR) & (TRANSFER_ERROR | UNDERRUN), TRANSFER_ERROR);
}

/// Table 183 has the LTDC among those that use the GFXMMU. Here line 1 of the
/// picture is before line 0 in the memory.
#[test]
fn the_ltdc_reads_through_the_gfxmmu() {
    const GFXMMU: u32 = 0x4002_C000;
    let mut b = Bench::new();
    b.or(RCC + 0x88, 1 << 19).poke(GFXMMU + gfxmmu::reg::B0CR, PICTURE);
    for (line, offset) in [(0, 16), (1, 0), (2, 32), (3, 48)] {
        // EN with the blocks 0 to 0.
        b.poke(GFXMMU + gfxmmu::reg::LUT + 8 * line, 1);
        b.poke(GFXMMU + gfxmmu::reg::LUT + 8 * line + 4, offset);
        b.poke(PICTURE + offset, 0x0101_0101 * (line + 1));
    }
    b.layer(1, L8, &[]).set_of(1, layer::reg::CFBAR, 0x2400_0000);
    b.set_of(1, layer::reg::CFBLR, 4096 << 16 | 11).on();
    let first = [0, 1, 2, 3].map(|row| b.line(0, row)[0]);
    assert_eq!(first, known([0x01_0101, 0x02_0202, 0x03_0303, 0x04_0404]));
}

/// Section 3.5.4: the accesses of the LTDC have the rights of its registers,
/// which LTDCSEC and LTDCPRIV give. SRAM1 is Secure and privileged after a
/// reset, and a blocked transfer completes with zeros (table 11).
#[test]
fn the_gtzc_gives_the_ltdc_its_rights() {
    for (secure, privileged) in [(true, true), (false, true), (true, false)] {
        let config = Config::new(stm32u599::device()).option("TZEN", 1);
        let mut b = Bench::clocked(config, 32);
        b.core.gtzc_enable();
        b.poke(0x4003_2414, u32::from(secure) << 9).poke(0x4003_2424, u32::from(privileged) << 9);
        b.layer(1, L8, &[0x1111_1111; 8]).on();
        let expected = if secure && privileged { 0x11_1111 } else { 0 };
        assert_eq!(b.line(0, 0)[0], Some(expected), "{secure} {privileged}");
    }
}

// ---- the registers ----

/// Section 43.4.1: a register of a layer is taken at once with IMR, or "at the
/// beginning of the vertical blanking period" with VBR, which RRIF tells.
/// "Reading from the shadow registers returns the actual active value."
#[test]
fn the_shadow_registers_are_taken_with_a_reload() {
    let mut b = Bench::new();
    let default = offset_of(1, layer::reg::DCCR);
    b.set(reg::LIPCR, 0x7FF).on().set(default, 0xFF11_1111);
    assert_eq!(b.get(default), 0);
    b.set(reg::SRCR, IMR);
    assert_eq!([default, reg::SRCR, reg::ISR].map(|at| b.get(at)), [0xFF11_1111, 0, 0]);
    b.set(default, 0xFF22_2222).set(reg::SRCR, VBR).go_to(0, (15, 5));
    assert_eq!([default, reg::SRCR].map(|at| b.get(at)), [0xFF11_1111, VBR]);
    assert_eq!(b.get(reg::ISR) & RELOAD, 0);
    // "This bit cannot be cleared through register write once it is set."
    b.set(reg::SRCR, 0);
    assert_eq!(b.get(reg::SRCR), VBR);
    b.go_to(0, (1, 6));
    assert_eq!([default, reg::SRCR].map(|at| b.get(at)), [0xFF22_2222, 0]);
    assert_eq!(b.get(reg::ISR) & RELOAD, RELOAD);
    assert_eq!(b.line(0, 3)[0], Some(0x11_1111));
    assert_eq!(b.line(1, 0)[0], Some(0x22_2222));
}

/// Section 43.5: LIF is set as the line of LTDC_LIPCR is reached, and cleared
/// through LTDC_ICR.
#[test]
fn the_line_interrupt_comes_at_its_line() {
    let mut b = Bench::new();
    b.set(reg::LIPCR, 3).on().go_to(0, (15, 2));
    assert_eq!(b.get(reg::ISR), 0);
    b.go_to(0, (1, 3));
    assert_eq!(b.get(reg::ISR), LINE);
    b.set(reg::ICR, LINE).go_to(1, (15, 2));
    assert_eq!(b.get(reg::ISR), 0);
    b.go_to(1, (1, 3));
    assert_eq!(b.get(reg::ISR), LINE);
}

/// Table 432 and figure 411: the line and the reload have the global interrupt,
/// and the errors the other, each with its enable bit.
#[test]
fn each_flag_has_its_interrupt() {
    for (flag, irq) in
        [(LINE, IRQ), (RELOAD, IRQ), (UNDERRUN, ERROR_IRQ), (TRANSFER_ERROR, ERROR_IRQ)]
    {
        for (ier, is_enabled) in [(flag, true), (0b1111 & !flag, false)] {
            let mut b = Bench::new();
            b.set(reg::LIPCR, if flag == LINE { 0 } else { 0x7FF });
            b.layer(1, L8, &[0; 8]);
            if flag == UNDERRUN {
                b.set_of(1, layer::reg::CFBLNR, 1);
            } else if flag == TRANSFER_ERROR {
                b.set_of(1, layer::reg::CFBAR, 0x4000_0000);
            }
            b.on().set(reg::IER, ier);
            if flag == RELOAD {
                b.set(reg::SRCR, VBR);
            }
            b.go_to(1, (0, 0));
            assert_eq!(b.get(reg::ISR), flag);
            for of in [IRQ, ERROR_IRQ] {
                let pending = b.core.load(0xE000_E200 + of / 32 * 4) >> (of % 32) & 1;
                assert_eq!(pending == 1, is_enabled && of == irq, "{flag:#x}, IRQ {of}");
            }
        }
    }
}

/// Tables 429 and 139: LIF is the trigger 47 of the GPDMA.
#[test]
fn the_line_flag_triggers_the_gpdma() {
    use crate::dma::u5::{self as dma, reg as dma_reg};
    const GPDMA1: u32 = 0x4002_0000;
    let mut b = Bench::new();
    b.or(RCC + 0x88, 1).poke(PICTURE, 0x77).poke(GPDMA1 + dma_reg::TR1, 2 | 2 << 16);
    b.poke(GPDMA1 + dma_reg::TR2, dma::SWREQ | 47 << 16 | 1 << 24);
    b.poke(GPDMA1 + dma_reg::SAR, PICTURE).poke(GPDMA1 + dma_reg::DAR, PICTURE + 4);
    b.poke(GPDMA1 + dma_reg::BR1, 4).poke(GPDMA1 + dma_reg::CR, dma::EN);
    b.set(reg::LIPCR, 2).on().go_to(0, (15, 1));
    assert_eq!(b.peek(PICTURE + 4), 0);
    b.go_to(0, (15, 2));
    assert_eq!(b.peek(PICTURE + 4), 0x77);
}

/// Sections 43.7.12 and 43.7.13: where the LTDC is, and the "current active
/// display phase", whatever the polarities.
#[test]
fn the_status_registers_follow_the_display() {
    for gcr in [0, HSPOL | VSPOL | DEPOL | PCPOL] {
        let mut b = Bench::new();
        b.on_with(gcr);
        for (position, status) in [
            ((1, 3), 0b1001),
            ((4, 3), 0b0001),
            ((6, 3), 0b0011),
            ((14, 3), 0b0001),
            ((1, 6), 0b1000),
            ((6, 7), 0b0010),
        ] {
            b.go_to(0, position);
            let (x, y) = position;
            assert_eq!(b.get(reg::CPSR), x << 16 | y);
            assert_eq!(b.get(reg::CDSR), status, "{position:?}");
        }
        b.go_to(1, (1, 0));
        assert_eq!(b.get(reg::CDSR), 0b1100);
    }
}

/// Section 43.7: the registers have their reset values, and hold what is
/// written to all their bits. Those of the layers do once they are taken.
#[test]
fn the_registers_hold_what_is_written() {
    let mut b = Bench::new();
    for (offset, bits) in [(reg::BCCR, 0xFF_FFFF), (reg::LIPCR, 0x7FF), (reg::IER, 0b1111)] {
        assert_eq!(b.get(offset), 0);
        b.set(offset, bits);
        assert_eq!(b.get(offset), bits);
        assert!(b.refused(offset, bits + 1).contains("reserved bit"));
    }
    for offset in [reg::SSCR, reg::BPCR, reg::AWCR, reg::TWCR] {
        b.set(offset, 0x0FFF_07FF);
        assert_eq!(b.get(offset), 0x0FFF_07FF);
        for bit in [0x800, 1 << 28] {
            assert!(b.refused(offset, bit).contains("reserved bit"));
        }
    }
    assert_eq!([reg::GCR, reg::CDSR, reg::SRCR].map(|at| b.get(at)), [0x2220, 0xF, 0]);
    let polarities = HSPOL | VSPOL | DEPOL | PCPOL;
    b.set(reg::GCR, polarities);
    assert_eq!(b.get(reg::GCR), polarities | 0x2220);
    for layer in [1, 2] {
        for (index, reset, bits) in [
            (layer::reg::CR, 0, 0x13),
            (layer::reg::WHPCR, 0, 0x0FFF_0FFF),
            (layer::reg::WVPCR, 0, 0x07FF_07FF),
            (layer::reg::CKCR, 0, 0xFF_FFFF),
            (layer::reg::PFCR, 0, 7),
            (layer::reg::CACR, 0xFF, 0),
            (layer::reg::DCCR, 0, u32::MAX),
            (layer::reg::BFCR, 0x607, 0x405),
            (layer::reg::CFBAR, 0, u32::MAX),
            (layer::reg::CFBLR, 0, 0x1FFF_1FFF),
            (layer::reg::CFBLNR, 0, 0x7FF),
        ] {
            let offset = offset_of(layer, index);
            assert_eq!(b.get(offset), reset, "{offset:#x}");
            b.set(offset, bits).set(reg::SRCR, IMR);
            assert_eq!(b.get(offset), bits, "{offset:#x}");
        }
        // Bit 2 and bit 5 of LTDC_LxCR, and one between the blending factors.
        for (index, value) in [(layer::reg::CR, 4), (layer::reg::CR, 32), (layer::reg::BFCR, 8)] {
            assert!(b.refused(offset_of(layer, index), value).contains("reserved"));
        }
    }
}

/// Section 43.7.14 of the STM32U5Fx's LTDC and table 433 have nothing at these
/// offsets, and an access is of a word.
#[test]
fn an_access_that_the_manual_does_not_have_is_a_fault() {
    let mut b = Bench::new();
    for offset in [0x00, 0x1C, 0x28, 0xA4, 0xA8, 0xB8, 0x128, 0x184] {
        assert!(b.core.mcu.read(LTDC + offset, Size::Word).is_err(), "{offset:#x}");
    }
    for size in [Size::Byte, Size::Half] {
        let error = b.core.mcu.read(LTDC + reg::GCR, size).unwrap_err().to_string();
        assert!(error.contains("not of a word"), "{error}");
    }
}

/// The manual has no sequence for the dithering, and nothing on what a change
/// while the LTDC is enabled does.
#[test]
fn what_no_document_has_is_a_fault() {
    let mut b = Bench::new();
    assert!(b.refused(reg::GCR, DEN).contains("dithering"));
    b.set(reg::TWCR, 11 << 16 | 7);
    assert!(b.refused(reg::GCR, LTDCEN).contains("do not add up"));
    b.set(reg::TWCR, TIMINGS[3]).on();
    assert!(b.refused(reg::GCR, LTDCEN).contains("polarity"));
    assert!(b.refused(reg::SSCR, 0).contains("timings"));
}

/// Section 43.4.2: a layer "must be inside the active display area". AN4861 rev
/// 7 has nothing on one that is not.
#[test]
fn a_window_outside_the_active_area_is_a_fault() {
    for (index, value) in [
        (layer::reg::WHPCR, 12 << 16 | 4),
        (layer::reg::WHPCR, 13 << 16 | 5),
        (layer::reg::WHPCR, 6 << 16 | 7),
        (layer::reg::WVPCR, 5 << 16 | 1),
        (layer::reg::WVPCR, 6 << 16 | 2),
    ] {
        let mut b = Bench::new();
        b.layer(1, L8, &[]).set_of(1, index, value).set(reg::SRCR, IMR).set(reg::GCR, LTDCEN);
        let later = b.core.mcu.now() + Time::from_us(1);
        let fault = b.core.mcu.advance_to(later).unwrap_err().to_string();
        assert!(fault.contains("window"), "{fault}");
    }
}

/// Section 43.7.21: blending factors are reserved but for two each. The HAL
/// clears LTDC_LxBFCR before it writes it, which the LTDC does not see until it
/// reloads its registers.
#[test]
fn a_reserved_blending_factor_is_a_fault_once_it_is_used() {
    for (bfcr, is_met) in [(0, false), (0x604, false), (0x606, false), (0x605, true)] {
        let mut b = Bench::new();
        b.layer(1, L8, &[0; 64]).set_of(1, layer::reg::BFCR, 0);
        b.set_of(1, layer::reg::BFCR, bfcr).set_of(1, layer::reg::CR, layer::LEN);
        b.set(reg::SRCR, IMR).set(reg::GCR, LTDCEN);
        let later = b.core.mcu.now() + Time::from_us(50);
        let result = b.core.mcu.advance_to(later).map_err(|fault| fault.to_string());
        match result {
            Ok(_) => assert!(is_met, "{bfcr:#x}"),
            Err(fault) => assert!(!is_met && fault.contains("blending"), "{bfcr:#x}: {fault}"),
        }
    }
}

/// Section 43.7.25: a CLUT "must be configured only during blanking period or
/// if the layer is disabled".
#[test]
fn a_clut_is_written_while_it_is_not_shown() {
    let mut b = Bench::showing(L8, &[0; 8]);
    b.go_to(0, (0, TOP + 1));
    let clut = offset_of(1, layer::reg::CLUTWR);
    assert!(b.refused(clut, 0).contains("CLUT"));
    b.set_of(2, layer::reg::CLUTWR, 0).go_to(0, (0, 6)).set(clut, 0);
}

/// Section 11.8.35: the LTDC has no clock without LTDCEN in RCC_APB2ENR, and it
/// is not modelled what a display shows that loses its clock.
#[test]
fn the_ltdc_needs_its_clock() {
    let mut b = Bench::new();
    b.on().pass(Time::from_us(1));
    let enabled = b.peek(RCC + 0xA4);
    let error = b.core.mcu.write(RCC + 0xA4, Size::Word, enabled & !(1 << 26)).unwrap_err();
    assert!(error.to_string().contains("the LTDC"), "{error}");
    b.set(reg::GCR, PCPOL).pass(Time::from_us(1)).poke(RCC + 0xA4, enabled & !(1 << 26));
    let error = b.core.mcu.read(LTDC + reg::GCR, Size::Word).unwrap_err().to_string();
    assert!(error.contains("clock disabled"), "{error}");
}

/// Section 11.8.27: LTDCRST in RCC_APB2RSTR puts the LTDC back.
#[test]
fn a_reset_in_rcc_stops_the_ltdc() {
    let mut b = Bench::new();
    b.on().pass(Time::from_us(1));
    b.poke(RCC + 0x7C, 1 << 26).poke(RCC + 0x7C, 0).pass(Time::from_us(1));
    assert_eq!([reg::GCR, reg::TWCR, reg::CDSR].map(|at| b.get(at)), [0x2220, 0, 0xF]);
}
