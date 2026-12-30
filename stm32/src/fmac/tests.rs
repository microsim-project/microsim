//! Tests of the FMAC on a whole STM32U545: RM0456 rev 7 chapter 26.
//!
//! The core sleeps while the test reads and writes registers as a debugger
//! would.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::dma::u5::tests::{GPDMA, channel};
use crate::dma::u5::{BNDT, DINC, DREQ, SINC, TCF, reg as dma};
use crate::rcc::u5::tests::refusal_of;
use crate::stm32u545::{Config, Param, Standalone, device};

/// RM0456 rev 7 table 6.
const FMAC: u32 = 0x4002_1400;
/// RCC_AHB1ENR and RCC_AHB1RSTR, sections 11.8.30 and 11.8.21.
const RCC_AHB1ENR: u32 = 0x4602_0C88;
const RCC_AHB1RSTR: u32 = 0x4602_0C60;
const FMACEN: u32 = 1 << 2;
const SRAM: u32 = 0x2000_1000;
/// GPDMA_CxTR1 for half-words, section 17.8.6: DDW_LOG2 and SDW_LOG2.
const HALVES: u32 = 1 << 16 | 1;

// FUNC, section 26.4.4.
const LOAD_X1: u32 = 1 << 24;
const LOAD_X2: u32 = 2 << 24;
const LOAD_Y: u32 = 3 << 24;
const FIR: u32 = 8 << 24;
const IIR: u32 = 9 << 24;

/// A half and a quarter in q1.15.
const HALF: i16 = 0x4000;
const QUARTER: i16 = 0x2000;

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

/// The chip with its core asleep, and the FMAC clocked.
fn bench() -> Bench {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.clock();
    b.pass(100);
    b
}

/// A buffer's configuration register.
fn buffer(base: u32, size: u32, wm: u32) -> u32 {
    wm << 24 | size << 8 | base
}

impl Bench {
    fn clock(&mut self) {
        let old = self.mcu.read(RCC_AHB1ENR, Size::Word).unwrap();
        self.mcu.write(RCC_AHB1ENR, Size::Word, old | FMACEN).unwrap();
    }

    fn pass(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        assert_eq!(self.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(FMAC + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(FMAC + offset, Size::Word).unwrap()
    }

    #[track_caller]
    fn data(&mut self, samples: &[i16]) -> &mut Self {
        for &sample in samples {
            self.mcu.write(FMAC + reg::WDATA, Size::Half, u32::from(sample as u16)).unwrap();
        }
        self
    }

    /// Configure X2, X1 and Y one after the other, with watermarks of 1.
    fn buffers(&mut self, x2: u32, x1: u32, y: u32) -> &mut Self {
        self.set(reg::X2BUFCFG, buffer(0, x2, 0)).set(reg::X1BUFCFG, buffer(x2, x1, 0));
        self.set(reg::YBUFCFG, buffer(x2 + x1, y, 0))
    }

    /// Load a buffer with P samples.
    #[track_caller]
    fn load(&mut self, function: u32, samples: &[i16]) -> &mut Self {
        self.set(reg::PARAM, START | function | samples.len() as u32).data(samples)
    }

    /// An FIR filter with `coefficients`, and as many spaces more in X1 as in
    /// Y.
    fn fir(&mut self, coefficients: &[i16], spaces: u32) -> &mut Self {
        let taps = coefficients.len() as u32;
        self.buffers(taps, taps + spaces, spaces).load(LOAD_X2, coefficients);
        self.set(reg::PARAM, START | FIR | taps)
    }

    fn output(&mut self) -> i16 {
        self.mcu.read(FMAC + reg::RDATA, Size::Half).unwrap() as i16
    }

    fn status(&mut self) -> u32 {
        self.read(reg::SR)
    }

    fn requested(&mut self) -> bool {
        let lines = *self.mcu.chip.io.interrupts(self.mcu.cycles());
        assert!(lines == Lines::NONE || lines == Lines::line(124));
        lines != Lines::NONE
    }

    #[track_caller]
    fn refuses(&mut self, offset: u32, value: u32, what: &'static str) {
        assert_eq!(self.write(offset, value), refusal_of("FMAC", what));
    }

    /// What reports unwritten memory as the test accesses `offset`: a write of
    /// a sample, or a read.
    #[track_caller]
    fn finding(&mut self, offset: u32) -> &'static str {
        let result = match offset {
            reg::WDATA => self.write(offset, 2),
            _ => self.mcu.read(FMAC + offset, Size::Word).map(|_| ()),
        };
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) = result
        else {
            panic!("{result:?}");
        };
        assert_eq!(kind, FindingKind::UnwrittenMemory);
        by
    }
}

/// RM0456 rev 7 sections 26.4.1 to 26.4.8.
#[test]
fn the_registers_keep_what_they_have() {
    let mut b = bench();
    for (offset, reset, value) in [
        (reg::X1BUFCFG, 0, 0x03FF_FFFF & !0x00FF_0000),
        (reg::X2BUFCFG, 0, 0xFFFF),
        (reg::YBUFCFG, 0, 0x0300_FFFF),
        (reg::PARAM, 0, 0x7FFF_FFFF),
        (reg::CR, 0, 0x0000_831F),
    ] {
        assert_eq!(b.read(offset), reset);
        assert_eq!(b.set(offset, value).read(offset), value);
    }
    let mut b = bench();
    assert_eq!(b.status(), YEMPTY);
    b.set(reg::SR, 0).set(reg::RDATA, 5);
    assert_eq!(b.status(), YEMPTY);
}

/// RM0456 rev 7 section 26.3.5 and figure 116: START resets by itself after the
/// writes, which for X2 are P + Q.
#[test]
fn a_buffer_is_loaded_by_as_many_writes_as_the_parameters_say() {
    for (function, writes) in [(LOAD_X1 | 4, 4), (LOAD_X2 | 3 << 8 | 4, 7), (LOAD_Y | 4, 4)] {
        let mut b = bench();
        b.buffers(8, 6, 6).set(reg::PARAM, START | function);
        for _ in 0..writes {
            assert_eq!(b.read(reg::PARAM), START | function);
            b.data(&[1]);
        }
        assert_eq!(b.read(reg::PARAM), function);
        assert_eq!(b.pass(10).status(), YEMPTY);
        b.refuses(reg::WDATA, 0, "writing FMAC_WDATA without a function that takes it");
    }
}

/// RM0456 rev 7 section 26.3.6: y(n) = 2^R times the sum of b(k) times x(n-k),
/// and the first output sample comes once there are as many samples as
/// coefficients.
#[test]
fn an_fir_filter_convolves_the_samples_with_the_coefficients() {
    let coefficients = [HALF, -QUARTER, 0x1000, 0x0800];
    let samples: Vec<i16> = (0..40).map(|n| (n * 37 % 23 - 11) * 256).collect();
    for gain in [0, 1] {
        let mut b = bench();
        b.fir(&coefficients, 1).set(reg::PARAM, FIR | 4).set(reg::CR, RESET);
        b.set(reg::PARAM, START | FIR | gain << 16 | 4).data(&samples[..3]).pass(20);
        assert_eq!(b.status() & YEMPTY, YEMPTY);
        for n in 3..samples.len() {
            b.data(&samples[n..=n]).pass(20);
            let product = |k: usize| f64::from(coefficients[k]) * f64::from(samples[n - k]);
            let sum = (0..4).map(product).sum::<f64>() / 32768.0 * f64::from(1 << gain);
            assert_eq!(f64::from(b.output()), sum, "sample {n}");
        }
        assert_eq!(b.pass(5).status(), YEMPTY);
    }
}

/// RM0456 rev 7 sections 26.3.6 and 26.3.9: the feedback coefficients follow
/// the others in X2, the first output sample uses those that were loaded into
/// Y, and is not one of them.
#[test]
fn an_iir_filter_feeds_the_output_samples_back() {
    let mut b = bench();
    b.buffers(5, 3, 4).set(reg::PARAM, START | LOAD_X2 | 3 << 8 | 2);
    b.data(&[HALF, QUARTER, HALF, -QUARTER, 0x1000]);
    // The oldest first.
    b.load(LOAD_Y, &[0x0100, 0x0200, 0x0400]).load(LOAD_X1, &[0x0800]);
    b.set(reg::PARAM, START | IIR | 3 << 8 | 2).pass(20);
    let (mut x, mut y) = (vec![0x0800], vec![0x0100, 0x0200, 0x0400]);
    for n in 0..30 {
        assert_eq!(b.status(), YEMPTY);
        let sample = (n * 5 % 7 - 3) * 0x0800;
        x.push(sample);
        b.data(&[sample as i16]).pass(20);
        let [x, last] = [&x[..], &y[..]].map(|of| of.iter().rev().copied().collect::<Vec<i32>>());
        let terms = [x[0] * 0x4000, x[1] * 0x2000, last[0] * 0x4000, last[1] * -0x2000];
        // The products are cut to 22 fractional bits, and the sum to 15.
        let sum: i32 = terms.iter().chain(&[last[2] * 0x1000]).map(|term| term >> 8).sum();
        y.push(sum >> 7);
        assert_eq!(i32::from(b.output()), sum >> 7, "sample {n}");
        b.pass(5);
    }
}

/// RM0456 rev 7 section 26.3.3 and figure 117: X1 has 6 places, 4 of which a
/// sample needs. Figure 117 also has the filter go on as soon as an output
/// sample has made place in Y.
#[test]
fn a_filter_stalls_without_samples_or_without_space() {
    let mut b = bench();
    b.set(reg::X2BUFCFG, buffer(0, 4, 0)).set(reg::X1BUFCFG, buffer(4, 6, 0));
    b.set(reg::YBUFCFG, buffer(10, 2, 0)).load(LOAD_X2, &[HALF; 4]).load(LOAD_X1, &[2, 4, 6, 8]);
    b.set(reg::PARAM, START | FIR | 4).data(&[10, 12]);
    // y(0) and y(1) fill Y.
    b.pass(50);
    assert_eq!(b.status(), 0);
    b.data(&[14, 16]).pass(50);
    assert_eq!(b.status(), X1FULL);
    assert_eq!((b.output(), b.output()), (10, 14));
    b.pass(50);
    assert_eq!((b.output(), b.output()), (18, 22));
    assert_eq!(b.pass(50).output(), 26);
    // It has the samples x(5) to x(7) left.
    assert_eq!(b.pass(50).status(), YEMPTY);
    assert_eq!(b.data(&[18]).pass(50).output(), 30);
}

/// RM0456 rev 7 figure 117: "the filter starts calculating the first output
/// sample, y[0], immediately after the START bit is set", with samples that
/// were loaded.
#[test]
fn a_filter_begins_with_the_samples_that_were_loaded() {
    let mut b = bench();
    b.buffers(4, 6, 2).load(LOAD_X2, &[HALF; 4]).load(LOAD_X1, &[2, 4, 6, 8]);
    b.set(reg::PARAM, START | FIR | 4).pass(4);
    assert_eq!((b.status(), b.output()), (0, 10));
}

/// Loading X1 fills it, and loading Y leaves nothing to be read.
///
/// RM0456 rev 7 section 26.3.5: after the latter, the read pointer is behind
/// the samples.
#[test]
fn loading_moves_the_pointers() {
    let mut b = bench();
    assert_eq!(b.set(reg::YBUFCFG, buffer(10, 4, 0)).pass(5).status(), YEMPTY);
    b.set(reg::X1BUFCFG, buffer(4, 4, 0)).load(LOAD_X1, &[1; 4]);
    assert_eq!(b.pass(5).status(), YEMPTY | X1FULL);
    assert_eq!(b.set(reg::X1BUFCFG, buffer(4, 5, 0)).pass(5).status(), YEMPTY);
    b.load(LOAD_Y, &[1, 2, 3, 4]).load(LOAD_Y, &[5, 6]);
    assert_eq!((b.output(), b.status()), (3, YEMPTY | UNFL));
    // The output samples of a filter that has stopped are gone.
    let mut b = bench();
    b.fir(&[HALF, HALF], 4).data(&[2; 4]).pass(10).set(reg::PARAM, FIR | 2);
    assert_eq!(b.pass(5).status(), 0);
    assert_eq!(b.load(LOAD_Y, &[7]).pass(5).status(), YEMPTY);
}

/// The buffers in the memory run round, whose last half-word is used too.
#[test]
fn a_filter_of_the_most_coefficients_fills_the_memory() {
    let mut b = bench();
    b.buffers(127, 127, 2).load(LOAD_X2, &[0x0100; 127]);
    b.set(reg::PARAM, START | FIR | 127).data(&[128; 127]);
    for _ in 0..200 {
        assert_eq!(b.pass(140).output(), 127);
        b.data(&[128]);
    }
    // The longest IIR filter.
    let mut b = bench();
    b.buffers(127, 64, 64).set(reg::PARAM, START | LOAD_X2 | 63 << 8 | 64);
    b.data(&[0x0100; 127]).load(LOAD_Y, &[0; 63]);
    b.set(reg::PARAM, START | IIR | 63 << 8 | 64).data(&[128; 64]);
    assert_eq!(b.pass(140).output(), 64);
    // Beyond the memory.
    let mut b = bench();
    b.buffers(127, 127, 3).load(LOAD_X2, &[0; 127]);
    let what = "a filter with a buffer beyond the memory of the FMAC";
    b.refuses(reg::PARAM, START | FIR | 127, what);
}

/// The model's own time: a cycle for each coefficient.
#[test]
fn an_output_sample_takes_a_cycle_for_each_coefficient() {
    let mut b = bench();
    b.fir(&[1; 5], 2).data(&[1; 5]).pass(4);
    assert_eq!(b.status(), YEMPTY);
    assert_eq!(b.pass(1).status(), 0);
    // A sample that comes meanwhile does not hold it up.
    let mut b = bench();
    b.fir(&[1; 5], 2).data(&[1; 5]).pass(3).data(&[1]).pass(1);
    assert_eq!(b.status(), YEMPTY);
    assert_eq!(b.pass(1).status(), 0);
    let mut b = bench();
    b.buffers(5, 2, 4).set(reg::PARAM, START | LOAD_X2 | 3 << 8 | 2).data(&[1; 5]);
    b.load(LOAD_Y, &[0; 3]).set(reg::PARAM, START | IIR | 3 << 8 | 2).data(&[1; 2]).pass(4);
    assert_eq!(b.status() & YEMPTY, YEMPTY);
    assert_eq!(b.pass(1).status(), 0);
}

/// RM0456 rev 7 section 26.4.6: "after the last available space in the X1
/// buffer is filled there is a delay of 3 clock cycles before the X1FULL flag
/// goes high", and as long for YEMPTY after the last read.
#[test]
fn the_flags_go_high_three_cycles_late() {
    let mut b = bench();
    b.fir(&[1; 100], 1).data(&[1; 101]).pass(2);
    assert_eq!(b.status(), YEMPTY);
    assert_eq!(b.pass(1).status(), YEMPTY | X1FULL);
    // They go low at once, as the output sample is there.
    assert_eq!(b.pass(96).status(), YEMPTY | X1FULL);
    assert_eq!(b.pass(1).status(), 0);
    b.output();
    assert_eq!(b.pass(2).status(), 0);
    assert_eq!(b.pass(1).status(), YEMPTY);
}

/// RM0456 rev 7 sections 26.4.1 and 26.4.3: the flags are set with fewer than
/// 2^FULL_WM spaces, and fewer than 2^EMPTY_WM unread samples.
#[test]
fn the_flags_have_watermarks() {
    for wm in 0..4 {
        let threshold = 1 << wm;
        let mut b = bench();
        b.set(reg::X2BUFCFG, buffer(0, 2, 0)).set(reg::X1BUFCFG, buffer(2, 20, wm));
        b.set(reg::YBUFCFG, buffer(30, 8, wm)).load(LOAD_X2, &[HALF; 2]);
        b.set(reg::PARAM, START | FIR | 2).data(&[1]);
        for unread in 0..8 {
            let expected = if unread < threshold { YEMPTY } else { 0 };
            assert_eq!(b.pass(10).status(), expected, "{unread} with {threshold}");
            b.data(&[1]);
        }
        // Y is full, and one sample stays in use.
        for free in (0..19).rev() {
            let expected = if free < threshold { X1FULL } else { 0 };
            assert_eq!(b.data(&[1]).pass(10).status(), expected, "{free} with {threshold}");
        }
    }
}

/// RM0456 rev 7 section 26.3.3: "the OVFL error flag is set and the write data
/// is ignored", and section 26.4.6: "cleared by a reset of the unit".
#[test]
fn a_sample_too_many_is_dropped() {
    let mut b = bench();
    b.set(reg::CR, OVFLIEN).fir(&[HALF, HALF], 1).data(&[2, 4, 6]);
    assert!(!b.pass(1).requested());
    b.data(&[1000]);
    assert!(b.pass(10).requested());
    assert_eq!(b.status() & OVFL, OVFL);
    b.set(reg::CR, 0).pass(1);
    assert!(!b.requested());
    // The samples are as they were.
    assert_eq!((b.output(), b.pass(10).output()), (3, 5));
    assert_eq!(b.data(&[8]).pass(10).output(), 7);
    assert_eq!(b.set(reg::CR, RESET).status(), YEMPTY);
}

/// RM0456 rev 7 section 26.3.4: "the UNFL error flag is set. In this case, the
/// read pointer is not incremented and the read operation returns the content
/// of the memory at the read pointer address."
#[test]
fn a_read_too_many_gives_the_memory_at_the_pointer() {
    let mut b = bench();
    b.set(reg::CR, UNFLIEN).fir(&[HALF, HALF], 2).data(&[2, 4, 6]).pass(10);
    assert_eq!((b.output(), b.output()), (3, 5));
    assert!(!b.pass(1).requested());
    assert_eq!((b.output(), b.output()), (3, 3));
    assert!(b.pass(1).requested());
    assert_eq!(b.status() & UNFL, UNFL);
    assert_eq!(b.data(&[8]).pass(10).output(), 7);
}

/// RM0456 rev 7 section 26.3.7: the accumulator holds -8 to +8, wraps, and SAT
/// is set even if a later sample undoes that.
#[test]
fn an_accumulator_that_wraps_sets_sat() {
    let mut b = bench();
    b.set(reg::CR, SATIEN).buffers(12, 13, 1).load(LOAD_X2, &[i16::MIN; 12]);
    // Seven times one.
    b.set(reg::PARAM, START | FIR | 12).data(&[0; 5]).data(&[i16::MIN; 7]).pass(20);
    assert!(!b.requested());
    assert_eq!(b.output(), (7 * 32768_i32) as i16);
    // Eight times one is beyond.
    b.data(&[i16::MIN]).pass(20);
    assert!(b.requested());
    assert_eq!(b.status() & SAT, SAT);
    b.output();
    // Eight and a half, and then less a half and one, are seven.
    let mut b = bench();
    b.set(reg::CR, CLIPEN).buffers(11, 12, 1).load(LOAD_X2, &[i16::MIN; 11]);
    b.set(reg::PARAM, START | FIR | 11).data(&[0x7FFF, 0x7FFF]).data(&[i16::MIN; 9]).pass(20);
    assert_eq!((b.status(), b.output()), (SAT, 0x7FFF));
    // Eight times minus one is not beyond.
    let mut b = bench();
    b.buffers(8, 9, 1).load(LOAD_X2, &[i16::MIN; 8]).set(reg::PARAM, START | FIR | 8);
    b.data(&[0x7FFF; 8]).pass(20);
    assert_eq!(b.status(), 0);
}

/// RM0456 rev 7 sections 26.3.7 and 26.4.5: without CLIPEN the bits beyond are
/// dropped, and with it the output is the greatest or the least number. Section
/// 26.3.6 has R from 0 to 7.
#[test]
fn an_output_out_of_range_wraps_or_is_clipped() {
    for (sample, gain, cut, clipped) in [
        // A half and a half, times one.
        (0x4000, 0, 0x4000, 0x4000),
        (0x4000, 1, i16::MIN, i16::MAX),
        (-0x4000, 1, i16::MIN, i16::MIN),
        (-0x6000, 1, 0x4000, i16::MIN),
        (0x0040, 7, 0x2000, 0x2000),
        (-0x0180, 7, 0x4000, i16::MIN),
    ] {
        for (cr, expected) in [(0, cut), (CLIPEN, clipped)] {
            let mut b = bench();
            b.set(reg::CR, cr).buffers(2, 2, 1).load(LOAD_X2, &[HALF; 2]);
            b.set(reg::PARAM, START | FIR | gain << 16 | 2).data(&[sample; 2]).pass(10);
            assert_eq!(b.output(), expected, "{sample:#x} by 2^{gain}");
            // Clipping is not the accumulator's saturation.
            assert_eq!(b.status() & SAT, 0);
        }
    }
}

/// RM0456 rev 7 section 26.4.5 and figures 117 and 118: with WIEN while X1FULL
/// is low, and with RIEN while YEMPTY is, from the start of the filter.
#[test]
fn a_filter_requests_the_interrupt_for_samples() {
    let mut b = bench();
    b.buffers(6, 6, 2).load(LOAD_X2, &[HALF; 6]).load(LOAD_X1, &[2; 4]);
    b.set(reg::CR, WIEN).pass(1);
    assert!(!b.requested());
    assert!(b.set(reg::PARAM, START | FIR | 6).pass(1).requested());
    assert!(b.data(&[2, 2]).pass(2).requested());
    assert!(!b.pass(1).requested());
    // The first output sample frees a space.
    assert!(!b.pass(2).requested());
    assert!(b.pass(1).requested());
    b.set(reg::CR, RIEN);
    assert!(b.pass(1).requested());
    b.output();
    assert!(b.pass(2).requested());
    assert!(!b.pass(1).requested());
    assert!(b.data(&[2]).pass(20).requested());
    b.set(reg::PARAM, FIR | 6).pass(1);
    assert!(!b.requested());
}

/// The GPDMA feeds the filter and takes its samples by itself.
///
/// RM0456 rev 7 section 26.3.8, and table 137 for the requests 99 and 100.
#[test]
fn the_dma_filters_a_series_of_samples() {
    const COUNT: u32 = 64;
    const TAPS: u32 = 20;
    const OUTPUTS: u32 = COUNT - TAPS + 1;
    for spaces in [1, 4] {
        let mut b = bench();
        for n in 0..COUNT {
            b.mcu.write(SRAM + 2 * n, Size::Half, 100 * n).unwrap();
        }
        // A coefficient of 1/2 for x(n), and of 1/4 for x(n-2). The others are
        // 0, and make the filter slower than the DMA.
        let mut coefficients = [0; TAPS as usize];
        [coefficients[0], coefficients[2]] = [HALF, QUARTER];
        b.buffers(TAPS, TAPS + spaces, spaces).load(LOAD_X2, &coefficients);
        b.set(reg::CR, DMAREN | DMAWEN);
        let from = [HALVES | DINC, 99, 2 * OUTPUTS, FMAC + reg::RDATA, SRAM + 0x400];
        channel(&mut b.mcu, GPDMA, 0, from).unwrap();
        let to = [HALVES | SINC, 100 | DREQ, 2 * COUNT, SRAM, FMAC + reg::WDATA];
        channel(&mut b.mcu, GPDMA, 1, to).unwrap();
        // There are no requests until the filter starts.
        b.pass(200);
        assert_eq!(b.mcu.read(GPDMA.2 + dma::BR1, Size::Word).unwrap() & BNDT, 2 * OUTPUTS);
        b.set(reg::PARAM, START | FIR | TAPS).pass(3_000);
        for x in 0..2 {
            let sr = b.mcu.read(GPDMA.2 + dma::SR + x * dma::STRIDE, Size::Word).unwrap();
            assert_eq!(sr & TCF, TCF, "channel {x}");
        }
        assert_eq!(b.status(), YEMPTY);
        for (index, n) in (0..).zip(TAPS - 1..COUNT) {
            let output = b.mcu.read(SRAM + 0x400 + 2 * index, Size::Half).unwrap();
            assert_eq!(output, 50 * n + 25 * (n - 2), "sample {n}");
        }
    }
}

/// RM0456 rev 7 section 26.3.6: a filter completes as START is cleared, and
/// requests no more transfers.
#[test]
fn a_filter_that_has_stopped_requests_no_dma() {
    let mut b = bench();
    b.buffers(2, 4, 2).load(LOAD_X2, &[HALF; 2]).set(reg::CR, DMAREN);
    b.set(reg::PARAM, START | FIR | 2).data(&[2, 2]).pass(10).set(reg::PARAM, FIR | 2);
    let from = [HALVES | DINC, 99, 2, FMAC + reg::RDATA, SRAM];
    channel(&mut b.mcu, GPDMA, 0, from).unwrap();
    b.pass(200);
    assert_eq!(b.mcu.read(GPDMA.2 + dma::BR1, Size::Word).unwrap() & BNDT, 2);
    assert_eq!(b.output(), 2);
}

/// RM0456 rev 7 section 26.4.5: each channel requests only with its enable.
#[test]
fn each_dma_channel_has_its_enable() {
    for (cr, x) in [(DMAREN, 0), (DMAWEN, 1)] {
        let mut b = bench();
        b.buffers(2, 3, 2).load(LOAD_X2, &[HALF; 2]).set(reg::CR, cr);
        for (x, tr1, tr2, from, to) in [
            (0, HALVES | DINC, 99, FMAC + reg::RDATA, SRAM + 0x400),
            (1, HALVES | SINC, 100 | DREQ, SRAM, FMAC + reg::WDATA),
        ] {
            channel(&mut b.mcu, GPDMA, x, [tr1, tr2, 2, from, to]).unwrap();
        }
        b.set(reg::PARAM, START | FIR | 2).data(&[2, 2]).pass(500);
        for other in 0..2 {
            let sr = b.mcu.read(GPDMA.2 + dma::SR + other * dma::STRIDE, Size::Word).unwrap();
            assert_eq!(sr & TCF != 0, other == x, "channel {other} with {cr:#x}");
        }
    }
}

/// RM0456 rev 7 section 26.3.8: "the X1 and Y buffer areas can be overlapped,
/// such that each output sample takes the place of the oldest input sample".
#[test]
fn output_samples_can_take_the_places_of_the_input_samples() {
    let mut b = bench();
    b.set(reg::X2BUFCFG, buffer(0, 2, 0)).set(reg::X1BUFCFG, buffer(2, 3, 0));
    b.set(reg::YBUFCFG, buffer(2, 3, 0)).load(LOAD_X2, &[HALF; 2]);
    b.set(reg::PARAM, START | FIR | 2).data(&[2]);
    for n in 2..20 {
        assert_eq!(b.data(&[2 * n]).pass(10).output(), 2 * n - 1);
    }
    b.data(&[0, 0]).pass(10);
    let what = "an input sample of the FMAC in the place of an unread output sample";
    b.refuses(reg::WDATA, 0, what);
}

/// RM0456 rev 7 sections 26.3.12 and 26.4.2: X2_BASE selects other coefficients
/// while the filter is stalled.
#[test]
fn x2_base_selects_the_coefficients_of_a_stalled_filter() {
    let mut b = bench();
    b.set(reg::X2BUFCFG, buffer(0, 4, 0)).load(LOAD_X2, &[HALF, HALF, QUARTER, QUARTER]);
    b.set(reg::X2BUFCFG, buffer(0, 2, 0)).set(reg::X1BUFCFG, buffer(4, 3, 0));
    b.set(reg::YBUFCFG, buffer(8, 1, 0)).set(reg::PARAM, START | FIR | 2).data(&[4, 4]);
    let what = "changing X2_BASE while the FMAC calculates";
    b.refuses(reg::X2BUFCFG, buffer(2, 2, 0), what);
    let mut b = bench();
    b.set(reg::X2BUFCFG, buffer(0, 4, 0)).load(LOAD_X2, &[HALF, HALF, QUARTER, QUARTER]);
    b.set(reg::X2BUFCFG, buffer(0, 2, 0)).set(reg::X1BUFCFG, buffer(4, 3, 0));
    b.set(reg::YBUFCFG, buffer(8, 1, 0)).set(reg::PARAM, START | FIR | 2).data(&[4, 4]);
    assert_eq!(b.pass(10).output(), 4);
    assert_eq!(b.set(reg::X2BUFCFG, buffer(2, 2, 0)).data(&[4]).pass(10).output(), 2);
    b.refuses(reg::X2BUFCFG, buffer(3, 2, 0), "a filter whose buffers overlap");
}

/// RM0456 rev 7 sections 26.4.4 and 26.4.5: clearing START stops the filter,
/// and RESET resets the pointers, FMAC_SR and FMAC_PARAM, but not the others.
#[test]
fn a_filter_stops_and_starts_again_after_a_reset() {
    let mut b = bench();
    b.fir(&[HALF, HALF], 2).data(&[2, 4, 6]).pass(2).set(reg::PARAM, FIR | 2).pass(10);
    // The first sample was there, and the second was not calculated.
    assert_eq!((b.status(), b.output()), (0, 3));
    assert_eq!(b.pass(3).status(), YEMPTY);
    let what = "a filter of the FMAC after another without a RESET in FMAC_CR";
    b.refuses(reg::PARAM, START | FIR | 2, what);
    let mut b = bench();
    b.fir(&[HALF, HALF], 2).data(&[2, 4, 6]);
    b.set(reg::CR, RESET | CLIPEN);
    assert_eq!((b.read(reg::CR), b.read(reg::PARAM), b.status()), (CLIPEN, 0, YEMPTY));
    assert_eq!(b.read(reg::X1BUFCFG), buffer(2, 4, 0));
    b.set(reg::PARAM, START | FIR | 2).data(&[8, 10]).pass(2);
    assert_eq!((b.status(), b.output()), (0, 9));
}

/// Hardware without a known value in its memory gives what it happens to hold.
#[test]
fn memory_that_was_never_written_is_a_finding() {
    let calculated = "the FMAC, which calculated with its memory";
    // An IIR filter without samples loaded into Y, of which section 26.3.9 says
    // that they are used "whether or not they are preloaded".
    let mut b = bench();
    b.buffers(3, 2, 2).load(LOAD_X2, &[HALF; 3]);
    b.set(reg::PARAM, START | IIR | 1 << 8 | 2).data(&[2]);
    assert_eq!(b.finding(reg::WDATA), calculated);
    b.mcu.sim.allow(FindingKind::UnwrittenMemory);
    assert_eq!(b.pass(10).output(), 2);
    // Coefficients that were not loaded, as after a reset of the peripheral.
    let mut b = bench();
    b.buffers(2, 2, 1).load(LOAD_X2, &[HALF; 2]);
    b.mcu.write(RCC_AHB1RSTR, Size::Word, FMACEN).unwrap();
    b.mcu.write(RCC_AHB1RSTR, Size::Word, 0).unwrap();
    b.buffers(2, 2, 1).set(reg::PARAM, START | FIR | 2).data(&[2]);
    assert_eq!(b.finding(reg::WDATA), calculated);
    let mut b = bench();
    assert_eq!(b.finding(reg::RDATA), "a read of FMAC_RDATA without an output sample");
}

/// RM0456 rev 7 section 11.8.21: FMACRST, and a reset of the chip.
#[test]
fn a_reset_puts_the_registers_back() {
    for alone in [true, false] {
        let mut b = bench();
        b.fir(&[HALF; 3], 1);
        b.set(reg::CR, WIEN).pass(5);
        assert!(b.requested());
        if alone {
            b.mcu.write(RCC_AHB1RSTR, Size::Word, FMACEN).unwrap();
            b.mcu.write(RCC_AHB1RSTR, Size::Word, 0).unwrap();
        } else {
            b.mcu.reset(Reset::Software).unwrap();
            b.mcu.advance_to(b.mcu.sim.now() + Time::from_us(100)).unwrap();
            b.clock();
        }
        for register in REGISTERS.iter().take(6) {
            assert_eq!(Some(b.read(register.offset)), register.reset);
        }
        assert!(!b.requested());
        b.fir(&[HALF; 2], 1).data(&[2, 4]).pass(10);
        assert_eq!(b.output(), 3);
    }
}

#[test]
fn loading_that_the_manual_leaves_open_is_refused() {
    let what = "loading nothing or more than fits into a buffer of the FMAC";
    for function in [LOAD_X1, LOAD_X2, LOAD_Y] {
        let mut b = bench();
        b.buffers(4, 4, 4).refuses(reg::PARAM, START | function, what);
        let mut b = bench();
        b.buffers(4, 4, 4).refuses(reg::PARAM, START | function | 5, what);
        let mut b = bench();
        b.buffers(250, 3, 4).load(LOAD_X1, &[0; 3]);
        b.refuses(reg::PARAM, START | LOAD_Y | 4, what);
        let what = "loading a buffer of the FMAC with interrupts or DMA requests on";
        for enable in [RIEN, WIEN, DMAREN, DMAWEN] {
            let mut b = bench();
            b.buffers(4, 4, 4).set(reg::CR, enable);
            b.refuses(reg::PARAM, START | function | 1, what);
        }
        for enable in [RIEN, WIEN] {
            let mut b = bench();
            b.buffers(4, 4, 4).set(reg::PARAM, START | function | 1).refuses(reg::CR, enable, what);
        }
    }
    let mut b = bench();
    b.buffers(4, 4, 4).set(reg::PARAM, START | LOAD_X2 | 1);
    let what = "changing a buffer of the FMAC while a function runs";
    b.set(reg::X2BUFCFG, buffer(0, 4, 0)).refuses(reg::X2BUFCFG, buffer(1, 4, 0), what);
}

#[test]
fn a_filter_that_the_manual_does_not_have_is_refused() {
    let with = |p: u32, q: u32, r: u32| r << 16 | q << 8 | p;
    let range = "a filter of the FMAC with a P, Q or R outside its range";
    for param in [
        FIR | with(1, 0, 0),
        FIR | with(128, 0, 0),
        FIR | with(2, 0, 8),
        IIR | with(1, 1, 0),
        IIR | with(65, 1, 0),
        IIR | with(2, 0, 0),
        IIR | with(2, 64, 0),
    ] {
        bench().refuses(reg::PARAM, START | param, range);
    }
    let what = "a reserved function of the FMAC (FMAC_PARAM FUNC)";
    for function in [0, 4, 7, 10, 127] {
        bench().refuses(reg::PARAM, START | function << 24 | 2, what);
    }
    let small = "a filter with a buffer that is too small for it or its watermark";
    let overlap = "a filter whose buffers overlap";
    let iir = IIR | with(2, 1, 0);
    let fir = FIR | with(2, 0, 0);
    for (x2, x1, y, param, what) in [
        (buffer(0, 1, 0), buffer(10, 2, 0), buffer(20, 1, 0), fir, small),
        (buffer(0, 2, 0), buffer(10, 1, 0), buffer(20, 1, 0), fir, small),
        (buffer(0, 2, 0), buffer(10, 4, 2), buffer(20, 1, 0), fir, small),
        (buffer(0, 2, 0), buffer(10, 2, 0), buffer(20, 0, 0), fir, small),
        (buffer(0, 2, 0), buffer(10, 2, 0), buffer(20, 3, 2), fir, small),
        (buffer(0, 2, 0), buffer(10, 2, 0), buffer(20, 2, 0), iir, small),
        (buffer(0, 3, 0), buffer(10, 2, 0), buffer(20, 1, 0), iir, small),
        (buffer(0, 2, 0), buffer(1, 2, 0), buffer(20, 1, 0), fir, overlap),
        (buffer(0, 2, 0), buffer(10, 2, 0), buffer(1, 1, 0), fir, overlap),
        (buffer(0, 2, 0), buffer(10, 2, 0), buffer(11, 2, 0), fir, overlap),
        (buffer(0, 2, 0), buffer(10, 2, 0), buffer(10, 3, 0), fir, overlap),
        (buffer(0, 3, 0), buffer(10, 2, 0), buffer(10, 2, 0), iir, overlap),
    ] {
        let mut b = bench();
        b.set(reg::X2BUFCFG, x2).set(reg::X1BUFCFG, x1).set(reg::YBUFCFG, y);
        b.refuses(reg::PARAM, START | param, what);
    }
    // Buffers next to each other do not overlap, in any order.
    for (x2, x1, y) in [(0, 2, 4), (4, 2, 0), (2, 0, 4)] {
        let mut b = bench();
        b.set(reg::X2BUFCFG, buffer(x2, 2, 0)).set(reg::X1BUFCFG, buffer(x1, 2, 0));
        b.set(reg::YBUFCFG, buffer(y, 2, 0)).set(reg::PARAM, START | fir);
    }
    let what = "a filter with more samples loaded into Y than it has coefficients";
    let mut b = bench();
    b.buffers(3, 2, 3).load(LOAD_Y, &[0; 2]).refuses(reg::PARAM, START | iir, what);
    let mut b = bench();
    b.buffers(3, 6, 3).load(LOAD_X1, &[0; 5]).set(reg::X1BUFCFG, buffer(3, 4, 0));
    b.refuses(reg::PARAM, START | fir, small);
    // Sections 26.4.1 and 26.4.3: "Threshold must be set to 1".
    let what = "a DMA request of the FMAC with a watermark other than 1";
    for (enable, x1_wm, y_wm) in [(DMAWEN, 1, 0), (DMAREN, 0, 1)] {
        let mut b = bench();
        b.set(reg::X1BUFCFG, buffer(2, 8, x1_wm)).set(reg::YBUFCFG, buffer(10, 8, y_wm));
        b.set(reg::X2BUFCFG, buffer(0, 2, 0)).set(reg::CR, enable);
        b.refuses(reg::PARAM, START | fir, what);
        let other = DMA & !enable;
        b.set(reg::PARAM, 0).set(reg::CR, other).set(reg::PARAM, START | fir);
    }
}

/// RM0456 rev 7 section 26.4 has what "can only be modified" with START clear.
#[test]
fn changes_while_a_filter_runs_are_refused() {
    let mut b = bench();
    b.fir(&[1, 1], 2);
    let param = START | FIR | 2;
    b.set(reg::PARAM, param).data(&[1; 2]).pass(10);
    assert_eq!(b.output(), 0);
    let what = "changing a buffer of the FMAC while a function runs";
    for (offset, value) in [
        (reg::X1BUFCFG, buffer(2, 5, 0)),
        (reg::X2BUFCFG, buffer(0, 3, 0)),
        (reg::YBUFCFG, buffer(7, 2, 0)),
    ] {
        let mut b = bench();
        b.fir(&[1, 1], 2).refuses(offset, value, what);
    }
    let what = "changing FUNC, P, Q or R in FMAC_PARAM while a function runs";
    b.refuses(reg::PARAM, param | 1 << 16, what);
    let what = "changing DMAREN or DMAWEN in FMAC_CR while a function runs";
    for enable in [DMAREN, DMAWEN] {
        b.refuses(reg::CR, enable, what);
    }
}

#[test]
fn reserved_bits_and_sizes_are_refused() {
    let what = "a reserved bit of a buffer configuration register of the FMAC";
    for (offset, bit) in
        [(reg::X1BUFCFG, 1 << 16), (reg::X2BUFCFG, 1 << 24), (reg::YBUFCFG, 1 << 26)]
    {
        bench().refuses(offset, bit, what);
    }
    let mut b = bench();
    b.refuses(reg::CR, 1 << 5, "a reserved bit of FMAC_CR");
    let what = "reading FMAC_WDATA, which is write-only";
    assert_eq!(b.mcu.read(FMAC + reg::WDATA, Size::Word), refusal_of("FMAC", what));
    let what = "an access to a register of the FMAC of a size that it does not have";
    for (offset, size) in [(reg::CR, Size::Half), (reg::WDATA, Size::Byte), (0x1A, Size::Half)] {
        assert_eq!(b.mcu.read(FMAC + offset, size), refusal_of("FMAC", what));
    }
    assert_eq!(b.mcu.write(FMAC + reg::CR, Size::Half, 0), refusal_of("FMAC", what));
}
