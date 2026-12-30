//! Tests of the RNG on a whole STM32U545: RM0456 rev 7 chapter 48.
//!
//! The test reads and writes registers as a debugger would, while the core
//! sleeps, or spins at 160 MHz.

use std::collections::BTreeSet;

use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::{Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::rcc::u5::pll_tests::at_160_mhz;
use crate::rcc::u5::tests::refusal_of;
use crate::rcc::u5::{HSI48ON, HSION, reg as rcc};
use crate::stm32u545::{Config, Param, Standalone, device};

/// RM0456 rev 7 table 6.
const RNG: u32 = 0x420C_0800;
const RCC: u32 = 0x4602_0C00;
/// RCC_AHB2ENR1 and RCC_AHB2RSTR1, sections 11.8.31 and 11.8.22.
const AHB2ENR1: u32 = 0x8C;
const AHB2RSTR1: u32 = 0x64;
const RNG_BIT: u32 = 1 << 18;

/// RCC_CR as the bench finds it: the MSIS and the MSIK, on and ready.
const RCC_CR_RESET: u32 = 0x35;

/// The configuration A, which is RNG_CR_NIST_VALUE of ST's stm32u545xx.h.
const A: u32 = 0x00F1_1F00;
/// The configurations B and C of table 464.
const B: u32 = 0x18 << 20 | NISTC;
const C: u32 = 0x0F << 20 | 0xD << 8;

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

fn chip() -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    mcu
}

/// `mcu` with the RNG clocked by the HSI48.
fn bench_of(mcu: Standalone) -> Bench {
    let mut b = Bench { mcu };
    let on = b.rcc(rcc::CR) | HSI48ON;
    b.rcc_set(rcc::CR, on).clock_enable(true).pass(1_000);
    b
}

/// The chip at 4 MHz, where the conditioning is slower than the noise source.
fn bench() -> Bench {
    bench_of(chip())
}

/// The chip at 160 MHz, where the noise source is the slower one.
fn fast_bench() -> Bench {
    bench_of(at_160_mhz())
}

impl Bench {
    fn rcc(&mut self, offset: u32) -> u32 {
        self.mcu.read(RCC + offset, Size::Word).unwrap()
    }

    #[track_caller]
    fn rcc_set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.mcu.write(RCC + offset, Size::Word, value).unwrap();
        self
    }

    /// Set the RNG's clock enable in RCC.
    fn clock_enable(&mut self, is_on: bool) -> &mut Self {
        let others = self.rcc(AHB2ENR1) & !RNG_BIT;
        self.rcc_set(AHB2ENR1, others | if is_on { RNG_BIT } else { 0 })
    }

    fn pass(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        assert_eq!(self.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(RNG + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(RNG + offset, Size::Word).unwrap()
    }

    /// Take the configuration `cr`, wait until that is done, and start.
    fn configure(&mut self, cr: u32) -> &mut Self {
        self.set(reg::CR, cr | CONDRST).set(reg::CR, cr);
        while self.read(reg::CR) & CONDRST != 0 {
            self.pass(1);
        }
        self.set(reg::CR, cr | RNGEN)
    }

    /// Wait for DRDY, and return the cycles that took.
    #[track_caller]
    fn wait(&mut self) -> u64 {
        // The core may take the test further than a cycle at a time.
        let start = self.mcu.cycles();
        while self.read(reg::SR) & DRDY == 0 {
            self.pass(1);
            assert!(self.mcu.cycles() - start < 1_000_000, "no DRDY");
        }
        self.mcu.cycles() - start
    }

    /// Read `count` words, and wait for each.
    fn words(&mut self, count: usize) -> Vec<u32> {
        let word = |_| {
            self.wait();
            self.read(reg::DR)
        };
        (0..count).map(word).collect()
    }

    /// The cycles that four words take once the RNG runs.
    fn round(&mut self) -> u64 {
        self.words(1);
        self.pass(20_000);
        (0..3).for_each(|_| _ = self.read(reg::DR));
        // These come out of the conditioning output register, and the next ones
        // are started.
        (0..4).for_each(|_| assert_ne!(self.read(reg::DR), 0));
        self.wait()
    }

    fn requested(&mut self) -> bool {
        let lines = *self.mcu.chip.io.interrupts(self.mcu.cycles());
        assert!(lines == Lines::NONE || lines == Lines::line(94));
        lines != Lines::NONE
    }

    #[track_caller]
    fn refuses(&mut self, offset: u32, value: u32, what: &'static str) {
        assert_eq!(self.write(offset, value), refusal_of("RNG", what));
    }
}

/// Whether `cycles` are as many as `expected`, to the few cycles that the core
/// may take at once and a period of the RNG's clock at the end of a step.
#[track_caller]
fn assert_cycles(cycles: u64, expected: f64) {
    let off = cycles as f64 - expected;
    assert!((-4.0..8.0).contains(&off), "{cycles} for {expected}");
}

/// RM0456 rev 7 section 48.7.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = bench();
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    // Read-only.
    b.set(reg::DR, 5).set(reg::SR, 0xFFFF_FFFF);
    assert_eq!((b.read(reg::DR), b.read(reg::SR)), (0, 0));
}

/// RM0456 rev 7 sections 48.3.3 and 48.3.5: four words, and "four additional
/// words can be read by the application (in this case the DRDY bit is still
/// high)".
#[test]
fn eight_words_can_be_read_in_a_row() {
    let mut b = bench();
    b.set(reg::CR, CR_RESET | RNGEN).pass(20_000);
    for _ in 0..8 {
        assert_eq!(b.read(reg::SR), DRDY);
        assert_ne!(b.read(reg::DR), 0);
    }
    // Section 48.7.3: "When DRDY = 0, the RNDATA value is zero."
    assert_eq!((b.read(reg::SR), b.read(reg::DR)), (0, 0));
    assert_ne!(b.words(1), [0]);
}

/// The numbers differ from each other, over a reset too, and follow from the
/// simulation's seed.
#[test]
fn the_numbers_follow_from_the_seed() {
    let numbers = |b: &mut Bench| {
        b.set(reg::CR, CR_RESET | RNGEN);
        b.words(20)
    };
    let mut b = bench();
    let mut first = numbers(&mut b);
    b.rcc_set(AHB2RSTR1, RNG_BIT).rcc_set(AHB2RSTR1, 0);
    first.extend(numbers(&mut b));
    b.mcu.reset(Reset::Software).unwrap();
    b.pass(1_000);
    let mut b = bench_of(b.mcu);
    first.extend(numbers(&mut b));
    assert_eq!(first.iter().collect::<BTreeSet<_>>().len(), 60);
    let ones: u32 = first.iter().map(|word| word.count_ones()).sum();
    assert!((800..1120).contains(&ones), "{ones} of 1920 bits");
    assert_eq!(numbers(&mut bench()), first[..20]);

    let word =
        |seed, reference: &str| Noise { seed, reference: reference.to_owned(), count: 0 }.word();
    assert_eq!(word(0, "U1"), first[0]);
    assert_ne!(word(1, "U1"), first[0]);
    assert_ne!(word(0, "U2"), first[0]);
}

/// RM0456 rev 7 table 463, whose example has "around 40 μs in the configuration
/// C (CLKDIV=1, N=2) and 28 μs in the configuration B" at 160 MHz. The cycles
/// are those of the slower part of each step.
#[test]
fn the_initialization_takes_the_time_of_the_table() {
    let ratio = 160.0 / 48.0;
    for (cr, expected) in [
        (CR_RESET, (16.0 + 11.0 + 1024.0 + 640.0) * ratio + 203.0),
        (C, (192.0 + 11.0 + 1024.0 + 640.0) * ratio + 203.0),
        (C | 2 << 16, (192.0 + 11.0 + 4096.0 + 2560.0) * ratio + 203.0),
        (A, (192.0 + 11.0 + 2048.0 + 2304.0) * ratio + 203.0),
        (B, (16.0 + 1035.0 + 32.0) * ratio + 812.0),
        (B | 3 << 16, (16.0 + 8280.0 + 768.0) * ratio + 203.0),
    ] {
        let mut b = fast_bench();
        b.configure(cr);
        assert_cycles(b.wait(), expected);
    }
    for (cr, expected) in [
        (CR_RESET, 2639.0 + 128.0 / 12.0 + 1218.0),
        (C, 2639.0 + 128.0 / 12.0 + 1218.0),
        (A, 2639.0 + 256.0 / 12.0 + 2030.0),
        (B, 2639.0 + 32.0 / 12.0 + 812.0),
    ] {
        let mut b = bench();
        b.configure(cr);
        assert_cycles(b.wait(), expected);
    }
}

/// RM0456 rev 7 section 48.5: 203 x N AHB cycles or 128 x N RNG cycles, and 203
/// or 32 with configuration B. N is 2 with configuration C, and 4 with A by
/// note 2 of table 464. A divides the clock by 2.
#[test]
fn four_words_take_the_time_of_the_slower_stage() {
    let ratio = 160.0 / 48.0;
    for (cr, expected) in
        [(C, 256.0 * ratio), (A, 1024.0 * ratio), (B, 203.0), (B | 2 << 16, 128.0 * ratio)]
    {
        assert_cycles(fast_bench().configure(cr).round(), expected);
    }
    for (cr, expected) in [(C, 406.0), (CR_RESET, 406.0), (A, 812.0), (B, 203.0)] {
        assert_cycles(bench().configure(cr).round(), expected);
    }
}

/// RM0456 rev 7 section 11.8.47: RNGSEL has the HSI48, the HSI48 over 2, or the
/// HSI16.
#[test]
fn rngsel_selects_the_clock() {
    for (rngsel, mhz) in [(1, 24.0), (2, 16.0)] {
        let mut b = fast_bench();
        let on = b.rcc(rcc::CR) | HSION;
        b.rcc_set(rcc::CR, on).rcc_set(rcc::CCIPR2, rngsel << 12).pass(1_000);
        assert_cycles(b.configure(B | 4 << 16).round(), 512.0 * 160.0 / mhz);
    }
    let mut b = bench();
    let what = "setting a reserved bit in an RCC register";
    let write = b.mcu.write(RCC + rcc::CCIPR2, Size::Word, 3 << 12);
    assert_eq!(write, refusal_of("RCC", what));
}

/// RM0456 rev 7 section 48.3.8: "the initialization sequence resumes from where
/// it was stopped when RNGEN bit is set to 1". It waits for its clock too, and
/// for its enable in RCC.
#[test]
fn the_initialization_resumes_where_it_was_stopped() {
    let expected = 1867.0 * 160.0 / 48.0 + 203.0;
    let on = C | RNGEN | CED;
    let stops: [fn(&mut Bench, bool); 3] = [
        |b, runs| _ = b.set(reg::CR, C | CED | if runs { RNGEN } else { 0 }),
        |b, runs| {
            let cr = b.rcc(rcc::CR) & !HSI48ON;
            b.rcc_set(rcc::CR, cr | if runs { HSI48ON } else { 0 });
            // It starts in 2.5 us.
            b.pass(if runs { 400 } else { 0 });
        },
        |b, runs| _ = b.clock_enable(runs),
    ];
    for stop in stops {
        let mut b = fast_bench();
        b.configure(C | CED);
        let start = b.mcu.cycles();
        b.pass(3_000);
        stop(&mut b, false);
        let ran = b.mcu.cycles() - start;
        b.pass(10_000);
        stop(&mut b, true);
        assert_eq!((b.read(reg::CR), b.read(reg::SR)), (on, 0));
        assert_cycles(b.wait() + ran, expected);
    }
    // At 4 MHz it is the conditioning that waits for the clock enable.
    let mut b = bench();
    b.configure(C).pass(1_000).clock_enable(false).pass(10_000).clock_enable(true);
    assert_cycles(b.wait() + 1_000, 2639.0 + 128.0 / 12.0 + 1218.0);
}

/// RM0456 rev 7 section 48.3.5: with both FIFOs full, the RNG rests. A write of
/// RNG_CR does not start it.
#[test]
fn a_full_rng_rests() {
    let mut benches = [bench(), bench()];
    for b in &mut benches {
        b.set(reg::CR, CR_RESET | RNGEN).pass(20_000);
    }
    benches[0].set(reg::CR, CR_RESET | RNGEN | IE).pass(20_000);
    let [written, other] = benches.each_mut().map(|b| b.words(12));
    assert_eq!(written, other);
}

/// RM0456 rev 7 section 48.3.6: the noise source goes by the RNG's clock, which
/// HCLK does not change.
#[test]
fn a_change_of_hclk_leaves_the_noise_source() {
    let mut b = fast_bench();
    b.configure(C | IE).pass(3_200);
    let start = b.mcu.sim.now();
    // 4 MHz, the MSIS.
    b.rcc_set(rcc::CFGR1, 0);
    // 20 of 25.56 us have passed, and the 2639 cycles of HCLK. The keys take
    // 128 cycles of the RNG's clock and 1218 of HCLK.
    // Only the interrupt is watched, as an access brings the RNG up to date.
    while !b.requested() {
        b.pass(1);
        assert!(b.mcu.sim.now() - start < Time::from_us(1_000));
    }
    let took = (b.mcu.sim.now() - start).as_ps() as f64 / 1e6;
    let expected = 5.56 + 128.0 / 48.0 + 1218.0 / 4.0;
    assert!((expected - 0.5..expected + 1.5).contains(&took), "{took} us for {expected}");
}

/// RM0456 rev 7 section 48.3.8: with RNGEN clear, the words that are there can
/// be read, and no more come.
#[test]
fn the_words_that_are_there_can_be_read_with_rngen_clear() {
    let mut b = bench();
    b.set(reg::CR, CR_RESET | RNGEN).pass(20_000).set(reg::CR, CR_RESET);
    for _ in 0..8 {
        assert_eq!(b.read(reg::SR), DRDY);
        assert_ne!(b.read(reg::DR), 0);
    }
    b.pass(20_000);
    assert_eq!((b.read(reg::SR), b.read(reg::DR)), (0, 0));
    // The conditioning is over, and the noise source has yet to give its bits.
    b.set(reg::CR, CR_RESET | RNGEN);
    assert_cycles(b.wait(), 256.0 / 12.0);
}

/// RM0456 rev 7 sections 48.3.7, 48.7.1 and 48.7.2.
#[test]
fn a_clock_that_is_off_is_an_error() {
    let mut b = bench();
    b.rcc_set(rcc::CR, RCC_CR_RESET).set(reg::CR, CR_RESET);
    // Not while the RNG is disabled.
    assert_eq!(b.read(reg::SR), 0);
    b.set(reg::CR, CR_RESET | RNGEN | IE);
    assert_eq!(b.read(reg::SR), CECS | CEIS);
    assert!(b.requested());
    b.set(reg::SR, !CEIS);
    assert_eq!(b.read(reg::SR), CECS);
    assert!(!b.requested());
    // "automatically cleared when the clocking condition is normal", which CEIS
    // is not.
    b.rcc_set(rcc::CR, RCC_CR_RESET | HSI48ON).pass(100);
    assert_eq!(b.read(reg::SR), 0);
    b.rcc_set(rcc::CR, RCC_CR_RESET).pass(1).rcc_set(rcc::CR, RCC_CR_RESET | HSI48ON);
    b.pass(100);
    assert_eq!(b.read(reg::SR), CEIS);
    // Writing 1 has no effect, and CONDRST clears it.
    b.set(reg::SR, 0xFFFF_FFFF);
    assert_eq!(b.read(reg::SR), CEIS);
    b.set(reg::CR, CR_RESET | CONDRST);
    assert_eq!(b.read(reg::SR), 0);
    // CED disables the check.
    let mut b = bench();
    b.rcc_set(rcc::CR, RCC_CR_RESET);
    b.set(reg::CR, CR_RESET | CED | CONDRST | RNGEN).pass(10_000);
    assert_eq!(b.read(reg::SR), 0);
    // Without the clock, the reset of the conditioning does not end.
    b.set(reg::CR, CR_RESET | CED | RNGEN).pass(10_000);
    assert_eq!(b.read(reg::CR), CR_RESET | CED | RNGEN | CONDRST);
}

/// RM0456 rev 7 section 48.4 and table 462: with IE and RNGEN, for DRDY. It is
/// "cleared automatically".
#[test]
fn a_word_requests_the_interrupt() {
    let mut b = bench();
    b.set(reg::CR, CR_RESET | RNGEN).wait();
    assert!(!b.requested());
    b.set(reg::CR, CR_RESET | RNGEN | IE);
    assert!(b.requested());
    b.set(reg::CR, CR_RESET | IE);
    assert!(!b.requested());
    b.set(reg::CR, CR_RESET | RNGEN | IE);
    (0..4).for_each(|_| _ = b.read(reg::DR));
    assert!(!b.requested());
    // The RNG rests with eight words, and goes on as they are read, without
    // another access.
    b.pass(20_000);
    (0..8).for_each(|_| _ = b.read(reg::DR));
    assert!(!b.requested());
    b.pass(500);
    assert!(b.requested());
}

/// RM0456 rev 7 section 48.7.1: the configuration is "taken into account only
/// if the CONDRST bit is set to 1 in the same access, while CONFIGLOCK remains
/// at 0", and sections 48.7.4 and 48.7.5 for the other two registers.
#[test]
fn the_configuration_needs_condrst_and_no_lock() {
    let mut b = bench();
    b.set(reg::CR, C | IE).set(reg::NSCR, 7).set(reg::HTCR, 0xAAC7);
    let others = |b: &mut Bench| (b.read(reg::NSCR), b.read(reg::HTCR));
    assert_eq!(b.read(reg::CR), CR_RESET | IE);
    assert_eq!(others(&mut b), (EN_OSC, HTCR_RESET));
    b.set(reg::CR, C | ARDIS | CONDRST).set(reg::NSCR, 7).set(reg::HTCR, 0xAAC7);
    assert_eq!(b.read(reg::CR), C | ARDIS | CONDRST);
    assert_eq!(others(&mut b), (7, 0xAAC7));
    // CONDRST clears neither, and the lock is there until a reset.
    b.set(reg::CR, C | CONDRST | CONFIGLOCK).set(reg::CR, B | CONDRST);
    b.set(reg::NSCR, 1).set(reg::HTCR, 1);
    assert_eq!(b.read(reg::CR), C | CONDRST | CONFIGLOCK);
    assert_eq!(others(&mut b), (7, 0xAAC7));
    b.set(reg::CR, RNGEN).wait();
    assert_eq!(b.read(reg::CR), C | CONFIGLOCK | RNGEN);
    b.rcc_set(AHB2RSTR1, RNG_BIT).rcc_set(AHB2RSTR1, 0);
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM0456 rev 7 section 48.7.1: CONDRST is to "clear all the FIFOs and start a
/// new RNG initialization process", and "takes about 2 AHB clock cycles + 2 RNG
/// clock cycles" to clear.
#[test]
fn condrst_starts_the_initialization_over() {
    let mut b = bench();
    b.set(reg::CR, CR_RESET | RNGEN).pass(20_000).set(reg::CR, CR_RESET | CONDRST | RNGEN);
    assert_eq!((b.read(reg::SR), b.read(reg::DR)), (0, 0));
    // Nothing happens before it is cleared.
    b.pass(20_000);
    assert_eq!((b.read(reg::CR), b.read(reg::SR)), (CR_RESET | CONDRST | RNGEN, 0));
    b.set(reg::CR, CR_RESET | RNGEN).pass(2);
    assert_eq!(b.read(reg::CR), CR_RESET | CONDRST | RNGEN);
    // Another write does not start that over, or end it.
    b.set(reg::CR, CR_RESET | RNGEN);
    assert_eq!(b.read(reg::CR), CR_RESET | CONDRST | RNGEN);
    b.pass(1);
    assert_eq!(b.read(reg::CR), CR_RESET | RNGEN);
    assert_cycles(b.wait(), 2639.0 + 128.0 / 12.0 + 1218.0);
    // Without RNGEN, the RNG waits for it.
    b.set(reg::CR, CR_RESET | CONDRST).set(reg::CR, CR_RESET).pass(20_000);
    assert_eq!((b.read(reg::CR), b.read(reg::SR)), (CR_RESET, 0));
    b.set(reg::CR, CR_RESET | RNGEN);
    assert_cycles(b.wait(), 2639.0 + 128.0 / 12.0 + 1218.0);
}

/// RM0456 rev 7 table 464 has two loops for configuration C, whose NISTC is
/// clear. Embassy sets NISTC beside its other values, of which RNG_CONFIG3[1:0]
/// "defines the loop number N: 0x0 corresponds to N=1, 0x1 to N=2".
#[test]
fn configuration_c_is_as_fast_with_nistc() {
    let time = |cr: u32| {
        let mut b = bench();
        b.set(reg::CR, cr | CONDRST).set(reg::CR, cr | RNGEN);
        b.wait();
        b.words(20);
        b.mcu.cycles()
    };
    assert_eq!(time(C | NISTC), time(C));
}

#[test]
fn settings_without_a_model_are_refused() {
    let mut b = bench();
    for bit in [0, 1, 4, 6, 26, 29] {
        b.refuses(reg::CR, CR_RESET | 1 << bit, "a reserved bit of RNG_CR");
    }
    let what = "a configuration in RNG_CR that RM0456 table 464 does not have";
    let others = [
        C & !RNG_CONFIG1,
        A & !(1 << 10),
        A & !(1 << 8),
        A ^ 1 << 23,
        B & !NISTC,
        B | 1 << 8,
        B | 2 << 13,
        C | 4 << 13,
    ];
    for cr in others {
        b.refuses(reg::CR, cr | CONDRST, what);
    }
    // RNG_CONFIG2 may be 1, and RNG_CONFIG3 does not count without NISTC.
    for cr in [A, A | 1 << 13, C | NISTC, C | 1 << 13, B | 1 << 13, C & !RNG_CONFIG3] {
        b.set(reg::CR, cr | CONDRST);
        assert_eq!(b.read(reg::CR), cr | CONDRST);
    }
    b.set(reg::CR, C | CONDRST).set(reg::CR, C | RNGEN);
    let what = "a change of CLKDIV or CED in RNG_CR with RNGEN set";
    for changed in [1 << 16, CED] {
        b.refuses(reg::CR, C | changed | RNGEN | CONDRST, what);
    }
    b.set(reg::CR, C | CED | CONDRST).set(reg::CR, C | 1 << 16 | RNGEN | CONDRST);
    b.refuses(reg::NSCR, 1 << 18, "a reserved bit of RNG_NSCR");
    b.refuses(reg::NSCR, 0, "RNG_NSCR without an oscillator for the RNG");
    let what = "an access to a register of the RNG that is not of a word";
    assert_eq!(b.mcu.read(RNG + reg::DR, Size::Half), refusal_of("RNG", what));
    assert_eq!(b.mcu.write(RNG + reg::CR, Size::Byte, 0), refusal_of("RNG", what));
}

/// The core sleeps, with the second word of the SRAM in SCR, each time the test
/// sets the first word.
const STOP: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        movs r0, #1
        lsls r0, r0, #29
        ldr r1, =0xE000E100   @ NVIC_ISER0
        ldr r2, =1 << 11      @ EXTI0
        str r2, [r1]
        ldr r1, =0xE000ED10   @ SCR
        movs r2, #0
    wait:
        ldr r3, [r0]
        cmp r3, #0
        beq wait
        str r2, [r0]
        ldr r3, [r0, #4]
        str r3, [r1]
        dsb
        wfi
        b wait
    "
);

/// SCR's bit for deep sleep.
const SLEEPDEEP: u32 = 1 << 2;

/// Set up the chip to enter Stop 0 as the test asks for it.
fn stop_bench() -> Bench {
    const PWR_VOSR: u32 = 0x4602_080C;
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(STOP, EM_ARM).unwrap()).unwrap();
    mcu.write(0x2000_0000, Size::Word, 0).unwrap();
    mcu.write(0x2000_0004, Size::Word, SLEEPDEEP).unwrap();
    let mut b = bench_of(mcu);
    // PWR's clock, and range 4, from which the chip can enter Stop 0.
    let pwren = b.rcc(0x94) | 1 << 2;
    b.rcc_set(0x94, pwren).pass(10);
    b.mcu.write(PWR_VOSR, Size::Word, 0).unwrap();
    b.pass(1_000);
    b
}

/// Ask for Stop 0 and pass a millisecond.
fn stop(b: &mut Bench) -> Result<Stop, Fault> {
    b.mcu.write(0x2000_0000, Size::Word, 1).unwrap();
    let later = b.mcu.now() + Time::from_ms(1);
    b.mcu.advance_to(later)
}

/// RM0456 rev 7 table 100: the RNG does not run in Stop mode. Section 48.3.8
/// recommends to clear RNGEN before it, and says nothing of a generation that
/// it interrupts.
#[test]
fn stop_mode_during_a_generation_is_refused() {
    let what = "Stop mode while the RNG generates numbers";
    // With the clock divided by 64, the samples take longer than the 2639
    // cycles of the conditioning beside them.
    let mut b = stop_bench();
    b.configure(C | CED | 6 << 16).pass(4_000);
    assert_eq!(stop(&mut b), refusal_of("RNG", what), "sampling");
    // The noise is sampled in 156 cycles, and conditioned in 2639.
    let mut b = stop_bench();
    b.configure(C | CED).pass(1_000);
    b.set(reg::CR, C | CED);
    assert_eq!(stop(&mut b), refusal_of("RNG", what), "conditioning without RNGEN");
}

/// Section 48.3.8: "the initialization sequence resumes from where it was
/// stopped when RNGEN bit is set to 1".
#[test]
fn a_generation_that_was_stopped_waits_through_stop_mode() {
    let mut b = stop_bench();
    b.configure(C | CED | 6 << 16).pass(4_000);
    b.set(reg::CR, C | CED | 6 << 16);
    assert_eq!(stop(&mut b), Ok(Stop::Deadline));
}

#[test]
fn a_generation_goes_on_in_sleep_mode() {
    let mut b = stop_bench();
    b.mcu.write(0x2000_0004, Size::Word, 0).unwrap();
    b.configure(C | CED).pass(10);
    assert_eq!(stop(&mut b), Ok(Stop::Deadline));
    assert_eq!(b.rcc(rcc::CR) & HSI48ON, HSI48ON);
    b.pass(4_000);
    assert_eq!(b.read(reg::SR), DRDY);
}

#[test]
fn stop_mode_after_a_generation_keeps_the_numbers() {
    let mut b = stop_bench();
    b.configure(C | CED);
    b.wait();
    b.pass(10_000);
    assert_eq!(stop(&mut b), Ok(Stop::Deadline));
    assert_eq!(b.rcc(rcc::CR) & HSI48ON, 0, "it stopped");
    assert_eq!(b.read(reg::SR), DRDY);
}
