//! Tests of the CORDIC on a whole STM32U545: RM0456 rev 7 chapter 25.
//!
//! Most have the core sleep while the test reads and writes registers as a
//! debugger would. Those of the stalls run a program.

use std::f64::consts::{FRAC_1_SQRT_2, PI};

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};
use crate::dma::u5::{BNDT, DINC, DREQ, SINC, TCF, reg as dma};
use crate::rcc::u5::tests::refusal_of;
use crate::stm32u545::{Config, Param, Standalone, device};

/// RM0456 rev 7 table 6.
const CORDIC: u32 = 0x4002_1000;
/// RCC_AHB1ENR and RCC_AHB1RSTR, sections 11.8.30 and 11.8.21.
const RCC_AHB1ENR: u32 = 0x4602_0C88;
const RCC_AHB1RSTR: u32 = 0x4602_0C60;
const CORDICEN: u32 = 1 << 1;
const SRAM: u32 = 0x2000_1000;

/// FUNC.
const COSINE: u32 = 0;
const SINE: u32 = 1;
const PHASE: u32 = 2;
const MODULUS: u32 = 3;
const ROOT: u32 = 9;

/// π/6, whose sine is a half, and π/3, whose cosine is.
const SIXTH: u32 = 0x1555_5555;
const THIRD: u32 = 0x2AAA_AAAA;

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

fn bench_with(program: &[u8]) -> Bench {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.clock();
    b
}

/// The chip with its core asleep, and the CORDIC clocked.
fn bench() -> Bench {
    let mut b = bench_with(SLEEP);
    b.pass(100);
    b
}

impl Bench {
    fn clock(&mut self) {
        let old = self.mcu.read(RCC_AHB1ENR, Size::Word).unwrap();
        self.mcu.write(RCC_AHB1ENR, Size::Word, old | CORDICEN).unwrap();
    }

    fn pass(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        assert_eq!(self.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(CORDIC + offset, Size::Word, value)
    }

    fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(CORDIC + offset, Size::Word)
    }

    /// Write CORDIC_CSR with a PRECISION of 6, and more.
    fn csr(&mut self, bits: u32) -> &mut Self {
        self.write(reg::CSR, 6 << 4 | bits).unwrap();
        self
    }

    fn argument(&mut self, value: u32) -> &mut Self {
        self.write(reg::WDATA, value).unwrap();
        self
    }

    fn is_ready(&mut self) -> bool {
        self.read(reg::CSR).unwrap() & RRDY != 0
    }

    /// The next word of the result, once it is there, in q1.31.
    fn result(&mut self) -> f64 {
        self.pass(20);
        f64::from(self.read(reg::RDATA).unwrap() as i32) / 2_147_483_648.0
    }

    #[track_caller]
    fn gives(&mut self, expected: f64) -> &mut Self {
        let result = self.result();
        assert!((result - expected).abs() < 1e-5, "{result} and not {expected}");
        self
    }

    fn requested(&mut self) -> Lines {
        *self.mcu.chip.io.interrupts(self.mcu.cycles())
    }

    #[track_caller]
    fn refuses(&mut self, offset: u32, value: u32, what: &'static str) {
        assert_eq!(self.write(offset, value), refusal_of("CORDIC", what));
    }
}

/// RM0456 rev 7 sections 25.4.1 to 25.4.3. RRDY and CORDIC_RDATA are read-only.
#[test]
fn the_registers_read_their_reset_values() {
    let mut b = bench();
    assert_eq!((b.read(reg::CSR), b.read(reg::RDATA)), (Ok(0x50), Ok(0)));
    b.write(reg::RDATA, 0x55).unwrap();
    assert_eq!(b.read(reg::RDATA), Ok(0));
    b.write(reg::CSR, 0x807F_0759).unwrap();
    assert_eq!(b.read(reg::CSR), Ok(0x007F_0759));
}

/// RM0456 rev 7 table 209: four iterations in each cycle, so that PRECISION is
/// the number of cycles.
#[test]
fn a_calculation_takes_as_many_cycles_as_its_precision() {
    for precision in 1..16 {
        let mut b = bench();
        b.write(reg::CSR, precision << 4 | ROOT).unwrap();
        b.argument(0x2000_0000).pass(u64::from(precision) - 1);
        assert!(!b.is_ready(), "{precision}");
        assert!(b.pass(1).is_ready(), "{precision}");
        let results = Function::SquareRoot.of([0x2000_0000, 0], 0, 4 * precision).unwrap();
        let [root, _] = results.words(false).unwrap();
        assert_eq!(b.read(reg::RDATA), Ok(root.to_q31() as u32));
    }
}

/// RM0456 rev 7 section 25.3.6: "ARG2 is set to +1 (0x7FFFFFFF) after a reset",
/// and RES2 comes with a second read with NRES. RRDY is reset once all are
/// read.
#[test]
fn a_cosine_comes_with_the_sine() {
    let mut b = bench();
    b.csr(COSINE | NRES).argument(THIRD).gives(0.5);
    assert!(b.is_ready());
    b.gives(0.866_025_4);
    assert!(!b.is_ready());
    b.csr(SINE).argument(SIXTH).gives(0.5);
    assert!(!b.is_ready());
}

/// RM0456 rev 7 section 25.3.6: with NARGS, ARG1 comes first and then ARG2,
/// which "retains its programmed value as long as the function is not changed".
#[test]
fn arg2_is_kept_for_the_next_calculations() {
    let mut b = bench();
    b.csr(COSINE | NARGS).argument(THIRD).pass(20);
    assert!(!b.is_ready());
    b.argument(0x4000_0000).gives(0.25);
    b.csr(COSINE).argument(0).gives(0.5);
    let what = "a function of the CORDIC on the ARG2 that was written for another one";
    b.csr(SINE).refuses(reg::WDATA, 0, what);
    // One that has no ARG2 does not care.
    b.csr(ROOT).argument(0x2000_0000).gives(0.5);
    b.csr(SINE | NARGS).argument(SIXTH).argument(0x4000_0000).gives(0.25);
}

/// RM0456 rev 7 section 25.3.6: ARG1 is in the lower half-word and ARG2 in the
/// upper one, and so are RES1 and RES2. A second read with NRES "must be
/// performed to free up the CORDIC".
#[test]
fn half_words_come_in_one_access() {
    let near = |half: u32, expected: f64| {
        let value = f64::from(half as i16) / 32768.0;
        assert!((value - expected).abs() < 1e-4, "{value} and not {expected}");
    };
    let mut b = bench();
    b.csr(PHASE | ARGSIZE | RESSIZE).argument(0x4000_C000).pass(20);
    let result = b.read(reg::RDATA).unwrap();
    // [-½, ½], at 3π/4.
    near(result & 0xFFFF, 0.75);
    near(result >> 16, FRAC_1_SQRT_2);
    assert!(!b.is_ready());
    b.csr(PHASE | ARGSIZE | RESSIZE | NRES).argument(0xC000_4000).pass(20);
    near(b.read(reg::RDATA).unwrap() & 0xFFFF, -0.25);
    assert!(b.is_ready());
    b.read(reg::RDATA).unwrap();
    assert!(!b.is_ready());
    let what = "two writes of CORDIC_WDATA for half-words (ARGSIZE with NARGS)";
    b.csr(PHASE | ARGSIZE | NARGS).refuses(reg::WDATA, 0, what);
}

/// RM0456 rev 7 section 25.3.6: "The next calculation starts when the expected
/// number of results has been read", and a write while an operation is pending
/// "cancels it and overwrites the data".
#[test]
fn an_operation_waits_for_the_results_to_be_read() {
    let mut b = bench();
    b.csr(ROOT).argument(0x2000_0000).argument(0x1000_0000).argument(0x4800_0000);
    b.pass(50).gives(0.5);
    // The next one has begun with the read.
    assert!(!b.is_ready());
    b.pass(5);
    assert!(!b.is_ready());
    assert!(b.pass(1).is_ready());
    b.gives(0.75).pass(20);
    assert!(!b.is_ready());
    // The first of two arguments cancels it too.
    b.csr(MODULUS | NARGS).argument(0x4000_0000).argument(0);
    b.argument(0x2000_0000).argument(0).argument(0x1000_0000).gives(0.5).pass(20);
    assert!(!b.is_ready());
    b.argument(0).gives(0.125);
}

/// RM0456 rev 7 section 25.3.6: "The CORDIC_CSR register can be reprogrammed
/// while a calculation is in progress, without affecting the result of the
/// ongoing calculation."
#[test]
fn a_running_calculation_keeps_its_settings() {
    let mut b = bench();
    b.csr(SINE | NRES).argument(SIXTH).csr(ROOT);
    b.gives(0.5).gives(0.866_025_4).argument(0x2000_0000).gives(0.5);
    assert!(!b.is_ready());
}

/// RM0456 rev 7 section 25.3.8 and table 186: vector 123, while RRDY is set.
#[test]
fn a_result_requests_the_interrupt() {
    let mut b = bench();
    b.csr(ROOT | IEN).argument(0x2000_0000);
    assert_eq!(b.requested(), Lines::NONE);
    b.pass(6);
    assert_eq!(b.requested(), Lines::line(123));
    b.csr(ROOT).pass(1);
    assert_eq!(b.requested(), Lines::NONE);
    b.csr(ROOT | IEN).pass(1).read(reg::RDATA).unwrap();
    b.pass(1);
    assert_eq!(b.requested(), Lines::NONE);
}

/// The GPDMA feeds the CORDIC and takes its results by itself.
///
/// RM0456 rev 7 section 25.3.9, and table 137 for the requests 101 and 102.
#[test]
fn the_dma_does_a_series_of_calculations() {
    const COUNT: u32 = 16;
    for (settings, words) in [(COSINE, 1), (MODULUS | NARGS | NRES, 2)] {
        let mut b = bench();
        for index in 0..COUNT * words {
            b.mcu.write(SRAM + 4 * index, Size::Word, index << 25).unwrap();
        }
        b.csr(settings | DMAREN);
        let bytes = 4 * COUNT * words;
        let from = [FIXED_WORDS | DINC, 101, bytes, CORDIC + reg::RDATA, SRAM + 0x400];
        channel(&mut b.mcu, GPDMA, 0, from).unwrap();
        let to = [FIXED_WORDS | SINC, 102 | DREQ, bytes, SRAM, CORDIC + reg::WDATA];
        channel(&mut b.mcu, GPDMA, 1, to).unwrap();
        b.pass(100);
        assert_eq!(b.mcu.read(GPDMA.2 + dma::BR1, Size::Word).unwrap() & BNDT, bytes);
        b.csr(settings | DMAREN | DMAWEN).pass(2_000);
        for x in 0..2 {
            let sr = b.mcu.read(GPDMA.2 + dma::SR + x * dma::STRIDE, Size::Word).unwrap();
            assert_eq!(sr & TCF, TCF, "channel {x}");
        }
        for index in 0..COUNT {
            let mut word = |at| f64::from(b.mcu.read(at, Size::Word).unwrap() as i32);
            let result = word(SRAM + 0x400 + 4 * index * words) / 2_147_483_648.0;
            let [x, y] = [0, 1].map(|arg| f64::from(index * words + arg) / 64.0);
            let expected = if words == 1 { (x * PI).cos() } else { x.hypot(y) };
            assert!((result - expected).abs() < 1e-5, "{index}: {result} and not {expected}");
        }
    }
}

/// RM0456 rev 7 sections 25.3.9 and 25.4.1: the write channel requests only
/// while "no operation is pending", and the read channel with DMAREN.
#[test]
fn the_requests_wait_for_the_results_and_their_enables() {
    let mut b = bench();
    b.csr(ROOT | DMAWEN);
    let bytes = |b: &mut Bench, x| {
        b.pass(500).mcu.read(GPDMA.2 + dma::BR1 + x * dma::STRIDE, Size::Word).unwrap() & BNDT
    };
    let roots = (1..10).map(|index| f64::from(index) / 16.0);
    for (index, root) in (0..).zip(roots.clone()) {
        let square = root * root * 2_147_483_648.0;
        b.mcu.write(SRAM + 4 * index, Size::Word, square as u32).unwrap();
    }
    // The first two are too small for a square root, and are left out.
    let to = [FIXED_WORDS | SINC, 102 | DREQ, 28, SRAM + 8, CORDIC + reg::WDATA];
    channel(&mut b.mcu, GPDMA, 1, to).unwrap();
    // One runs, one is pending, and the channel has read the next.
    assert_eq!(bytes(&mut b, 1), 28 - 12);
    let from = [FIXED_WORDS | DINC, 101, 28, CORDIC + reg::RDATA, SRAM + 0x100];
    channel(&mut b.mcu, GPDMA, 0, from).unwrap();
    assert_eq!((bytes(&mut b, 0), bytes(&mut b, 1)), (28, 28 - 12));
    b.csr(ROOT | DMAWEN | DMAREN);
    assert_eq!((bytes(&mut b, 0), bytes(&mut b, 1)), (0, 0));
    // None was overwritten.
    for (index, root) in (0..7).zip(roots.skip(2)) {
        let result = b.mcu.read(SRAM + 0x100 + 4 * index, Size::Word).unwrap();
        assert!((f64::from(result) / 2_147_483_648.0 - root).abs() < 1e-5, "{index}");
    }
}

/// Write an argument and read the result at once. The registers are the
/// parameters.
const AT_ONCE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021000
        ldr r3, =0x20000100
    wait:
        ldr r1, [r3]
        cmp r1, #0
        beq wait
        ldr r4, [r3, #4]
        str r1, [r0]
        str r4, [r0, #4]
        ldr r2, [r0, #8]
        str r2, [r3, #8]
        b .
    "
);

/// The cycles until [`AT_ONCE`] has stored its result at `precision`, and that.
fn at_once(precision: u32) -> (u64, u32, Bench) {
    let mut b = bench_with(AT_ONCE);
    b.pass(200);
    for (offset, value) in [(8, 0xDEAD_BEEF), (4, 0x2000_0000), (0, precision << 4 | ROOT)] {
        b.mcu.write(0x2000_0100 + offset, Size::Word, value).unwrap();
    }
    let start = b.mcu.cycles();
    for _ in 0..200 {
        b.mcu.step().unwrap();
        let result = b.mcu.read(0x2000_0108, Size::Word).unwrap();
        if result != 0xDEAD_BEEF {
            return (b.mcu.cycles() - start, result, b);
        }
    }
    panic!("the program never stored the result");
}

/// RM0456 rev 7 section 25.3.6: "any attempt to read the CORDIC_RDATA register
/// inserts bus wait-states until the calculation is completed".
#[test]
fn a_read_waits_for_the_result() {
    let (shorter, ..) = at_once(5);
    let (longer, result, mut b) = at_once(15);
    assert_eq!(longer - shorter, 10);
    assert!((f64::from(result) / 2_147_483_648.0 - 0.5).abs() < 1e-6);
    // The next result finds no read that waits, and requests the DMA.
    let from = [FIXED_WORDS, 101, 4, CORDIC + reg::RDATA, SRAM];
    channel(&mut b.mcu, GPDMA, 0, from).unwrap();
    b.csr(ROOT | DMAREN).argument(0x2000_0000).pass(100);
    assert!(b.mcu.read(SRAM, Size::Word).unwrap().abs_diff(0x4000_0000) < 0x1000);
}

/// Go into Stop 0 mode after an argument, right then or after as many turns of
/// a loop as the parameter has.
const STOP: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021000
        ldr r2, =0xE000ED10     @ SCR
        movs r3, #4
        str r3, [r2]
        movs r4, #200
        ldr r5, =0x20000100
        ldr r5, [r5]
    wait:
        subs r4, #1
        bne wait
        movs r1, #0xF9          @ PRECISION 15, square root
        ldr r3, =0x20000000
        str r1, [r0]
        str r3, [r0, #4]
        cbz r5, stop
    calculate:
        subs r5, #1
        bne calculate
    stop:
        wfi
        b .
    "
);

#[test]
fn stop_mode_during_a_calculation_is_refused() {
    let mut b = bench_with(STOP);
    let end = b.mcu.sim.now() + Time::from_ms(1);
    let what = "Stop mode while the CORDIC calculates";
    assert_eq!(b.mcu.advance_to(end), refusal_of("CORDIC", what));
    let mut b = bench_with(STOP);
    b.mcu.write(0x2000_0100, Size::Word, 10).unwrap();
    assert_eq!(b.mcu.advance_to(end), Ok(Stop::Deadline));
    assert!(b.is_ready());
}

#[test]
fn what_the_manual_leaves_open_is_refused() {
    let mut b = bench();
    b.refuses(reg::CSR, 1 << 11, "a reserved bit of CORDIC_CSR");
    let what = "a reserved function of the CORDIC (CORDIC_CSR FUNC)";
    b.csr(10).refuses(reg::WDATA, 0, what);
    b.write(reg::CSR, ROOT).unwrap();
    b.refuses(reg::WDATA, 0, "a calculation with a PRECISION of 0, which is reserved");
    let what = "changing the settings in CORDIC_CSR between two arguments or while an operation \
                is pending";
    b.csr(MODULUS | NARGS).argument(0).refuses(reg::CSR, 6 << 4 | MODULUS, what);
    // The phase of [0, 0] is not read.
    b.csr(MODULUS | NARGS | IEN).argument(0).gives(0.0);
    b.csr(ROOT).argument(0x2000_0000).argument(0x2000_0000);
    b.refuses(reg::CSR, 5 << 4 | ROOT, what);
    b.gives(0.5).gives(0.5);
    let what = "reading CORDIC_RDATA without a new result";
    assert_eq!(b.read(reg::RDATA), refusal_of("CORDIC", what));
    let what = "reading CORDIC_WDATA, which is write-only";
    assert_eq!(b.read(reg::WDATA), refusal_of("CORDIC", what));
    let what = "an access to a register of the CORDIC that is not of a word";
    assert_eq!(b.mcu.read(CORDIC, Size::Half), refusal_of("CORDIC", what));
    assert_eq!(b.mcu.write(CORDIC, Size::Byte, 0), refusal_of("CORDIC", what));
    let what = "the phase of a vector of length 0, which has none";
    b.csr(PHASE | NARGS).argument(0).refuses(reg::WDATA, 0, what);
    b.csr(MODULUS | NARGS | NRES).argument(0).refuses(reg::WDATA, 0, what);
}

/// A debugger cannot wait for the result.
#[test]
fn a_debugger_cannot_read_a_result_that_is_to_come() {
    let mut b = bench();
    b.csr(ROOT).argument(0x2000_0000);
    let what = "an access from outside the core that is answered later";
    assert_eq!(b.read(reg::RDATA), refusal_of("CORDIC", what));
    b.gives(0.5);
}

/// RM0456 rev 7 section 11.8.21: CORDICRST, and a reset of the chip.
#[test]
fn a_reset_drops_the_calculations() {
    for alone in [true, false] {
        let mut b = bench();
        b.csr(ROOT | IEN | DMAWEN).argument(0x2000_0000).argument(0x1000_0000).pass(10);
        if alone {
            b.mcu.write(RCC_AHB1RSTR, Size::Word, CORDICEN).unwrap();
            b.mcu.write(RCC_AHB1RSTR, Size::Word, 0).unwrap();
        } else {
            b.mcu.reset(Reset::Software).unwrap();
            b.mcu.advance_to(b.mcu.sim.now() + Time::from_us(100)).unwrap();
            b.clock();
        }
        assert_eq!((b.read(reg::CSR), b.read(reg::RDATA)), (Ok(0x50), Ok(0)));
        assert_eq!(b.requested(), Lines::NONE);
        b.csr(COSINE).argument(THIRD).gives(0.5);
    }
}
