//! Tests of when the STM32F4's flash and SRAM answer.
//!
//! RM is RM0383 rev 4. The cycles of the programs are those of an
//! STM32F411RET6, which ran each from the RAM with its caches empty. They are
//! given by FLASH_ACR: LATENCY in bits 3:0, and PRFTEN 0x100, ICEN 0x200 and
//! DCEN 0x400.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::stm32f411::{Config, Standalone, device};
use crate::testing::boot0_low;

const ACR: u32 = 0x4002_3C00;
const FLASH: u32 = 0x0800_0000;
const PROGRAM: u32 = FLASH + 0x400;
const RAM: u32 = 0x2000_0000;
const SYSTICK: u32 = 0xE000_E010;
/// Where a program finds data in the flash, with `r4`.
const DATA: u32 = FLASH + 0x8000;

/// SysTick started with `r7` as its reload value, in the RAM, and the program
/// called: `str r7, [r6, #4]; str r7, [r6, #8]; str r5, [r6]; bx r9`.
const START: [u16; 4] = [0x6077, 0x60B7, 0x6035, 0x4748];

/// Before a program, 28 bytes: MOV r8, LR; MOVW r5, #16; NOP; NOP.W; CMP r3,
/// r3; three NOPs; ISB, and LDR.W r10, [r12], which reads SysTick.
const BEFORE: [u16; 14] = [
    0x46F0, 0xF240, 0x0510, 0xBF00, 0xF3AF, 0x8000, 0x429B, 0xBF00, 0xBF00, 0xBF00, 0xF3BF, 0x8F6F,
    0xF8DC, 0xA000,
];
/// After it: LDR.W r11, [r12] and `b .`.
const AFTER: [u16; 3] = [0xF8DC, 0xB000, 0xE7FE];

/// The halfwords of a program from `thumb_asm!`.
fn code(elf: &[u8]) -> Vec<u16> {
    let segments = elf_parse(elf, EM_ARM).unwrap();
    segments[0].data.chunks(2).map(|h| u16::from_le_bytes([h[0], h[1]])).collect()
}

/// The cycles of `body`, from one load to the other, with `acr` in FLASH_ACR.
fn cycles(body: &[u16], acr: u32) -> u32 {
    let bytes = |code: &[u16]| code.iter().flat_map(|half| half.to_le_bytes()).collect();
    let vectors = [RAM + 0x1_0000, RAM | 1].iter().flat_map(|word| word.to_le_bytes()).collect();
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&[
        Segment { addr: FLASH, data: vectors },
        Segment { addr: PROGRAM, data: bytes(&[&BEFORE[..], body, &AFTER].concat()) },
        Segment { addr: RAM, data: bytes(&START) },
    ])
    .unwrap();
    mcu.write(ACR, Size::Word, acr).unwrap();
    mcu.cpu.r[0] = RAM + 0x100;
    (mcu.cpu.r[2], mcu.cpu.r[3], mcu.cpu.r[4]) = (4, 7, DATA);
    (mcu.cpu.r[5], mcu.cpu.r[6], mcu.cpu.r[7]) = (0b101, SYSTICK, 0xFF_FFFF);
    (mcu.cpu.r[9], mcu.cpu.r[12]) = (PROGRAM | 1, SYSTICK + 8);
    mcu.run_until(Time::from_ms(1)).unwrap();
    mcu.cpu.r[10].wrapping_sub(mcu.cpu.r[11]) & 0xFF_FFFF
}

/// Check `body` against its cycles on the chip, by FLASH_ACR.
fn check(body: &[u16], chip: &[(u32, u32)]) {
    let model: Vec<_> = chip.iter().map(|&(acr, _)| (acr, cycles(body, acr))).collect();
    assert_eq!(model, chip, "{body:x?}");
}

/// A row of 128 bits takes a cycle and the wait states of LATENCY, for each
/// four instructions of 32 bits.
///
/// RM sections 3.4.1 and 3.4.2.
#[test]
fn code_waits_for_each_row() {
    let wide = [0xF240, 0x0601].repeat(13);
    check(&wide, &[(0, 15), (1, 18), (2, 22), (3, 26)]);
    let narrow = [0xBF00; 24];
    check(&narrow, &[(0, 25), (1, 25), (2, 26), (3, 27)]);
}

/// With the prefetch, code that runs on does not wait: "in case of sequential
/// code, at least four CPU cycles are needed to execute the previous read
/// instruction line".
///
/// RM section 3.4.2, "Instruction prefetch".
#[test]
fn the_prefetch_reads_the_next_row_ahead() {
    let wide = [0xF240, 0x0601].repeat(13);
    check(&wide, &[(0x101, 15), (0x102, 15), (0x103, 16)]);
}

/// The instruction cache saves the wait of a loop from its second round on. The
/// prefetch, without it, does not.
///
/// RM section 3.4.2, "Instruction cache memory".
#[test]
fn the_instruction_cache_saves_the_wait_of_a_loop() {
    let short = code(thumb_asm!(cpu = "cortex-m4", "1: subs r5, #1\n bne 1b"));
    check(&short, &[(0, 49), (3, 125), (0x103, 125), (0x203, 49), (0x303, 50), (0x703, 50)]);
    let long = code(thumb_asm!(
        cpu = "cortex-m4",
        "1: movw r6, #1\n movw r6, #1\n movw r6, #1\n movw r6, #1\n subs r5, #1\n bne 1b"
    ));
    check(&long, &[(0, 113), (3, 237), (0x103, 219), (0x203, 116), (0x303, 114), (0x703, 114)]);
}

/// A row that the cache takes is not the prefetched one, unless the core waited
/// for it.
///
/// RM does not say. On the chip, this loop over two rows takes a cycle or more
/// longer with the prefetch than with the cache alone at 1 wait state.
#[test]
fn the_prefetch_and_the_cache_work_together() {
    let nops = |count| [vec![0xBF00; count], vec![0x3D01]].concat();
    // SUBS and BNE, back over the NOPs.
    let two = [nops(6), vec![0xD1F7]].concat();
    let chip = [(0, 144), (1, 174), (2, 205), (3, 251), (0x103, 235), (0x203, 147), (0x303, 145)];
    check(&two, &chip);
}

/// A read of data has its row read, in the way of the code. The last row stays
/// for data as for instructions, also without the data cache.
///
/// RM section 3.4.2, "Data management".
#[test]
fn data_waits_for_its_row() {
    let one = code(thumb_asm!(
        cpu = "cortex-m4",
        "ldr r6, [r4]\n .inst.n 0xbf00, 0xbf00, 0xbf00, 0xbf00, 0xbf00"
    ));
    check(&one, &[(0, 8), (1, 9), (2, 10), (3, 12), (0x103, 11), (0x203, 11), (0x403, 12)]);
    let same_row = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        ldr r6, [r4]
        .inst.n 0xbf00
        ldr r6, [r4, #4]
        movw r6, #1
        ldr r6, [r4, #8]
        movw r6, #1
        movw r6, #1
        movw r6, #1
        movw r6, #1
        "
    ));
    check(&same_row, &[(0, 13), (1, 14), (2, 16), (3, 19), (0x103, 16), (0x203, 18)]);
}

/// A read of data aborts the prefetch, which starts again after it.
///
/// RM section 3.4.2: accesses of data "have priority". That the prefetch starts
/// again is what the chip does.
#[test]
fn data_goes_before_the_prefetch() {
    let three_rows = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        ldr r6, [r4]
        .inst.n 0xbf00, 0xbf00
        ldr r6, [r4, #16]
        movw r6, #1
        movw r6, #1
        ldr r6, [r4, #32]
        movw r6, #1
        movw r6, #1
        movw r6, #1
        movw r6, #1
        "
    ));
    check(&three_rows, &[(3, 31), (0x101, 19), (0x102, 22), (0x103, 26), (0x703, 26)]);
}

/// A branch waits for its row, prefetched or not, and one that is not taken for
/// none.
///
/// RM does not say. The cycles are the chip's.
#[test]
fn branches_wait_for_the_row_they_go_to() {
    let over = |count: u16| [vec![0xE000 + count - 1], vec![0xBF00; count as usize + 4]].concat();
    check(&over(3), &[(0, 8), (1, 8), (2, 9), (3, 10), (0x103, 9), (0x303, 9)]);
    check(&over(20), &[(0, 8), (1, 9), (2, 12), (3, 15), (0x103, 12), (0x203, 12)]);
    // BNE, with Z set.
    let not_taken = [vec![0xD100 + 9], vec![0xBF00; 11]].concat();
    check(&not_taken, &[(0, 14), (1, 14), (2, 14), (3, 15), (0x103, 14), (0x703, 14)]);
}

const LATENCY_3: u32 = 3;

/// [`Timed::fetch`] or [`Timed::read`].
type Access = fn(&mut Timed, u32) -> i64;

/// A flash with `control` in FLASH_ACR, and the cycles it takes to answer an
/// access long after the last one.
struct Timed(Accelerator, i64);

impl Timed {
    fn new(control: u32) -> Self {
        let mut flash = Accelerator::default();
        flash.control(control);
        Timed(flash, 0)
    }

    fn fetch(&mut self, addr: u32) -> i64 {
        self.1 += 100;
        self.0.fetch(addr, self.1, self.1) - self.1
    }

    fn read(&mut self, addr: u32) -> i64 {
        self.1 += 100;
        self.0.read(addr, self.1).arrives - self.1
    }
}

/// The instruction cache keeps 64 rows and the data cache 8, and each replaces
/// the one that was used the longest ago.
///
/// RM section 3.4.2.
#[test]
fn the_caches_replace_the_least_recently_used_row() {
    let caches: [(u32, u32, Access); 2] = [(ICEN, 64, Timed::fetch), (DCEN, 8, Timed::read)];
    for (enable, lines, access) in caches {
        let mut flash = Timed::new(LATENCY_3 | enable);
        for row in 0..lines {
            assert_eq!(access(&mut flash, FLASH + 16 * row), 4);
        }
        // Row 0 is used again, so row 1 goes for the next one.
        assert_eq!(access(&mut flash, FLASH + 4), 1);
        assert_eq!(access(&mut flash, FLASH + 16 * lines), 4);
        assert_eq!(access(&mut flash, FLASH + 8), 1);
        assert_eq!(access(&mut flash, FLASH + 32), 1);
        assert_eq!(access(&mut flash, FLASH + 16), 4);
    }
}

/// ICRST and DCRST empty the caches. Turning a cache off and on does not.
///
/// RM section 3.8.1.
#[test]
fn a_reset_empties_a_cache() {
    let caches: [(u32, u32, Access); 2] = [(ICEN, ICRST, Timed::fetch), (DCEN, DCRST, Timed::read)];
    for (enable, reset, access) in caches {
        let mut flash = Timed::new(LATENCY_3 | enable);
        for (control, wait) in [(0, 1), (reset, 4)] {
            access(&mut flash, FLASH);
            access(&mut flash, FLASH + 16);
            flash.0.control(LATENCY_3 | control);
            flash.0.control(LATENCY_3 | enable);
            assert_eq!(access(&mut flash, FLASH), wait);
        }
    }
}

/// The flash is one, at its own address and at 0.
///
/// RM section 2.4.
#[test]
fn the_flash_at_0_has_the_same_rows() {
    let mut flash = Timed::new(LATENCY_3);
    assert_eq!((flash.fetch(FLASH + 0x100), flash.fetch(0x108)), (4, 1));
}

/// A reset of the chip takes the wait states back, as FLASH_ACR resets to 0.
///
/// RM section 3.8.1.
#[test]
fn a_reset_of_the_chip_clears_the_wait_states() {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    let vectors = [RAM + 0x1000, FLASH + 9].iter().flat_map(|word| word.to_le_bytes());
    // Three times MOVW r6, #1, in a loop.
    let code = [0xF240u16, 0x0601, 0xF240, 0x0601, 0xF240, 0x0601, 0xE7F8];
    let data = vectors.chain(code.iter().flat_map(|half| half.to_le_bytes())).collect();
    mcu.load(&[Segment { addr: FLASH, data }]).unwrap();
    let time = |mcu: &mut Standalone| {
        // Ten rounds, once it has settled.
        (0..8).for_each(|_| mcu.step().unwrap());
        let start = mcu.cycles();
        (0..40).for_each(|_| mcu.step().unwrap());
        mcu.cycles() - start
    };
    let without = time(&mut mcu);
    mcu.write(ACR, Size::Word, 3).unwrap();
    let with = time(&mut mcu);
    mcu.reset(Reset::Software).unwrap();
    let after = time(&mut mcu);
    assert!(with > without, "{with} cycles, and {without} without wait states");
    assert_eq!(after, without);
}

/// A load from the SRAM takes a cycle more right after a store of 1 cycle to
/// it: 4 and not 3 for the pair. After a store with a register offset, or with
/// an instruction between, it takes its 2. The reads of SysTick around each
/// program add 2.
///
/// No document gives the cycle.
#[test]
fn a_load_from_the_sram_waits_after_a_store_to_it() {
    let load = code(thumb_asm!(cpu = "cortex-m4", "str r5, [r0]\n ldr r6, [r0, #16]"));
    let two = code(thumb_asm!(cpu = "cortex-m4", "str r5, [r0]\n str r5, [r0]\n ldr r6, [r0]"));
    let offset = code(thumb_asm!(cpu = "cortex-m4", "str r5, [r0, r2]\n ldr r6, [r0]"));
    let between = code(thumb_asm!(cpu = "cortex-m4", "str r5, [r0]\n nop\n ldr r6, [r0]"));
    check(&load, &[(0, 6), (0x703, 6)]);
    check(&two, &[(0, 7), (0x703, 7)]);
    check(&offset, &[(0, 6), (0x703, 6)]);
    check(&between, &[(0, 6), (0x703, 6)]);
}
