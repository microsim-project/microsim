//! The CRC engine of the LPC55S69 against the user manual, UM11126 rev 2.8
//! chapter 45.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;

use crate::bench::{Bench, SYSCON};
use crate::dma::{CFGVALID, DMA0, ENABLESET, FROM, SRCINC, SWTRIG, WORDS, transfers, xfercfg};

const PRESETCTRLSET0: u32 = SYSCON + 0x120;
const PRESETCTRLCLR0: u32 = SYSCON + 0x140;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const CRC_BIT: u32 = 1 << 21;

const CRC: u32 = 0x4009_5000;
const MODE: u32 = CRC;
const SEED: u32 = CRC + 4;
const SUM: u32 = CRC + 8;
const WR_DATA: u32 = CRC + 8;

/// MODE (table 864).
const CRC_CCITT: u32 = 0;
const CRC_32: u32 = 2;
const BIT_RVS_WR: u32 = 1 << 2;
const CMPL_WR: u32 = 1 << 3;
const BIT_RVS_SUM: u32 = 1 << 4;
const CMPL_SUM: u32 = 1 << 5;

/// What the check values of the common CRCs are of.
const CHECK: &[u8] = b"123456789";

fn crc() -> Bench {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, CRC_BIT);
    b
}

impl Bench {
    /// Write `bytes` to WR_DATA by `width`, and what is left by bytes.
    fn sum_add(&mut self, bytes: &[u8], width: Size) {
        let chunks = bytes.chunks_exact(width.bytes() as usize);
        let rest = chunks.remainder();
        let mut write = |bytes: &[u8], size| {
            let value = bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte));
            self.0.write(WR_DATA, size, value).unwrap();
            // Nothing outside the core can wait for the engine.
            self.wait(Time::from_us(1)).unwrap();
        };
        chunks.for_each(|chunk| write(chunk, width));
        rest.iter().for_each(|&byte| write(&[byte], Size::Byte));
    }

    fn sum(&mut self, mode: u32, seed: u32, bytes: &[u8]) -> u32 {
        self.write(MODE, mode);
        self.write(SEED, seed);
        self.sum_add(bytes, Size::Byte);
        self.read(SUM)
    }
}

/// Table 863.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = crc();
    assert_eq!([MODE, SEED, SUM].map(|register| b.read(register)), [0, 0xFFFF, 0xFFFF]);
}

/// Sections 45.7.1 to 45.7.3 have the settings of three standards, whose check
/// values these are: CRC-16/CCITT-FALSE, CRC-16/ARC and CRC-32. Any size of a
/// write gives the same (table 867), with the lowest byte first.
#[test]
fn the_standards_of_the_manual_give_their_check_values() {
    let standards =
        [(0x00, 0xFFFF, 0x29B1), (0x15, 0x0000, 0xBB3D), (0x36, 0xFFFF_FFFF, 0xCBF4_3926)];
    for (mode, seed, sum) in standards {
        for width in [Size::Byte, Size::Half, Size::Word] {
            let mut b = crc();
            b.write(MODE, mode);
            b.write(SEED, seed);
            b.sum_add(CHECK, width);
            assert_eq!(b.read(SUM), sum, "{mode:#x} {width:?}");
            assert_eq!([b.read(MODE), b.read(SEED)], [mode, seed]);
        }
    }
}

/// Table 864: the bits of MODE for the data. 1X is the CRC-32.
#[test]
fn mode_reverses_and_complements_the_data() {
    let mut b = crc();
    let plain = b.sum(CRC_CCITT, 0, &[0x35, 0x80]);
    for (mode, bytes) in
        [(BIT_RVS_WR, [0xAC, 0x01]), (CMPL_WR, [0xCA, 0x7F]), (BIT_RVS_WR | CMPL_WR, [0x53, 0xFE])]
    {
        assert_eq!(b.sum(mode, 0, &bytes), plain, "{mode:#x}");
    }
    assert_eq!(b.sum(CRC_32 | 1, 0, CHECK), b.sum(CRC_32, 0, CHECK));
}

/// Table 864: BIT_RVS_SUM and CMPL_SUM change what SUM reads as, of a CRC of 16
/// bits those.
#[test]
fn mode_reverses_and_complements_the_sum() {
    let mut b = crc();
    b.sum(CRC_CCITT, 0xFFFF, CHECK);
    for (mode, sum) in
        [(BIT_RVS_SUM, 0x8D94), (CMPL_SUM, 0xD64E), (BIT_RVS_SUM | CMPL_SUM, 0x726B), (0, 0x29B1)]
    {
        b.write(MODE, mode);
        assert_eq!(b.read(SUM), sum, "{mode:#x}");
    }
}

/// `CRC_GetConfig` of `fsl_crc.c` reads the plain sum, for a seed to go on from
/// with the same settings. By table 865 a seed has "a selected bit order and
/// 1's complement pre-processes", with which it would not.
#[test]
fn the_plain_sum_is_a_seed_to_go_on_from() {
    let mut b = crc();
    let mode = CRC_32 | BIT_RVS_WR | BIT_RVS_SUM | CMPL_SUM;
    b.sum(mode, 0xFFFF_FFFF, &CHECK[..5]);
    b.write(MODE, mode & !(BIT_RVS_SUM | CMPL_SUM));
    let seed = b.read(SUM);
    assert_eq!(b.sum(CRC_CCITT, 0, CHECK), 0x31C3);
    assert_eq!(b.sum(mode, seed, &CHECK[5..]), 0xCBF4_3926);
}

/// Section 45.2: an "8-bit write: 1-cycle operation" and a "32-bit write:
/// 4-cycle operation", and section 45.6.3 has the read of SUM wait for the end.
/// That a write waits for the one before it is an assumption, which gives the
/// same sum of cycles.
#[test]
fn a_read_of_the_sum_waits_for_the_calculation() {
    // It times each sequence with SysTick, into the words from 0x20002000 on.
    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 62, 4, 0
            .macro start
            isb
            ldr r5, [r4]
            .endm
            .macro stop
            ldr r7, [r0, #8]
            ldr r6, [r4]
            sub r5, r5, r6
            str r5, [r3], #4
            .endm
            .thumb_func
        main:
            ldr r0, =0x40000220
            mov r1, #0x200000
            str r1, [r0]
            ldr r0, =0x40095000
            ldr r3, =0x20002000
            ldr r4, =0xE000E010
            ldr r1, =0xFFFFFF
            str r1, [r4, #4]
            str r1, [r4, #8]
            mov r1, #5
            str r1, [r4], #8
            start
            strb r1, [r0, #8]
            stop
            start
            strh r1, [r0, #8]
            stop
            start
            str r1, [r0, #8]
            stop
            start
            str r1, [r0, #8]
            str r1, [r0, #8]
            stop
            start
            str r1, [r0, #8]
            nop
            nop
            stop
            b .
        "
    ));
    b.wait(Time::from_us(50)).unwrap();
    let [byte, half, word, words, nops] = [0, 1, 2, 3, 4].map(|n| b.read(FROM + 4 * n));
    assert_eq!([half, word, words, nops].map(|cycles| cycles - byte), [1, 3, 7, 3]);
}

/// "The read request to this register is automatically delayed", but what is
/// outside the core cannot wait.
#[test]
fn an_access_from_outside_the_core_cannot_wait() {
    let mut b = crc();
    b.write(WR_DATA, 0);
    let refused = b.0.read(SUM, Size::Word).unwrap_err().to_string();
    assert!(refused.contains("while the CRC engine calculates"), "{refused}");
    // It takes four clocks of 83 ns.
    b.wait(Time::from_ns(340)).unwrap();
    b.read(SUM);
}

/// "A write access to this register will overrule the current CRC calculation"
/// (table 865).
#[test]
fn a_seed_ends_a_calculation() {
    let mut b = crc();
    b.write(WR_DATA, 0x1234_5678);
    b.write(SEED, 0x4321);
    assert_eq!(b.read(SUM), 0x4321);
}

/// Section 21.3 has the memory to memory transfers of the DMA.
#[test]
fn a_dma_can_write_the_data() {
    let mut b = crc();
    b.dma_on();
    b.write(FROM, u32::from_le_bytes(*b"1234"));
    b.write(FROM + 4, u32::from_le_bytes(*b"5678"));
    b.descriptor_set(0, FROM + 4, WR_DATA, 0);
    b.write(DMA0 + ENABLESET, 1);
    let control = CFGVALID | SWTRIG | WORDS | SRCINC | transfers(2);
    b.write(DMA0 + xfercfg(0), control);
    b.wait(Time::from_us(10)).unwrap();
    b.sum_add(b"9", Size::Byte);
    assert_eq!(b.read(SUM), 0x29B1);
}

#[test]
fn a_reset_resets_the_crc_engine() {
    let mut b = crc();
    b.sum(CRC_32, 5, CHECK);
    b.write(PRESETCTRLSET0, CRC_BIT);
    b.write(PRESETCTRLCLR0, CRC_BIT);
    assert_eq!([MODE, SEED, SUM].map(|register| b.read(register)), [0, 0xFFFF, 0xFFFF]);
}

#[test]
fn what_the_crc_engine_has_no_model_for_is_a_fault() {
    let mut b = crc();
    assert!(b.refusal(MODE, 1 << 6).contains("a reserved bit"));
    let narrow = b.0.write(SEED, Size::Byte, 0).unwrap_err().to_string();
    assert!(narrow.contains("less than a word"), "{narrow}");
    let mut b = crc();
    b.write(WR_DATA, 0);
    b.write(MODE, BIT_RVS_SUM | CMPL_SUM);
    assert!(b.refusal(MODE, BIT_RVS_WR).contains("while it calculates"));
}
