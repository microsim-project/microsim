//! The RP2350's random numbers and its SHA-256, which the boot ROM makes a
//! random number for each boot from.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::sim::Sim;
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size::{self, Byte, Half, Word};
use microsim_rp::rp2350::{Standalone, Stop};

use crate::rp2350::{CLR, SET, asm, config, unmodelled, with, x};

const RESETS: u32 = 0x4002_0000;
const DMA_BIT: u32 = 1 << 2;
const SHA256_BIT: u32 = 1 << 17;
const TRNG_BIT: u32 = 1 << 25;

const SRAM: u32 = 0x2000_1000;
const CH0_READ_ADDR: u32 = 0x5000_0000;

const TRNG: u32 = 0x400F_0000;
const RNG_IMR: u32 = TRNG + 0x100;
const RNG_ISR: u32 = TRNG + 0x104;
const RNG_ICR: u32 = TRNG + 0x108;
const TRNG_CONFIG: u32 = TRNG + 0x10C;
const TRNG_VALID: u32 = TRNG + 0x110;
const EHR_DATA0: u32 = TRNG + 0x114;
const EHR_DATA5: u32 = TRNG + 0x128;
const RND_SOURCE_ENABLE: u32 = TRNG + 0x12C;
const SAMPLE_CNT1: u32 = TRNG + 0x130;
const TRNG_DEBUG_CONTROL: u32 = TRNG + 0x138;
const TRNG_SW_RESET: u32 = TRNG + 0x140;
const TRNG_BUSY: u32 = TRNG + 0x1B8;
const RST_BITS_COUNTER: u32 = TRNG + 0x1BC;

const CSR: u32 = 0x400F_8000;
const WDATA: u32 = CSR + 0x04;
const SUM0: u32 = CSR + 0x08;
const BSWAP: u32 = 1 << 12;
const SUM_VLD: u32 = 1 << 2;
const WDATA_RDY: u32 = 1 << 1;
const START: u32 = 1 << 0;

/// The digest of "abc", from FIPS 180-2 appendix B.1.
const ABC: [u32; 8] = [
    0xBA78_16BF,
    0x8F01_CFEA,
    0x4141_40DE,
    0x5DAE_2223,
    0xB003_61A3,
    0x9617_7A9C,
    0xB410_FF61,
    0xF200_15AD,
];

const LOOP: &[u8] = asm!("1: addi a0, a0, 1\nj 1b");

/// "abc" with its padding, as section 12.13.1 has it.
fn abc() -> [u8; 64] {
    let mut block = [0; 64];
    block[..4].copy_from_slice(b"abc\x80");
    block[63] = 24;
    block
}

/// The chip in a loop, with the TRNG and the SHA-256 out of reset.
fn chip() -> Standalone {
    let mut mcu = with(LOOP);
    mcu.write(RESETS + CLR, Word, SHA256_BIT | TRNG_BIT).unwrap();
    mcu
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

/// Have `cycles` of `clk_sys` pass.
fn wait(mcu: &mut Standalone, cycles: u64) {
    let until = mcu.cycles() + cycles;
    while mcu.cycles() < until {
        mcu.step().unwrap();
    }
}

fn sum(mcu: &mut Standalone) -> [u32; 8] {
    [0, 1, 2, 3, 4, 5, 6, 7].map(|word| read(mcu, SUM0 + 4 * word))
}

/// Write `block` to WDATA in parts of `size`.
fn block_write(mcu: &mut Standalone, block: &[u8; 64], size: Size) {
    let bytes = match size {
        Byte => 1,
        Half => 2,
        Word => 4,
    };
    for part in block.chunks(bytes) {
        let value = part.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte));
        mcu.write(WDATA, size, value).unwrap();
    }
}

/// Have the TRNG take raw samples, one every `period` cycles.
fn sample(mcu: &mut Standalone, period: u32) {
    write(mcu, SAMPLE_CNT1, period);
    write(mcu, TRNG_DEBUG_CONTROL, 0xFFFF_FFFF);
    write(mcu, RND_SOURCE_ENABLE, 1);
}

fn number(mcu: &mut Standalone) -> [u32; 6] {
    [0, 1, 2, 3, 4, 5].map(|word| read(mcu, EHR_DATA0 + 4 * word))
}

/// Section 12.13: the five steps to compute a digest. Table 1390: BSWAP is set
/// after reset, so that the bytes of a buffer are in the message's order.
#[test]
fn the_sha_256_digests_a_message() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, CSR), 0x1206);
    write(&mut mcu, CSR + SET, START);
    block_write(&mut mcu, &abc(), Word);
    wait(&mut mcu, 60);
    assert_eq!(read(&mut mcu, CSR), 0x1206);
    assert_eq!(sum(&mut mcu), ABC);
}

/// The message of FIPS 180-2 appendix B.2, which takes two blocks, and its
/// digest.
fn two_blocks() -> ([u8; 128], [u32; 8]) {
    let mut message = [0; 128];
    message[..56].copy_from_slice(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq");
    message[56] = 0x80;
    message[126..].copy_from_slice(&448_u16.to_be_bytes());
    let digest = [
        0x248D_6A61,
        0xD206_38B8,
        0xE5C0_2693,
        0x0C3E_6039,
        0xA33C_E459,
        0x64FF_2167,
        0xF6EC_EDD4,
        0x19DB_06C1,
    ];
    (message, digest)
}

#[test]
fn a_digest_goes_on_over_blocks() {
    let (message, digest) = two_blocks();
    let mut mcu = chip();
    write(&mut mcu, CSR, BSWAP | START);
    for block in message.as_chunks().0 {
        block_write(&mut mcu, block, Word);
        wait(&mut mcu, 60);
    }
    assert_eq!(sum(&mut mcu), digest);
}

/// Have DMA channel 0 write `count` transfers of `size` to WDATA, paced by
/// DREQ_SHA256, number 54 of table 1254.
fn dma(mcu: &mut Standalone, count: u32, size: u32) {
    write(mcu, RESETS + CLR, DMA_BIT);
    write(mcu, CH0_READ_ADDR, SRAM);
    write(mcu, CH0_READ_ADDR + 0x4, WDATA);
    write(mcu, CH0_READ_ADDR + 0x8, count);
    write(mcu, CH0_READ_ADDR + 0xC, 54 << 17 | 1 << 4 | size << 2 | 1);
}

/// Table 1390: DMA_SIZE is to "Configure DREQ logic for the correct DMA data
/// size". Section 12.13.2: the DREQ holds the DMA off while the core digests,
/// so that it writes a message of more than one block without the processor.
#[test]
fn the_dma_writes_a_message_of_two_blocks() {
    let (message, digest) = two_blocks();
    for size in 0..3 {
        let mut mcu = chip();
        write(&mut mcu, CSR, BSWAP | size << 8 | START);
        for (&word, addr) in message.as_chunks().0.iter().zip((SRAM..).step_by(4)) {
            write(&mut mcu, addr, u32::from_le_bytes(word));
        }
        dma(&mut mcu, 128 >> size, size);
        wait(&mut mcu, 600);
        assert_eq!(read(&mut mcu, CH0_READ_ADDR), SRAM + 128, "{size}");
        assert_eq!(sum(&mut mcu), digest, "{size}");
    }
}

/// The requests are for a whole block, so a processor's write would take the
/// place of one of the DMA's.
#[test]
fn a_cores_write_while_the_dma_writes_the_message_is_a_fault() {
    let mut mcu = with(asm!("lui a0, 0x400f8\n1: sw zero, 4(a0)\nj 1b"));
    write(&mut mcu, RESETS + CLR, SHA256_BIT);
    write(&mut mcu, CSR + SET, START);
    dma(&mut mcu, 1000, 2);
    let refused = (0..20).find_map(|_| mcu.step().err()).unwrap();
    let what = "a core's write to WDATA while the DMA serves it";
    assert_eq!(unmodelled(Err::<(), _>(refused)), ("SHA256".into(), what));
}

/// Table 1390 has values for 8, 16 and 32 bits.
#[test]
fn the_reserved_dma_size_is_a_fault() {
    let mut mcu = chip();
    let refused = unmodelled(mcu.write(CSR, Word, 3 << 8));
    assert_eq!(refused, ("SHA256".into(), "the reserved DMA_SIZE of the SHA-256"));
}

/// Section 12.13.3: "WDATA supports 8-bit, 16-bit and 32-bit writes."
#[test]
fn a_message_can_be_written_in_bytes_and_halfwords() {
    for size in [Byte, Half] {
        let mut mcu = chip();
        write(&mut mcu, CSR + SET, START);
        block_write(&mut mcu, &abc(), size);
        wait(&mut mcu, 60);
        assert_eq!(sum(&mut mcu), ABC, "{size:?}");
    }
}

/// Table 1390: BSWAP is for "byte swapping of 32-bit values at the point they
/// are committed to the SHA message scheduler".
#[test]
fn without_bswap_the_words_are_big_endian() {
    let mut mcu = chip();
    write(&mut mcu, CSR, START);
    for &word in abc().as_chunks().0 {
        write(&mut mcu, WDATA, u32::from_be_bytes(word));
    }
    wait(&mut mcu, 60);
    assert_eq!(sum(&mut mcu), ABC);
}

/// Section 12.13.3: "taking the shift register level from less than to greater
/// than 32 bits in a single write will silently drop data".
#[test]
fn writes_that_overfill_a_word_are_a_fault() {
    let mut mcu = chip();
    write(&mut mcu, CSR + SET, START);
    mcu.write(WDATA, Byte, 0x61).unwrap();
    let what = "writes to WDATA of widths that do not make a word";
    assert_eq!(unmodelled(mcu.write(WDATA, Word, 0)), ("SHA256".into(), what));
}

/// Table 1390: WDATA_RDY "will go low for 57 cycles whilst the core completes
/// its digest". SUM_VLD "Goes low when WDATA is first written, then returns
/// high once 16 words have been written and the digest" is complete.
#[test]
fn a_digest_takes_57_cycles() {
    let mut mcu = chip();
    write(&mut mcu, CSR + SET, START);
    write(&mut mcu, WDATA, 0);
    assert_eq!(read(&mut mcu, CSR) & (WDATA_RDY | SUM_VLD), WDATA_RDY);
    for _ in 1..16 {
        write(&mut mcu, WDATA, 0);
    }
    let start = mcu.cycles();
    while read(&mut mcu, CSR) & (WDATA_RDY | SUM_VLD) == 0 {
        mcu.step().unwrap();
    }
    assert!((57..=59).contains(&(mcu.cycles() - start)), "{}", mcu.cycles() - start);
    assert_eq!(read(&mut mcu, CSR) & (WDATA_RDY | SUM_VLD), WDATA_RDY | SUM_VLD);
}

/// Section 12.13.2: "you must not write to WDATA during this time".
#[test]
fn a_write_before_the_core_is_ready_is_a_fault() {
    let mut mcu = chip();
    write(&mut mcu, CSR + SET, START);
    block_write(&mut mcu, &abc(), Word);
    let refused = unmodelled(mcu.write(WDATA, Word, 0));
    assert_eq!(refused, ("SHA256".into(), "a write to WDATA while WDATA_RDY is 0"));
}

/// Table 1390: START has "The SUMx registers [...] initialised to the proper
/// values", and "immediately forces WDATA_RDY and SUM_VLD high".
#[test]
fn start_ends_a_digest() {
    let mut mcu = chip();
    assert_eq!(sum(&mut mcu), [0; 8]);
    write(&mut mcu, CSR + SET, START);
    block_write(&mut mcu, &abc(), Word);
    write(&mut mcu, CSR + SET, START);
    assert_eq!(read(&mut mcu, CSR), 0x1206);
    assert_eq!(read(&mut mcu, SUM0), 0x6A09_E667);
    wait(&mut mcu, 60);
    assert_eq!(read(&mut mcu, SUM0), 0x6A09_E667);
}

/// Section 12.12.4.1: before the digest is complete "we get the previous
/// block's digest".
#[test]
fn the_sum_is_the_one_before_until_the_digest_is_complete() {
    let mut mcu = chip();
    write(&mut mcu, CSR + SET, START);
    block_write(&mut mcu, &abc(), Word);
    assert_eq!(read(&mut mcu, SUM0), 0x6A09_E667);
}

/// Tables 1373 to 1386.
#[test]
fn the_trng_is_off_after_reset() {
    let mut mcu = chip();
    let expected =
        [(RNG_IMR, 0xF), (RNG_ISR, 0), (SAMPLE_CNT1, 0xFFFF), (TRNG_BUSY, 0), (TRNG_VALID, 0)];
    for (register, value) in expected {
        assert_eq!(read(&mut mcu, register), value, "{register:#x}");
    }
    assert_eq!(number(&mut mcu), [0; 6]);
}

/// Section 12.12.4.1: with SAMPLE_CNT1 at 0 the TRNG samples "one ROSC bit into
/// EHR every cycle", and has a number of 192. Table 1374: EHR_VALID is 1 when
/// "192 bits have been collected".
#[test]
fn a_number_takes_192_samples() {
    for (period, cycles) in [(0, 192), (20, 20 * 192)] {
        let mut mcu = chip();
        sample(&mut mcu, period);
        let start = mcu.cycles();
        assert_eq!((read(&mut mcu, TRNG_BUSY), read(&mut mcu, RNG_ISR)), (1, 0));
        // Section 12.12.3: they "read 0 until successful generation".
        assert_eq!(number(&mut mcu), [0; 6]);
        while read(&mut mcu, TRNG_BUSY) == 1 {
            mcu.step().unwrap();
        }
        assert!((cycles..=cycles + 2).contains(&(mcu.cycles() - start)), "{period}");
        assert_eq!((read(&mut mcu, RNG_ISR), read(&mut mcu, TRNG_VALID)), (1, 1));
        assert!(number(&mut mcu).iter().all(|&word| word != 0));
    }
}

/// Section 12.12.3: "read the last result register, EHR_DATA[5] to clear all of
/// the result registers". Section 12.12.4.1: the TRNG is then "sampling again,
/// having started after we read the last EHR word".
#[test]
fn the_read_of_the_last_word_starts_the_next_number() {
    let mut mcu = chip();
    sample(&mut mcu, 0);
    wait(&mut mcu, 200);
    let first = read(&mut mcu, EHR_DATA0);
    assert_eq!(read(&mut mcu, EHR_DATA0), first);
    read(&mut mcu, EHR_DATA5);
    assert_eq!((read(&mut mcu, EHR_DATA0), read(&mut mcu, TRNG_BUSY)), (0, 1));
    // Table 1375: the flag is for software to clear.
    assert_eq!(read(&mut mcu, RNG_ISR), 1);
    write(&mut mcu, RNG_ICR, 1);
    assert_eq!(read(&mut mcu, RNG_ISR), 0);
    wait(&mut mcu, 200);
    assert_ne!(read(&mut mcu, EHR_DATA0), first);
}

/// Table 1379: with RND_SRC_EN at 0 the "entropy source is disabled". Table
/// 1386: RST_BITS_COUNTER resets "the bits counter and RNG valid registers",
/// for which the source "must be unset".
#[test]
fn a_source_that_is_disabled_takes_no_samples() {
    let mut mcu = chip();
    sample(&mut mcu, 0);
    wait(&mut mcu, 100);
    write(&mut mcu, RND_SOURCE_ENABLE, 0);
    wait(&mut mcu, 200);
    assert_eq!((read(&mut mcu, TRNG_VALID), read(&mut mcu, TRNG_BUSY)), (0, 0));
    write(&mut mcu, RND_SOURCE_ENABLE, 1);
    wait(&mut mcu, 100);
    assert_eq!(read(&mut mcu, TRNG_VALID), 1);
    write(&mut mcu, RST_BITS_COUNTER, 1);
    assert_eq!(read(&mut mcu, TRNG_VALID), 1);
    write(&mut mcu, RND_SOURCE_ENABLE, 0);
    write(&mut mcu, RST_BITS_COUNTER, 1);
    assert_eq!(read(&mut mcu, TRNG_VALID), 0);
}

/// Table 1383: "Writing 1 to this register causes an internal RNG reset."
#[test]
fn the_trngs_own_reset_stops_it() {
    let mut mcu = chip();
    sample(&mut mcu, 0);
    write(&mut mcu, TRNG_CONFIG, 0xFFFF_FFFF);
    assert_eq!(read(&mut mcu, TRNG_CONFIG), 3);
    write(&mut mcu, TRNG_SW_RESET, 1);
    for (register, value) in
        [(TRNG_SW_RESET, 0), (TRNG_CONFIG, 0), (RND_SOURCE_ENABLE, 0), (SAMPLE_CNT1, 0xFFFF)]
    {
        assert_eq!(read(&mut mcu, register), value, "{register:#x}");
    }
}

/// The numbers are random to the firmware, but a run can be repeated.
#[test]
fn the_numbers_follow_from_the_seed() {
    let number = |seed| {
        let sim = Sim::with_seed(seed);
        let mut mcu = Standalone::within(sim, config(), |_, _, chip| chip).unwrap();
        mcu.load(&elf_parse(LOOP, EM_RISCV).unwrap()).unwrap();
        write(&mut mcu, RESETS + CLR, TRNG_BIT);
        sample(&mut mcu, 0);
        wait(&mut mcu, 200);
        number(&mut mcu)
    };
    assert_eq!(number(1), number(1));
    assert_ne!(number(1), number(2));
}

#[test]
fn the_trngs_checks_and_interrupt_are_faults() {
    let mut mcu = chip();
    let checked = unmodelled(mcu.write(RND_SOURCE_ENABLE, Word, 1));
    assert_eq!(checked, ("TRNG".into(), "a random number with the entropy checks"));
    let mut mcu = chip();
    let unmasked = unmodelled(mcu.write(RNG_IMR, Word, 0xE));
    assert_eq!(unmasked, ("TRNG".into(), "the interrupt of the TRNG"));
}

/// Section 12.12.4.1 has the boot ROM hash 25 blocks of samples, each number
/// with the two registers after it. The SHA-256 is ready for each block by the
/// time the TRNG has the next number.
#[test]
fn a_program_streams_numbers_into_the_sha_256() {
    let mut mcu = with(asm!(
        "
        lui a0, 0x400f0
        lui a1, 0x400f8
        lui a2, 0x40023
        li a3, 0x02020000
        sw a3, 0(a2)
        li a3, 0x1207
        sw a3, 0(a1)
        sw zero, 0x130(a0)
        li a3, 0xff
        sw a3, 0x138(a0)
        sw a3, 0x12c(a0)
        li s0, 50
    1:
        sw a3, 0x108(a0)
    2:
        lw a4, 0x1b8(a0)
        bnez a4, 2b
        addi a5, a0, 0x114
        li a4, 8
    3:
        lw t0, 0(a5)
        sw t0, 4(a1)
        addi a5, a5, 4
        addi a4, a4, -1
        bnez a4, 3b
        lw t0, 8(a1)
        sw t0, 0x10c(a0)
        addi s0, s0, -1
        bnez s0, 1b
    4:
        lw a4, 0(a1)
        andi a4, a4, 4
        beqz a4, 4b
        lw s1, 8(a1)
        j .
        "
    ));
    assert_eq!(mcu.run(20_000), Ok(Stop::Halted));
    assert_ne!(x(&mcu, 9), 0);
    assert_eq!(x(&mcu, 8), 0);
}
