//! CRC tests, on a whole STM32C031. Most have its core sleep while the test
//! reads and writes registers as a debugger would. Those of the timing run a
//! short program and step it.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::{Config, StartUp, device};
use crate::testing::in_u1;

const CRC: u32 = 0x4002_3000;
/// Where the timing programs take their data and the address they read, and
/// where they store what they read.
const PARAMETERS: u32 = 0x2000_0100;
const RESULT: u32 = PARAMETERS + 8;

/// The CRC refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "CRC".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// Sleeps in a WFI loop.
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

/// A C031 running `program`, with the CRC clocked.
fn bench_with(program: &[u8]) -> Bench {
    let config = Config::new(device()).start_up(StartUp::Skip);
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_elf(program, EM_ARM).unwrap()).unwrap();
    // RCC_AHBENR: CRC, and FLASH as after reset. RM0490 rev 6 section 6.4.13.
    mcu.write(0x4002_1038, Size::Word, 1 << 12 | 1 << 8).unwrap();
    Bench { mcu }
}

fn bench() -> Bench {
    bench_with(SLEEP)
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.run_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(CRC + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(CRC + offset, Size::Word)
    }

    /// CRC_DR once the computations are done.
    fn dr(&mut self) -> u32 {
        let next = self.mcu.cycles() + 10;
        self.at(next).read(reg::DR).unwrap()
    }
}

/// The CRC of `data` written to CRC_DR as a word, with CRC_CR at `cr`.
fn crc_of_word(cr: u32, data: u32) -> u32 {
    let mut b = bench();
    b.at(10).set(reg::CR, cr).set(reg::DR, data);
    b.dr()
}

/// Write CRC_DR as `program` does, read the address in the parameters, and
/// store what it reads.
const ONE_WORD: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40023000
        ldr r3, =0x20000100
        ldr r1, [r3]
        ldr r5, [r3, #4]
        str r1, [r0]
        ldr r2, [r5]
        str r2, [r3, #8]
        b .
    "
);

const ONE_HALF: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40023000
        ldr r3, =0x20000100
        ldr r1, [r3]
        ldr r5, [r3, #4]
        strh r1, [r0]
        ldr r2, [r5]
        str r2, [r3, #8]
        b .
    "
);

const ONE_BYTE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40023000
        ldr r3, =0x20000100
        ldr r1, [r3]
        ldr r5, [r3, #4]
        strb r1, [r0]
        ldr r2, [r5]
        str r2, [r3, #8]
        b .
    "
);

const TWO_WORDS: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40023000
        ldr r3, =0x20000100
        ldr r1, [r3]
        ldr r5, [r3, #4]
        str r1, [r0]
        str r1, [r0]
        ldr r2, [r5]
        str r2, [r3, #8]
        b .
    "
);

const THREE_WORDS: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40023000
        ldr r3, =0x20000100
        ldr r1, [r3]
        ldr r5, [r3, #4]
        str r1, [r0]
        str r1, [r0]
        str r1, [r0]
        ldr r2, [r5]
        str r2, [r3, #8]
        b .
    "
);

const FOUR_WORDS: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40023000
        ldr r3, =0x20000100
        ldr r1, [r3]
        ldr r5, [r3, #4]
        str r1, [r0]
        str r1, [r0]
        str r1, [r0]
        str r1, [r0]
        ldr r2, [r5]
        str r2, [r3, #8]
        b .
    "
);

/// Run `program` with it reading `offset` of the CRC after its writes, and
/// give the cycle at which it has stored what it read, and that.
fn run(program: &[u8], offset: u32) -> (u64, u32) {
    let mut b = bench_with(program);
    let w = |b: &mut Bench, addr: u32, value: u32| b.mcu.write(addr, Size::Word, value).unwrap();
    w(&mut b, PARAMETERS, 0x1A2B_3C4D);
    w(&mut b, PARAMETERS + 4, CRC + offset);
    w(&mut b, RESULT, 0xDEAD_BEEF);
    for _ in 0..100 {
        b.mcu.step().unwrap();
        let result = b.mcu.read(RESULT, Size::Word).unwrap();
        if result != 0xDEAD_BEEF {
            return (b.mcu.cycles(), result);
        }
    }
    panic!("the program never stored what it read");
}

/// The cycles that reading CRC_DR after `program`'s writes waits, beyond
/// reading CRC_IDR there.
fn stall(program: &[u8]) -> u64 {
    let (dr, _) = run(program, reg::DR);
    let (idr, _) = run(program, reg::IDR);
    dr - idr
}

/// Each register reads its reset value.
///
/// RM0490 rev 6 sections 15.4.1 to 15.4.5.
#[test]
fn registers_read_their_reset_values() {
    let mut b = bench();
    let resets = [
        (reg::DR, 0xFFFF_FFFF),
        (reg::IDR, 0),
        (reg::CR, 0),
        (reg::INIT, 0xFFFF_FFFF),
        (reg::POL, 0x04C1_1DB7),
    ];
    for (offset, reset) in resets {
        assert_eq!(b.read(offset), Ok(reset), "offset {offset:#x}");
    }
}

/// CRC_IDR keeps what is written to it, and RESET leaves it alone.
///
/// RM0490 rev 6 section 15.4.2: "This register is not affected by CRC resets
/// generated by the RESET bit in the CRC_CR register".
#[test]
fn idr_keeps_its_value_through_reset() {
    let mut b = bench();
    b.set(reg::IDR, 0x1234_5678).set(reg::CR, RESET);
    assert_eq!(b.read(reg::IDR), Ok(0x1234_5678));
}

/// A write to CRC_INIT loads CRC_DR with it.
///
/// RM0490 rev 6 section 15.3.3: "The CRC_DR register is automatically
/// initialized upon CRC_INIT register write access."
#[test]
fn writing_init_loads_dr() {
    let mut b = bench();
    b.set(reg::INIT, 0x1357_9BDF);
    assert_eq!(b.read(reg::INIT), Ok(0x1357_9BDF));
    assert_eq!(b.read(reg::DR), Ok(0x1357_9BDF));
}

/// RESET loads CRC_DR from CRC_INIT, and clears itself.
///
/// RM0490 rev 6 section 15.4.3: RESET sets "the data register to the value
/// stored in the CRC_INIT register. This bit can only be set, it is
/// automatically cleared by hardware."
#[test]
fn reset_loads_dr_from_init_and_clears_itself() {
    let mut b = bench();
    b.set(reg::INIT, 0x2468_ACE0).set(reg::DR, 0x1234_5678);
    let after_data = b.dr();
    assert_ne!(after_data, 0x2468_ACE0, "the data changed the CRC");
    b.set(reg::CR, RESET | REV_IN);
    assert_eq!(b.read(reg::DR), Ok(0x2468_ACE0));
    assert_eq!(b.read(reg::CR), Ok(REV_IN));
}

/// RESET abandons the computations under way.
#[test]
fn reset_abandons_a_computation() {
    let mut b = bench();
    b.at(10).set(reg::INIT, 0x2468_ACE0).set(reg::DR, 0x1234_5678).set(reg::CR, RESET);
    assert_eq!(b.read(reg::DR), Ok(0x2468_ACE0), "no wait");
    assert_eq!(b.dr(), 0x2468_ACE0);
}

/// An 8-bit polynomial 0xCB from 0xFF, fed the byte 0xC1, gives 0x4C.
///
/// AN4187 rev 2 figure 3, whose note 1 says the result "has been verified by
/// the CRC peripheral on STM32F37x products".
#[test]
fn an_8_bit_crc_matches_an4187s_example() {
    let mut b = bench();
    b.at(10).set(reg::CR, 0b10 << 3).set(reg::POL, 0xCB).set(reg::INIT, 0xFF);
    b.mcu.write(CRC, Size::Byte, 0xC1).unwrap();
    assert_eq!(b.dr(), 0x4C);
}

/// A word is computed as its four bytes, most significant first, and a
/// half-word as its two, with a polynomial of any size.
///
/// RM0490 rev 6 section 15.3.3: "CRC computation is done on the whole 32-bit
/// data word or byte by byte depending on the format of the data being
/// written", and "a CRC for 5 bytes can be computed with a word write
/// followed by a byte write".
#[test]
fn a_word_is_computed_as_its_bytes() {
    let fed = |cr: u32, pol: u32, writes: &[(Size, u32)]| {
        let mut b = bench();
        b.at(10).set(reg::CR, cr).set(reg::POL, pol);
        for &(size, value) in writes {
            b.mcu.write(CRC, size, value).unwrap();
            let next = b.mcu.cycles() + 5;
            b.at(next);
        }
        b.dr()
    };
    let bytes = [0x1A, 0x2B, 0x3C, 0x4D].map(|byte| (Size::Byte, byte));
    let halves = [(Size::Half, 0x1A2B), (Size::Half, 0x3C4D)];
    for (cr, pol) in [(0, CRC32), (0b01 << 3, 0x1021), (0b10 << 3, 0xCB)] {
        let word = fed(cr, pol, &[(Size::Word, 0x1A2B_3C4D)]);
        assert_eq!(word, fed(cr, pol, &bytes), "POLYSIZE {cr:#x}");
        assert_eq!(word, fed(cr, pol, &halves), "POLYSIZE {cr:#x}");
        let five = fed(cr, pol, &[(Size::Word, 0x1A2B_3C4D), (Size::Byte, 0x5E)]);
        assert_eq!(
            five,
            fed(cr, pol, &[bytes[0], bytes[1], bytes[2], bytes[3], (Size::Byte, 0x5E)])
        );
    }
}

/// REV_IN reverses the bits of the data by byte, by half-word or by word
/// before the computation: the CRC is that of the reversed data.
///
/// RM0490 rev 6 section 15.3.3: "0x1A2B3C4D input data are used for CRC
/// calculation as: 0x58D43CB2 with bit-reversal done by byte, 0xD458B23C with
/// bit-reversal done by half-word, 0xB23CD458 with bit-reversal done on the
/// full word".
#[test]
fn rev_in_reverses_the_data_by_byte_half_word_or_word() {
    let plain = crc_of_word(0, 0x1A2B_3C4D);
    for (mode, used) in [(0b01, 0x58D4_3CB2), (0b10, 0xD458_B23C), (0b11, 0xB23C_D458)] {
        let reversed = crc_of_word(mode << 5, 0x1A2B_3C4D);
        assert_eq!(reversed, crc_of_word(0, used), "REV_IN {mode:#b}");
        assert_ne!(reversed, plain, "REV_IN {mode:#b}");
    }
    assert_eq!(crc_of_word(0b11 << 5, 0x8000_0000), crc_of_word(0, 1), "the top bit too");
}

/// REV_IN by byte reverses each byte of a half-word, and the one byte of a
/// byte.
///
/// RM0490 rev 6 section 15.3.3.
#[test]
fn rev_in_by_byte_reverses_narrower_data_too() {
    let narrow = |cr: u32, size: Size, data: u32| {
        let mut b = bench();
        b.at(10).set(reg::CR, cr);
        b.mcu.write(CRC, size, data).unwrap();
        b.dr()
    };
    assert_eq!(narrow(0b01 << 5, Size::Half, 0x1A2B), narrow(0, Size::Half, 0x58D4));
    assert_eq!(narrow(0b10 << 5, Size::Half, 0x1A2B), narrow(0, Size::Half, 0xD458));
    assert_eq!(narrow(0b01 << 5, Size::Byte, 0x1A), narrow(0, Size::Byte, 0x58));
}

/// REV_OUT reverses CRC_DR as it is read.
///
/// RM0490 rev 6 section 15.3.3: "0x11223344 output data are converted to
/// 0x22CC4488."
#[test]
fn rev_out_reverses_dr_as_it_is_read() {
    let mut b = bench();
    b.set(reg::INIT, 0x1122_3344).set(reg::CR, REV_OUT);
    assert_eq!(b.read(reg::DR), Ok(0x22CC_4488));
    b.set(reg::CR, 0);
    assert_eq!(b.read(reg::DR), Ok(0x1122_3344));
    let crc = crc_of_word(0, 0x1A2B_3C4D);
    let mut b = bench();
    b.at(10).set(reg::DR, 0x1A2B_3C4D);
    b.dr();
    b.set(reg::CR, REV_OUT);
    assert_eq!(b.read(reg::DR), Ok(crc.reverse_bits()), "without RESET the CRC stays");
}

/// A half-word or byte read of CRC_DR reads its low bits.
///
/// RM0490 rev 6 section 15.4: CRC_DR "can be accessed by words, right-aligned
/// half-words and right-aligned bytes".
#[test]
fn narrow_reads_of_dr_read_its_low_bits() {
    let mut b = bench();
    b.set(reg::INIT, 0x1122_3344);
    assert_eq!(b.mcu.read(CRC, Size::Half), Ok(0x3344));
    assert_eq!(b.mcu.read(CRC, Size::Byte), Ok(0x44));
}

/// A read of CRC_DR right after a store to it waits for the computation. The
/// store takes effect as it ends, and the load reads in its second cycle, one
/// later: so the read waits 3 cycles after a word, 1 after a half-word, and
/// none after a byte.
///
/// RM0490 rev 6 section 15.3.3: "4 AHB clock cycles for 32 bits, 2 AHB clock
/// cycles for 16 bits, 1 AHB clock cycles for 8 bits". DDI0484C table 3-1: a
/// store and a load take 2 cycles each.
#[test]
fn a_read_of_dr_waits_for_the_computation() {
    assert_eq!(stall(ONE_WORD), 3);
    assert_eq!(stall(ONE_HALF), 1);
    assert_eq!(stall(ONE_BYTE), 0);
}

/// The input buffer takes a second word while the first is computed, so the
/// stores do not wait, and its computation follows the first. A read after
/// two words waits until 8 cycles after the first takes effect, 5 more than
/// a read of CRC_IDR, and after three until 12, 7 more.
///
/// RM0490 rev 6 section 15.3.3: "An input buffer allows a second data to be
/// immediately written without waiting for any wait-states due to the
/// previous CRC calculation."
#[test]
fn the_input_buffer_takes_a_second_word() {
    assert_eq!(stall(TWO_WORDS), 5);
    assert_eq!(stall(THREE_WORDS), 7);
}

/// A fourth word written while the third waits in the input buffer waits
/// until the third's computation starts, 8 cycles after the first takes
/// effect: 2 cycles. A read of CRC_DR then waits for the fourth's
/// computation to end, 16 cycles after the first.
///
/// RM0490 rev 6 section 15.3.3: 4 cycles a word, and an input buffer for one.
#[test]
fn a_write_to_a_full_input_buffer_waits() {
    let (three, _) = run(THREE_WORDS, reg::IDR);
    let (four, _) = run(FOUR_WORDS, reg::IDR);
    assert_eq!(four - three, 2 + 2, "the store's 2 cycles and the wait");
    assert_eq!(stall(FOUR_WORDS), 7);
    let (_, read) = run(FOUR_WORDS, reg::DR);
    let mut b = bench();
    b.at(10);
    for _ in 0..4 {
        b.set(reg::DR, 0x1A2B_3C4D);
        let next = b.mcu.cycles() + 4;
        b.at(next);
    }
    assert_eq!(read, b.dr());
}

/// What the program reads after the wait is the CRC of what it wrote.
#[test]
fn the_waiting_read_reads_the_crc() {
    let (_, read) = run(TWO_WORDS, reg::DR);
    let mut b = bench();
    b.at(10).set(reg::DR, 0x1A2B_3C4D).set(reg::DR, 0x1A2B_3C4D);
    assert_eq!(read, b.dr());
}

/// An access from outside the core cannot wait, so a debugger's read of
/// CRC_DR during a computation is a fault, and one after it is not.
#[test]
fn an_access_from_outside_the_core_cannot_wait() {
    let mut b = bench();
    b.at(10).set(reg::DR, 0x1A2B_3C4D);
    assert_eq!(b.read(reg::DR), refused("an access from outside the core that is answered later"));
    let mut b = bench();
    b.at(10).set(reg::DR, 0x1A2B_3C4D).at(14);
    assert!(b.read(reg::DR).is_ok(), "4 cycles later");
}

/// The registers other than CRC_DR take only words, and CRC_DR only
/// right-aligned narrower accesses.
///
/// RM0490 rev 6 section 15.4.
#[test]
fn narrow_accesses_other_than_right_aligned_ones_to_dr_are_refused() {
    let mut b = bench();
    let other = "an access narrower than a word to a CRC register other than CRC_DR";
    assert_eq!(b.mcu.read(CRC + reg::IDR, Size::Half), refused(other));
    assert_eq!(b.mcu.write(CRC + reg::POL, Size::Byte, 7), refused(other));
    let unaligned = "an access to CRC_DR that is not right-aligned";
    assert_eq!(b.mcu.read(CRC + 2, Size::Half), refused(unaligned));
    assert_eq!(b.mcu.write(CRC + 1, Size::Byte, 0), refused(unaligned));
}

/// A reserved bit of CRC_CR is refused.
///
/// RM0490 rev 6 section 15.4.3: bits 31:8 and 2:1 are reserved.
#[test]
fn reserved_bits_of_cr_are_refused() {
    let mut b = bench();
    assert_eq!(b.write(reg::CR, 1 << 1), refused("a reserved bit of CRC_CR"));
    assert_eq!(b.write(reg::CR, 1 << 8), refused("a reserved bit of CRC_CR"));
}

/// A computation with an even polynomial, or with bits of CRC_POL above its
/// size, is refused.
///
/// RM0490 rev 6 section 15.3.3: "Even polynomials are not supported."
/// Section 15.4.5: "If the polynomial size is less than 32 bits, the least
/// significant bits have to be used".
#[test]
fn even_and_oversized_polynomials_are_refused() {
    let mut b = bench();
    b.set(reg::POL, 0x04C1_1DB6);
    assert_eq!(b.write(reg::DR, 0), refused("an even polynomial in CRC_POL"));
    let mut b = bench();
    b.set(reg::POL, 0x1_07).set(reg::CR, 0b10 << 3);
    let above = "bits of CRC_POL above the polynomial's size";
    assert_eq!(b.write(reg::DR, 0), refused(above));
}

/// Changing the polynomial, its size, the input reversal or the initial value
/// while a computation runs is refused. Changing them after it is not, nor is
/// REV_OUT, which acts on reads.
///
/// RM0490 rev 6 section 15.3.3: "the change on-fly of the polynomial value or
/// size can not be performed during a CRC calculation".
#[test]
fn changes_during_a_computation_are_refused() {
    let busy = |b: &mut Bench| {
        b.at(10).set(reg::DR, 0x1A2B_3C4D);
    };
    let mut b = bench();
    busy(&mut b);
    assert_eq!(b.write(reg::POL, 0x07), refused("a write to CRC_POL while a CRC computation runs"));
    let mut b = bench();
    busy(&mut b);
    assert_eq!(b.write(reg::INIT, 0), refused("a write to CRC_INIT while a CRC computation runs"));
    let changes = "a change of POLYSIZE or REV_IN while a CRC computation runs";
    for cr in [0b01 << 3, 0b01 << 5] {
        let mut b = bench();
        busy(&mut b);
        assert_eq!(b.write(reg::CR, cr), refused(changes), "CR {cr:#x}");
    }
    let mut b = bench();
    b.set(reg::POL, 0x1021).set(reg::CR, 0b01 << 3 | 0b01 << 5);
    busy(&mut b);
    assert_eq!(b.write(reg::CR, 0b01 << 3 | 0b01 << 5 | REV_OUT), Ok(()), "the same sizes");
    let mut b = bench();
    b.at(10).set(reg::DR, 0x1A2B_3C4D).at(14);
    assert_eq!(b.write(reg::POL, 0x07), Ok(()));
    assert_eq!(b.write(reg::CR, 0b11 << 3 | 0b01 << 5), Ok(()));
    assert_eq!(b.write(reg::INIT, 0), Ok(()));
}

/// What neither RM0490 nor AN4187 describes is refused: input reversal in
/// units wider than the data, and REV_OUT with a polynomial narrower than 32
/// bits.
#[test]
fn unsettled_reversals_are_refused() {
    let mut b = bench();
    b.set(reg::CR, 0b10 << 5);
    let wider = "a write to CRC_DR narrower than the unit of REV_IN's bit reversal";
    assert_eq!(b.mcu.write(CRC, Size::Byte, 0x1A), refused(wider));
    let mut b = bench();
    b.set(reg::CR, REV_OUT | 0b01 << 3);
    let out = "REV_OUT with a polynomial narrower than 32 bits";
    assert_eq!(b.read(reg::DR), refused(out));
}
