//! CRC tests against the PY32F030 Reference Manual V1.6 ("RM").

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::crc::{RESET, reg};

use crate::testing::{Bench, RCC_AHBENR};

const CRC: u32 = 0x4002_3000;
/// RCC_AHBENR's CRCEN: RM section 8.6.14.
const CRCEN: u32 = 1 << 12;

fn bench() -> Bench {
    Bench::new(CRC).enable(RCC_AHBENR, CRCEN)
}

/// The CRC of `words`, each written once the one before is computed.
fn crc_of(words: &[u32]) -> u32 {
    let mut b = bench();
    for (n, &word) in (1..).zip(words) {
        b.at(10 * n).set(reg::DR, word);
    }
    let end = 10 * (words.len() as u64 + 1);
    b.at(end).read(reg::DR)
}

/// RM section 13.2: "CRC-32 (Ethernet) polynomial: 0x4C11DB7". Section 13.4.1:
/// CRC_DR is 0xFFFF_FFFF after reset. The values are those of the CRC that
/// catalogues call CRC-32/MPEG-2.
#[test]
fn the_crc_is_of_the_ethernet_polynomial_from_all_ones() {
    assert_eq!(crc_of(&[]), 0xFFFF_FFFF);
    assert_eq!(crc_of(&[0x1234_5678]), 0xDF8A_8A2B);
    assert_eq!(crc_of(&[0]), 0xC704_DD7B);
    assert_eq!(crc_of(&[0x1234_5678, 0x9ABC_DEF0]), 0x7D24_A31B);
}

/// RM section 13.3.1: RESET sets CRC_DR to 0xFFFF_FFFF and "does not affect the
/// data in register CRC_IDR". Section 13.4.3: it is "automatically cleared by
/// hardware".
#[test]
fn reset_clears_the_crc_and_not_idr() {
    let mut b = bench();
    b.at(10).set(reg::IDR, 0xA5).set(reg::DR, 1).set(reg::CR, RESET);
    assert_eq!(b.read(reg::DR), 0xFFFF_FFFF);
    assert_eq!(b.read(reg::CR), 0);
    assert_eq!(b.read(reg::IDR), 0xA5);
}

/// Writes CRC_DR, reads the address that is at 0x2000_0000, and stores what it
/// reads at 0x2000_0004.
const ONE_WORD: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40023000 @ CRC_DR
        ldr r1, =0x12345678
        ldr r5, =0x20000000
        ldr r5, [r5]
        str r1, [r0]
        ldr r2, [r5]
        ldr r3, =0x20000004
        str r2, [r3]
        b .
    "
);

const TWO_WORDS: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40023000 @ CRC_DR
        ldr r1, =0x12345678
        ldr r5, =0x20000000
        ldr r5, [r5]
        str r1, [r0]
        str r1, [r0]
        ldr r2, [r5]
        ldr r3, =0x20000004
        str r2, [r3]
        b .
    "
);

/// Run `program`, which reads the CRC's register at `offset` after its writes:
/// the cycle at which it has stored what it read, and that.
fn run(program: &[u8], offset: u32) -> (u64, u32) {
    let mut b = bench();
    b.mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    b.mcu.write(0x2000_0000, Size::Word, CRC + offset).unwrap();
    b.mcu.write(0x2000_0004, Size::Word, 0xDEAD_BEEF).unwrap();
    for _ in 0..50 {
        b.mcu.step().unwrap();
        let read = b.mcu.read(0x2000_0004, Size::Word).unwrap();
        if read != 0xDEAD_BEEF {
            return (b.mcu.cycles(), read);
        }
    }
    panic!("the program never stored what it read");
}

/// RM section 13.2: "4 AHB clocks for 32bits data". Section 13.3.1: "While the
/// CRC is being calculated, writes are blocked until the end". A store takes 2
/// cycles and takes effect as it ends, and a load reads one cycle later. So a
/// second store waits 2 cycles, and a load of CRC_DR 3. CRC_IDR does not wait.
#[test]
fn a_computation_takes_4_cycles_and_the_core_waits_for_it() {
    let (dr, value) = run(ONE_WORD, reg::DR);
    let (idr, _) = run(ONE_WORD, reg::IDR);
    assert_eq!((dr - idr, value), (3, 0xDF8A_8A2B));
    let (two, _) = run(TWO_WORDS, reg::IDR);
    assert_eq!(two - idr, 2 + 2, "the store's 2 cycles and the wait");
    assert_eq!(run(TWO_WORDS, reg::DR).0 - two, 3);
}

/// Nothing outside the core can wait for a computation.
#[test]
fn a_debugger_cannot_read_dr_during_a_computation() {
    let mut b = bench();
    b.at(10).set(reg::DR, 1);
    assert!(b.at(13).unreadable(reg::DR).contains("from outside the core"));
}

/// RM section 13.2: "Support 32-bit data input". Sections 13.4.2 and 13.4.3:
/// CRC_IDR has 8 bits and CRC_CR one. Section 8.6.14: CRCEN clocks the unit.
#[test]
fn what_the_unit_does_not_take_is_refused() {
    let mut b = bench();
    assert!(b.mcu.write(CRC, Size::Byte, 1).is_err());
    assert!(b.mcu.read(CRC, Size::Half).is_err());
    assert!(b.refused(reg::IDR, 0x100).contains("CRC_IDR"));
    assert!(b.refused(reg::CR, 2).contains("CRC_CR"));
    // CRC_INIT and CRC_POL, which the STM32C0 has.
    assert!(b.unreadable(0x10).contains("CRC"));
    assert!(b.refused(0x14, 0).contains("CRC"));
    assert!(Bench::new(CRC).unreadable(reg::DR).contains("its clock disabled in RCC"));
}

/// PY32L090 Reference Manual (Chinese) V0.2 sections 11.4.3 to 11.4.5: POLYSIZE
/// at 01 is for a polynomial of 16 bits, which CRC_POL has, and CRC_INIT has
/// what RESET loads. A byte is a whole item. The value is that of the CRC that
/// catalogues call CRC-16/XMODEM.
#[test]
fn the_py32l090_has_a_programmable_polynomial_and_initial_value() {
    let config = crate::Config::new(crate::py32l090::device());
    let mut b = Bench::with(config, CRC).enable(RCC_AHBENR, CRCEN);
    b.set(reg::POL, 0x1021).set(reg::INIT, 0).set(reg::CR, 0b01 << 3 | RESET);
    for (n, byte) in (1..).zip(*b"123456789") {
        b.at(100 + 10 * n).mcu.write(CRC, Size::Byte, byte.into()).unwrap();
    }
    assert_eq!(b.at(300).read(reg::DR), 0x31C3);
}
