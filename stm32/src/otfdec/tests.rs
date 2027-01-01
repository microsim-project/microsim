//! Tests of OTFDEC1 on a whole STM32U545, in front of a W25Q16JV on OCTOSPI1:
//! see [`crate::octospi::tests`].

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::sim::Time;

use super::*;
use crate::octospi::tests::{Bench, READER, WINDOW, board, board_of, ccr, chip, image, what, word};
use crate::octospi::{self, reg as ospi};

/// RM0456 rev 7 table 6, and RCC_AHB2ENR1 (section 11.8.31).
const OTFDEC1: u32 = 0x420C_5000;
const AHB2ENR1: u32 = 0x4602_0C8C;
const OTFDEC1EN: u32 = 1 << 23;
/// OTFDEC1's interrupt: section 22 table 186.
const IRQ: u32 = 108;

const KEYS: [u32; 4] = [0x2345_6789, 0xABCD_EF01, 0x1357_9BDF, 0x0246_8ACE];
/// What the code of section 52.5.4, built with GCC, gives for them.
const KEYS_CRC: u32 = 0x1B;
const NONCE: [u32; 2] = [0x1122_3344, 0x5566_7788];
const VERSION: u32 = 0xBEEF << 16;

/// The first address of the encrypted region.
const START: u32 = 0x1_0000;
/// The keystream of the words from 0x9001_0020 on in region 2 and in region 4,
/// made with OpenSSL as section 52.3.4 has it: AES-128-ECB of `5566778811223344
/// 0000BEEF19001002`, and `39001002` last, with the key
/// `02468ACE13579BDFABCDEF0123456789`.
const STREAMS: [(u32, [u32; 4]); 2] = [
    (2, [0x84B0_B7CC, 0x9A0D_3F10, 0x555D_395C, 0x0BB8_A5A9]),
    (4, [0xA8F3_7F79, 0x17FA_C3FF, 0x52E8_475E, 0xA622_E908]),
];

impl Bench {
    fn otf_write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(OTFDEC1 + offset, Size::Word, value)
    }

    fn otf(&mut self, offset: u32, value: u32) -> &mut Self {
        self.otf_write(offset, value).unwrap();
        self
    }

    fn otf_get(&mut self, offset: u32) -> u32 {
        self.peek(OTFDEC1 + offset)
    }

    fn otf_refused(&mut self, offset: u32, value: u32) -> String {
        what(self.otf_write(offset, value).unwrap_err())
    }

    /// Set region `x` up for 4 Kbytes at [`START`], in the order of section
    /// 52.5.1.
    fn region(&mut self, x: u32) -> &mut Self {
        let base = at(x, 0);
        self.otf(base, STANDARD).keys(x);
        self.otf(base + reg::NONCER0, NONCE[0]).otf(base + reg::NONCER1, NONCE[1]);
        self.otf(base + reg::STARTADDR, WINDOW + START);
        self.otf(base + reg::ENDADDR, WINDOW + START + 0xFFF);
        self.otf(base, STANDARD | VERSION).otf(base, STANDARD | VERSION | REG_EN)
    }

    fn keys(&mut self, x: u32) -> &mut Self {
        for (number, key) in (0..).zip(KEYS) {
            self.otf(at(x, reg::KEYR0) + 4 * number, key);
        }
        self
    }

    fn otf_requests(&mut self) -> bool {
        self.pass(Time::from_us(1));
        self.mcu.chip.io.interrupts(self.mcu.cycles()).contains(IRQ)
    }

    /// Have the core read a word, and return what the model refuses.
    fn read_refused(&mut self, address: u32) -> String {
        self.reads_start(Size::Word, &[address]);
        what(self.stops(Time::from_us(100)))
    }
}

/// The offset of a register of region `x`.
fn at(x: u32, register: u32) -> u32 {
    0x20 + 0x30 * (x - 1) + register
}

/// The board with OTFDEC1 clocked, and OCTOSPI1 enabled for its memory.
fn clocked(mut b: Bench) -> Bench {
    b.or(AHB2ENR1, OTFDEC1EN);
    b.set(ospi::DCR1, 20 << 16).set(ospi::DCR2, 1).set(ospi::CR, octospi::EN);
    b
}

fn bench() -> Bench {
    clocked(board(chip(READER)))
}

/// Words, halfwords and bytes in a region are decrypted, and others are not.
///
/// RM0456 rev 7 section 52.3.4. The first and the last word of the region are
/// changed, and those around it are not.
#[test]
fn reads_from_a_region_are_decrypted() {
    for (x, stream) in STREAMS {
        let mut b = bench();
        b.region(x).map(0);
        let addresses = [0, 4, 8, 12].map(|offset| START + 0x20 + offset);
        let expected: Vec<_> = addresses.iter().zip(stream).map(|(&a, s)| word(a) ^ s).collect();
        assert_eq!(b.reads(Size::Word, &addresses), expected);
        assert_eq!(b.reads(Size::Half, &[START + 0x26]), [expected[1] >> 16]);
        assert_eq!(b.reads(Size::Byte, &[START + 0x29]), [expected[2] >> 8 & 0xFF]);
        let edges = [START - 4, START, START + 0xFFC, START + 0x1000];
        let read = b.reads(Size::Word, &edges);
        let changed: Vec<_> = read.iter().zip(edges).map(|(&got, a)| got != word(a)).collect();
        assert_eq!(changed, [false, true, true, false]);
        // Off again.
        b.otf(at(x, 0), STANDARD | VERSION);
        assert_eq!(b.reads(Size::Word, &addresses), addresses.map(word));
        assert_eq!(b.otf_get(reg::ISR), 0);
        b.clean();
    }
}

/// Wait for an address at 0x2000_0800, call it, and put what it returns after
/// it.
const CALLER: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r7, =0x20000800
    1:
        ldr r1, [r7]
        cmp r1, #0
        beq 1b
        blx r1
        str r0, [r7, #4]
        b .
    "
);

/// Code that OTFDEC1 has encrypted runs from the external flash.
///
/// RM0456 rev 7 section 52.5.3: "Encryption application writes 32-bit of
/// clear-text data at the expected protected address, then reads it back
/// encrypted at the same address".
#[test]
fn code_that_otfdec1_encrypted_runs() {
    // movs r0, #20; 1: adds r0, #1; cmp r0, #42; bne 1b; bx lr; nop
    let code = [0x3001_2014_u32, 0xD1FC_282A, 0xBF00_4770];
    let mut b = bench();
    b.region(1).otf(reg::CR, ENC);
    let mut image = image();
    for (address, plain) in (START + 0x100..).step_by(4).zip(code) {
        b.poke(WINDOW + address, plain);
        let cipher = b.peek(WINDOW + address);
        assert_ne!(cipher, plain);
        image[address as usize..][..4].copy_from_slice(&cipher.to_le_bytes());
    }
    b.otf(reg::CR, 0);
    assert_eq!(b.get(ospi::SR), 4, "the OCTOSPI has seen nothing");

    let mut b = clocked(board_of(chip(CALLER), &image));
    b.region(1).map(0);
    b.poke(0x2000_0800, WINDOW + START + 0x101).pass(Time::from_ms(2));
    assert_eq!(b.peek(0x2000_0804), 42);
    b.clean();
}

/// Encryption gives the ciphertext of AES in counter mode.
#[test]
fn encryption_is_with_the_same_keystream() {
    let (x, stream) = STREAMS[0];
    let mut b = bench();
    b.region(x).otf(reg::CR, ENC);
    for (address, stream) in (WINDOW + START + 0x20..).step_by(4).zip(stream) {
        b.poke(address, 0x1234_5678);
        assert_eq!(b.peek(address), 0x1234_5678 ^ stream);
    }
}

/// RM0456 rev 7 section 52.5.3: "Encryption granularity is 32-bit (single
/// 32-bit access is mandatory)", and "While in encryption mode, no access to
/// OCTOSPI (including registers) must be done."
#[test]
fn encryption_mode_refuses_what_the_manual_rules_out() {
    let mut b = bench();
    b.region(1).otf(reg::CR, ENC);
    let inside = WINDOW + START;
    let refused = |b: &mut Bench, addr, size| what(b.mcu.write(addr, size, 0).unwrap_err());
    assert!(refused(&mut b, inside, Size::Half).contains("not of a word"));
    assert!(refused(&mut b, WINDOW, Size::Word).contains("outside the regions"));
    assert!(refused(&mut b, 0x420D_1400, Size::Word).contains("ENC set"));
    b.poke(inside, 1);
    let read = |b: &mut Bench, addr, size| what(b.mcu.read(addr, size).unwrap_err());
    assert!(read(&mut b, inside + 4, Size::Word).contains("not written last"));
    assert!(read(&mut b, inside, Size::Half).contains("not of a word"));
    // Left and entered again.
    b.otf(reg::CR, 0).otf(reg::CR, ENC);
    assert!(read(&mut b, inside, Size::Word).contains("not written last"));
    b.poke(inside, 1);
    // DCACHE1's EN.
    b.poke(0x4003_1400, 1);
    assert!(read(&mut b, inside, Size::Word).contains("DCACHE1 enabled"));
}

/// KEYCRC is there once the four registers of a key were written in their
/// order.
///
/// RM0456 rev 7 section 52.6.3: "KEYCRC is read as zero until a valid sequence
/// is completed".
#[test]
fn keycrc_needs_the_registers_in_order() {
    for (order, is_valid) in [
        (&[0, 1, 2, 3][..], true),
        (&[0, 1, 2], false),
        (&[1, 2, 3, 0], false),
        (&[0, 2, 1, 3], false),
        (&[0, 1, 1, 2, 3], false),
        (&[2, 0, 1, 2, 3], true),
        (&[0, 1, 0, 1, 2, 3], true),
        (&[0, 1, 2, 3, 3], false),
        (&[0, 1, 2, 3, 0], false),
    ] {
        let mut b = bench();
        b.otf(at(3, 0), STANDARD);
        for &number in order {
            b.otf(at(3, reg::KEYR0) + 4 * number, KEYS[number as usize]);
        }
        let crc = if is_valid { KEYS_CRC << 8 } else { 0 };
        assert_eq!(b.otf_get(at(3, 0)), STANDARD | crc, "{order:?}");
    }
    assert_eq!([key_crc([0; 4]), key_crc([1, 2, 3, 4])], [0x7E, 0x4C]);
}

/// Another MODE clears the key: section 52.6.3.
#[test]
fn a_change_of_mode_clears_the_key() {
    let mut b = bench();
    b.region(1);
    assert_eq!(b.otf_get(at(1, 0)), STANDARD | VERSION | REG_EN | KEYS_CRC << 8);
    b.otf(at(1, 0), MODE);
    assert_eq!(b.otf_get(at(1, 0)), MODE);
    // What was written of a key before does not count.
    for number in 0..3 {
        b.otf(at(1, reg::KEYR0) + 4 * number, 0);
    }
    b.otf(at(1, 0), STANDARD).otf(at(1, reg::KEYR3), 0);
    assert_eq!(b.otf_get(at(1, 0)), STANDARD);
    b.otf(at(1, 0), STANDARD | KEYLOCK);
    assert!(b.otf_refused(at(1, 0), MODE).contains("KEYLOCK"));
}

/// A region without a valid key reads as zeros and sets KEIF, which requests
/// the interrupt with KEIE.
///
/// RM0456 rev 7 section 52.3.6 and table 490.
#[test]
fn a_region_without_a_key_reads_as_zeros() {
    let mut b = bench();
    b.region(1).otf(at(1, reg::KEYR3), 0).otf(reg::IER, KEIF).map(0);
    assert!(!b.otf_requests());
    assert_eq!(b.reads(Size::Word, &[START, START + 4]), [0, 0]);
    assert!(b.otf_requests());
    assert_eq!(b.otf_get(reg::ISR), KEIF);
    b.otf(reg::ICR, KEIF);
    assert_eq!(b.otf_get(reg::ISR), 0);
    assert!(!b.otf_requests());
    // Once more, and with a key.
    assert_eq!(b.reads(Size::Word, &[START]), [0]);
    assert!(b.otf_requests());
    b.otf(reg::ICR, KEIF).keys(1);
    assert_ne!(b.reads(Size::Word, &[START]), [0]);
    assert!(!b.otf_requests());
}

/// The locks keep the registers as they are until a reset, and a write to one
/// or a read of a key sets SEIF.
///
/// RM0456 rev 7 sections 52.3.6 and 52.6.3: "Setting this bit forces KEYLOCK
/// bit to 1."
#[test]
fn the_locks_keep_the_registers() {
    let mut b = bench();
    b.region(2).otf(reg::IER, SEIF);
    let cfgr = STANDARD | VERSION | REG_EN | KEYS_CRC << 8;
    assert_eq!(b.otf_get(at(2, reg::KEYR0)), 0);
    assert_eq!(b.otf_get(reg::ISR), SEIF);
    assert!(b.otf_requests());
    b.otf(reg::ICR, SEIF).otf(at(2, 0), cfgr | KEYLOCK);
    // It is only ever set.
    b.otf(at(2, 0), cfgr);
    assert_eq!(b.otf_get(at(2, 0)), cfgr | KEYLOCK);
    b.otf(at(2, reg::NONCER0), 5);
    assert_eq!(b.otf_get(reg::ISR), 0);
    b.otf(at(2, reg::KEYR0), 5);
    assert_eq!(b.otf_get(reg::ISR), SEIF);
    b.otf(reg::ICR, SEIF).otf(at(2, 0), cfgr | CONFIGLOCK);
    let locked = cfgr | CONFIGLOCK | KEYLOCK;
    for (register, expected) in [
        (reg::CFGR, locked),
        (reg::STARTADDR, START),
        (reg::ENDADDR, START + 0xFFF),
        (reg::NONCER0, 5),
        (reg::NONCER1, NONCE[1]),
    ] {
        b.otf(at(2, register), 0);
        assert_eq!(b.otf_get(reg::ISR), SEIF, "{register:#x}");
        b.otf(reg::ICR, SEIF);
        assert_eq!(b.otf_get(at(2, register)), expected);
    }
    // CONFIGLOCK alone locks the key too.
    b.otf(at(4, 0), CONFIGLOCK);
    assert_eq!(b.otf_get(at(4, 0)), CONFIGLOCK | KEYLOCK);
    // Others are not locked. RCC_AHB2RSTR1 (section 11.8.22) clears the locks.
    b.otf(at(1, reg::NONCER0), 7);
    b.poke(0x4602_0C64, OTFDEC1EN).poke(0x4602_0C64, 0).pass(Time::from_us(1));
    for register in REGISTERS {
        if !register.name.contains("KEYR") {
            assert_eq!(Some(b.otf_get(register.offset)), register.reset, "{}", register.name);
        }
    }
}

/// RM0456 rev 7 sections 52.6.4 and 52.6.5: of the addresses "the 4 MSB bits
/// and the 12 LSB bits return zeros", and for the end "the 4 MSB bits return
/// zeros and the 12 LSB bits return ones".
#[test]
fn a_region_is_of_whole_pages() {
    let mut b = bench();
    b.otf(at(1, reg::STARTADDR), 0x9ABC_DEF0).otf(at(1, reg::ENDADDR), 0x9ABC_DEF0);
    let read = [reg::STARTADDR, reg::ENDADDR].map(|register| b.otf_get(at(1, register)));
    assert_eq!(read, [0x0ABC_D000, 0x0ABC_DFFF]);
}

/// What has no result, or no model, is refused.
#[test]
fn what_has_no_model_is_refused() {
    let mut b = bench();
    assert!(b.otf_refused(reg::CR, 2).contains("reserved"));
    assert!(b.otf_refused(reg::PRIVCFGR, 2).contains("reserved"));
    assert!(b.otf_refused(reg::ICR, 8).contains("reserved"));
    assert!(b.otf_refused(reg::IER, 8).contains("reserved"));
    for bit in [3, 6, 7] {
        assert!(b.otf_refused(at(1, 0), 1 << bit).contains("reserved"));
    }
    let fault = b.mcu.write(OTFDEC1, Size::Byte, 0).unwrap_err();
    assert!(what(fault).contains("narrower"));
    // As the core reads the region.
    type Setting = fn(&mut Bench);
    let enhanced: Setting = |b| {
        b.otf(at(1, 0), MODE | REG_EN);
    };
    let reserved: Setting = |b| {
        b.otf(at(1, 0), REG_EN);
    };
    let overlap: Setting = |b| {
        b.region(3);
    };
    let backwards: Setting = |b| {
        b.otf(at(1, reg::ENDADDR), 0);
    };
    let unclocked: Setting = |b| {
        let clocks = b.peek(AHB2ENR1);
        b.poke(AHB2ENR1, clocks & !OTFDEC1EN);
    };
    for (change, expected) in [
        (unclocked, "with its clock disabled"),
        (enhanced, "enhanced encryption"),
        (reserved, "reserved MODE"),
        (overlap, "overlap"),
        (backwards, "ends before it starts"),
    ] {
        let mut b = bench();
        b.region(1).map(0);
        change(&mut b);
        let what = b.read_refused(START + 4);
        assert!(what.contains(expected), "{what}");
    }
    let clocks = b.peek(AHB2ENR1);
    b.poke(AHB2ENR1, clocks & !OTFDEC1EN);
    let fault = b.mcu.read(OTFDEC1, Size::Word).unwrap_err();
    assert_eq!(what(fault), "an OTFDEC with its clock disabled in RCC");
}

/// Writes in the window are not encrypted, so one to a region has no model:
/// RM0456 rev 7 chapter 52 has the encryption for a mode of its own.
#[test]
fn a_write_to_a_region_is_refused() {
    let mut b = bench();
    b.region(1);
    let wccr = ccr(1, 1, 1) | octospi::DQSE;
    b.set(ospi::WCCR, wccr).set(ospi::WIR, 0x02).map(0);
    for address in [START, START + 0xFFC] {
        let fault = b.mcu.write(WINDOW + address, Size::Word, 0).unwrap_err();
        assert!(what(fault).contains("an OTFDEC decrypts"), "{address:#x}");
    }
    b.mcu.write(WINDOW + START + 0x1000, Size::Word, 0).unwrap();
}
