//! The MSP430FR2433's CRC module. SLAU445I chapter 11.
//!
//! CRCDI is at 01C0h, CRCDIRB at 01C2h, CRCINIRES at 01C4h and CRCRESR at
//! 01C6h, SLASE59F table 6-30. The programs leave CRCINIRES in R5 and
//! CRCRESR in R6.

use microsim_asm::msp430_asm;
use microsim_core::PeripheralFault;

use crate::fr2xx::chip::tests::{fault, named, r, run};

/// CRCINIRES and CRCRESR in R5 and R6 after the program `elf`.
fn results(elf: &[u8]) -> (u32, u32) {
    let mcu = run(elf);
    (r(&mcu, 5), r(&mcu, 6))
}

/// Example 11-2: "123456789" a byte at a time to CRCDI_L, seeded with FFFFh,
/// gives 89F6h, and "CRCRESR contains 06F91h".
#[test]
fn bytes_to_crcdi_give_the_reference_signature() {
    let signature = results(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xffff, &0x01c4
         mov.b #0x31, &0x01c0
         mov.b #0x32, &0x01c0
         mov.b #0x33, &0x01c0
         mov.b #0x34, &0x01c0
         mov.b #0x35, &0x01c0
         mov.b #0x36, &0x01c0
         mov.b #0x37, &0x01c0
         mov.b #0x38, &0x01c0
         mov.b #0x39, &0x01c0
         mov &0x01c4, r5
         mov &0x01c6, r6
         jmp ."
    ));
    assert_eq!(signature, (0x89F6, 0x6F91));
}

/// Example 11-2: the same as words to CRCDI, lower byte first, and the last
/// byte alone.
#[test]
fn words_to_crcdi_enter_lower_byte_first() {
    let signature = results(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xffff, &0x01c4
         mov #0x3231, &0x01c0
         mov #0x3433, &0x01c0
         mov #0x3635, &0x01c0
         mov #0x3837, &0x01c0
         mov.b #0x39, &0x01c0
         mov &0x01c4, r5
         mov &0x01c6, r6
         jmp ."
    ));
    assert_eq!(signature, (0x89F6, 0x6F91));
}

/// Example 11-2: "123456789" to CRCDIRB gives 29B1h, and "CRCRESR contains
/// 08D94h", as bytes and as words.
#[test]
fn data_to_crcdirb_gives_the_reversed_reference_signature() {
    let bytes = results(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xffff, &0x01c4
         mov.b #0x31, &0x01c2
         mov.b #0x32, &0x01c2
         mov.b #0x33, &0x01c2
         mov.b #0x34, &0x01c2
         mov.b #0x35, &0x01c2
         mov.b #0x36, &0x01c2
         mov.b #0x37, &0x01c2
         mov.b #0x38, &0x01c2
         mov.b #0x39, &0x01c2
         mov &0x01c4, r5
         mov &0x01c6, r6
         jmp ."
    ));
    assert_eq!(bytes, (0x29B1, 0x8D94));
    let words = results(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xffff, &0x01c4
         mov #0x3231, &0x01c2
         mov #0x3433, &0x01c2
         mov #0x3635, &0x01c2
         mov #0x3837, &0x01c2
         mov.b #0x39, &0x01c2
         mov &0x01c4, r5
         mov &0x01c6, r6
         jmp ."
    ));
    assert_eq!(words, (0x29B1, 0x8D94));
}

/// "If the checksum itself (with reversed bit order) is included into the
/// CRC operation (as data written to CRCDI or CRCDIRB), the result in the
/// CRCINIRES and CRCRESR registers must be zero", section 11.3.1: here
/// CRCRESR of "12" written back to CRCDI.
#[test]
fn the_reversed_checksum_written_back_leaves_zero() {
    let signature = results(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xffff, &0x01c4
         mov #0x3231, &0x01c0
         mov &0x01c6, r7
         mov r7, &0x01c0
         mov &0x01c4, r5
         mov &0x01c6, r6
         jmp ."
    ));
    assert_eq!(signature, (0, 0));
}

/// The registers read their reset values, table 11-1: CRCDI 0000h, and
/// CRCINIRES and CRCRESR FFFFh. A write to CRCINIRES seeds the signature,
/// and "The value just written can be read from CRCINIRES register", table
/// 11-4. A byte write seeds that byte alone.
#[test]
fn crcinires_reads_its_seed() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x01c0, r4
         mov &0x01c4, r5
         mov &0x01c6, r6
         mov #0x1234, &0x01c4
         mov &0x01c4, r7
         mov.b #0xab, &0x01c5
         mov &0x01c4, r8
         mov &0x01c6, r9
         jmp ."
    ));
    let read = [4, 5, 6, 7, 8, 9].map(|n| r(&mcu, n));
    assert_eq!(read, [0x0000, 0xFFFF, 0xFFFF, 0x1234, 0xAB34, 0x2CD5]);
}

/// CRCDI reads what was written to it, and "Reading the register [CRCDIRB]
/// returns the register CRCDI content", table 11-3.
#[test]
fn crcdirb_reads_crcdi() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5aa5, &0x01c0
         mov &0x01c0, r5
         mov &0x01c2, r6
         mov.b #0x12, &0x01c1
         mov &0x01c0, r7
         jmp ."
    ));
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x5AA5, 0x5AA5, 0x12A5]);
}

/// What CRCDI holds after a write to CRCDIRB, the documents do not say.
#[test]
fn reading_crcdi_after_a_write_to_crcdirb_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5aa5, &0x01c2
         mov &0x01c0, r5
         jmp ."
    );
    let what = "a read of CRCDI or CRCDIRB after a write to CRCDIRB, which SLAU445I section \
                11.4.2 does not give";
    assert_eq!(fault(elf), named("CRC", PeripheralFault::Undefined { what }));
}

/// Table 11-1 gives CRCRESR as "Read only" and its bytes as "Read/write".
#[test]
fn writing_crcresr_faults() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #0, &0x01c6\n jmp .");
    let what = "a write to CRCRESR, which SLAU445I table 11-1 gives as read only and its bytes \
                as read/write";
    assert_eq!(fault(elf), named("CRC", PeripheralFault::Undefined { what }));
}

/// A reset sets the registers to their reset values, table 11-1: here a
/// PUC by a wrong password to WDTCTL. SYSRSTIV gives 02h after power-on,
/// SLASE59F table 6-9.
#[test]
fn a_reset_seeds_the_signature_again() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         cmp #0x02, &0x015e
         jne second
         mov #0x1234, &0x01c4
         mov #0x5678, &0x01c0
         mov #0, &0x01cc
     second:
         mov &0x01c0, r4
         mov &0x01c4, r5
         jmp ."
    ));
    assert_eq!([4, 5].map(|n| r(&mcu, n)), [0x0000, 0xFFFF]);
}
