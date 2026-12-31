//! The reader, on excerpts written in the support files' formats.

use super::*;

const HEADER: &str = "
sfr_b(SFRIE1);
/************************************************************
* WATCHDOG TIMER
************************************************************/
sfr_w(WDTCTL);                                /* Watchdog Timer Control */
sfr_b(WDTCTL_L);                              /* Watchdog Timer Control */
sfr_b(WDTCTL_H);                              /* Watchdog Timer Control */
sfr_b(IE1);                                   /* Interrupt Enable 1 */
/************************************************************
* DIGITAL I/O Port1/2
************************************************************/
sfr_b(CAPD_L);
sfr_a(DMA0SA);
sfr_w(PAIN);
sfr_b(PAIN_L);
sfr_b(PAIN_H);
#define P1IN                   (PAIN_L)       /* Port 1 Input */
#define P2IN                   (PAIN_H)       /* Port 2 Input */
#define WDTPW_L                (WDTIS_L)      /* not a register's byte */
#define WDTIS0                 (0x0001)       /* WDT - Timer Interval Select 0 */
#define PORT1_VECTOR            ( 3)                     /* 0xFFE4 Port 1 */
#define TIMER0_B1_VECTOR        PORT1_VECTOR             /* another name */
#define TIMER0_B0_VECTOR        (PORT1_VECTOR)           /* another name */
#define RESET_VECTOR            (\"reset\")                /* 0xFFFE Reset */
";

const SYMBOLS: &str = "
/* the addresses */
PROVIDE(IE1                = 0x0000);
PROVIDE(SFRIE1             = 0x0100);
PROVIDE(WDTCTL             = 0x0120);
PROVIDE(WDTCTL_L           = 0x0120);
PROVIDE(WDTCTL_H           = 0x0121);
PROVIDE(CAPD_L             = 0x020E);
PROVIDE(DMA0SA             = 0x0512);
PROVIDE(PAIN               = 0x0200);
";

const LINKER: &str = "
MEMORY {
  SFR              : ORIGIN = 0x0000, LENGTH = 0x0010 /* END=0x000F, size 16 */
  ROM (rx)         : ORIGIN = 0xC000, LENGTH = 0x3FDE /* END=0xFFDD, size 16350 */
  VECT1            : ORIGIN = 0xFFE0, LENGTH = 0x0002
  RESETVEC         : ORIGIN = 0xFFFE, LENGTH = 0x0002
}

SECTIONS
{
  .resetvec : { KEEP (*(__interrupt_vector_reset)) } > RESETVEC
}
";

fn device() -> Device {
    parse(HEADER, SYMBOLS, LINKER).unwrap()
}

/// Each register has the address that the symbols give and the size of its
/// declaration.
#[test]
fn registers_have_their_addresses_and_sizes() {
    let registers: Vec<_> =
        device().registers.into_iter().map(|r| (r.name, r.address, r.size)).collect();
    let expected = [
        ("SFRIE1", 0x0100, 8),
        ("WDTCTL", 0x0120, 16),
        ("IE1", 0x0000, 8),
        ("CAPD_L", 0x020E, 8),
        ("DMA0SA", 0x0512, 20),
        ("PAIN", 0x0200, 16),
        ("P1IN", 0x0200, 8),
        ("P2IN", 0x0201, 8),
    ];
    assert_eq!(registers, expected.map(|(name, address, size)| (name.to_owned(), address, size)));
}

/// A byte that the header names by another name is a register at the word's
/// address, or the next for the upper byte: see
/// [`registers_have_their_addresses_and_sizes`]. A define of another `_L` is
/// not a byte.
///
/// The bytes of a word register are left out. A byte whose name ends in `_L`
/// without a word register of that name is a register of its own.
#[test]
fn the_bytes_of_a_word_register_are_left_out() {
    let names: Vec<_> = device().registers.into_iter().map(|r| r.name).collect();
    assert!(!names.contains(&"WDTCTL_L".to_owned()) && !names.contains(&"WDTCTL_H".to_owned()));
    assert!(names.contains(&"CAPD_L".to_owned()));
}

/// Vector n is at VECT1's origin + 2 × (n - 1), and the reset vector at
/// RESETVEC's. Another name of a vector is none of its own.
#[test]
fn vectors_are_numbered_from_vect1() {
    let vectors: Vec<_> = device().vectors.into_iter().map(|v| (v.name, v.address)).collect();
    assert_eq!(vectors, [("PORT1_VECTOR".to_owned(), 0xFFE4), ("RESET_VECTOR".to_owned(), 0xFFFE)]);
}

/// The memories are the regions of the MEMORY block, without their
/// attributes.
#[test]
fn memories_are_the_regions_of_the_memory_block() {
    let memories: Vec<_> =
        device().memories.into_iter().map(|m| (m.name, m.origin, m.length)).collect();
    let expected = [
        ("SFR", 0x0000, 0x0010),
        ("ROM", 0xC000, 0x3FDE),
        ("VECT1", 0xFFE0, 0x0002),
        ("RESETVEC", 0xFFFE, 0x0002),
    ];
    assert_eq!(memories, expected.map(|(name, origin, length)| (name.to_owned(), origin, length)));
}

/// Each register has the title of the section it is in, the line after a
/// banner, and none before the first.
#[test]
fn registers_have_the_title_of_their_section() {
    let sections: Vec<_> = device().registers.into_iter().map(|r| (r.name, r.section)).collect();
    let expected = [
        ("SFRIE1", ""),
        ("WDTCTL", "WATCHDOG TIMER"),
        ("IE1", "WATCHDOG TIMER"),
        ("CAPD_L", "DIGITAL I/O Port1/2"),
        ("DMA0SA", "DIGITAL I/O Port1/2"),
        ("PAIN", "DIGITAL I/O Port1/2"),
        ("P1IN", "DIGITAL I/O Port1/2"),
        ("P2IN", "DIGITAL I/O Port1/2"),
    ];
    assert_eq!(sections, expected.map(|(name, section)| (name.to_owned(), section.to_owned())));
}

/// A register that the symbols give no address is an error, as one would
/// otherwise go missing unnoticed.
#[test]
fn a_register_without_an_address_is_an_error() {
    let error = parse("sfr_b(P9OUT);", SYMBOLS, LINKER).unwrap_err();
    assert_eq!(error.message, "P9OUT has no address in the symbols");
}

/// A vector whose value is neither a number nor the reset vector's is an
/// error.
#[test]
fn a_vector_without_a_number_is_an_error() {
    let error = parse("#define X_VECTOR (Y)", SYMBOLS, LINKER).unwrap_err();
    assert_eq!(error.message, "X_VECTOR has no number: (Y)");
}

/// Without VECT1 the vectors have no addresses.
#[test]
fn a_linker_script_without_vect1_is_an_error() {
    let linker = "MEMORY {\n  RESETVEC : ORIGIN = 0xFFFE, LENGTH = 0x0002\n}";
    let error = parse(HEADER, SYMBOLS, linker).unwrap_err();
    assert_eq!(error.message, "the linker script has no VECT1");
}

/// Bits follow a declaration or a comment, or nothing.
const BITS: &str = "
sfr_b(IE1);                                   /* Interrupt Enable 1 */
#define WDTIE                  (0x01)         /* Watchdog Interrupt Enable */
#define OFIE                   (0x02)         /* Osc. Fault  Interrupt Enable */
#define UC0IE                  IE1

/* ADCCTL0 Control Bits */
#define ADCSC                  (0x0001)       /* ADC Start Conversion */
//#define RESERVED            (0x0004)  /* RESERVED */
#define ADCSHT0                (0x0100)       /* ADC Sample Hold Select Bit: 0 */

// UART-Mode Bits
#define UCPEN                  (0x80)

#define MOD0                   (0x01)         /* Modulation Bit 0 */
";

#[test]
fn bits_have_the_line_before_them() {
    let device = parse(BITS, SYMBOLS, LINKER).unwrap();
    let runs: Vec<_> = device.bits.iter().map(|run| (&run.heading[..], run.mask())).collect();
    assert_eq!(
        runs,
        [("IE1", 0x03), ("ADCCTL0 Control Bits", 0x0101), ("UART-Mode Bits", 0x80), ("", 0x01)]
    );
}

/// Values of fields, of bytes and of interrupt vectors are not bits, nor are
/// values of more than one bit. A name that ends in a number is a bit unless
/// its field has a value 0.
const VALUES: &str = "
/* WDTCTL Control Bits */
#define WDTIS0                 (0x0001)
#define WDTIS_0                (0x0000)
#define WDTIS_4                (0x0004)
#define OP2_32                 (0x0080)
#define MC__UP                 (0x0010)
#define ADCSC_L                (0x0001)
#define ADCSHT0_H              (0x0001)
#define TA0IV_TACCR1           (0x0002)
#define WDTPW                  (0x5A00)
#define WDTHOLD                (0x0080)
";

#[test]
fn values_that_are_not_bits_are_left_out() {
    let device = parse(VALUES, SYMBOLS, LINKER).unwrap();
    let names: Vec<_> = device.bits[0].bits.iter().map(|(name, _)| &name[..]).collect();
    assert_eq!(names, ["WDTIS0", "OP2_32", "WDTHOLD"]);
}

#[test]
fn runs_without_bits_are_left_out() {
    assert!(device().bits.iter().all(|run| !run.bits.is_empty()));
    assert_eq!(device().bits.len(), 1);
}
