//! The digital input disable registers DIDR0, DIDR1 and DIDR2 (sections
//! 25.2.3, 26.8.6 and 26.8.7).

use super::*;

/// Write PCMSK2 from r19, DIDR0 from r16, DIDR1 from r17 and DIDR2 from r18,
/// then PCMSK2 from r26. Read PINF into r20, PINE into r21 and PINK into r22,
/// and DIDR0, DIDR1 and DIDR2 into r23, r24 and r25.
const DISABLE: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts PCMSK2, r19
        sts DIDR0, r16
        sts DIDR1, r17
        sts DIDR2, r18
        sts PCMSK2, r26
        nop
        in r20, PINF
        in r21, PINE
        lds r22, PINK
        lds r23, DIDR0
        lds r24, DIDR1
        lds r25, DIDR2
    halt:
        rjmp halt
    "
);

/// A chip that runs [`DISABLE`] with `didr`, DIDR0 to DIDR2, and `pcmsk2`
/// before and after, with every pin of ports E, F and K held high.
fn disabling(didr: [u8; 3], pcmsk2: [u8; 2]) -> Standalone {
    let mut mcu = load_elf_for(board(), DISABLE);
    mcu.set_volts(VCC);
    (mcu.cpu.r[16], mcu.cpu.r[17], mcu.cpu.r[18]) = (didr[0], didr[1], didr[2]);
    (mcu.cpu.r[19], mcu.cpu.r[26]) = (pcmsk2[0], pcmsk2[1]);
    for port in ['E', 'F', 'K'] {
        for bit in 0..8 {
            hold(&mut mcu, &format!("P{port}{bit}"), VCC);
        }
    }
    mcu
}

/// PINF, PINE and PINK, then DIDR0, DIDR1 and DIDR2, as [`DISABLE`] read
/// them.
fn read_back(didr: [u8; 3]) -> [u8; 6] {
    let mut mcu = disabling(didr, [0; 2]);
    step_to(&mut mcu, DISABLE, "halt");
    std::array::from_fn(|n| mcu.cpu.r[20 + n])
}

/// Sections 26.8.6 and 26.8.7: "The corresponding PIN Register bit will
/// always read as zero when this bit is set." ADC0 to ADC7 are PF0 to PF7,
/// and ADC8 to ADC15 PK0 to PK7 (table 26-4).
#[test]
fn a_bit_of_didr0_or_didr2_makes_its_pins_bit_of_pinx_read_0() {
    let [pinf, pine, pink, ..] = read_back([0b0000_0101, 0, 0b1010_0000]);
    assert_eq!((pinf, pine, pink), (0b1111_1010, 0xFF, 0b0101_1111));
}

/// Section 25.2.3: the same of AIN0D and AIN1D, for AIN0 on PE2 and AIN1 on
/// PE3 (table 13-12).
#[test]
fn a_bit_of_didr1_makes_its_pins_bit_of_pine_read_0() {
    let [pinf, pine, pink, ..] = read_back([0, 0b10, 0]); // AIN1D
    assert_eq!((pinf, pine, pink), (0xFF, 0b1111_0111, 0xFF));
}

/// Sections 25.2.3, 26.8.6 and 26.8.7: DIDR0 and DIDR2 are read/write, and
/// of DIDR1 only bits 1 and 0 are.
#[test]
fn didrx_read_as_written_but_for_the_read_only_bits_of_didr1() {
    let [.., didr0, didr1, didr2] = read_back([0x5A, 0xFF, 0xC3]);
    assert_eq!((didr0, didr1, didr2), (0x5A, 0b11, 0xC3));
}

/// With its bit of DIDRx clear again, a pin reads as it is.
#[test]
fn clearing_a_bit_of_didrx_makes_its_pin_read_again() {
    let mut mcu = load_elf_for(
        board(),
        avr_asm!(
            mcu = "atmega2560",
            "
            ldi r16, 1
            sts DIDR0, r16
            nop
            in r20, PINF
            sts DIDR0, r1
            nop
            in r21, PINF
        halt:
            rjmp halt
            "
        ),
    );
    mcu.set_volts(VCC);
    hold(&mut mcu, "PF0", VCC);
    mcu.run(100).unwrap();
    assert_eq!((mcu.cpu.r[20] & 1, mcu.cpu.r[21] & 1), (0, 1));
}

/// DS40002211A table 13-32 has PCINT16 to PCINT23 on PK0 to PK7 enable
/// their digital inputs, without a word on DIDR2. DS40002061B tables 14-7
/// and 14-8 have a pin change interrupt that PCMSKx and PCICR enable keep a
/// pin's input on whatever DIDR0 says, while the text of DIDR0 and DIDR2 has
/// the bit of PINx read 0. So a pin with both its bits set faults, whichever
/// is set first.
#[test]
fn a_pin_with_its_bits_of_didrx_and_pcmskx_set_faults() {
    let what = PIN_CHANGE_OFF;
    let mcu = disabling([0, 0, 1 << 3], [1 << 3, 1 << 3]);
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
    let mcu = disabling([0, 0, 1 << 3], [0, 1 << 3]);
    let fault = in_u1("ATmega2560", in_peripheral("EXINT", PeripheralFault::Undefined { what }));
    assert_eq!(fault_of(mcu), fault);
}

/// A pin's bit of PCMSKx and another's of DIDRx do not fault.
#[test]
fn bits_of_didrx_and_pcmskx_for_different_pins_do_not_fault() {
    let mut mcu = disabling([0, 0, 1 << 3], [1 << 2, 1 << 2]);
    step_to(&mut mcu, DISABLE, "halt");
    assert_eq!(mcu.cpu.r[22], 0b1111_0111);
}
