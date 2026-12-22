//! Segment A's tag-length-value structure, as a chip is built with it and
//! as firmware reads it.

use microsim_asm::msp430_asm;

use super::{Adc10Calibration, SEGMENT_A, SIZE, TAG_ADC10_1, TAG_DCO_30, TAG_EMPTY, segment_a};
use crate::bcs::Calibrated;
use crate::chip::Config;
use crate::chip::Standalone;
use crate::chip::tests::{config, finish, r, standalone};
use microsim_loader::{EM_MSP430, parse_elf};

/// The DCO's calibration constants of a chip: CALBC1_xMHZ, CALDCO_xMHZ and
/// the frequency they give.
const DCO: [(Calibrated, u8, u8, u64); 4] = [
    (Calibrated::Mhz1, 0x86, 0xC1, 1_003_000),
    (Calibrated::Mhz8, 0x8D, 0x8B, 7_990_000),
    (Calibrated::Mhz12, 0x8E, 0x8F, 12_040_000),
    (Calibrated::Mhz16, 0x8F, 0x91, 15_970_000),
];

/// An ADC10's calibration.
const ADC10: Adc10Calibration = Adc10Calibration {
    gain_factor: 0x8012,
    offset: 0xFFFC,
    vref15_factor: 0x7F9C,
    t30_15: 0x02E1,
    t85_15: 0x0337,
    vref25_factor: 0x7F88,
    t30_25: 0x01B6,
    t85_25: 0x01E6,
};

/// The byte at `addr` in `segment`.
fn at(segment: &[Option<u8>; SIZE], addr: u32) -> Option<u8> {
    segment[(addr - SEGMENT_A) as usize]
}

/// A chip with all of segment A's calibration data.
fn calibrated() -> Config {
    let config = DCO.into_iter().fold(config(), |config, (at, bcsctl1, dcoctl, hz)| {
        config.calibrated(at, bcsctl1, dcoctl, hz)
    });
    config.adc10_calibrated(ADC10)
}

/// `elf` run to its end on a chip built with `config`.
fn ran(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = standalone(config).unwrap();
    mcu.load(&parse_elf(elf, EM_MSP430).unwrap()).unwrap();
    finish(&mut mcu);
    mcu
}

/// TAG_DCO_30 is at 010F6h and TAG_ADC10_1 at 010DAh, SLAS735J table 10,
/// each followed by its length. The rest is TAG_EMPTY, as in SLAU144K
/// table 24-1, from 010C2h.
#[test]
fn segment_a_has_its_tags_where_slas735j_puts_them() {
    let segment = segment_a(&[], None);
    let tags =
        [0x10C2, 0x10DA, 0x10EC, 0x10F6].map(|addr| (at(&segment, addr), at(&segment, addr + 1)));
    assert_eq!(
        tags,
        [
            (Some(TAG_EMPTY), Some(0x16)),
            (Some(TAG_ADC10_1), Some(0x10)),
            (Some(TAG_EMPTY), Some(0x08)),
            (Some(TAG_DCO_30), Some(0x08)),
        ]
    );
    assert_eq!(at(&segment, 0x10C4), Some(0xFF));
    assert_eq!(at(&segment, 0x10F5), Some(0xFF));
}

/// What the chip is not built with holds nothing known, and so neither
/// does the checksum.
#[test]
fn calibration_data_that_a_chip_is_not_built_with_is_unknown() {
    let segment =
        segment_a(&DCO[..1].iter().map(|&(at, b, d, _)| (at, b, d)).collect::<Vec<_>>(), None);
    assert_eq!((at(&segment, 0x10FF), at(&segment, 0x10FE)), (Some(0x86), Some(0xC1)));
    assert_eq!((at(&segment, 0x10FD), at(&segment, 0x10DC)), (None, None));
    assert_eq!((at(&segment, 0x10C0), at(&segment, 0x10C1)), (None, None));
}

/// The ADC10's words follow TAG_ADC10_1, at the offsets of SLAS735J table
/// 11.
#[test]
fn the_adc10_calibration_is_at_its_offsets() {
    let segment = segment_a(&[], Some(ADC10));
    let word = |offset: u32| {
        let addr = 0x10DA + offset;
        u16::from_le_bytes([at(&segment, addr).unwrap(), at(&segment, addr + 1).unwrap()])
    };
    assert_eq!((word(0x02), word(0x04)), (ADC10.gain_factor, ADC10.offset));
    assert_eq!((word(0x06), word(0x08), word(0x0A)), (ADC10.vref15_factor, 0x02E1, 0x0337));
    assert_eq!((word(0x0C), word(0x0E), word(0x10)), (ADC10.vref25_factor, 0x01B6, 0x01E6));
}

/// "The checksum is a bit-wise XOR of 31 words stored in the twos-
/// complement data format", which SLAU144K section 24.3's example checks
/// by adding it to their XOR. The example's firmware gets 0.
#[test]
fn firmware_finds_the_checksum_of_segment_a_correct() {
    let mcu = ran(
        calibrated(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov #0x10c0, r10
             clr r11
             add #2, r10
         lp0: xor @r10+, r11
             cmp #0x10ff, r10
             jn lp0
             add &0x10c0, r11
             jmp ."
        ),
    );
    assert_eq!(r(&mcu, 11), 0);
}

/// "A program routine looking for tags starting at the SegmentA address
/// 0x10C2 can extract all information", SLAU144K section 24.1: it finds
/// TAG_DCO_30, and CALBC1_1MHZ 9 bytes after it, SLAS735J table 11.
#[test]
fn firmware_finds_the_dco_calibration_by_its_tag() {
    let mcu = ran(
        calibrated(),
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov #0x10c2, r10
         lp: cmp.b #0x01, 0(r10)
             jeq found
             mov.b 1(r10), r9
             add r9, r10
             add #2, r10
             cmp #0x1100, r10
             jlo lp
             jmp .
      found: mov r10, r5
             mov.b 9(r10), r6
             mov.b 8(r10), r7
             jmp ."
        ),
    );
    assert_eq!((r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x10F6, 0x86, 0xC1));
}
