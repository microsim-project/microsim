//! Tests of the calibration: RM0456 rev 7 section 33.4.8.

use super::*;

/// The factors as firmware reads them, from index 0 to 9.
fn factors(b: &mut Bench) -> Vec<u32> {
    b.set(reg::CALFACT, CAPTURE_COEF);
    let read = |index: u32| b.set(reg::CR, ADVREGEN | index << 24).get(reg::CALFACT2);
    let factors = (0..10).map(read).collect();
    b.set(reg::CALFACT, 0);
    factors
}

/// DS14216 table 105: tOFF_CAL is 885 cycles, and tCAL with the linearity
/// 31849. "ADCAL bit remains at 1 during all the calibration sequence."
#[test]
fn a_calibration_takes_885_or_31849_cycles() {
    for (callin, cycles) in [(0, 885), (ADCALLIN, 31_849)] {
        for (presc, divider) in [(0, 1), (1, 2)] {
            let mut b = powered();
            b.set(reg::CCR, presc << 18).command(callin | ADCAL);
            let start = b.mcu.cycles();
            assert_eq!(b.get(reg::CR), ADVREGEN | callin | ADCAL);
            b.cycles(cycles * divider - 4);
            while b.get(reg::CR) & ADCAL != 0 {
                b.cycles(1);
            }
            let taken = b.mcu.cycles() - start;
            assert!((cycles * divider..cycles * divider + divider).contains(&taken), "{taken}");
        }
    }
}

/// Section 33.4.6: "In ADC Deep-power-down mode (DEEPPWD = 1), the internal
/// analog calibration is lost". With ADVREGEN clear it "is kept".
#[test]
fn deep_power_down_loses_the_calibration() {
    for (cr, findings) in [(DEEPPWD, vec![FindingKind::SetupTime]), (0, vec![])] {
        let mut b = ready();
        b.allow(FindingKind::SetupTime).command(ADDIS).set(reg::CR, cr).power().command(ADEN);
        b.us(5).four().regular(&[1]);
        assert_eq!((b.converted(1), b.kinds()), (vec![0x400], findings));
    }
}

/// Table 309: the default values, "after reset". ADCAL gives the offset, and
/// with ADCALLIN the linearity too.
#[test]
fn the_factors_are_read_by_their_index() {
    let mut b = powered();
    b.command(ADEN).us(5);
    assert_eq!(factors(&mut b), DEFAULTS);
    let offsets: Vec<_> = (0..10)
        .map(|index| if [0, 8].contains(&index) { FACTORS[index] } else { DEFAULTS[index] })
        .collect();
    assert_eq!(factors(&mut ready()), offsets);
    let mut b = powered();
    b.command(ADCALLIN | ADCAL).us(2000).command(ADEN | ADCALLIN).us(5);
    b.set(reg::CALFACT, CAPTURE_COEF);
    for (index, factor) in FACTORS.iter().enumerate() {
        let read = b.command(ADCALLIN | (index as u32) << 24).get(reg::CALFACT2);
        assert_eq!(read, *factor, "{index}");
    }
}

/// Without CAPTURE_COEF, ADC_CALFACT2 keeps what it has.
#[test]
fn a_factor_is_captured_with_capture_coef() {
    let mut b = ready();
    b.set(reg::CALFACT, CAPTURE_COEF);
    assert_eq!(b.get(reg::CALFACT2), FACTORS[0]);
    b.set(reg::CALFACT, 0).command(1 << 24);
    assert_eq!(b.get(reg::CALFACT2), FACTORS[0]);
}

/// "Software procedure to reinject the calibration factor into the ADC", here
/// after a deep power-down. "The internal offset calibration factor must be
/// programmed into byte 2 of index (0b0111). However, it is read at byte 3 of
/// index 0b1000."
#[test]
fn kept_factors_may_be_written() {
    let mut b = powered();
    b.command(ADEN).us(5);
    for (index, factor) in FACTORS.iter().enumerate().take(8) {
        // Byte 2 of index 7 is byte 3 of index 8.
        let factor = if index == 7 { factor & 0xFFFF | FACTORS[8] >> 24 << 16 } else { *factor };
        b.command((index as u32) << 24).set(reg::CALFACT2, factor);
        assert_eq!((b.get(reg::CALFACT2), b.get(reg::CALFACT)), (factor, VALIDITY));
    }
    b.four().regular(&[1]).set(reg::CALFACT, LATCH_COEF);
    assert_eq!(b.get(reg::CALFACT), LATCH_COEF | VALIDITY);
    assert_eq!(factors(&mut b)[..9], FACTORS);
    assert_eq!((b.converted(1), b.kinds()), (vec![0x400], vec![]));
}

/// "When the calibration factor is latched, all the index bytes must be
/// uploaded, otherwise the non-uploaded index bytes are reset to their default
/// value."
#[test]
fn a_factor_that_is_not_written_is_the_default_one() {
    let mut b = ready();
    b.command(1 << 24).set(reg::CALFACT2, FACTORS[1]).set(reg::CALFACT, LATCH_COEF);
    let mut expected = DEFAULTS;
    expected[1] = FACTORS[1];
    assert_eq!(factors(&mut b), expected);
}

/// Another chip's offset, or linearity, gives results that the model does not
/// know.
#[test]
fn factors_of_another_chip_are_refused() {
    let offset = "an ADC1 conversion with calibration factors of another chip";
    let linearity = "an ADC1 conversion with linearity factors of another chip";
    let other_linearity = "an ADC1 conversion with linearity factors of another chip";
    assert_eq!(linearity, other_linearity);
    let mut b = ready();
    b.regular(&[1]).command(0).set(reg::CALFACT2, FACTORS[0] + 1).set(reg::CALFACT, LATCH_COEF);
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), offset);
    let mut b = ready();
    b.regular(&[1]).set(reg::CALFACT2, FACTORS[0]);
    b.command(7 << 24).set(reg::CALFACT2, FACTORS[7] & 0xFFFF | FACTORS[8] >> 24 << 16);
    b.command(3 << 24).set(reg::CALFACT2, 0x1234_5678).set(reg::CALFACT, LATCH_COEF);
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), linearity);
}

/// The extended calibration: "Set CALINDEX\[3:0\] = 0b1001, then write
/// CALFACT\[31:0\] = 0x0302 1100", latch it and calibrate. "Once the
/// calibration is complete, the value of CALFACT\[31:0\] at CALINDEX\[3:0\] =
/// 0b1001 is reset."
#[test]
fn an_extended_calibration_resets_its_mode() {
    let mut b = powered();
    b.command(ADEN).us(5).command(9 << 24).set(reg::CALFACT2, 0x0302_1100);
    b.set(reg::CALFACT, LATCH_COEF);
    assert_eq!(factors(&mut b)[9], 0x0302_1100);
    b.command(ADDIS).command(ADCALLIN | ADCAL).us(2000);
    b.command(ADCALLIN).command(0).command(ADEN).us(5);
    let after = factors(&mut b);
    assert_eq!((after[9], &after[..9]), (DEFAULTS[9], &FACTORS[..]));
}

/// Section 33.6.28 and table 309 have the indices, and section 33.6.27 when the
/// factors may be accessed.
#[test]
fn an_access_to_a_factor_needs_the_adc_on_and_idle() {
    assert_eq!(powered().refused(reg::CALFACT2, FACTORS[0]), IDLE[0]);
    assert_eq!(powered().refused(reg::CALFACT, LATCH_COEF), IDLE[0]);
    let mut b = ready();
    b.four().regular(&[1]).set(reg::CALFACT, CAPTURE_COEF).command(ADSTART);
    assert_eq!(b.refused(reg::CALFACT2, FACTORS[0]), IDLE[0]);
    assert_eq!(what(b.mcu.read(ADC + reg::CALFACT2, Size::Word).unwrap_err()), IDLE[0]);
    let reserved = "a reserved calibration factor or mode of ADC1 (table 309)";
    for (index, value) in [(8, FACTORS[8]), (9, 0x0302_1200)] {
        let mut b = ready();
        assert_eq!(b.command(index << 24).refused(reg::CALFACT2, value), reserved);
    }
    let what = "a reserved bit or a field of delayed accesses in ADC1_CALFACT";
    assert_eq!(ready().refused(reg::CALFACT, 1), what);
}

/// "Clear LATCH_COEF" is a step of its own before the next factors.
#[test]
fn latch_coef_has_to_be_cleared_before_it_is_set_again() {
    let mut b = ready();
    b.set(reg::CALFACT, LATCH_COEF).set(reg::CALFACT, LATCH_COEF);
    b.command(0).set(reg::CALFACT2, FACTORS[0]);
    let what = "LATCH_COEF in ADC1_CALFACT set again without being cleared";
    assert_eq!(b.refused(reg::CALFACT, LATCH_COEF), what);
}
