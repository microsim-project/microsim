//! Tests of the oversampler: RM0456 rev 7 section 33.4.30.

use super::*;

/// ADC_CFGR2 for `ratio` conversions and a shift.
fn ratio(ratio: u32, shift: u32) -> u32 {
    (ratio - 1) << 16 | shift << 5
}

/// The codes of `volts`, in 16ths of VDDA, on channel 1 oversampled by `cfgr2`.
fn oversampled(cfgr2: u32, sixteenths: f64) -> u32 {
    let mut b = ready();
    b.volts("PC0", VDDA * sixteenths / 16.0).regular(&[1]).set(reg::CFGR2, ROVSE | cfgr2);
    b.converted(1)[0]
}

/// The sum of 1 to 1024 conversions, with a right shift of up to 10 bits,
/// "rounded to the nearest value using the least significant bits left apart by
/// the shifting".
#[test]
fn the_oversampler_adds_shifts_and_rounds() {
    for (conversions, shift, expected) in [
        (1, 0, 0x1000),
        (3, 0, 0x3000),
        (16, 0, 0x1_0000),
        (1024, 0, 0x40_0000),
        (1024, 10, 0x1000),
        (3, 1, 0x1800),
        // 0x3000 / 2^10 is 12, and 0x7000 / 2^10 28.
        (3, 10, 12),
        (7, 10, 28),
    ] {
        assert_eq!(oversampled(ratio(conversions, shift), 4.0), expected, "{conversions}");
    }
    // 3 × 683 = 2049, of which a shift by 2 gives 512.25, and by 1 1024.5.
    let sixteenths = 683.0 / 1024.0;
    assert_eq!(oversampled(ratio(3, 2), sixteenths), 512);
    assert_eq!(oversampled(ratio(3, 1), sixteenths), 1025);
}

/// "A new data is provided every N conversions with an equivalent delay equal
/// to N x TCONV", and "EOC … occurs once every N conversions".
#[test]
fn an_oversampled_conversion_takes_as_long_as_its_conversions() {
    let mut b = ready();
    b.four().regular(&[1, 2]).set(reg::CFGR2, ROVSE | ratio(4, 2)).command(ADSTART);
    assert_eq!(b.until(EOC), LATENCY + 4 * CONVERSION);
    assert_eq!(b.until(EOS), 4 * CONVERSION);
    assert_eq!([b.get(reg::DR), b.get(reg::DR)], [0x400, 0x800]);
}

/// Section 33.4.26: "offset is subtracted before OVSS right shift applied", and
/// "the gain calculation is performed after the accumulation and right-shift
/// operations", on data of "less than 18 bits".
#[test]
fn the_offset_goes_before_the_shift_and_the_gain_after() {
    let mut b = ready();
    b.four().regular(&[1]).set(reg::CFGR2, ROVSE | ratio(4, 2)).set(reg::OFR[0], 6 | 1 << 27);
    // 0x1000 - 6 is 1022.5 after the shift.
    assert_eq!(b.converted(1), [1023]);
    b.set(reg::GCOMP, GCOMP | 8192);
    assert_eq!(b.converted(1), [2046]);
    // A sum of 18 bits is too much for it.
    b.set(reg::OFR[0], 0).set(reg::CFGR2, ROVSE | ratio(128, 0)).command(ADSTART);
    let what = "GCOMP of ADC1_GCOMP on a result of 18 bits or more";
    assert_eq!(b.fault(Time::from_us(300)), what);
}

/// Figure 254: with TROVS each conversion has a trigger of its own, and "the
/// content of the DISCEN bit is ignored and considered as 1".
#[test]
fn with_trovs_each_conversion_needs_a_trigger() {
    let mut b = ready();
    b.four().tim6(80).regular(&[1, 2]).set(reg::CFGR2, ROVSE | TROVS | ratio(3, 0));
    b.set(reg::CFGR1, CFGR1_RESET | DISCEN | BY_TIM6).command(ADSTART).run();
    for (us, results) in [(14, 0), (5, 1), (10, 1), (5, 2)] {
        b.us(us);
        let isr = b.get(reg::ISR);
        assert_eq!((isr & EOC != 0, isr & EOS != 0), (results > 0, results > 1), "{results}");
    }
    assert_eq!([b.get(reg::DR), b.get(reg::DR)], [0xC00, 0x1800]);
}

/// Table 318 has the modes that TROVS goes with.
#[test]
fn trovs_needs_its_mode() {
    let what = "TROVS in ADC1_CFGR2 without ROVSE or a hardware trigger, or with JOVSE or DISCNUM";
    for (cfgr1, cfgr2) in
        [(BY_TIM6, 0), (0, ROVSE), (BY_TIM6, ROVSE | JOVSE), (BY_TIM6 | DISCEN | 1 << 17, ROVSE)]
    {
        let mut b = ready();
        b.regular(&[1]).set(reg::CFGR1, CFGR1_RESET | cfgr1).set(reg::CFGR2, TROVS | cfgr2);
        assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    }
    let mut b = ready();
    b.regular(&[1]).set(reg::CFGR2, 1 << 5);
    let what = "OVSS in ADC1_CFGR2 without the oversampler";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
}

/// ROVSM: "In continued mode, the accumulation restarts from the last valid
/// data", and "In resumed mode, the accumulation restarts from 0". With JOVSE
/// too "the regular oversampling mode is forced to resumed mode".
#[test]
fn an_injected_start_continues_or_restarts_the_oversampling() {
    for (cfgr2, regular, injected) in
        [(0, 2, 1), (ROVSM, 4, 1), (JOVSE, 4, 4), (JOVSE | ROVSM, 4, 4)]
    {
        let mut b = ready();
        b.four().regular(&[1]).injected(&[2], 0).set(reg::CFGR2, ROVSE | cfgr2 | ratio(4, 0));
        // The third conversion is under way.
        b.command(ADSTART).cycles(LATENCY + 2 * CONVERSION + 5).command(JADSTART);
        assert_eq!(b.until(JEOC), 4 + injected * CONVERSION);
        assert_eq!(b.get(reg::JDR[0]), 0x800 * injected as u32);
        assert_eq!(b.until(EOC), regular * CONVERSION);
        assert_eq!(b.get(reg::DR), 0x1000);
    }
    // JOVSE alone does not oversample the regular group.
    let mut b = ready();
    b.four().regular(&[1]).set(reg::CFGR2, JOVSE | ratio(4, 0));
    assert_eq!(b.converted(1), [0x400]);
}

/// Auto-injected mode: "This mode is available only when both regular and
/// injected oversampling active".
#[test]
fn jauto_oversamples_both_groups_or_none() {
    let what = "JAUTO in ADC1_CFGR1 with only one of ROVSE and JOVSE";
    for bits in [ROVSE, JOVSE] {
        let mut b = ready();
        b.regular(&[1]).set(reg::CFGR1, CFGR1_RESET | JAUTO).set(reg::CFGR2, bits);
        assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    }
    let mut b = ready();
    b.four().regular(&[1]).injected(&[2], 0).set(reg::CFGR1, CFGR1_RESET | JAUTO);
    b.set(reg::CFGR2, ROVSE | JOVSE | ratio(2, 0)).command(ADSTART);
    assert_eq!(b.until(JEOS), LATENCY + 4 * CONVERSION);
    assert_eq!([b.get(reg::DR), b.get(reg::JDR[0])], [0x800, 0x1000]);
}

/// What the manual leaves open.
#[test]
fn combinations_without_a_result_are_refused() {
    let mut b = ready();
    b.four().regular(&[1]).injected(&[2], 0).set(reg::GCOMP, GCOMP | 4096);
    b.set(reg::CFGR2, ROVSE | ratio(2, 0));
    let what = "GCOMP with ROVSE and injected conversions without ROVSM";
    assert_eq!(b.refused(reg::CR, ADVREGEN | JADSTART), what);
    // With ROVSM it is defined.
    let mut b = ready();
    b.four().regular(&[1]).injected(&[2], 0).set(reg::GCOMP, GCOMP | 4096);
    b.set(reg::CFGR2, ROVSE | ROVSM | ratio(2, 0)).command(JADSTART).us(4);
    assert_eq!(b.get(reg::JDR[0]), 0x800);
    for saturation in [SSAT, USAT] {
        let mut b = ready();
        b.four().regular(&[1]).set(reg::OFR[0], 1 | 1 << 27 | saturation);
        b.set(reg::CFGR2, ROVSE | ratio(2, 0)).command(ADSTART);
        let what = "SSAT or USAT in ADC1_OFRy with the oversampler";
        assert_eq!(b.fault(Time::from_us(5)), what);
    }
}

/// Figure 257: with TROVS "the ROVSM bit is ignored (resumed mode forced)". The
/// conversion that an injected start resets begins the oversampling anew.
#[test]
fn with_trovs_an_injected_start_restarts_the_oversampling() {
    for (interrupts, results) in [(false, 1), (true, 0)] {
        let mut b = ready();
        b.four().tim6(80).regular(&[1]).injected(&[2], 0);
        b.set(reg::CFGR2, ROVSE | TROVS | ratio(3, 0)).set(reg::CFGR1, CFGR1_RESET | BY_TIM6);
        // In the second conversion.
        b.command(ADSTART).run().cycles(2 * 80 + 10);
        if interrupts {
            b.command(JADSTART);
        }
        b.cycles(80 + 30);
        assert_eq!(b.get(reg::ISR) & EOC != 0, results > 0);
        b.cycles(80);
        assert_eq!((b.get(reg::ISR) & EOC, b.get(reg::DR)), (EOC, 0xC00));
    }
}
