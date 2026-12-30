//! Tests of ADC4's watchdogs and its oversampler: RM0456 rev 7 sections 34.4.25
//! and 34.4.26.

use super::*;

/// Section 34.7.7: HT1 and LT1.
fn window(low: u32, high: u32) -> u32 {
    high << 16 | low
}

/// AWDx.
fn flag(which: usize) -> u32 {
    AWD1 << which
}

/// The bench converting channels 1 to 4 once, with `cfgr1`, and AWDx for them.
fn guarded(cfgr1: u32, awdcr: [u32; 2], windows: [u32; 3]) -> u32 {
    let mut b = bench();
    b.calibrated().four().set(reg::CFGR1, cfgr1 | OVRMOD).set(reg::CHSELR, 0b1_1110);
    for (register, value) in reg::AWDTR.into_iter().zip(windows) {
        b.set(register, value);
    }
    b.set(reg::AWDCR[0], awdcr[0]).set(reg::AWDCR[1], awdcr[1]);
    b.command(ADEN).us(10).command(ADSTART).us(30);
    b.get(reg::ISR) >> 7 & 0b111
}

/// Table 334: AWD1 guards no channel, all, or that of AWD1CH, and "is set if
/// the analog voltage … is below a lower threshold or above a higher
/// threshold".
#[test]
fn awd1_guards_one_channel_or_all() {
    let all = window(0, 0xFFF);
    for (cfgr1, low, high, expected) in [
        (0, 0x200, 0x300, 0),
        (AWD1EN, 0x100, 0x400, 0),
        (AWD1EN, 0x101, 0x400, 1),
        (AWD1EN, 0x100, 0x3FF, 1),
        (AWD1EN | AWD1SGL | 2 << 26, 0x200, 0x200, 0),
        (AWD1EN | AWD1SGL | 2 << 26, 0x201, 0x300, 1),
        (AWD1SGL | 2 << 26, 0x201, 0x300, 0),
    ] {
        let seen = guarded(cfgr1, [0; 2], [window(low, high), all, all]);
        assert_eq!(seen, expected, "{cfgr1:#x}, {low:#x} to {high:#x}");
    }
}

/// "The second and third analog watchdogs … can guard several selected
/// channels by programming the AWDxCHy".
#[test]
fn awd2_and_awd3_guard_the_channels_of_their_masks() {
    let (all, narrow) = (window(0, 0xFFF), window(0x200, 0x300));
    for (awdcr, expected) in [
        ([0, 0], 0b000),
        ([0b1100, 0], 0b000),
        ([0b0010, 0], 0b010),
        ([0b1_0000, 0b1100], 0b010),
        ([0b1100, 0b1_0000], 0b100),
    ] {
        assert_eq!(guarded(0, awdcr, [all, narrow, narrow]), expected, "{awdcr:?}");
    }
}

/// Table 333: the comparison is of the raw data, left-aligned to 12 bits,
/// "before any alignment calculation", and the lowest bits of the thresholds
/// have to be clear.
#[test]
fn a_watchdog_compares_left_aligned_data() {
    let all = window(0, 0xFFF);
    for (res, align) in [(0b01, 0), (0b10, ALIGN), (0b11, 0)] {
        for (low, expected) in [(0x100, 0), (0x140, 1)] {
            let cfgr1 = AWD1EN | res << 2 | align;
            assert_eq!(guarded(cfgr1, [0; 2], [window(low, 0x400), all, all]), expected);
        }
    }
    let mut b = bench();
    b.calibrated().four().set(reg::CFGR1, AWD1EN | 0b11 << 2).set(reg::CHSELR, 0b10);
    b.set(reg::AWDTR[0], window(0x20, 0x400)).command(ADEN).us(10).command(ADSTART);
    let what = "a threshold of ADC4's watchdogs with bits below its resolution (table 333)";
    assert_eq!(b.fault(Time::from_us(10)), what);
}

/// Figures 299 and 301: ADC_AWDx_OUT rises and falls "two ADC_CLK clock cycles
/// after the comparison", does not change for a channel that is not guarded,
/// and not as firmware clears AWDx.
#[test]
fn a_watchdogs_signal_follows_the_guarded_conversions() {
    for (which, signal) in AWD.into_iter().enumerate() {
        let mut b = ready();
        b.four().tim6(80).set(reg::CHSELR, 0b110);
        b.set(reg::AWDTR[which], window(0, 0x180));
        let cfgr1 = if which == 0 { AWD1EN | AWD1SGL | 1 << 26 } else { 0 };
        if which > 0 {
            b.set(reg::AWDCR[which - 1], 0b10);
        }
        b.set(reg::CFGR1, cfgr1 | BY_TIM6 | DMAEN | OVRMOD).command(ADSTART).run().us(10);
        // Channel 1 inside, outside twice, and inside again. Channel 2 is
        // outside.
        for sixteenths in [1.0, 2.0, 2.0, 1.0] {
            b.volts("PC0", VDDA * sixteenths / 16.0).us(20);
            b.set(reg::ISR, flag(which));
        }
        b.us(20);
        let triggers = b.rises("TIM6_TRGO");
        let delay = CYCLE * (4 + 14 + 2);
        assert_eq!(b.rises(signal), [triggers[1] + delay], "{signal}");
        let last = *b.went(signal, Level::Low).last().unwrap();
        assert_eq!(last, triggers[3] + delay);
    }
}

/// "ADC_AWDx_OUT is also reset when disabling the ADC".
#[test]
fn addis_resets_a_watchdogs_signal() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, AWD1EN);
    b.set(reg::AWDTR[0], window(0, 0x80)).command(ADSTART).us(10).command(ADSTP);
    let net = b.mcu.nets().find(AWD[0]).unwrap();
    assert_eq!(b.mcu.nets().level(net), Level::High);
    b.command(ADDIS).cycles(1);
    assert_eq!(b.mcu.nets().level(net), Level::Low);
}

/// "If HTx and LTx bits are programmed during the ADC guarded channel
/// conversion, the watchdog function is masked for this conversion."
#[test]
fn new_thresholds_count_from_the_next_conversion() {
    let mut b = ready();
    b.four().set(reg::CHSELR, 0b10).set(reg::CFGR1, AWD1EN).command(ADSTART).us(2);
    b.set(reg::AWDTR[0], window(0, 0x80)).us(10);
    assert_eq!(b.get(reg::ISR) & (AWD1 | EOC), EOC);
    b.command(ADSTART).us(10);
    assert_eq!(b.get(reg::ISR) & AWD1, AWD1);
}

/// Table 539: tim_etr11 to tim_etr13 of TIM1 and TIM8 are adc4_awd1 to
/// adc4_awd3.
#[test]
fn a_watchdogs_signal_is_etr_of_tim1_and_tim8() {
    for (tim, bit) in [(0x4001_2C00, 11), (0x4001_3400, 13)] {
        for which in 0..3 {
            let mut b = ready();
            b.or(APB2ENR, 1 << bit).us(1);
            // TIMx_AF1's ETRSEL, SMCR's ECE and CR1's CEN.
            b.put(tim + 0x60, (0b1011 + which as u32) << 14).put(tim + 8, 1 << 14).put(tim, 1);
            b.four().set(reg::CHSELR, 0b10).set(reg::AWDTR[which], window(0, 0x80));
            if which == 0 {
                b.set(reg::CFGR1, AWD1EN);
            } else {
                b.set(reg::AWDCR[which - 1], 0b10);
            }
            assert_eq!(b.mcu.read(tim + 0x24, Size::Word), Ok(0));
            b.command(ADSTART).us(10);
            assert_eq!(b.mcu.read(tim + 0x24, Size::Word), Ok(1), "{tim:#x}, {which}");
        }
    }
}

// ---- the oversampler ----

/// Table 335, for raw data of 0xFFF, and the example of figure 304.
#[test]
fn a_sum_is_shifted_and_rounded() {
    let maxima = [
        [0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200, 0x0100, 0x0080, 0x0040, 0x0020],
        [0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200, 0x0100, 0x0080, 0x0040],
        [0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200, 0x0100, 0x0080],
        [0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200, 0x0100],
        [0xFFE0, 0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200],
        [0xFFC0, 0xFFE0, 0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400],
        [0xFF80, 0xFFC0, 0xFFE0, 0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800],
        [0xFF00, 0xFF80, 0xFFC0, 0xFFE0, 0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF],
    ];
    for (ratio, row) in maxima.into_iter().enumerate() {
        for (shift, expected) in row.into_iter().enumerate() {
            assert_eq!(oversampled(0xFFF * (2 << ratio), shift as u32), expected);
        }
    }
    assert_eq!(oversampled(0x3_B7D7, 5), 0x1DBF);
}

/// "New data are provided every N conversion, with an equivalent delay equal to
/// N x tCONV", and "the ALIGN bit in ADC_CFGR1 is ignored".
#[test]
fn the_oversampler_adds_up_conversions_of_a_channel() {
    for ovsr in 0..8 {
        let mut b = ready();
        let ratio = 2 << ovsr;
        b.four().tim6(5000).set(reg::CHSELR, 0b110).set(reg::CFGR2, OVSE | ovsr << 2 | LFTRIG);
        b.set(reg::CFGR1, BY_TIM6 | DMAEN | ALIGN).command(ADSTART).run();
        b.us(1250 + 3 + 14 * ratio / 4);
        assert_eq!(b.get(reg::DR), (0x100 * ratio as u32) & 0xFFFF, "{ratio}");
        assert_eq!(b.latency(), CYCLE * (6 + 14 * ratio));
        assert_eq!(b.get(reg::ISR) & (EOSMP | EOS), EOSMP);
        b.us(2 + 14 * ratio / 4);
        assert_eq!(b.get(reg::DR), (0x200 * ratio as u32) & 0xFFFF, "{ratio}");
        assert_eq!(b.get(reg::ISR) & EOS, EOS);
    }
}

/// "The reduced conversion values … are accumulated".
#[test]
fn the_oversampler_adds_up_results_of_fewer_bits() {
    let mut b = bench();
    b.calibrated().four().set(reg::CFGR1, 0b10 << 2).set(reg::CFGR2, OVSE | 1 << 2 | 1 << 5);
    b.set(reg::CHSELR, 0b1000).command(ADEN).us(10);
    // Four times 0x30, halved.
    assert_eq!(b.converted(1), [0x60]);
}

/// Figure 305: with TOVS, "Each oversampled conversion for a channel needs a
/// trigger", and DISCEN counts as set.
#[test]
fn tovs_has_a_trigger_for_each_conversion() {
    let mut b = ready();
    b.four().tim6(80).set(reg::CHSELR, 0b110).set(reg::CFGR2, OVSE | 1 << 2 | TOVS);
    b.set(reg::CFGR1, BY_TIM6 | DMAEN).command(ADSTART).run().us(10);
    for trigger in 1..=8 {
        b.us(20);
        let isr = b.get(reg::ISR) & (EOC | EOS);
        let expected = if trigger % 4 == 0 { EOC } else { 0 };
        assert_eq!(isr & EOC, expected, "{trigger}");
        assert_eq!(isr & EOS != 0, trigger == 8);
        if trigger % 4 == 0 {
            assert_eq!(b.get(reg::DR), 0x100 * trigger);
        }
    }
    let what = "TOVS in ADC4_CFGR2 without OVSE or without a hardware trigger";
    for (cfgr1, cfgr2) in [(0, OVSE | TOVS), (BY_TIM6, TOVS)] {
        let mut b = ready();
        b.set(reg::CFGR1, cfgr1).set(reg::CFGR2, cfgr2).set(reg::CHSELR, 0b10);
        assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    }
}

/// "The comparison is performed on the most significant 12 bits of the 16 bits
/// oversampled results ADC_DR[15:4]", and "the RES[1:0] bits are ignored".
#[test]
fn a_watchdog_compares_the_highest_bits_of_an_oversampled_result() {
    for (high, expected) in [(0x3F, AWD1), (0x40, 0)] {
        // Four times 0x100 is 0x400, and sixteen times 0x40 with 10 bits.
        for (res, ovsr) in [(0, 1), (0b01, 3)] {
            let mut b = bench();
            b.calibrated().four().set(reg::CHSELR, 0b10).set(reg::CFGR2, OVSE | ovsr << 2);
            b.set(reg::CFGR1, AWD1EN | res << 2).set(reg::AWDTR[0], window(0, high));
            assert_eq!(b.command(ADEN).us(10).converted(1), [0x400]);
            assert_eq!(b.get(reg::ISR) & AWD1, expected);
        }
    }
}
