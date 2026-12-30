//! Tests of the analog watchdogs: RM0456 rev 7 section 33.4.29.

use super::*;

/// The bench with watchdog `which` at a window, on channels 1 to 4.
fn bench_at(which: usize, low: u32, high: u32) -> Bench {
    let mut b = ready();
    b.four().regular(&[1, 2, 3, 4]).set(reg::LTR[which], low).set(reg::HTR[which], high);
    b
}

/// The flags AWD1 to AWD3 once the regular and the injected group are over.
fn seen(b: &mut Bench) -> u32 {
    b.command(ADSTART).us(8).command(JADSTART).us(3);
    b.get(reg::ISR) >> 7 & 0b111
}

/// Table 316: AWD1 guards the regular channels with AWD1EN, the injected ones
/// with JAWD1EN, and with AWD1SGL only that of AWD1CH. It "is set if the analog
/// voltage … is below a lower threshold or above a higher threshold".
#[test]
fn awd1_guards_the_channels_of_table_316() {
    let two = AWD1SGL | 2 << 26;
    // Channels 1 to 4 are regular, and 1 is injected.
    for (cfgr1, low, high, expected) in [
        (0, 0x2000, 0x3000, 0),
        (AWD1EN, 0x400, 0x1000, 0),
        (AWD1EN, 0x401, 0x1000, 1),
        (AWD1EN, 0x400, 0xFFF, 1),
        (JAWD1EN, 0x400, 0x400, 0),
        (JAWD1EN, 0x401, 0x1000, 1),
        (AWD1EN | two, 0x800, 0x800, 0),
        (AWD1EN | two, 0x801, 0x1000, 1),
        (JAWD1EN | two, 0x801, 0x1000, 0),
        (JAWD1EN | AWD1SGL | 1 << 26, 0x401, 0x1000, 1),
        (two, 0x801, 0x1000, 0),
    ] {
        let mut b = bench_at(0, low, high);
        b.injected(&[1], 0).set(reg::CFGR1, CFGR1_RESET | cfgr1);
        assert_eq!(seen(&mut b), expected, "{cfgr1:#x}, {low:#x} to {high:#x}");
    }
}

/// "The second and third analog watchdogs … can guard several selected
/// channels", of either group.
#[test]
fn awd2_and_awd3_guard_the_channels_of_their_masks() {
    for which in [1, 2] {
        for (mask, expected) in [(0, 0), (0b01100, 0), (0b00010, 1), (0b10000, 1)] {
            let mut b = bench_at(which, 0x800, 0xC00);
            b.injected(&[2], 0).set(reg::AWDCR[which - 1], mask);
            assert_eq!(seen(&mut b), expected << which, "{which}, {mask:#b}");
        }
        let mut b = bench_at(which, 0x401, 0xC00);
        b.injected(&[1], 0).set(reg::AWDCR[which - 1], 0b10).command(JADSTART).us(3);
        assert_eq!(b.get(reg::ISR) >> 7 & 0b111, 1 << which);
    }
}

/// "The LSBs of the programmed thresholds must be kept cleared, the internal
/// comparison being performed on the full 14-bit converted data (left
/// aligned)": table 317.
#[test]
fn a_watchdog_compares_left_aligned_data() {
    for (res, step) in [(0b01, 0x4), (0b10, 0x10), (0b11, 0x40)] {
        for (low, expected) in [(0x400, 0), (0x400 + step, 1)] {
            let mut b = bench_at(0, low, 0x1000);
            b.injected(&[1], 0).set(reg::CFGR1, CFGR1_RESET | AWD1EN | res << 2);
            assert_eq!(seen(&mut b), expected);
        }
        let mut b = bench_at(0, step / 2, 0x1000);
        b.set(reg::CFGR1, CFGR1_RESET | AWD1EN | res << 2).command(ADSTART);
        let what = "a threshold of ADC1's watchdogs with bits below its resolution (table 317)";
        assert_eq!(b.fault(Time::from_us(3)), what);
        // The reset value of ADC_HTR1 is above every result.
        let mut b = bench_at(0, 0x400, THRESHOLD);
        b.injected(&[1], 0).set(reg::CFGR1, CFGR1_RESET | AWD1EN | res << 2);
        assert_eq!(seen(&mut b), 0);
    }
}

/// Table 317: "The watchdog comparison is performed when the oversampling, the
/// gain compensation and the offset compensation are complete", but "on the
/// oversampled accumulated value before shifting".
#[test]
fn a_watchdog_compares_processed_data() {
    for (ofr, gcomp, cfgr2, value) in [
        (0x100 | 1 << 27, 0, 0, 0x300),
        (0, GCOMP | 8192, 0, 0x800),
        (0, 0, ROVSE | 7 << 16 | 3 << 5, 0x2000),
        (0, 0, 2 << 28, 0x400),
    ] {
        for (low, expected) in [(value, 0), (value + 1, 1)] {
            let mut b = bench_at(0, low, THRESHOLD);
            b.regular(&[1]).injected(&[2], 0).set(reg::OFR[0], ofr).set(reg::GCOMP, gcomp);
            b.set(reg::CFGR2, cfgr2).set(reg::CFGR1, CFGR1_RESET | AWD1EN).command(ADSTART).us(15);
            assert_eq!(b.get(reg::ISR) >> 7 & 0b111, expected, "{value:#x}");
        }
    }
    let mut b = bench_at(0, 0, 0x1000);
    b.set(reg::OFR[0], 0x401 | 1 << 27).set(reg::CFGR1, CFGR1_RESET | AWD1EN).command(ADSTART);
    assert_eq!(b.fault(Time::from_us(3)), "a negative result under a watchdog of ADC1");
    let mut b = bench_at(0, 0, 0x1000);
    b.set(reg::GCOMP, GCOMP | 4096).set(reg::CFGR2, ROVSE | 1 << 16);
    b.set(reg::CFGR1, CFGR1_RESET | AWD1EN).command(ADSTART);
    let what = "a watchdog of ADC1 on the oversampler with GCOMP";
    assert_eq!(b.fault(Time::from_us(5)), what);
}

/// Section 33.6.21, AWDFILT1: "two consecutive detection generates an AWDx
/// flag" with 001, and so on. One inside starts the count over.
#[test]
fn awdfilt1_waits_for_several_results_outside() {
    let mut b = ready();
    b.four().regular(&[1]).set(reg::LTR[0], 0x401).set(reg::HTR[0], 0x1000 | 2 << 29);
    b.set(reg::CFGR1, CFGR1_RESET | AWD1EN);
    let mut flag = |sixteenths: f64| {
        b.volts("PC0", VDDA * sixteenths / 16.0).converted(1);
        b.get(reg::ISR) & AWD1 != 0
    };
    let seen = [1.0, 1.0, 2.0, 1.0, 1.0, 1.0].map(&mut flag);
    assert_eq!(seen, [false, false, false, false, false, true]);
    let what = "AWDFILT1 in ADC1_HTR1 with several channels in the sequence";
    b.regular(&[1, 2]);
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    // It does not matter to a group that AWD1 does not guard.
    let mut b = ready();
    b.four().regular(&[1, 2]).set(reg::HTR[0], 2 << 29);
    assert_eq!(b.converted(2), [0x400, 0x800]);
}

/// "New thresholds" written during a conversion count from the next one: "the
/// watchdog function is masked for this conversion".
#[test]
fn new_thresholds_count_from_the_next_conversion() {
    for register in [reg::LTR[0], reg::HTR[0]] {
        let value = if register == reg::LTR[0] { 0x401 } else { 0x3FF };
        let mut b = ready();
        b.four().regular(&[1]).set(reg::CFGR1, CFGR1_RESET | AWD1EN | CONT).command(ADSTART);
        b.cycles(10).set(register, value).cycles(LATENCY + CONVERSION);
        assert_eq!(b.get(reg::ISR) & (EOC | AWD1), EOC);
        b.cycles(CONVERSION);
        assert_eq!(b.get(reg::ISR) & AWD1, AWD1);
    }
}

/// "ADC_AWDx_OUT is … set when a guarded conversion is outside the programmed
/// thresholds" and "reset after the end of the next guarded conversion which is
/// inside". The flag does not matter, and ADDIS resets it.
#[test]
fn the_signal_follows_the_guarded_channel() {
    for (which, signal) in AWD.into_iter().enumerate() {
        let mut b = ready();
        b.four().regular(&[1]).set(reg::LTR[which], 0x401);
        if which == 0 {
            b.set(reg::CFGR1, CFGR1_RESET | AWD1EN);
        } else {
            b.set(reg::AWDCR[which - 1], 0b10);
        }
        b.converted(1);
        assert_eq!((b.rises(signal).len(), b.went(signal, Level::Low).len()), (1, 1));
        b.set(reg::ISR, FLAGS).volts("PC0", 2.0).converted(1);
        assert_eq!(b.went(signal, Level::Low).len(), 2);
        b.volts("PC0", 0.0).converted(1);
        assert_eq!(b.rises(signal).len(), 2);
        b.us(1).command(ADDIS);
        assert_eq!(b.went(signal, Level::Low).len(), 3);
    }
}

/// ES0587 rev 6 section 2.5.1: "ADC_AWDx_OUT is … also reset at the end of
/// conversion of non-guarded channels."
#[test]
fn a_channel_that_is_not_guarded_resets_the_signal() {
    let mut b = ready();
    b.four().regular(&[1, 2]).set(reg::LTR[1], 0x401).set(reg::AWDCR[0], 0b10).converted(2);
    let (rise, fall) = (b.rises(AWD[1])[0], b.went(AWD[1], Level::Low)[1]);
    assert_eq!(fall - rise, CYCLE * CONVERSION);
}

/// Tables 539 and 564: ETRSEL of TIM1 and TIM8 has adc1_awd1 to adc1_awd3 as 8
/// to 10, and that of TIM3 as 11 to 13. Here they trigger the counter.
#[test]
fn the_signals_are_external_triggers_of_timers() {
    for (base, enable, bit, first) in [
        (0x4001_2C00, APB2ENR, 11, 8),
        (0x4001_3400, APB2ENR, 13, 8),
        (0x4000_0400, APB1ENR1, 1, 11),
    ] {
        for which in 0..3 {
            let mut b = ready();
            // TIMx_AF1's ETRSEL, and TIMx_SMCR's TS for ETRF and SMS for the
            // trigger mode.
            b.or(enable, 1 << bit).us(1).put(base + 0x60, (first + which) << 14);
            b.put(base + 8, 0b111 << 4 | 0b110);
            b.four().regular(&[1]).set(reg::LTR[which as usize], 0x401);
            match which {
                0 => b.set(reg::CFGR1, CFGR1_RESET | AWD1EN),
                which => b.set(reg::AWDCR[which as usize - 1], 0b10),
            };
            assert_eq!(b.mcu.read(base, Size::Word).unwrap() & 1, 0);
            b.converted(1);
            b.us(1);
            assert_eq!(b.mcu.read(base, Size::Word).unwrap() & 1, 1, "{base:#x}, {which}");
        }
    }
}

/// A watchdog has nothing to compare for a pin without a voltage.
#[test]
fn an_unknown_result_under_a_watchdog_is_a_finding() {
    let mut b = ready();
    b.allow(FindingKind::FloatingInput).allow(FindingKind::UndefinedRegister);
    b.regular(&[1]).set(reg::CFGR1, CFGR1_RESET | AWD1EN).command(ADSTART).us(3);
    assert_eq!(b.kinds(), [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
}

/// Table 139: adc1_awd1 is trigger 58 of the GPDMA. Here it lets a channel copy
/// a word.
#[test]
fn the_signal_of_awd1_triggers_the_gpdma() {
    use crate::dma::u5::{EN, SWREQ, reg as channel};
    const GPDMA1: u32 = 0x4002_0000;
    const SRAM1: u32 = 0x2000_0000;
    let mut b = ready();
    b.or(AHB1ENR, 1).us(1).put(SRAM1, 0x1234_5678).put(SRAM1 + 4, 0);
    b.put(GPDMA1 + channel::TR1, 0b10 | 0b10 << 16);
    b.put(GPDMA1 + channel::TR2, SWREQ | 58 << 16 | 0b01 << 24).put(GPDMA1 + channel::BR1, 4);
    b.put(GPDMA1 + channel::SAR, SRAM1).put(GPDMA1 + channel::DAR, SRAM1 + 4);
    b.put(GPDMA1 + channel::CR, EN).four().regular(&[1]);
    b.set(reg::CFGR1, CFGR1_RESET | AWD1EN).converted(1);
    assert_eq!(b.us(1).mcu.read(SRAM1 + 4, Size::Word), Ok(0));
    b.set(reg::LTR[0], 0x401).converted(1);
    assert_eq!(b.us(1).mcu.read(SRAM1 + 4, Size::Word), Ok(0x1234_5678));
}

/// Section 33.4.30: with the oversampler, "the RES\[1:0\] bits are ignored. The
/// comparison is always done using the full 25-bit values".
#[test]
fn a_watchdog_on_the_oversampler_ignores_res() {
    for (low, expected) in [(0x300, 0), (0x301, AWD1)] {
        let mut b = bench_at(0, low, THRESHOLD);
        b.regular(&[1]).set(reg::CFGR2, ROVSE | 2 << 16);
        b.set(reg::CFGR1, CFGR1_RESET | AWD1EN | 0b01 << 2).command(ADSTART).us(6);
        assert_eq!(b.get(reg::ISR) & (EOC | AWD1), EOC | expected);
    }
}
