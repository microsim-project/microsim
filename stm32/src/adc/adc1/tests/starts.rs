//! Tests of regular conversions: their starts, timing, channels and sequences.

use super::*;

/// The signals of table 307 or 308, as the model names them.
fn signals(names: &str, first: u32) -> Vec<(u32, trigger::Input)> {
    let input = |name: &str| match name.strip_prefix("exti") {
        Some(line) => trigger::Input::Exti(line.parse().unwrap()),
        None => {
            let name = name.to_uppercase().replace("_OC", "_CH").replace("_OUT1", "_OUT");
            trigger::Input::Signal(name.leak())
        }
    };
    names.split(' ').enumerate().map(|(at, name)| (first + at as u32, input(name))).collect()
}

/// Tables 307 and 308.
#[test]
fn the_triggers_have_the_numbers_of_the_manual() {
    let regular = [
        signals("tim1_oc1 tim1_oc2 tim1_oc3 tim2_oc2 tim3_trgo tim4_oc4 exti11 tim8_trgo", 0),
        signals("tim8_trgo2 tim1_trgo tim1_trgo2 tim2_trgo tim4_trgo tim6_trgo tim15_trgo", 8),
        signals("tim3_oc4 exti15", 15),
        signals("lptim1_ch1 lptim2_ch1 lptim3_ch1 lptim4_out1", 18),
    ];
    let injected = [
        signals("tim1_trgo tim1_oc4 tim2_trgo tim2_oc1 tim3_oc4 tim4_trgo exti15 tim8_oc4", 0),
        signals("tim1_trgo2 tim8_trgo tim8_trgo2 tim3_oc3 tim3_trgo tim3_oc1 tim6_trgo", 8),
        signals("tim15_trgo", 15),
        signals("lptim1_ch2 lptim2_ch2 lptim3_ch1 lptim4_out1", 18),
    ];
    assert_eq!(format!("{TRIGGERS:?}"), format!("{:?}", regular.concat()));
    assert_eq!(format!("{INJECTED_TRIGGERS:?}"), format!("{:?}", injected.concat()));
}

/// Every signal of the tables is one that a model drives.
#[test]
fn each_trigger_exists() {
    let b = bench();
    for (_, input) in TRIGGERS.iter().chain(INJECTED_TRIGGERS) {
        if let trigger::Input::Signal(name) = input {
            let net = b.mcu.nets().find(name).unwrap();
            assert!(b.mcu.nets().driver_count(net) > 0, "{name}");
        }
    }
}

/// DS14216 table 105, tLATR: 3, 7 and 13 for PRESC 0 to 2, here in cycles of
/// the kernel clock, and then tS and tSAR.
#[test]
fn the_latency_of_a_trigger_is_that_of_the_datasheet() {
    for (presc, divider, latency) in [(0, 1, 3), (1, 2, 7), (2, 4, 13)] {
        let mut b = bench();
        b.allow(FindingKind::ClockFrequency).set(reg::CCR, presc << 18).power().command(ADCAL);
        b.us(230).command(ADEN).us(15).tim6(320).four().regular(&[1]);
        b.set(reg::CFGR1, CFGR1_RESET | BY_TIM6 | DMA_CIRCULAR).command(ADSTART).run().us(35);
        let taken = b.rises("ADC1_DMA")[0] - b.rises("TIM6_TRGO")[0];
        assert_eq!(taken, CYCLE * (latency + CONVERSION * divider), "PRESC {presc}");
    }
}

/// Section 33.4.17 and table 312: "TCONV = TSMPL + TSAR". A start by software
/// has the latency of a trigger. Section 33.4.12: EOSMP is set at the end of
/// the sampling.
#[test]
fn a_conversion_takes_its_sampling_time_and_the_bits() {
    let samplings = [5, 6, 12, 20, 36, 68, 391, 814];
    for (smp, sampling) in (0..).zip(samplings) {
        for (res, sar) in (0..).zip([17, 15, 13, 11]) {
            let mut b = ready();
            b.four().regular(&[1]).set(reg::SMPR[0], smp << 3);
            b.set(reg::CFGR1, CFGR1_RESET | res << 2).command(ADSTART);
            assert_eq!(b.get(reg::CR), ADVREGEN | ADEN | ADSTART);
            assert_eq!(b.until(EOSMP), LATENCY + sampling);
            assert_eq!(b.until(EOC), sar);
        }
    }
}

/// Section 33.6.7: SMP10 to SMP19 are in ADC_SMPR2.
#[test]
fn each_channel_has_its_sampling_time() {
    for (channel, pin) in [(9, "PA4"), (10, "PA5"), (12, "PA7")] {
        let mut b = ready();
        b.volts(pin, 1.0).regular(&[channel]);
        b.set(reg::SMPR[channel as usize / 10], 3 << (3 * (channel % 10))).command(ADSTART);
        assert_eq!(b.until(EOSMP), LATENCY + 20);
    }
}

/// DS14216 table 27, and the order of SQ1 to SQ16 in ADC_SQR1 to ADC_SQR4.
#[test]
fn each_pin_has_its_channel_and_its_place() {
    let pins = [
        ("PC0", 1),
        ("PC1", 2),
        ("PC2", 3),
        ("PC3", 4),
        ("PA0", 5),
        ("PA1", 6),
        ("PA2", 7),
        ("PA3", 8),
        ("PA4", 9),
        ("PA5", 10),
        ("PA6", 11),
        ("PA7", 12),
        // The package lacks PC4 and PC5, channels 13 and 14.
        ("PB0", 15),
        ("PB1", 16),
        ("PB2", 17),
    ];
    let mut b = ready();
    for (pin, channel) in pins {
        b.volts(pin, VDDA * f64::from(channel) / 32.0);
    }
    let mut channels: Vec<u32> = pins.iter().rev().map(|&(_, channel)| channel).collect();
    channels.push(9);
    b.regular(&channels);
    let expected: Vec<u32> = channels.iter().map(|channel| channel * 0x200).collect();
    assert_eq!(b.converted(16), expected);
    let what = "a channel of ADC1 that the package has no pin for";
    assert_eq!(b.regular(&[13]).refused(reg::CR, ADVREGEN | ADSTART), what);
}

/// Table 312: 14, 12, 10 and 8 bits. The highest code is that of VREF+.
#[test]
fn a_result_has_the_bits_of_res() {
    for (res, expected) in [(0, [0x1000, 0x3FFF, 0]), (1, [0x400, 0xFFF, 0])] {
        let mut b = ready();
        b.set(reg::CFGR1, CFGR1_RESET | res << 2).regular(&[1]);
        let mut code = |volts: f64| b.volts("PC0", volts).converted(1)[0];
        assert_eq!([VDDA / 4.0, VDDA, 0.0].map(&mut code), expected);
        assert_eq!(code(VDDA + 0.1), expected[1]);
    }
    for (res, expected) in [(2, 0x100), (3, 0x40)] {
        let mut b = ready();
        b.set(reg::CFGR1, CFGR1_RESET | res << 2).regular(&[1]).volts("PC0", VDDA / 4.0);
        assert_eq!(b.converted(1), [expected]);
    }
}

/// Table 306, and section 33.4.32: VREFINT, 1.215 V typically, VBAT / 4, and
/// the sensor, 752 mV at 30 °C.
#[test]
fn channels_0_18_and_19_are_inside_the_chip() {
    let mut b = bench_of(asleep(config().temperature(30.0)));
    b.set(reg::CCR, VREFEN | VBATEN | VSENSESEL).on().regular(&[0, 18, 19]);
    b.set(reg::SMPR[0], 7).set(reg::SMPR[1], 0o77 << 24);
    let code = |volts: f64| (volts / VDDA * 16384.0).round() as u32;
    assert_eq!(b.converted(3), [code(1.215), 0x1000, code(0.752)]);
    for (channel, what) in [
        (0, "a conversion of VREFINT with VREFEN in the ADC's CCR clear"),
        (18, "a conversion of VBAT with VBATEN in the ADC's CCR clear"),
        (19, "a conversion of VSENSE with VSENSESEL in the ADC's CCR clear"),
    ] {
        assert_eq!(ready().regular(&[channel]).refused(reg::CR, ADVREGEN | ADSTART), what);
    }
}

/// Section 33.4.7: the result is of VINP[i] - VINN[i], and 0x2000 stands for
/// 0. Figure 223 has the next channel's pin as VINN.
#[test]
fn a_differential_channel_converts_a_difference() {
    let mut b = bench();
    b.set(reg::DIFSEL, 1 << 2).on().regular(&[2]);
    for (positive, negative, expected) in
        [(0.5, 0.5, 0x2000), (0.75, 0.25, 0x3000), (0.125, 0.875, 0x800), (1.0, 0.0, 0x3FFF)]
    {
        b.volts("PC1", VDDA * positive).volts("PC2", VDDA * negative);
        assert_eq!(b.converted(1), [expected]);
    }
    // PC4, the negative input of channel 12, is not on the package.
    let mut b = bench();
    b.set(reg::DIFSEL, 1 << 12).on().regular(&[12]);
    let what = "a channel of ADC1 that the package has no pin for";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    // DS14216 table 105, VCMIV: within 10 % of VREF+ / 2.
    let what = "a differential conversion of ADC1 whose inputs are not biased at VREF+ / 2 within \
                10 %";
    for (ends, is_refused) in [(0.44, true), (0.46, false), (0.54, false), (0.56, true)] {
        let mut b = bench();
        b.set(reg::DIFSEL, 1 << 2).on().regular(&[2]);
        b.volts("PC1", VDDA * ends).volts("PC2", VDDA * ends).command(ADSTART);
        if is_refused {
            assert_eq!(b.fault(Time::from_us(3)), what);
        } else {
            assert_eq!(b.result(), 0x2000);
        }
    }
}

/// Section 33.4.12: "For each channel selected through SQRx or JSQRx bits, the
/// corresponding ADC_PCSEL bit must be configured in advance." There is no
/// channel 20.
#[test]
fn a_channel_has_to_be_there_and_preselected() {
    let mut b = ready();
    b.set(reg::SQR[0], 1 << 6);
    let what = "a conversion of a channel whose bit in ADC1_PCSEL is clear";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    let mut b = ready();
    assert_eq!(b.set(reg::SQR[0], 20 << 6).refused(reg::CR, ADVREGEN | ADSTART), RESERVED[0]);
}

/// Section 13.3.2 has an ADC's pin in analog mode. One that floats is a
/// finding.
#[test]
fn a_pin_has_to_be_analog_and_have_a_voltage() {
    const GPIOC_MODER: u32 = 0x4202_0800;
    let mut b = ready();
    b.allow(FindingKind::FloatingInput).allow(FindingKind::UndefinedRegister);
    b.regular(&[1]).converted(1);
    assert_eq!(b.kinds(), [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
    let mut b = ready();
    // An input.
    b.or(AHB2ENR1, 1 << 2).us(1).four().regular(&[1]).put(GPIOC_MODER, 0xFFFF_FFFC);
    let what = "an ADC channel on a pin that is not in analog mode";
    assert_eq!(b.command(ADSTART).fault(Time::from_us(3)), what);
}

// ---- sequences ----

/// Section 33.4.15: "the ADC performs once all the regular conversions of the
/// channels and then automatically restarts and continuously converts each
/// conversion of the sequence". They follow without a gap.
#[test]
fn a_continuous_sequence_goes_on_until_adstp() {
    let mut b = ready();
    b.four().regular(&[1, 2]).set(reg::CFGR1, CFGR1_RESET | CONT);
    assert_eq!(b.converted(5), [0x400, 0x800, 0x400, 0x800, 0x400]);
    assert_eq!(b.until(EOC), CONVERSION);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN | ADSTART);
    assert_eq!(b.command(ADSTP).get(reg::CR), ADVREGEN | ADEN);
    b.get(reg::DR);
    assert_eq!(b.us(5).get(reg::ISR) & EOC, 0);
}

/// Section 33.4.14: EOS is set at the end of the sequence, and by section
/// 33.4.16 ADSTART is cleared with it after a start by software.
#[test]
fn a_single_sequence_ends_with_eos() {
    let mut b = ready();
    b.four().regular(&[1, 2]).command(ADSTART);
    b.cycles(LATENCY + CONVERSION);
    assert_eq!((b.get(reg::ISR) & (EOC | EOS), b.get(reg::CR) & ADSTART), (EOC, ADSTART));
    b.cycles(CONVERSION);
    assert_eq!((b.get(reg::ISR) & (EOC | EOS), b.get(reg::CR) & ADSTART), (EOC | EOS, 0));
    assert_eq!([b.get(reg::DR), b.get(reg::DR)], [0x400, 0x800]);
    // With a trigger, "the ADSTART bit is not cleared".
    let mut b = ready();
    b.four().tim6(160).regular(&[1]).set(reg::CFGR1, CFGR1_RESET | BY_TIM6);
    b.command(ADSTART).run().us(15);
    assert_eq!((b.get(reg::ISR) & EOS, b.get(reg::CR) & ADSTART), (EOS, ADSTART));
    // The next trigger converts again.
    b.get(reg::DR);
    b.us(10);
    assert_eq!(b.get(reg::ISR) & EOC, EOC);
}

/// Section 33.4.20, discontinuous mode: with DISCNUM of 2 channels, three
/// triggers convert five, and the next starts over.
#[test]
fn a_discontinuous_sequence_converts_some_channels_for_each_start() {
    for is_triggered in [false, true] {
        let mut b = ready();
        let trigger = if is_triggered { BY_TIM6 } else { 0 };
        let cfgr1 = CFGR1_RESET | DISCEN | 1 << 17 | trigger;
        b.four().regular(&[1, 2, 3, 4, 1]).set(reg::CFGR1, cfgr1);
        if is_triggered {
            b.tim6(320).command(ADSTART).run().us(10);
        }
        for expected in [vec![0x400, 0x800], vec![0xC00, 0x1000], vec![0x400], vec![0x400, 0x800]] {
            if is_triggered {
                b.us(20)
            } else {
                b.command(ADSTART).us(10)
            };
            let mut results = Vec::new();
            while b.get(reg::ISR) & EOC != 0 {
                results.push(b.get(reg::DR));
                b.cycles(1);
            }
            // EOC is clear after each read, though the FIFO has more.
            while results.len() < expected.len() {
                results.push(b.get(reg::DR));
            }
            assert_eq!(results, expected);
            let is_end = expected.len() == 1;
            assert_eq!(b.get(reg::ISR) & EOS != 0, is_end);
            assert_eq!(b.get(reg::CR) & ADSTART != 0, is_triggered);
            b.set(reg::ISR, EOS);
        }
    }
    // "It is not possible to have both discontinuous mode and continuous mode
    // enabled."
    let mut b = ready();
    b.regular(&[1]).set(reg::CFGR1, CFGR1_RESET | DISCEN | CONT);
    let what = "CONT together with DISCEN or TROVS in ADC1_CFGR1 and ADC1_CFGR2";
    assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
}

/// Table 310: EXTEN takes rising edges, falling ones or both, here those of the
/// pin of line 11.
#[test]
fn exten_selects_the_edges() {
    for (exten, expected) in [(0b01, [1, 1]), (0b10, [0, 1]), (0b11, [1, 2])] {
        let mut b = ready();
        // PA11 on line 11.
        b.or(AHB2ENR1, 1).us(1).put(0x4202_0000, 0xFF3F_FFFF).volts("PA11", 0.0);
        b.four().regular(&[1]).set(reg::CFGR1, CFGR1_RESET | exten << 10 | 6 << 5);
        b.command(ADSTART).us(1);
        let mut seen = 0;
        for (level, expected) in [(VDDA, expected[0]), (0.0, expected[1])] {
            b.volts("PA11", level).us(5);
            seen += u32::from(b.get(reg::ISR) & EOC != 0);
            b.get(reg::DR);
            assert_eq!(seen, expected, "{exten:#b}");
        }
    }
}

/// Section 33.4.19: "Any hardware trigger which occurs while a conversion is
/// ongoing are ignored."
#[test]
fn a_trigger_during_a_conversion_is_ignored() {
    let mut b = ready();
    // The conversion takes 25 cycles, and the triggers come each 20.
    b.tim6(20).four().regular(&[1]).set(reg::CFGR1, CFGR1_RESET | BY_TIM6 | DMA_CIRCULAR);
    b.command(ADSTART).run().cycles(20 * 6 + 10);
    let taken = b.get(reg::ISR) & EOC;
    let mut results = 0;
    for _ in 0..8 {
        b.get(reg::DR);
        results += 1;
        if b.mcu.nets().find("ADC1_DMA").is_some_and(|net| b.mcu.nets().level(net) == Level::Low) {
            break;
        }
    }
    // Triggers 1, 3 and 5 convert, and 2, 4 and 6 do not.
    assert_eq!((taken, results), (EOC, 3));
}

/// Section 33.4.18: "any ongoing regular conversion is aborted with partial
/// result discarded", and the sequence is reset.
#[test]
fn adstp_discards_the_conversion() {
    let mut b = ready();
    b.four().regular(&[1, 2]).command(ADSTART).cycles(LATENCY + CONVERSION + 10).command(ADSTP);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN);
    b.us(5);
    assert_eq!((b.get(reg::ISR) & (EOC | EOS), b.get(reg::DR)), (EOC, 0x400));
    // The sequence starts over.
    assert_eq!(b.converted(2), [0x400, 0x800]);
    // Triggers then do nothing.
    b.tim6(80).set(reg::CFGR1, CFGR1_RESET | BY_TIM6).command(ADSTART).command(ADSTP).run();
    assert_eq!(b.us(12).get(reg::ISR) & EOC, 0);
}

/// Section 33.4.16: "the ADSTART bit must not be set if the EOC flag is still
/// high".
#[test]
fn a_start_with_a_result_to_read_is_a_finding() {
    let mut b = ready();
    b.allow(FindingKind::Busy).four().regular(&[1]).command(ADSTART).us(3).command(ADSTART);
    assert_eq!(b.kinds(), [FindingKind::Busy]);
    let mut b = ready();
    b.four().regular(&[1]).command(ADSTART).us(3).set(reg::ISR, EOC).command(ADSTART);
    assert_eq!(b.kinds(), []);
}

/// Section 33.4.28: with AUTDLY, "a new conversion can start only if all the
/// previous data of the same group has been treated": "once the ADC_DR register
/// has been read or if the EOC bit has been cleared". Triggers in the delay are
/// ignored.
#[test]
fn autdly_holds_the_next_conversion_until_the_data_are_read() {
    for clears in [false, true] {
        let mut b = ready();
        b.four().regular(&[1, 2]).set(reg::CFGR1, CFGR1_RESET | AUTDLY | CONT).command(ADSTART);
        for expected in [0x400, 0x800, 0x400] {
            b.until(EOC);
            b.us(5);
            assert_eq!(b.get(reg::ISR) & OVR, 0);
            if clears {
                b.set(reg::ISR, EOC);
            } else {
                assert_eq!(b.get(reg::DR), expected);
            }
        }
        assert_eq!(b.until(EOC), CONVERSION);
    }
    let mut b = ready();
    b.four().tim6(80).regular(&[1]).set(reg::CFGR1, CFGR1_RESET | AUTDLY | BY_TIM6);
    b.command(ADSTART).run().us(17);
    b.get(reg::DR);
    // The triggers at 10 and 15 µs did nothing, and that at 20 µs converts.
    assert_eq!(b.us(2).get(reg::ISR) & EOC, 0);
    assert_eq!(b.us(3).get(reg::ISR) & EOC, EOC);
}
