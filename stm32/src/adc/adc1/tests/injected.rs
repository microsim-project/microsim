//! Tests of the injected group: RM0456 rev 7 sections 33.4.20, 33.4.21 and
//! 33.4.28.

use super::*;

const JDR: [u32; 4] = reg::JDR;

/// ADC_JDR1 to ADC_JDR4.
fn data(b: &mut Bench) -> [u32; 4] {
    JDR.map(|register| b.get(register))
}

/// Section 33.6.14: JL and JSQ1 to JSQ4. JEOC is set after each conversion and
/// JEOS after the last.
#[test]
fn the_injected_group_has_a_data_register_for_each_conversion() {
    let mut b = ready();
    b.four().injected(&[4, 3, 2, 1], 0).command(JADSTART);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN | JADSTART);
    b.cycles(LATENCY + CONVERSION);
    assert_eq!(b.get(reg::ISR) & (JEOC | JEOS | EOSMP), JEOC);
    b.cycles(3 * CONVERSION);
    assert_eq!(b.get(reg::ISR) & (JEOC | JEOS | EOC | EOS), JEOC | JEOS);
    // Section 33.6.3: JADSTART is cleared with JEOS.
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN);
    assert_eq!(data(&mut b), [0x1000, 0xC00, 0x800, 0x400]);
}

/// Section 33.6.1: JEOC is cleared by writing 1, "or by reading the
/// corresponding ADC_JDRy register".
#[test]
fn a_read_of_its_data_register_clears_jeoc() {
    let mut b = ready();
    b.four().injected(&[1, 2], 0).command(JADSTART).us(4);
    b.get(JDR[0]);
    assert_eq!(b.get(reg::ISR) & JEOC, JEOC);
    b.get(JDR[1]);
    assert_eq!(b.get(reg::ISR) & (JEOC | JEOS), JEOS);
    b.command(JADSTART).us(4).set(reg::ISR, JEOC);
    assert_eq!(b.get(reg::ISR) & JEOC, 0);
}

/// Section 33.4.20: "the current conversion is reset and the injected channel
/// sequence switches are launched". "Then, the regular conversion of the
/// regular group of channels is resumed from the last interrupted regular
/// conversion." DS14216 table 105, tLATRINJ: 4.
#[test]
fn an_injected_start_resets_the_regular_conversion() {
    let mut b = ready();
    b.four().regular(&[1, 2, 3]).injected(&[4], 0).command(ADSTART);
    b.cycles(LATENCY + CONVERSION + 10).command(JADSTART);
    assert_eq!(b.until(JEOC), 4 + CONVERSION);
    assert_eq!(b.get(JDR[0]), 0x1000);
    b.set(reg::ISR, EOC);
    assert_eq!(b.until(EOC), CONVERSION);
    assert_eq!(b.until(EOS), CONVERSION);
    assert_eq!([0; 3].map(|_| b.get(reg::DR)), [0x400, 0x800, 0xC00]);
}

/// Table 105 has tLATRINJ for PRESC 0 to 2 as 4, 9 and 17, here in cycles of
/// the kernel clock.
#[test]
fn the_latency_of_an_injected_start_depends_on_presc() {
    for (presc, divider, latency) in [(1, 2, 9), (2, 4, 17)] {
        let mut b = bench();
        b.allow(FindingKind::ClockFrequency).set(reg::CCR, presc << 18).power().command(ADCAL);
        b.us(230).command(ADEN).us(15).four().regular(&[1]).set(reg::CFGR1, CFGR1_RESET | CONT);
        b.injected(&[4], J_BY_TIM6).tim6(320).command(ADSTART).command(JADSTART).run();
        // Until a cycle after the trigger.
        while b.rises("TIM6_TRGO").is_empty() {
            b.cycles(1);
        }
        let trigger = b.rises("TIM6_TRGO")[0];
        b.set(reg::ISR, JEOC).until(JEOC);
        let taken = b.mcu.sim.now() - trigger;
        assert_eq!(taken, CYCLE * (latency + CONVERSION * divider));
    }
}

/// Section 33.4.20: "If a regular event occurs during an injected conversion,
/// the injected conversion is not interrupted but the regular sequence is
/// executed at the end of the injected sequence."
#[test]
fn a_regular_start_waits_for_the_injected_conversions() {
    for is_triggered in [false, true] {
        let mut b = ready();
        b.four().regular(&[1]).injected(&[3, 4], 0).tim6(80);
        if is_triggered {
            b.set(reg::CFGR1, CFGR1_RESET | BY_TIM6).command(ADSTART).run().cycles(70);
        }
        b.command(JADSTART).cycles(20);
        if !is_triggered {
            b.command(ADSTART);
        }
        assert_eq!(b.until(EOC), LATENCY + 3 * CONVERSION - 20);
        assert_eq!((b.get(reg::ISR) & JEOS, b.get(reg::DR)), (JEOS, 0x400));
        assert_eq!(data(&mut b)[..2], [0xC00, 0x1000]);
    }
}

/// A stop of the regular group also drops the start that waits.
#[test]
fn adstp_drops_a_start_that_waits() {
    let mut b = ready();
    b.four().regular(&[1]).injected(&[3, 4], 0).command(JADSTART).command(ADSTART);
    b.command(ADSTP).us(6);
    assert_eq!(b.get(reg::ISR) & (EOC | JEOS), JEOS);
}

/// Section 33.4.21: JDISCEN "converts the sequence selected in the ADC_JSQR
/// register, channel by channel", and JEOS comes after the last.
#[test]
fn a_discontinuous_injected_group_converts_one_at_a_time() {
    let mut b = ready();
    b.four().injected(&[1, 2, 3], 0).set(reg::CFGR1, CFGR1_RESET | JDISCEN);
    for (expected, flags) in [
        ([0x400, 0, 0, 0], JEOC),
        ([0x400, 0x800, 0, 0], JEOC),
        ([0x400, 0x800, 0xC00, 0], JEOC | JEOS),
    ] {
        b.command(JADSTART).us(4);
        assert_eq!(b.get(reg::ISR) & (JEOC | JEOS), flags);
        assert_eq!((data(&mut b), b.get(reg::CR) & JADSTART), (expected, 0));
    }
}

/// Section 33.4.18: JADSTP, alone or with ADSTP. The other group goes on.
#[test]
fn jadstp_ends_the_injected_conversions() {
    let mut b = ready();
    b.four().regular(&[1]).injected(&[3, 4], 0).command(JADSTART).cycles(10).command(ADSTART);
    b.command(JADSTP);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN | ADSTART);
    assert_eq!(b.until(EOC), CONVERSION);
    assert_eq!(b.get(reg::ISR) & JEOC, 0);
    b.get(reg::DR);
    b.command(ADSTART | JADSTART).cycles(10).command(ADSTP | JADSTP);
    assert_eq!(b.get(reg::CR), ADVREGEN | ADEN);
    assert_eq!(b.us(5).get(reg::ISR) & (EOC | JEOC), 0);
}

/// Table 311, and both start bits on their own triggers.
#[test]
fn a_trigger_starts_the_injected_group() {
    let mut b = ready();
    b.four().tim6(160).injected(&[2], J_BY_TIM6).command(JADSTART).us(5);
    assert_eq!(b.get(reg::ISR) & JEOC, 0);
    b.run().us(15);
    assert_eq!((b.get(reg::ISR) & JEOS, b.get(JDR[0])), (JEOS, 0x800));
    assert_eq!(b.get(reg::CR) & JADSTART, JADSTART);
}

/// Section 33.4.20, JAUTO: "the channels in the injected group are
/// automatically converted after the regular group of channels", and with CONT
/// "regular channels followed by injected channels are continuously converted".
#[test]
fn jauto_converts_the_injected_group_after_the_regular_one() {
    let mut b = ready();
    b.four().regular(&[1, 2]).injected(&[3, 4], 0).set(reg::CFGR1, CFGR1_RESET | JAUTO | CONT);
    b.command(ADSTART);
    assert_eq!(b.until(JEOS), LATENCY + 4 * CONVERSION);
    assert_eq!(data(&mut b)[..2], [0xC00, 0x1000]);
    b.set(reg::ISR, FLAGS);
    assert_eq!(b.until(EOS), 2 * CONVERSION);
    b.command(ADSTP).set(reg::ISR, FLAGS);
    assert_eq!(b.us(8).get(reg::ISR) & FLAGS, 0);
}

/// Section 33.4.20: JAUTO with a trigger of the injected group, with
/// discontinuous mode or with JADSTART is not allowed.
#[test]
fn jauto_excludes_other_starts() {
    let what = "JAUTO in ADC1_CFGR1 with DISCEN, JDISCEN or JEXTEN set";
    for (cfgr1, trigger) in [(DISCEN, 0), (JDISCEN, 0), (0, J_BY_TIM6)] {
        let mut b = ready();
        b.regular(&[1]).injected(&[2], trigger).set(reg::CFGR1, CFGR1_RESET | JAUTO | cfgr1);
        assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    }
    let mut b = ready();
    b.injected(&[2], 0).set(reg::CFGR1, CFGR1_RESET | JAUTO);
    let what = "JADSTART in ADC1_CR with JAUTO set";
    assert_eq!(b.refused(reg::CR, ADVREGEN | JADSTART), what);
}

/// Section 33.4.28: with AUTDLY, a new injected conversion can start "when the
/// JEOS bit has been cleared", and triggers before are ignored. "There is no
/// delay inserted between each conversion of the injected sequence, except
/// after the last one."
#[test]
fn autdly_holds_the_next_injected_sequence_until_jeos_is_cleared() {
    let mut b = ready();
    b.four().tim6(160).injected(&[1, 2], J_BY_TIM6).set(reg::CFGR1, CFGR1_RESET | AUTDLY);
    b.command(JADSTART).run().us(15);
    assert_eq!(b.get(reg::ISR) & JEOS, JEOS);
    b.set(reg::ISR, JEOC).us(10);
    assert_eq!(b.get(reg::ISR) & (JEOC | JEOS), JEOS);
    b.set(reg::ISR, JEOS).us(10);
    assert_eq!(b.get(reg::ISR) & (JEOC | JEOS), JEOC | JEOS);
}

/// Section 33.4.28 with JAUTO: "a new regular conversion can start only when
/// the automatic delay of the previous injected sequence of conversion has
/// ended". There is none before the injected sequence.
#[test]
fn autdly_with_jauto_waits_for_jeos() {
    let mut b = ready();
    b.four().regular(&[1]).injected(&[2], 0);
    b.set(reg::CFGR1, CFGR1_RESET | AUTDLY | JAUTO | CONT).command(ADSTART);
    assert_eq!(b.until(JEOS), LATENCY + 2 * CONVERSION);
    assert_eq!(b.get(reg::DR), 0x400);
    assert_eq!(b.us(5).get(reg::ISR) & EOC, 0);
    b.set(reg::ISR, JEOS);
    assert_eq!(b.until(EOC), CONVERSION);
}

/// Section 33.4.28 has a regular trigger then wait for the delay, and figure
/// 245 for the end of the conversions.
#[test]
fn a_regular_trigger_with_autdly_during_the_injected_group_is_refused() {
    let what = "a regular trigger of ADC1 with AUTDLY during the injected conversions or before \
                JEOS is cleared, for which section 33.4.28 and figure 245 differ";
    for cycles in [70, 20] {
        let mut b = ready();
        b.four().tim6(80).regular(&[1]).injected(&[2], 0);
        b.set(reg::CFGR1, CFGR1_RESET | AUTDLY | BY_TIM6).command(ADSTART).run().cycles(cycles);
        assert_eq!(b.command(JADSTART).fault(Time::from_us(8)), what);
    }
}

/// ES0587 rev 6 section 2.5.2: JADSTP exactly as the data of the second
/// conversion come puts them into ADC_JDR1, with HCLK faster than ten times
/// the ADC's clock.
#[test]
fn jadstp_as_the_data_come_misplaces_them() {
    // PRESC divides by 12, and by 10.
    for (presc, divider, is_misplaced) in [(6, 12, true), (5, 10, false)] {
        for late in [0, 1] {
            let mut b = bench();
            b.allow(FindingKind::ClockFrequency).allow(FindingKind::Erratum);
            b.set(reg::CCR, presc << 18).power().command(ADCAL).us(700).command(ADEN).us(40);
            b.four().injected(&[1, 2, 3], 0).command(JADSTART);
            b.cycles(3 * divider + 1 + 2 * CONVERSION * divider);
            // The second conversion ends in this cycle.
            assert_eq!(b.until(JEOC), 0);
            b.cycles(late).command(JADSTP);
            let is_misplaced = is_misplaced && late == 0;
            let expected = if is_misplaced { [0x800, 0] } else { [0x400, 0x800] };
            assert_eq!(data(&mut b)[..2], expected);
            assert_eq!(b.kinds().contains(&FindingKind::Erratum), is_misplaced);
        }
    }
}

/// With JAUTO the groups are one: a trigger during its injected part is
/// ignored too.
#[test]
fn a_trigger_during_an_auto_injected_sequence_is_ignored() {
    let mut b = ready();
    b.four().tim6(60).regular(&[1]).injected(&[2, 3], 0);
    b.set(reg::CFGR1, CFGR1_RESET | JAUTO | BY_TIM6 | DMA_CIRCULAR).command(ADSTART).run();
    // The sequence takes 69 cycles, of which the injected part is the last 44.
    // Triggers 1 and 3 convert, and 2 does not.
    b.cycles(60 * 4 - 5);
    for _ in 0..2 {
        b.get(reg::DR);
    }
    assert_eq!(b.cycles(1).went("ADC1_DMA", Level::Low).len(), 2);
}

/// A start that waited is checked as any other.
#[test]
fn a_start_that_waited_needs_its_channel() {
    let mut b = ready();
    b.four().injected(&[1], 0).set(reg::SQR[0], 2 << 6).command(JADSTART).command(ADSTART);
    let what = "a conversion of a channel whose bit in ADC1_PCSEL is clear";
    assert_eq!(b.fault(Time::from_us(5)), what);
}

/// The delay "is inserted … after each sequence of injected conversions
/// (whatever JDISCEN = 0 or 1)", and so not after a channel within it.
#[test]
fn autdly_does_not_hold_a_discontinuous_injected_sequence() {
    let mut b = ready();
    b.four().tim6(80).injected(&[1, 2], J_BY_TIM6);
    b.set(reg::CFGR1, CFGR1_RESET | AUTDLY | JDISCEN).command(JADSTART).run().us(9);
    assert_eq!(data(&mut b)[..2], [0x400, 0]);
    b.us(5);
    assert_eq!(data(&mut b)[..2], [0x400, 0x800]);
}

/// A start by software does not wait for JEOS: "This is not true for software
/// triggers".
#[test]
fn a_start_by_software_ends_the_delay_of_autdly() {
    let mut b = ready();
    b.four().regular(&[1, 2]).injected(&[3], 0).set(reg::CFGR1, CFGR1_RESET | AUTDLY | JAUTO);
    for _ in 0..2 {
        assert_eq!(b.converted(2), [0x400, 0x800]);
        assert_eq!(b.until(JEOC), CONVERSION);
        b.set(reg::ISR, JEOC);
    }
}

/// "No delay is inserted between conversions of different groups": the regular
/// group goes on with JEOS set, and the injected one starts with EOC set.
#[test]
fn autdly_does_not_hold_the_other_group() {
    let mut b = ready();
    b.four().regular(&[1, 2, 3]).injected(&[4], 0).set(reg::CFGR1, CFGR1_RESET | AUTDLY);
    b.command(ADSTART).us(3).command(JADSTART);
    assert_eq!(b.until(JEOS), LATENCY + CONVERSION);
    assert_eq!([0; 3].map(|_| b.result()), [0x400, 0x800, 0xC00]);
    assert_eq!(b.get(reg::ISR) & (EOS | JEOS), EOS | JEOS);
}
