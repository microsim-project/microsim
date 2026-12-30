//! Tests of ADC4 next to ADC1: RM0456 rev 7 section 34.4.29 and ES0587 rev 6
//! section 2.6.1.

use super::*;
use crate::adc::adc1;
use crate::adc::adc1::tests::asleep;

const ADC1: u32 = 0x4202_8000;

/// Both ADCs calibrated on, on an HCLK of 16 MHz, with a channel each: PC0 for
/// ADC4 and PC3 for ADC1, whose injected channel is the same.
fn both(presc: [u32; 2]) -> Bench {
    let mut mcu = asleep(config());
    one_wait_state(&mut mcu);
    hsi16_start(&mut mcu);
    let mut b = bench_of(mcu);
    b.allow(FindingKind::Erratum).allow(FindingKind::ClockFrequency);
    b.put(0x4602_0C1C, 1).or(AHB2ENR1, 1 << 10).us(1);
    b.put(ADC1 + adc1::reg::CCR, presc[1] << 18);
    b.put(ADC1 + adc1::reg::CR, 0).adc1(0).us(18).adc1(adc1::ADCAL).us(120).adc1(adc1::ADEN);
    b.us(5).set(reg::CCR, presc[0] << 18).command(0).us(30).command(ADCAL).us(40);
    b.command(ADEN).us(10).four().set(reg::CHSELR, 0b10).set(reg::SMPR, 3).set(reg::ISR, FLAGS);
    b.put(ADC1 + adc1::reg::PCSEL, 1 << 4).put(ADC1 + adc1::reg::SQR[0], 4 << 6);
    b.put(ADC1 + adc1::reg::JSQR, 4 << 9);
    b
}

impl Bench {
    /// Give a command in ADC1's ADC_CR.
    #[track_caller]
    fn adc1(&mut self, bit: u32) -> &mut Self {
        self.put(ADC1 + adc1::reg::CR, adc1::ADVREGEN | bit)
    }

    /// The cycles until EOC.
    #[track_caller]
    fn taken(&mut self) -> u64 {
        let start = self.mcu.cycles();
        self.result();
        self.mcu.cycles() - start
    }
}

/// "As soon as ADCx sampling phase starts, ADC4 is put on hold during one ADC4
/// clock cycle", and with VREFSECSMP "ADC4 operation can be held twice during
/// the conversion phase". Here ADC1 samples at 20 and, with an injected start,
/// at 25. ADC4 samples from cycle 4 to 16.5, and is done at 29.
#[test]
fn a_sampling_of_adc1_holds_adc4_with_vrefprot() {
    for (pwrr, starts, held) in [
        (0, 2, 0),
        (VREFPROT, 0, 0),
        (VREFPROT, 1, 1),
        (VREFPROT, 2, 1),
        (VREFPROT | VREFSECSMP, 1, 1),
        (VREFPROT | VREFSECSMP, 2, 2),
    ] {
        let mut b = both([0; 2]);
        b.command(ADDIS).set(reg::PWRR, pwrr).command(ADEN).us(10).command(ADSTART).cycles(17);
        if starts > 0 {
            b.adc1(adc1::ADSTART);
        }
        b.cycles(4);
        if starts > 1 {
            b.adc1(adc1::JADSTART);
        }
        assert_eq!(b.taken(), 29 - 21 + held, "{pwrr:#x}, {starts}");
        assert_eq!(b.kinds(), []);
    }
}

/// A sampling before the conversion phase of ADC4, or after it, does not hold
/// it.
#[test]
fn a_sampling_outside_the_conversion_phase_does_not_hold_adc4() {
    for before in [5, 27] {
        let mut b = both([0; 2]);
        b.command(ADDIS).set(reg::PWRR, VREFPROT).command(ADEN).us(10);
        b.command(ADSTART).cycles(before).adc1(adc1::ADSTART);
        assert_eq!(b.taken(), 29 - before);
    }
}

/// ES0587: "The error is due to a VREF+ disturbance during an ADC1 sampling
/// phase", unless "both ADC prescalers are programmed without any division
/// factor".
#[test]
fn a_sampling_of_adc1_disturbs_adc4_with_a_prescaler() {
    for (presc, findings) in [([0, 0], 0), ([1, 0], 1), ([0, 1], 1), ([1, 1], 1)] {
        let mut b = both(presc);
        b.command(ADSTART).cycles(10).adc1(adc1::ADSTART).us(10);
        assert_eq!(b.kinds(), vec![FindingKind::Erratum; findings], "{presc:?}");
    }
    // "The use of ADC kernel clock division factor is possible if ADC1 and ADC4
    // do not convert simultaneously."
    let mut b = both([1, 1]);
    b.adc1(adc1::ADSTART).us(5).command(ADSTART).us(10).adc1(adc1::JADSTART);
    // One that is stopped before it samples does not either.
    b.command(ADSTART).adc1(adc1::JADSTP).us(10);
    assert_eq!(b.kinds(), []);
    // One that is cut short is over then.
    let mut b = both([1, 1]);
    b.put(ADC1 + adc1::reg::SMPR[0], 7 << 12).adc1(adc1::ADSTART).us(5).adc1(adc1::ADSTP);
    b.command(ADSTART).us(10);
    assert_eq!(b.kinds(), []);
}
