//! Tests of ADC1 in Stop mode: RM0456 rev 7 table 100, which has no function
//! for it there.

use super::*;
use crate::adc::adc1::{ADCAL, ADDIS, ADEN, ADVREGEN, reg};

const ADC: u32 = 0x4202_8000;

/// The bench with ADC1's regulator on, on the HSI16.
fn powered() -> Bench {
    let mut b = bench();
    b.mcu.volts_set(3.3);
    b.modify(RCC + AHB2ENR1, 0, 1 << 10).modify(RCC + AHB3ENR, 0, 1 << 2);
    b.after(Time::from_us(1)).set(PWR + pwr::SVMCR, 1 << 30);
    b.modify(RCC + rcc::CR, 0, HSION).modify(RCC + rcc::CCIPR3, 0, 0b100 << 12);
    b.after(Time::from_us(10)).set(ADC + reg::CR, 0).set(ADC + reg::CR, ADVREGEN);
    b.after(Time::from_us(20));
    b
}

#[test]
fn adc1_has_to_be_disabled_for_stop_mode() {
    let what = "Stop mode with ADC1 enabled or calibrating, in which it has no function";
    for lpms in 0..4 {
        for command in [ADEN, ADCAL] {
            let mut b = powered();
            b.set(ADC + reg::CR, ADVREGEN | command);
            assert_eq!(b.sleep(lpms), Err(undefined("ADC1", what)), "{lpms}");
        }
    }
}

/// Table 100: the registers of an ADC that is off are kept in Stop 0 to Stop 2.
#[test]
fn a_disabled_adc1_lets_the_chip_stop() {
    for lpms in 0..3 {
        let mut b = powered();
        b.set(ADC + reg::CR, ADVREGEN | ADEN).after(Time::from_us(5));
        b.set(ADC + reg::CR, ADVREGEN | ADDIS).set(ADC + reg::PCSEL, 1 << 1);
        b.stop(lpms).after(Time::from_us(50)).press();
        assert_eq!(b.read(ADC + reg::PCSEL), 1 << 1);
        assert_eq!(b.read(ADC + reg::CR), ADVREGEN);
    }
}
