//! Tests of the DAC in Stop mode: RM0456 rev 7 sections 35.4.16 and 35.5.

use super::dma::{LPDMA1, SRAM4};
use super::*;
use crate::dac::u5::{AUTOMODE, DMAEN, EN, OUTPUTS, TEN, reg};
use crate::dma::u5::{SINC, TCF, reg as dma};
use crate::pwr::u5::reg::SVMCR;
use crate::rcc::u5::kernels::tests::lsi_start;

const DAC: u32 = 0x4602_1800;
const LPTIM1: u32 = 0x4600_4400;
/// RCC_CCIPR3: the LSI for the sample and hold mode and LPTIM1, and the HSI16
/// and MSIK for the DAC.
const LSI: u32 = 1 << 15 | 0b01 << 10;
const HSI16: u32 = 0b100 << 12;
const MSIK: u32 = 0b101 << 12;
/// RCC_SRDAMR's DAC1AMEN and LPTIM1AMEN, section 11.8.45.
const DAC1AMEN: u32 = 1 << 27;
const LPTIM1AMEN: u32 = 1 << 11;
/// TSEL for lptim1_ch1: table 342.
const BY_LPTIM1: u32 = TEN | 11 << 2;
/// Table 148: dac1_ch1_dma.
const REQUEST: u32 = 8;
const WORDS: u32 = SINC | 0b10 | 0b10 << 16;

/// The bench with the DAC clocked, with `mcr` in DAC_MCR and 0x800 to convert.
fn converting(mcr: u32) -> Bench {
    let mut b = bench();
    b.mcu.volts_set(3.3);
    b.modify(RCC + AHB3ENR, 0, 1 << 6).set(PWR + SVMCR, 1 << 30).after(Time::from_us(1));
    b.set(PWR + pwr::DBPR, 1);
    lsi_start(&mut b.mcu);
    b.modify(RCC + rcc::CCIPR3, 0, LSI | HSI16).modify(RCC + rcc::CR, 0, HSION);
    b.after(Time::from_us(10));
    b.set(DAC + reg::MCR, mcr).set(DAC + reg::DHR[0][0], 0x800).after(Time::from_us(1));
    b
}

/// The bench with channel 1 in the sample and hold mode, inside the chip, and
/// converting for LPTIM1, which has a rising edge every 32 periods of the LSI.
fn autonomous(kernel: u32) -> Bench {
    let mut b = converting(0b111);
    b.modify(RCC + rcc::CCIPR3, 0b111 << 12, kernel).modify(RCC + rcc::CR, 0, MSIKON);
    b.modify(RCC + APB3ENR, 0, 1 << 11).after(Time::from_us(10));
    b.set(DAC + reg::CR, BY_LPTIM1 | EN).after(Time::from_us(10));
    b.modify(RCC + rcc::SRDAMR, 0, DAC1AMEN | LPTIM1AMEN).set(DAC + reg::AUTOCR, AUTOMODE);
    // LPTIM_CCMR1's CC1E, LPTIM_CR's ENABLE, LPTIM_ARR and LPTIM_CCR1.
    b.set(LPTIM1 + 0x2C, 1 << 1).set(LPTIM1 + 0x10, 1).after(Time::from_us(200));
    b.set(LPTIM1 + 0x18, 31).set(LPTIM1 + 0x14, 15).after(Time::from_us(200));
    // CNTSTRT.
    b.set(LPTIM1 + 0x10, 0b101);
    b
}

fn inside(b: &Bench) -> Option<f64> {
    let net = b.mcu.nets().find(OUTPUTS[0]).unwrap();
    b.mcu.nets().voltage(net, b.mcu.rails.gnd)
}

fn undefined(what: &'static str) -> Fault {
    let Err(Fault::Component { component, .. }) = refusal_of::<()>("DAC1", what) else {
        unreachable!("it is one of a component")
    };
    let fault = PeripheralFault::Undefined { what };
    Fault::Component {
        component,
        fault: ComponentFault::Peripheral { peripheral: "DAC1".into(), fault },
    }
}

/// Section 35.4.16: "The DAC outputs the voltage on a GPIO or on an on-chip
/// peripheral (dac_ker_ck and dac_hclk are not required)".
#[test]
fn an_output_stays_in_stop_0_to_stop_2() {
    for lpms in 0..3 {
        for mcr in [0, 0b010, 0b111] {
            let mut b = converting(mcr);
            b.set(DAC + reg::CR, EN).after(Time::from_us(10));
            b.stop(lpms).after(Time::from_ms(2));
            assert!(b.stopped());
            let pa4 = b.mcu.nets().voltage(b.mcu.pad("PA4").unwrap(), b.mcu.rails.gnd);
            let volts = if mcr == 0b111 { inside(&b) } else { pa4 }.unwrap();
            assert!((volts - 1.65).abs() < 1e-5, "Stop {lpms}: {volts} V");
            b.press();
        }
    }
}

/// Section 35.4.16: the LPDMA gives a channel the next data at each trigger,
/// and the chip wakes once the LPDMA has written the last.
#[test]
fn the_lpdma_feeds_a_channel_in_stop_mode() {
    for (kernel, lpms) in [(HSI16, 0), (HSI16, 2), (MSIK, 1), (MSIK, 2)] {
        let mut b = autonomous(kernel);
        b.dmas().set(SRAM4, 0x400).set(SRAM4 + 4, 0xC00).set(SRAM4 + 8, 0x200);
        b.modify(DAC + reg::CR, 0, DMAEN);
        b.channel(LPDMA1, [SRAM4, DAC + reg::DHR[0][0], 12], WORDS, REQUEST);
        b.stop(lpms);
        let mut volts = vec![inside(&b).unwrap()];
        // Not beyond the wake-up, after which the HSI16 is off: section 11.8.1.
        while b.stopped() {
            b.after(Time::from_us(50));
            volts.extend(inside(&b).filter(|now| (now - volts.last().unwrap()).abs() > 1e-3));
        }
        let expected = [1.65, 0.825, 2.475];
        // Data that was not triggered yet is 0.
        let volts: Vec<f64> = volts.into_iter().filter(|&volts| volts > 0.01).collect();
        assert_eq!(volts.len(), 3, "{volts:?}");
        assert!(std::iter::zip(&volts, expected).all(|(volts, to)| (volts - to).abs() < 1e-5));
        assert_eq!(b.read(LPDMA1 + dma::SR) & TCF, TCF);
        assert!(b.went(Level::Low) - b.went(Level::High) > Time::from_ms(2));
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

/// Section 35.7.21 and the sequence of section 35.4.16.
#[test]
fn a_trigger_in_stop_mode_needs_the_autonomous_mode() {
    let mut b = autonomous(HSI16);
    b.set(DAC + reg::AUTOCR, 0).stop(1);
    let without = undefined("a trigger of the DAC in Stop mode without AUTOMODE");
    assert_eq!(b.run(Time::from_ms(2)), Err(without));
    let mut b = autonomous(HSI16);
    b.modify(RCC + rcc::SRDAMR, DAC1AMEN, 0);
    let what = "Stop mode with AUTOMODE and DAC1AMEN of RCC_SRDAMR clear";
    assert_eq!(b.sleep(1), refusal_of("DAC1", what));
    let mut b = autonomous(0);
    let what = "Stop mode with AUTOMODE and a DAC not on the HSI16 or MSIK";
    assert_eq!(b.sleep(1), Err(undefined(what)));
    let mut b = converting(0);
    b.set(DAC + reg::CR, BY_LPTIM1 | EN).set(DAC + reg::AUTOCR, AUTOMODE);
    let what = "Stop mode with AUTOMODE and a DAC channel not in sample and hold";
    assert_eq!(b.sleep(1), Err(undefined(what)));
}

/// DS14216 rev 5 table 9 has "DAC1 (2 static channels)" in Stop 3, and RM0456
/// rev 7 table 100 nothing.
#[test]
fn stop_3_with_the_dac_on_is_refused() {
    let what = "Stop 3 mode with the DAC on, of which DS14216 rev 5 table 9 and RM0456 rev 7 \
                table 100 disagree";
    let mut b = converting(0);
    b.set(DAC + reg::CR, EN);
    assert_eq!(b.sleep(3), refusal_of("DAC1", what));
    converting(0).stop(3);
}

/// Table 347: "The DAC peripheral is powered down" in Standby.
#[test]
fn standby_switches_the_dac_off() {
    let mut b = converting(0b011);
    b.set(DAC + reg::CR, EN).after(Time::from_us(10));
    assert!(inside(&b).is_some());
    b.sleep(4).unwrap();
    assert_eq!(inside(&b), None);
}
