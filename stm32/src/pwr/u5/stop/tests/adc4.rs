//! Tests of ADC4 in Stop mode: RM0456 rev 7 sections 34.4.24 and 34.5.

use super::dma::{LPDMA1, SRAM4};
use super::*;
use crate::adc::adc4::{
    ADCAL, ADEN, ADSTART, ADVREGEN, AUTOFF, AWD, AWD1, AWD1EN, DMACFG, DMAEN, DPD, EOC, EOS, EOSMP,
    LDORDY, OVR, OVRMOD, reg,
};
use crate::dma::u5::{DINC, TCF, reg as dma};
use crate::pwr::u5::reg::SVMCR;
use crate::rcc::u5::kernels::tests::lsi_start;

const ADC: u32 = 0x4602_1000;
const LPTIM1: u32 = 0x4600_4400;
const SYSCFG_CFGR1: u32 = 0x4600_0404;
/// RCC_CCIPR3: the LSI for LPTIM1, and the HSI16 and MSIK for the ADC.
const LSI: u32 = 0b01 << 10;
const HSI16: u32 = 0b100 << 12;
const MSIK: u32 = 0b101 << 12;
/// RCC_SRDAMR's ADC4AMEN and LPTIM1AMEN, section 11.8.45.
const ADC4AMEN: u32 = 1 << 25;
const LPTIM1AMEN: u32 = 1 << 11;
/// EXTEN for rising edges, and EXTSEL for lptim1_ch1: table 329.
const BY_LPTIM1: u32 = 0b01 << 10 | 5 << 6;
/// Table 148: adc4_dma.
const REQUEST: u32 = 7;
/// ADC4 in table 186.
const ADC4_IRQ: u32 = 1 << (113 - 96);
/// CxTR1 for half-words.
const HALVES: u32 = DINC | 0b01 | 0b01 << 16;

/// The bench with ADC4 calibrated and enabled on `kernel`, with `cfgr1` and
/// `pwrr`, for channel 1, PC0, which is at a quarter of VDDA. LPTIM1 has a
/// rising edge every 32 periods of the LSI.
fn converting(kernel: u32, cfgr1: u32, pwrr: u32) -> Bench {
    let mut b = bench();
    b.mcu.volts_set(3.3);
    let (pc0, gnd) = (b.mcu.pad("PC0").unwrap(), b.mcu.rails.gnd);
    b.mcu.sim.source_add(pc0, gnd, 0.825);
    b.modify(RCC + AHB3ENR, 0, 1 << 5).modify(RCC + APB3ENR, 0, 1 << 1 | 1 << 11);
    b.set(PWR + SVMCR, 1 << 30).set(PWR + pwr::DBPR, 1).after(Time::from_us(1));
    b.set(SYSCFG_CFGR1, 1 << 9);
    lsi_start(&mut b.mcu);
    b.modify(RCC + rcc::CCIPR3, 0, LSI | kernel).modify(RCC + rcc::CR, 0, HSION | MSIKON);
    b.modify(RCC + rcc::SRDAMR, 0, ADC4AMEN | LPTIM1AMEN).after(Time::from_us(10));
    b.set(ADC + reg::CR, ADVREGEN).after(Time::from_us(30));
    b.set(ADC + reg::CR, ADVREGEN | ADCAL).after(Time::from_us(40));
    b.set(ADC + reg::CFGR1, cfgr1).set(ADC + reg::PWRR, pwrr).set(ADC + reg::CHSELR, 1 << 1);
    b.set(ADC + reg::CR, ADVREGEN | ADEN).after(Time::from_us(10));
    b.set(ADC + reg::ISR, 0x1FFF & !(1 << 5 | 1 << 6 | 1 << 10));
    // LPTIM_CCMR1's CC1E, LPTIM_CR's ENABLE, LPTIM_ARR, LPTIM_CCR1 and CNTSTRT.
    b.set(LPTIM1 + 0x2C, 1 << 1).set(LPTIM1 + 0x10, 1).after(Time::from_us(200));
    b.set(LPTIM1 + 0x18, 31).set(LPTIM1 + 0x14, 15).after(Time::from_us(200));
    b.set(LPTIM1 + 0x10, 0b101);
    b
}

/// The bench with ADC4 waiting for LPTIM1 in the autonomous mode.
fn armed(kernel: u32, cfgr1: u32) -> Bench {
    let mut b = converting(kernel, cfgr1 | BY_LPTIM1, AUTOFF | DPD);
    b.set(ADC + reg::CR, ADVREGEN | ADEN | ADSTART);
    b
}

fn undefined(what: &'static str) -> Fault {
    let Err(Fault::Component { component, .. }) = refusal_of::<()>("ADC4", what) else {
        unreachable!("it is one of a component")
    };
    let fault = PeripheralFault::Undefined { what };
    Fault::Component {
        component,
        fault: ComponentFault::Peripheral { peripheral: "ADC4".into(), fault },
    }
}

/// Section 34.4.24: "the ADC wakes up on trigger event", and the LPDMA takes
/// its results without waking the chip before the last.
#[test]
fn the_adc_converts_for_the_lpdma_in_stop_mode() {
    for (kernel, lpms) in [(HSI16, 0), (HSI16, 2), (MSIK, 1), (MSIK, 2)] {
        let mut b = armed(kernel, DMAEN | DMACFG);
        b.dmas().set(SRAM4, 0).set(SRAM4 + 4, 0);
        b.channel(LPDMA1, [ADC + reg::DR, SRAM4, 6], HALVES, REQUEST);
        b.stop(lpms);
        while b.stopped() {
            b.after(Time::from_us(50));
        }
        assert_eq!([b.read(SRAM4), b.read(SRAM4 + 4)], [0x400_0400, 0x400]);
        assert_eq!(b.read(LPDMA1 + dma::SR) & TCF, TCF);
        assert_eq!(b.read(ADC + reg::ISR) & (OVR | LDORDY), LDORDY);
        assert!(b.went(Level::Low) - b.went(Level::High) > Time::from_ms(2));
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

/// Figure 297: the kernel clock, the regulator's start-up, the start-up time
/// and the latency come before the sampling.
#[test]
fn a_conversion_in_stop_mode_starts_the_regulator_first() {
    let mut b = armed(HSI16, DMAEN | DMACFG);
    b.dmas();
    b.channel(LPDMA1, [ADC + reg::DR, SRAM4, 2], HALVES, REQUEST);
    b.stop(2);
    while b.stopped() {
        b.after(Time::from_us(50));
    }
    let rise = |signal: &str| {
        let net = b.mcu.nets().find(signal).unwrap();
        let history = b.mcu.nets().history(net).iter();
        history.rev().find(|&&(_, to)| to == Level::High).unwrap().0
    };
    let taken = rise("ADC4_DMA") - rise("LPTIM1_CH1");
    // 25 µs for the regulator, and 17 cycles to start up, 4 of latency and 14
    // to convert, at 16 MHz. The HSI16 starts before.
    let least = Time::from_us(25) + Time::from_ps(35 * 62_500);
    assert!((least..least + Time::from_us(6)).contains(&taken), "{taken:?}");
}

/// Table 337: every interrupt but the end of the sampling wakes the chip from
/// Stop 0 to Stop 2.
#[test]
fn the_adcs_interrupts_wake_the_chip() {
    for (flag, lpms) in [(EOC, 0), (EOS, 1), (EOC, 2), (AWD1, 2)] {
        let guards = if flag == AWD1 { AWD1EN } else { 0 };
        let mut b = converting(HSI16, guards | BY_LPTIM1, AUTOFF | DPD);
        b.set(ADC + reg::AWDTR[0], 0x3FF << 16).set(ADC + reg::IER, flag).set(ISER3, ADC4_IRQ);
        b.set(ADC + reg::CR, ADVREGEN | ADEN | ADSTART);
        b.stop(lpms);
        let start = b.mcu.sim.now();
        // Not beyond the wake-up, after which the HSI16 is off: section 11.8.1.
        while b.stopped() {
            assert!(b.mcu.sim.now() - start < Time::from_ms(2), "{flag:#x}");
            b.after(Time::from_us(50));
        }
        assert_eq!(b.read(ADC + reg::ISR) & flag, flag);
    }
    let mut b = converting(HSI16, OVRMOD | BY_LPTIM1, AUTOFF | DPD);
    b.set(ADC + reg::IER, EOSMP).set(ISER3, ADC4_IRQ);
    b.set(ADC + reg::CR, ADVREGEN | ADEN | ADSTART).stop(1).after(Time::from_ms(3));
    assert!(b.stopped());
    b.mcu.drive(b.pa0, Drive::High);
    b.after(Time::from_us(50));
    assert!(!b.stopped());
    assert_eq!(b.read(ADC + reg::ISR) & (EOSMP | EOC), EOSMP | EOC);
}

/// A window that the voltage stays in lets the chip sleep on: section 34.4.24
/// has the watchdog for this.
#[test]
fn a_watchdog_wakes_the_chip_only_outside_its_window() {
    let mut b = converting(HSI16, AWD1EN | OVRMOD | BY_LPTIM1, AUTOFF | DPD);
    b.set(ADC + reg::AWDTR[0], 0x500 << 16 | 0x300).set(ADC + reg::IER, AWD1);
    b.set(ISER3, ADC4_IRQ).set(ADC + reg::CR, ADVREGEN | ADEN | ADSTART);
    b.stop(2).after(Time::from_ms(3));
    assert!(b.stopped());
    let net = b.mcu.nets().find(AWD[0]).unwrap();
    assert_eq!(b.mcu.nets().level(net), Level::Low);
    // Its signal follows in Stop mode too, two cycles after the comparison.
    let mut b = converting(HSI16, AWD1EN | OVRMOD | BY_LPTIM1, AUTOFF | DPD);
    b.set(ADC + reg::AWDTR[0], 0x300 << 16);
    b.set(ADC + reg::CR, ADVREGEN | ADEN | ADSTART).stop(2).after(Time::from_ms(3));
    assert!(b.stopped());
    let first = |signal: &str| {
        let net = b.mcu.nets().find(signal).unwrap();
        let history = b.mcu.nets().history(net).iter();
        history.clone().find(|&&(_, to)| to == Level::High).unwrap().0
    };
    let taken = first(AWD[0]) - first("LPTIM1_CH1");
    assert!(taken < Time::from_us(40), "{taken:?}");
}

/// Section 34.4.24, and ADC4AMEN of section 11.8.45.
#[test]
fn a_conversion_in_stop_mode_needs_the_autonomous_mode() {
    let mut b = converting(HSI16, BY_LPTIM1, AUTOFF);
    b.set(ADC + reg::CR, ADVREGEN | ADEN | ADSTART);
    let what = "Stop mode with ADSTART set in ADC4_CR, not in the autonomous mode";
    assert_eq!(b.sleep(1), Err(undefined(what)));
    let what = "Stop mode with ADC4 to convert there, not on the HSI16 or MSIK";
    assert_eq!(armed(0, 0).sleep(1), Err(undefined(what)));
    let mut b = armed(HSI16, 0);
    b.modify(RCC + rcc::SRDAMR, ADC4AMEN, 0);
    let what = "Stop mode with ADC4 to convert there and its ADC4AMEN bit clear";
    assert_eq!(b.sleep(1), refusal_of("ADC4", what));
    let what = "a start of ADC4 by software in the autonomous mode (AUTOFF, DPD)";
    let mut b = converting(HSI16, 0, AUTOFF | DPD);
    let write = b.mcu.write(ADC + reg::CR, Size::Word, ADVREGEN | ADEN | ADSTART);
    assert_eq!(write, Err(undefined(what)));
}

/// An ADC that is enabled but converts nothing keeps its registers, and Stop 3
/// powers it down: table 100.
#[test]
fn an_idle_adc_lets_the_chip_stop() {
    for lpms in 0..3 {
        let mut b = converting(0, 0, AUTOFF);
        b.set(LPTIM1 + 0x10, 0).stop(lpms).after(Time::from_us(50)).press();
        assert_eq!(b.read(ADC + reg::CR), ADVREGEN | ADEN);
        b.after(Time::from_us(10)).set(ADC + reg::CR, ADVREGEN | ADEN | ADSTART);
        b.after(Time::from_us(50));
        assert_eq!(b.read(ADC + reg::DR), 0x400);
    }
    let mut b = converting(0, 0, 0);
    b.set(LPTIM1 + 0x10, 0);
    let what = "Stop 3 mode with ADC4 enabled, in which it has no function";
    assert_eq!(b.sleep(3), Err(undefined(what)));
    let mut b = converting(0, BY_LPTIM1, 0);
    b.set(LPTIM1 + 0x10, 0).set(ADC + reg::CR, ADVREGEN | 1 << 1);
    b.set(ADC + reg::CR, ADVREGEN | ADCAL);
    let what = "Stop mode while ADC4 converts, calibrates or starts up";
    let slept = b.modify(PWR + pwr::CR1, 0b111, 1).set(GO, 1).run(Time::from_us(20));
    assert_eq!(slept, refusal_of("ADC4", what));
}
