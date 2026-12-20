//! The STM32G071's TIM1, TIM3, TIM16 and TIM17, where they differ from the
//! C031's: RM0444 rev 6 chapters 21, 22 and 25.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_ARM, parse_elf};

use crate::stm32g071::{Config, StartUp, device};

const TIM1: u32 = 0x4001_2C00;
const TIM3: u32 = 0x4000_0400;
const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;

/// RCC_IOPENR, RCC_APBENR1 and RCC_APBENR2, RM0444 rev 6 sections 5.4.13,
/// 5.4.15 and 5.4.16.
const IOPENR: u32 = 0x4002_1034;
const APBENR1: u32 = 0x4002_103C;
const APBENR2: u32 = 0x4002_1040;

/// A G071 with TIM1, TIM3, TIM16 and TIM17 clocked, APBENR1's bit 1 and
/// APBENR2's bits 11, 17 and 18, sleeping in a WFI loop.
fn chip() -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).start_up(StartUp::Skip)).unwrap();
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    mcu.write(APBENR1, Size::Word, 1 << 1).unwrap();
    mcu.write(APBENR2, Size::Word, 1 << 11 | 1 << 17 | 1 << 18).unwrap();
    mcu
}

/// `peripheral` refusing what `what` names.
fn refused(peripheral: &str, what: &'static str) -> Result<(), Fault> {
    let fault = PeripheralFault::Unmodelled { what };
    let component = Component { reference: "U1".into(), value: Some("STM32G071RBT".into()) };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) -> Result<(), Fault> {
    mcu.write(addr, Size::Word, value)
}

/// RM0444 rev 6 sections 21.4.23 and 22.4.23: TIMx_OR1's OCREF_CLR selects
/// COMP1 (00) or COMP2 (01) for OCREF clear. 10, COMP3, is on the G0B1 and
/// G0C1 only, and 11 is reserved.
#[test]
fn or1_selects_comp1_or_comp2_for_ocref_clear() {
    let mut mcu = chip();
    for (name, base) in [("TIM1", TIM1), ("TIM3", TIM3)] {
        assert_eq!(write(&mut mcu, base + 0x50, 0b01), Ok(()), "{name}");
        assert_eq!(mcu.read(base + 0x50, Size::Word), Ok(0b01), "{name}");
        let reserved = refused(name, "a reserved TIMx_OR1 OCREF_CLR value");
        assert_eq!(write(&mut mcu, base + 0x50, 0b10), reserved, "{name}");
        let reserved = refused(name, "a reserved bit of TIMx_OR1");
        assert_eq!(write(&mut mcu, base + 0x50, 1 << 2), reserved, "{name}");
    }
}

/// RM0444 rev 6 section 21.4.27: TIM1_AF1's ETRSEL selects COMP1 (0001),
/// COMP2 (0010) or one of the ADC's analog watchdogs (0011 to 0101). Section
/// 22.4.26: TIM3's selects COMP1 or COMP2. COMP3, 0110, is on the G0B1 and
/// G0C1 only, and the other values are reserved.
#[test]
fn etrsel_names_the_comparators_and_the_adc_watchdogs() {
    let mut mcu = chip();
    for (name, base) in [("TIM1", TIM1), ("TIM3", TIM3)] {
        let comp1 = refused(name, "COMP1 as the timer's ETR source (TIMx_AF1 ETRSEL)");
        assert_eq!(write(&mut mcu, base + 0x60, 0b0001 << 14), comp1, "{name}");
        let comp2 = refused(name, "COMP2 as the timer's ETR source (TIMx_AF1 ETRSEL)");
        assert_eq!(write(&mut mcu, base + 0x60, 0b0010 << 14), comp2, "{name}");
        let reserved = refused(name, "a reserved TIMx_AF1 ETRSEL value");
        assert_eq!(write(&mut mcu, base + 0x60, 0b0110 << 14), reserved, "{name}");
    }
    let watchdog =
        refused("TIM1", "an ADC analog watchdog as the timer's ETR source (TIMx_AF1 ETRSEL)");
    assert_eq!(write(&mut mcu, TIM1 + 0x60, 1 | 0b0101 << 14), watchdog);
    let reserved = refused("TIM3", "a reserved TIMx_AF1 ETRSEL value");
    assert_eq!(write(&mut mcu, TIM3 + 0x60, 0b0011 << 14), reserved);
}

/// RM0444 rev 6 sections 21.4.27, 21.4.28 and 25.6.17: BKCMP1E and BKCMP2E
/// in TIM1_AF1 and TIMx_AF1, and BK2CMP1E and BK2CMP2E in TIM1_AF2, let
/// COMP1 and COMP2 break the outputs. Their polarity bits are kept.
/// BKCMP3E and BKCMP3P are on the G0B1 and G0C1 only.
#[test]
fn the_comparators_as_break_inputs_are_refused() {
    let mut mcu = chip();
    let comparators = "COMP1 or COMP2 as a timer break input (BKCMPxE, BK2CMPxE)";
    for (name, base) in [("TIM1", TIM1), ("TIM16", TIM16), ("TIM17", TIM17)] {
        assert_eq!(write(&mut mcu, base + 0x60, 1 | 1 << 1), refused(name, comparators), "{name}");
        assert_eq!(write(&mut mcu, base + 0x60, 1 | 1 << 2), refused(name, comparators), "{name}");
        assert_eq!(write(&mut mcu, base + 0x60, 1 | 0b11 << 10), Ok(()), "{name}");
        assert_eq!(mcu.read(base + 0x60, Size::Word), Ok(1 | 0b11 << 10), "{name}");
        let reserved = refused(name, "a reserved bit of TIMx_AF1");
        assert_eq!(write(&mut mcu, base + 0x60, 1 | 1 << 3), reserved, "{name}");
    }
    assert_eq!(write(&mut mcu, TIM1 + 0x64, 1 | 1 << 2), refused("TIM1", comparators));
    assert_eq!(write(&mut mcu, TIM1 + 0x64, 1 | 0b11 << 10), Ok(()));
    let reserved = refused("TIM1", "a reserved bit of TIMx_AF2");
    assert_eq!(write(&mut mcu, TIM1 + 0x64, 1 | 1 << 12), reserved);
}

/// RM0444 rev 6 sections 21.4.29 and 22.4.29: TI1SEL's 0001 selects COMP1
/// and TI2SEL's COMP2. TI3SEL's 0001, COMP3, is on the G0B1 and G0C1 only,
/// and the other values are reserved.
#[test]
fn tisel_names_the_comparators_on_tim1_and_tim3() {
    let mut mcu = chip();
    for (name, base) in [("TIM1", TIM1), ("TIM3", TIM3)] {
        let comp1 = refused(name, "COMP1 as the timer's TI1 input (TIMx_TISEL TI1SEL)");
        assert_eq!(write(&mut mcu, base + 0x68, 0b0001), comp1, "{name}");
        let comp2 = refused(name, "COMP2 as the timer's TI2 input (TIMx_TISEL TI2SEL)");
        assert_eq!(write(&mut mcu, base + 0x68, 0b0001 << 8), comp2, "{name}");
        let reserved = refused(name, "a reserved TIMx_TISEL value");
        assert_eq!(write(&mut mcu, base + 0x68, 0b0001 << 16), reserved, "{name}");
        assert_eq!(write(&mut mcu, base + 0x68, 0b0010), reserved, "{name}");
    }
}

/// RM0444 rev 6 section 25.6.18: TIM16's TI1SEL selects the LSI (0001), the
/// LSE (0010) or the RTC's wake-up (0011). Section 25.6.20: TIM17's selects
/// HSE/32 (0010) or MCO (0011). HSI48/256 (0001) and MCO2 (0100) are on the
/// G0B1 and G0C1 only.
#[test]
fn tim16_and_tim17_select_different_inputs() {
    let mut mcu = chip();
    let tisel = |mcu: &mut Standalone, base, value| write(mcu, base + 0x68, value);
    let tim16 = [
        "the LSI as TIM16's TI1 input (TIM16_TISEL TI1SEL)",
        "the LSE as TIM16's TI1 input (TIM16_TISEL TI1SEL)",
        "the RTC wake-up as TIM16's TI1 input (TIM16_TISEL TI1SEL)",
    ];
    for (value, what) in (1..).zip(tim16) {
        assert_eq!(tisel(&mut mcu, TIM16, value), refused("TIM16", what), "{value}");
    }
    let reserved = "a reserved TIMx_TISEL value";
    assert_eq!(tisel(&mut mcu, TIM16, 0b0100), refused("TIM16", reserved));
    let hse = refused("TIM17", "HSE/32 as TIM17's TI1 input (TIM17_TISEL TI1SEL)");
    assert_eq!(tisel(&mut mcu, TIM17, 0b0010), hse);
    let mco = refused("TIM17", "MCO as TIM17's TI1 input (TIM17_TISEL TI1SEL)");
    assert_eq!(tisel(&mut mcu, TIM17, 0b0011), mco);
    for value in [0b0001, 0b0100] {
        assert_eq!(tisel(&mut mcu, TIM17, value), refused("TIM17", reserved), "{value}");
    }
}

/// The G071's TIM3 drives PWM on its pin as the C031's does.
///
/// RM0444 rev 6 section 22.3.9: in PWM mode 1 (OC1M = 0110, section
/// 22.4.8) the channel is high while the counter is below CCR1, in a period
/// of ARR + 1 counts. DS12232 rev 5 table 13: PA6's AF1 is TIM3_CH1.
#[test]
fn tim3_drives_pwm_on_its_pin() {
    let mut mcu = chip();
    let pa6 = mcu.pin("PA6").unwrap();
    mcu.write(IOPENR, Size::Word, 1).unwrap();
    // GPIOA_AFRL's AF1 on PA6, and MODER's alternate function mode.
    mcu.write(0x5000_0020, Size::Word, 1 << 24).unwrap();
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_EFFF).unwrap();
    mcu.write(TIM3 + 0x18, Size::Half, 0b110 << 4).unwrap();
    mcu.write(TIM3 + 0x20, Size::Half, 1).unwrap();
    mcu.write(TIM3 + 0x2C, Size::Half, 15).unwrap();
    mcu.write(TIM3 + 0x34, Size::Half, 4).unwrap();
    mcu.write(TIM3, Size::Half, 1).unwrap();
    let start = mcu.now();
    assert_eq!(mcu.run_to(start + Time::from_us(3)), Ok(Stop::Deadline));
    let edges: Vec<_> =
        mcu.nets().history(pa6).iter().filter(|&&(t, _)| t > start).copied().collect();
    let rises: Vec<_> = edges.iter().filter(|&&(_, level)| level == Level::High).collect();
    let fall = edges.iter().find(|&&(t, level)| level == Level::Low && t > rises[0].0).unwrap();
    // 16 counts of 62.5 ns at 16 MHz: high for 4 of them.
    assert_eq!(rises[1].0 - rises[0].0, Time::from_us(1));
    assert_eq!(fall.0 - rises[0].0, Time::from_ns(250));
}
