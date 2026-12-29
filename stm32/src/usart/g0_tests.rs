//! The STM32G071's USART2 on SYSCLK, on a whole chip whose core sleeps while
//! the test writes registers, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Component, ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32g071::{Config, PART, device};

const USART2: u32 = 0x4000_4400;
const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;
const HSION: u32 = 1 << 8;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_CCIPR: u32 = 0x4002_1054;

/// USART2 on SYSCLK counts SYSCLK's cycles with the APB prescaler at 4: BRR =
/// 16 makes bits of 16 HCLK cycles, where on PCLK they would last 64.
///
/// RM0444 rev 6 section 5.4.21: USART2SEL 01 selects SYSCLK. DS12232 rev 5
/// table 13: USART2_TX is PA2's AF1.
#[test]
fn usart2_on_sysclk_counts_sysclk_with_an_apb_prescaler() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let mut w = |addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(0x4002_1034, 1); // RCC_IOPENR: GPIOA
    w(RCC_CCIPR, 0b01 << 2);
    w(RCC_APBENR1, 1 << 17);
    w(RCC_CFGR, 0b101 << 12);
    w(0x5000_0020, 0x0000_0100); // GPIOA_AFRL: PA2 on AF1
    w(0x5000_0000, 0xEBFF_FFEF); // GPIOA_MODER: PA2 alternate
    w(USART2 + reg::BRR, 16);
    w(USART2 + reg::CR1, UE | TE);
    w(USART2 + reg::TDR, 0x55);
    let start = mcu.now();
    // A bit lasts 1 µs: the idle frame and the byte take 20.
    let end = start + Time::from_us(25);
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    let pa2 = mcu.pad("PA2").unwrap();
    let clock = mcu.chip.clock();
    let history = mcu.nets().history(pa2).iter();
    let edges: Vec<_> = history.filter(|&&(time, _)| time > start).map(|&(time, _)| time).collect();
    // The byte's alternating bits, from the start bit to the stop bit.
    let lengths: Vec<_> = edges
        .windows(2)
        .map(|pair| clock.edge_at_or_after(pair[1]) - clock.edge_at_or_after(pair[0]))
        .collect();
    assert_eq!(lengths, [16; 9], "{edges:?}");
}

/// A G071 whose core sleeps, as in
/// [`usart2_on_sysclk_counts_sysclk_with_an_apb_prescaler`], with USART2's TX
/// on PA2.
fn sleeping() -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.write(0x4002_1034, Size::Word, 1).unwrap(); // RCC_IOPENR: GPIOA
    mcu.write(0x5000_0020, Size::Word, 0x0000_0100).unwrap(); // GPIOA_AFRL: PA2 on AF1
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_FFEF).unwrap(); // GPIOA_MODER: PA2 alternate
    mcu
}

/// USART2 on HSI16 counts HSI16's cycles with HSISYS at HSI16 / 4: BRR = 16
/// makes bits of 1 µs, 4 HCLK cycles.
///
/// RM0444 rev 6 section 5.4.21: USART2SEL 10 selects HSI16. Section 5.4.1:
/// HSIDIV 010 divides HSI16 by 4 for HSISYS.
#[test]
fn usart2_on_hsi16_counts_hsi16_whatever_hsidiv() {
    let mut mcu = sleeping();
    let mut w = |addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(RCC_CR, 0x0000_1500);
    w(RCC_CCIPR, 0b10 << 2);
    w(RCC_APBENR1, 1 << 17);
    w(USART2 + reg::BRR, 16);
    w(USART2 + reg::CR1, UE | TE);
    w(USART2 + reg::TDR, 0x55);
    let start = mcu.now();
    let end = start + Time::from_us(25);
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    let pa2 = mcu.pad("PA2").unwrap();
    let clock = mcu.chip.clock();
    let history = mcu.nets().history(pa2).iter();
    let edges: Vec<_> = history.filter(|&&(time, _)| time > start).map(|&(time, _)| time).collect();
    // In HCLK cycles, to the nearest: HSI16's edges need not fall on HCLK's
    // to the picosecond.
    let hz = u128::from(clock.hz());
    let lengths: Vec<_> = edges
        .windows(2)
        .map(|pair| ((pair[1] - pair[0]).as_ps() as u128 * hz + 500_000_000_000) / 10u128.pow(12))
        .collect();
    assert_eq!(lengths, [4; 9], "{edges:?}");
}

/// USART2 on HSI16 may be clocked only while HSION and HSIRDY are set, and
/// HSION may not be cleared while it is.
///
/// RM0444 rev 6 section 5.4.1: HSIRDY "is set only when HSI16 is enabled by
/// software by setting HSION". Section 5.4.21: USART2SEL 10 selects HSI16.
/// DS12232 rev 5 table 41: tsu(HSI16) is 0.8 µs typical.
#[test]
fn usart2_on_hsi16_needs_hsion_and_hsirdy() {
    const RCC_CSR: u32 = 0x4002_1060;
    let mut mcu = sleeping();
    // The LSI as the system clock, so that HSI16 may stop.
    mcu.write(RCC_CSR, Size::Word, 1).unwrap();
    let end = mcu.now() + Time::from_us(100);
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    mcu.write(RCC_CFGR, Size::Word, 0b011).unwrap();
    mcu.write(RCC_CR, Size::Word, 0).unwrap();
    let end = mcu.now() + Time::from_us(100);
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    mcu.write(RCC_CCIPR, Size::Word, 0b10 << 2).unwrap();
    let what = "a USART or I2C clocked in RCC on the HSI while HSION is clear or HSIRDY is not \
                yet set";
    let refusal = Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: "RCC".into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    });
    assert_eq!(mcu.write(RCC_APBENR1, Size::Word, 1 << 17), refusal);
    mcu.write(RCC_CR, Size::Word, HSION).unwrap();
    assert_eq!(mcu.write(RCC_APBENR1, Size::Word, 1 << 17), refusal);
    let end = mcu.now() + Time::from_us(1);
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    assert_eq!(mcu.write(RCC_APBENR1, Size::Word, 1 << 17), Ok(()));
    assert_eq!(mcu.write(RCC_CR, Size::Word, 0), refusal);
}

/// USART2 on the LSE sends and receives at 2048 baud, bits of 16 LSE cycles,
/// the fastest that oversampling by 16 allows.
///
/// RM0444 rev 6 section 5.4.21: USART2SEL 11 selects the LSE. Section 33.5.7:
/// with oversampling by 16, baud = usart_ker_ck_pres / USARTDIV. DS12232 rev 5
/// table 13: USART2_RX is PA3's AF1.
#[test]
fn usart2_on_the_lse_sends_and_receives_at_2048_baud() {
    const PWR_CR1: u32 = 0x4000_7000;
    const RCC_BDCR: u32 = 0x4002_105C;
    let mut mcu = sleeping();
    crate::testing::crystal_place(&mut mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    let pa3 = mcu.pad("PA3").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let sender = mcu.nets_mut().driver_add(pa3, bench, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    let mut w = |addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(0x5000_0020, 0x0000_1100); // GPIOA_AFRL: PA2 and PA3 on AF1
    w(0x5000_0000, 0xEBFF_FFAF); // GPIOA_MODER: PA2 and PA3 alternate
    w(RCC_APBENR1, 1 << 28); // PWREN
    w(PWR_CR1, 0x0000_0308); // DBP
    w(RCC_BDCR, 1); // LSEON
    let end = mcu.now() + Time::from_ms(2);
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    let mut w = |addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(RCC_CCIPR, 0b11 << 2);
    w(RCC_APBENR1, 1 << 28 | 1 << 17);
    w(USART2 + reg::BRR, 16);
    w(USART2 + reg::CR1, UE | TE | RE);
    w(USART2 + reg::TDR, 0x55);
    let start = mcu.now();
    // 16 periods of 30 517 578.125 ps.
    let bit = Time::from_ps(488_281_250);
    // 0xA3 from the sender, LSB first, after the byte goes out.
    let at = start + bit * 25;
    let levels = [false, true, true, false, false, false, true, false, true, true];
    for (index, high) in levels.into_iter().enumerate() {
        let drive = if high { Drive::High } else { Drive::Low };
        mcu.driver_schedule(sender, drive, at + bit * index as u64);
    }
    assert_eq!(mcu.advance_to(at + bit * 11), Ok(Stop::Deadline));
    let pa2 = mcu.pad("PA2").unwrap();
    let history = mcu.nets().history(pa2).iter();
    let edges: Vec<_> = history.filter(|&&(time, _)| time > start).map(|&(time, _)| time).collect();
    let lengths: Vec<_> = edges.windows(2).map(|pair| (pair[1] - pair[0]).as_ps()).collect();
    assert_eq!(lengths.len(), 9, "{edges:?}");
    assert!(lengths.iter().all(|&ps| ps.abs_diff(488_281_250) <= 1), "{lengths:?}");
    assert_eq!(mcu.read(USART2 + reg::ISR, Size::Word).unwrap() & RXNE, RXNE);
    assert_eq!(mcu.read(USART2 + reg::RDR, Size::Word), Ok(0xA3));
}
