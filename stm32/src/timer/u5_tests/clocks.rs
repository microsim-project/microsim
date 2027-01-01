//! Tests of the clocks and other signals on the chip that the timers of the
//! STM32U545 read as TI1 and as ETR.

use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;

use super::*;
use crate::rcc::u5::outputs::tests::{mco, with_all_clocks};
use crate::rcc::u5::outputs::{LSI, TIMICSEL};

const RCC_CR: u32 = RCC;
const MSIKON: u32 = 1 << 4;
const RCC_CFGR1: u32 = RCC + 0x1C;
const RCC_CCIPR1: u32 = RCC + 0xE0;
const RCC_BDCR: u32 = RCC + 0xF0;
/// TIMICSEL at 100, with the MSIS over 1024 and over 4.
const DIVIDED: u32 = 0b100 << 29;

const KHZ: u64 = 1_000;

fn signal(mcu: &Standalone, name: &str) -> NetId {
    mcu.nets().find(name).unwrap()
}

/// Have `timer` count HCLK and capture rising edges of TI1, by `select` of
/// TIMx_TISEL.
fn capture(timer: Timer, mcu: &mut Standalone, select: u32) {
    timer.enable(mcu);
    timer.set(mcu, &[(0x5C, select), (reg::CCMR1, 0b01), (reg::CR1, CEN), (reg::CCER, CC1E)]);
}

/// The cycles of HCLK, at 4 MHz, between two captures of `timer`, up to 1 ms
/// apart.
fn period(timer: Timer, mcu: &mut Standalone, select: u32) -> u32 {
    capture(timer, mcu, select);
    pass(mcu, Time::from_ms(1));
    let mut captures = vec![timer.read(mcu, reg::CCR1)];
    while captures.len() < 3 {
        pass(mcu, Time::from_ns(250));
        let last = timer.read(mcu, reg::CCR1);
        if *captures.last().unwrap() != last {
            captures.push(last);
        }
    }
    timer.set(mcu, &[(reg::CCER, 0)]);
    captures[2].wrapping_sub(captures[1]) & 0xFFFF
}

/// RM0456 rev 7 tables 559 and 578, with the HSE at 8 MHz, the MSIS at 4 MHz
/// and the LSI over 2 on MCO.
#[test]
fn ti1sel_gives_the_timers_of_the_u545_a_clock_to_capture() {
    let mut mcu = with_all_clocks();
    mcu.write(RCC_CFGR1, Size::Word, mco(LSI, 1)).unwrap();
    mcu.write(RCC_CCIPR1, Size::Word, DIVIDED).unwrap();
    for (timer, rows) in [
        (TIM5, [(1, 125), (2, 122)].as_slice()),
        (TIM15, &[(1, 122)]),
        (TIM16, &[(2, 250), (3, 16), (5, 122), (6, 125), (7, 1024), (8, 4), (9, 64)]),
        (TIM17, &[(2, 250), (3, 16), (5, 122), (6, 125), (7, 1024), (8, 4), (9, 64)]),
    ] {
        for &(select, cycles) in rows {
            timer.enable(&mut mcu);
            if select == 3 {
                timer.set(&mut mcu, &[(0x68, HSE32EN)]);
            }
            let found = period(timer, &mut mcu, select);
            // The LSE has 122.07 cycles.
            let jitter = u32::from(cycles == 122);
            assert!(
                (cycles..=cycles + jitter).contains(&found),
                "{} {select}: {found}",
                timer.name
            );
        }
    }
}

/// RM0456 rev 7 section 56.8.20: HSE32EN "enables the HSE divider by 32 for the
/// tim_ti1_in3".
#[test]
fn the_hse_over_32_needs_hse32en() {
    let mut mcu = with_all_clocks();
    mcu.sim.allow(FindingKind::FloatingInput);
    capture(TIM16, &mut mcu, 3);
    pass(&mut mcu, Time::from_us(100));
    let off = signal(&mcu, "RCC_HSE_32_OFF");
    assert!(mcu.sim.findings().iter().any(|finding| finding.net == Some(off)));
    assert_eq!(TIM16.read(&mut mcu, reg::SR) & CC1IF, 0);
    let what = "a change of a timer's TI1 source (TIMx_TISEL or TIMx_OR) while a channel captures \
                from it";
    TIM16.refuses(&mut mcu, 0x68, HSE32EN, what);
    TIM16.refuses(&mut mcu, 0x68, 1, "a reserved bit of TIMx_OR1");
    TIM16.set(&mut mcu, &[(reg::CCER, 0), (0x68, HSE32EN), (reg::CCER, CC1E)]);
    assert_eq!(TIM16.read(&mut mcu, 0x68), HSE32EN);
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(TIM16.read(&mut mcu, reg::SR) & CC1IF, CC1IF);
}

/// HSE32EN matters for the HSE alone.
#[test]
fn hse32en_leaves_another_capture_alone() {
    let mut mcu = with_all_clocks();
    capture(TIM16, &mut mcu, 5);
    TIM16.set(&mut mcu, &[(0x68, HSE32EN)]);
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(TIM16.read(&mut mcu, reg::SR) & CC1IF, CC1IF);
}

/// The clock on the net `name`, in hertz.
fn hertz(mcu: &Standalone, name: &str) -> Option<u64> {
    let clock = mcu.nets().wave(signal(mcu, name)).clock()?;
    Some(clock.frequency().as_hz() / u64::from(clock.divider()))
}

/// RM0456 rev 7 section 11.8.47, TIMICSEL, with the MSIK at 1 MHz and the MSIS
/// at 4 MHz.
#[test]
fn timicsel_selects_the_msi_that_is_divided() {
    let mut mcu = with_all_clocks();
    // RCC_ICSCR1 with MSIRGSEL, MSISRANGE 4 and MSIKRANGE 7.
    let icscr1 = mcu.read(RCC + 0x08, Size::Word).unwrap() & 0x00FF_FFFF;
    mcu.write(RCC + 0x08, Size::Word, icscr1 | 4 << 28 | 7 << 24 | 1 << 23).unwrap();
    pass(&mut mcu, Time::from_us(20));
    let hsi = Some(16_000 * KHZ / 256);
    for (timicsel, clocks) in [
        (0b000, [None; 3]),
        (0b011, [None; 3]),
        (0b100, [hsi, Some(3906), Some(1_000 * KHZ)]),
        (0b101, [hsi, Some(3906), Some(250 * KHZ)]),
        (0b110, [hsi, Some(976), Some(1_000 * KHZ)]),
        (0b111, [hsi, Some(976), Some(250 * KHZ)]),
    ] {
        mcu.write(RCC_CCIPR1, Size::Word, 0).unwrap();
        mcu.write(RCC_CCIPR1, Size::Word, timicsel << 29).unwrap();
        pass(&mut mcu, Time::from_us(1));
        let found = ["RCC_HSI_256", "RCC_MSI_1024", "RCC_MSI_4"].map(|name| hertz(&mcu, name));
        assert_eq!(found, clocks, "{timicsel:#05b}");
    }
}

/// RM0456 rev 7 section 11.8.47: "The clock division must be disabled
/// (TIMICSEL configured to 0xx) before selecting or changing a clock sources
/// division."
#[test]
fn timicsel_changes_only_while_the_dividers_are_off() {
    let mut mcu = with_all_clocks();
    let mut write = |timicsel: u32| mcu.write(RCC_CCIPR1, Size::Word, timicsel << 29 | 1 << 26);
    for timicsel in [0b001, 0b100, 0b100, 0b010, 0b111, 0b011] {
        write(timicsel).unwrap();
    }
    write(0b110).unwrap();
    let what = "a change of RCC_CCIPR1's TIMICSEL without 0xx in between, which stops the dividers";
    assert_eq!(write(0b111), refusal_of("RCC", what));
    assert_eq!(mcu.read(RCC_CCIPR1, Size::Word).unwrap() & TIMICSEL, 0b110 << 29);
}

/// A clock that is off is at a level nobody knows, and capturing from it is a
/// finding. Section 11.4.7: the LSE reaches the timers with LSESYSEN alone.
#[test]
fn a_clock_of_the_u545_that_is_off_is_a_finding() {
    let mut mcu = with_all_clocks();
    mcu.sim.allow(FindingKind::UnknownInput);
    let bdcr = mcu.read(RCC_BDCR, Size::Word).unwrap();
    mcu.write(RCC_BDCR, Size::Word, bdcr & !(1 << 7)).unwrap();
    pass(&mut mcu, Time::from_us(1));
    let found = |mcu: &Standalone, name: &str| {
        let net = signal(mcu, name);
        mcu.sim.findings().iter().any(|finding| finding.net == Some(net))
    };
    capture(TIM16, &mut mcu, 6);
    assert!(!found(&mcu, "RCC_LSI"));
    for (timer, select, name) in [(TIM17, 7, "RCC_MSI_1024"), (TIM15, 1, "RCC_LSE")] {
        capture(timer, &mut mcu, select);
        pass(&mut mcu, Time::from_us(100));
        assert!(found(&mcu, name), "{name}");
        assert_eq!(timer.read(&mut mcu, reg::SR) & CC1IF, 0);
    }
    mcu.write(RCC_BDCR, Size::Word, bdcr).unwrap();
    // LSESYSRDY comes after two cycles of the LSE.
    pass(&mut mcu, Time::from_us(55));
    assert_eq!(TIM15.read(&mut mcu, reg::SR) & CC1IF, 0);
    pass(&mut mcu, Time::from_us(70));
    assert_eq!(TIM15.read(&mut mcu, reg::SR) & CC1IF, CC1IF);
}

/// RM0456 rev 7 section 11.4.16: the independent watchdog forces the LSI on,
/// which TIM16 then captures without LSION.
#[test]
fn a_timer_of_the_u545_captures_the_watchdogs_lsi() {
    let mut mcu = chip();
    mcu.sim.allow(FindingKind::UnknownInput);
    capture(TIM16, &mut mcu, 6);
    // IWDG_KR.
    mcu.write(0x4000_3000, Size::Word, 0xCCCC).unwrap();
    pass(&mut mcu, Time::from_ms(1));
    assert_eq!(TIM16.read(&mut mcu, reg::SR) & CC1IF, CC1IF);
}

/// RM0456 rev 7 section 11.3.2: a system reset switches the HSE and the HSI16
/// off, and leaves the backup domain with the LSE alone.
#[test]
fn the_clocks_for_the_timers_follow_a_reset() {
    let mut mcu = with_all_clocks();
    mcu.write(RCC_CCIPR1, Size::Word, DIVIDED).unwrap();
    pass(&mut mcu, Time::from_us(1));
    assert!(hertz(&mcu, "RCC_HSI_256").is_some() && hertz(&mcu, "RCC_HSE_32").is_some());
    mcu.reset(Reset::Software).unwrap();
    pass(&mut mcu, Time::from_us(1));
    for name in ["RCC_HSI_256", "RCC_HSE_32", "RCC_HSI16"] {
        assert_eq!(hertz(&mcu, name), None, "{name}");
    }
    assert_eq!(hertz(&mcu, "RCC_MSIS"), Some(4_000 * KHZ));
    assert_eq!(hertz(&mcu, "RCC_LSE"), Some(32_768));
}

/// RM0456 rev 7 tables 559 and 578: rtc_wut_trg, on TIM5 as TI1 3 and on TIM16
/// and TIM17 as 4.
#[test]
fn a_timer_of_the_u545_captures_the_rtcs_wake_up() {
    use crate::rtc::{self, WUTE};
    const RTC: u32 = 0x4600_7800;
    let mut mcu = with_all_clocks();
    // RTCEN, with RTCSEL for the LSE, and RTCAPBEN in RCC_APB3ENR.
    let bdcr = mcu.read(RCC_BDCR, Size::Word).unwrap();
    mcu.write(RCC_BDCR, Size::Word, bdcr | 1 << 15 | 0b01 << 8).unwrap();
    let apb3enr = mcu.read(RCC + 0xA8, Size::Word).unwrap();
    mcu.write(RCC + 0xA8, Size::Word, apb3enr | 1 << 21).unwrap();
    pass(&mut mcu, Time::from_us(100));
    for (timer, select) in [(TIM5, 3), (TIM16, 4), (TIM17, 4)] {
        capture(timer, &mut mcu, select);
    }
    // WUCKSEL 011: RTCCLK / 2, 64 of whose periods are 3.9 ms.
    for (offset, value) in [
        (rtc::reg::WPR, 0xCA),
        (rtc::reg::WPR, 0x53),
        (rtc::reg::WUTR, 63),
        (rtc::reg::CR, WUTE | 0b011),
    ] {
        mcu.write(RTC + offset, Size::Word, value).unwrap();
    }
    for (time, flag) in [(Time::from_us(3_800), 0), (Time::from_us(400), CC1IF)] {
        pass(&mut mcu, time);
        for timer in [TIM5, TIM16, TIM17] {
            assert_eq!(timer.read(&mut mcu, reg::SR) & CC1IF, flag, "{}", timer.name);
        }
    }
}

/// RM0456 rev 7 tables 539 and 564: ETRSEL 3 to 5 are the MSIK, the HSI16 and
/// the MSIS, and TIM2's 11 the LSE, whose edges external clock mode 2 counts.
#[test]
fn etrsel_has_the_timers_of_the_u545_count_a_clock() {
    // ETR takes at most a quarter of the timer clock.
    for timer in [TIM1, TIM2, TIM3, TIM4, TIM5, TIM8] {
        let mut mcu = at_160_mhz();
        let cr = mcu.read(RCC_CR, Size::Word).unwrap();
        mcu.write(RCC_CR, Size::Word, cr | MSIKON | 1 << 8).unwrap();
        pass(&mut mcu, Time::from_us(20));
        timer.enable(&mut mcu);
        for (etrsel, count) in [(3, 400), (4, 1600), (5, 400)] {
            timer.set(&mut mcu, &[(reg::SMCR, 0), (0x60, etrsel << 14), (reg::CNT, 0)]);
            timer.set(&mut mcu, &[(reg::CR1, CEN), (reg::SMCR, ECE)]);
            pass(&mut mcu, Time::from_us(100));
            let found = timer.read(&mut mcu, reg::CNT);
            assert!(found.abs_diff(count) <= 1, "{} {etrsel}: {found}", timer.name);
        }
    }
    let mut mcu = with_all_clocks();
    TIM2.enable(&mut mcu);
    TIM2.set(&mut mcu, &[(0x60, 11 << 14), (reg::SMCR, ECE), (reg::CR1, CEN)]);
    pass(&mut mcu, Time::from_ms(10));
    assert!(TIM2.read(&mut mcu, reg::CNT).abs_diff(328) <= 1);
}

/// RM0456 rev 7 table 564: a timer's ETR can be the pin of another's.
#[test]
fn etrsel_has_a_timer_of_the_u545_count_at_the_etr_of_another() {
    for (timer, etrsel, other) in [
        (TIM2, 8, "TIM3_ETR"),
        (TIM2, 9, "TIM4_ETR"),
        (TIM2, 10, "TIM5_ETR"),
        (TIM3, 8, "TIM2_ETR"),
        (TIM3, 9, "TIM4_ETR"),
        (TIM4, 8, "TIM3_ETR"),
        (TIM4, 9, "TIM5_ETR"),
        (TIM5, 8, "TIM2_ETR"),
        (TIM5, 9, "TIM3_ETR"),
    ] {
        let mut mcu = chip();
        let etr = signal(&mcu, other);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let etr = mcu.nets_mut().driver_add(etr, bench, Electrical::PLACEHOLDER);
        mcu.drive(etr, Drive::Low);
        timer.enable(&mut mcu);
        timer.set(&mut mcu, &[(0x60, etrsel << 14), (reg::SMCR, ECE), (reg::CR1, CEN)]);
        for _ in 0..5 {
            for drive in [Drive::High, Drive::Low] {
                mcu.drive(etr, drive);
                pass(&mut mcu, Time::from_us(5));
            }
        }
        assert_eq!(timer.read(&mut mcu, reg::CNT), 5, "{} {etrsel}", timer.name);
    }
}

/// What a change of the source does to a timer that reads ETR is not
/// documented.
#[test]
fn etrsel_stays_while_the_timer_uses_etr() {
    let mut mcu = at_160_mhz();
    TIM2.enable(&mut mcu);
    TIM2.set(&mut mcu, &[(0x60, 5 << 14), (reg::SMCR, ECE)]);
    let what = "a change of a timer's ETR source (TIMx_AF1 ETRSEL) while the timer uses ETR";
    TIM2.refuses(&mut mcu, 0x60, 3 << 14, what);
    TIM2.set(&mut mcu, &[(0x60, 5 << 14), (reg::SMCR, 0), (0x60, 0)]);
    assert_eq!(TIM2.read(&mut mcu, 0x60), 0);
}

/// RM0456 rev 7 section 54.6.29: DBSS 0110 is the commutation event and 0111
/// the trigger. Table 137: these are the requests 48 and 47.
#[test]
fn a_trigger_and_a_commutation_have_the_dma_write_a_burst() {
    for (source, dier, event, request) in [(0b0110, COMDE, COMG, 48), (0b0111, TDE, TG, 47)] {
        let mut mcu = at_160_mhz();
        burst(TIM1, &mut mcu, source, dier, request);
        TIM1.set(&mut mcu, &[(reg::CR2, CCPC), (reg::EGR, event)]);
        pass(&mut mcu, Time::from_us(2));
        let ccrs = [reg::CCR2, reg::CCR3, reg::CCR4];
        assert_eq!(ccrs.map(|ccr| TIM1.read(&mut mcu, ccr)), [11, 12, 13], "{source:#06b}");
    }
}

/// RM0456 rev 7 tables 540 and 565: the sources of ETR of the STM32U595, whose
/// AWDs of ADC2 the STM32U545 lacks. Those of the LTDC and the DSI host are of
/// other chips.
#[test]
fn the_u595_has_the_etr_sources_of_the_manual() {
    use crate::timer::u5::{TIM1_U595, TIM2_U595, TIM3_U595, TIM4_U595, TIM5_U595, TIM8_U595};
    let adc4 = ["ADC4_AWD1", "ADC4_AWD2", "ADC4_AWD3"];
    let adc1 = ["ADC1_AWD1", "ADC1_AWD2", "ADC1_AWD3"];
    let adc2 = ["ADC2_AWD1", "ADC2_AWD2", "ADC2_AWD3"];
    let advanced = [
        (6, adc2[1]),
        (7, adc2[2]),
        (8, adc1[0]),
        (9, adc1[1]),
        (10, adc1[2]),
        (11, adc4[0]),
        (12, adc4[1]),
        (13, adc4[2]),
        (14, adc2[0]),
    ];
    let (vsync, hsync) = ((6, "DCMI_VSYNC"), (14, "DCMI_HSYNC"));
    let tim2 = [(8, "TIM3_ETR"), (9, "TIM4_ETR"), (10, "TIM5_ETR"), vsync, hsync];
    let tim3 = [
        (8, "TIM2_ETR"),
        (9, "TIM4_ETR"),
        (11, adc1[0]),
        (12, adc1[1]),
        (13, adc1[2]),
        vsync,
        hsync,
    ];
    let tim4 = [
        (8, "TIM3_ETR"),
        (9, "TIM5_ETR"),
        (11, adc2[0]),
        (12, adc2[1]),
        (13, adc2[2]),
        vsync,
        hsync,
    ];
    let tim5 = [(8, "TIM2_ETR"), (9, "TIM3_ETR"), vsync, hsync];
    let mcu = Standalone::new(crate::Config::new(crate::stm32u595::device())).unwrap();
    for (name, capabilities, expected) in [
        ("TIM1", &TIM1_U595, &advanced[..]),
        ("TIM8", &TIM8_U595, &advanced),
        ("TIM2", &TIM2_U595, &tim2),
        ("TIM3", &TIM3_U595, &tim3),
        ("TIM4", &TIM4_U595, &tim4),
        ("TIM5", &TIM5_U595, &tim5),
    ] {
        for &(select, signal) in expected {
            let found = capabilities.etr_sources.iter().find(|source| source.0 == select);
            let Some((_, TiSource::Signal(found))) = found else { panic!("{name} {select}") };
            assert_eq!(*found, signal, "{name} {select}");
            assert!(mcu.nets().find(signal).is_some(), "{signal}");
        }
        // And 1 to 5, and the LSE of TIM2.
        let others = 5 + usize::from(name == "TIM2");
        assert_eq!(capabilities.etr_sources.len(), expected.len() + others, "{name}");
    }
}
