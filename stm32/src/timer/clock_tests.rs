//! Tests of the capture of clocks, those of RCC on TI1 and one on a pin, on
//! whole chips whose registers the test reads and writes, as a debugger would.
//!
//! SYSCLK and HCLK are 12 MHz on the STM32C031 after reset, and 16 MHz on the
//! STM32G071.

use microsim_arm::mcu::Standalone;
use microsim_core::param::Param;
use microsim_core::{Fault, FindingKind};
use microsim_loader::Segment;

use super::*;
use crate::testing::crystal_place;
use crate::{Config, Description, stm32c031, stm32g071};

const TIM14: u32 = 0x4000_2000;
const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;
const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_CSR1: u32 = 0x4002_105C;
const RCC_CSR2: u32 = 0x4002_1060;
const IWDG_KR: u32 = 0x4000_3000;

/// RCC_CFGR's MCOSEL and MCO2SEL values.
const SYSCLK: u32 = 0b0001;
const HSI: u32 = 0b0011;
const HSE: u32 = 0b0100;
const MCO_LSE: u32 = 0b0111;

/// `device` asleep, with GPIOA, PWR and the timers clocked.
fn chip(device: &'static Description) -> Standalone {
    let mut mcu =
        Standalone::new(Config::new(device).params(Param::Typical).skip_start_up()).unwrap();
    // The stack's top, the reset vector, `wfi` and a branch back to it.
    let words = [0x2000_0400_u32, 0x0800_0009, 0xE7FD_BF30];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    // RCC_IOPENR, RCC_APBENR1 and RCC_APBENR2.
    or(&mut mcu, 0x4002_1034, 1);
    or(&mut mcu, 0x4002_103C, 1 << 28);
    or(&mut mcu, 0x4002_1040, 1 << 15 | 0b11 << 17);
    mcu
}

/// [`chip`] with an HSE of 8 MHz, an LSE that is RTCCLK, and the LSI, all
/// ready.
fn with_all_clocks(device: &'static Description) -> Standalone {
    let mut mcu = chip(device);
    let start_up = Time::from_us(100);
    crystal_place(&mut mcu, ["PF0", "PF1"], 8_000_000, start_up);
    crystal_place(&mut mcu, ["PC14", "PC15"], 32_768, start_up);
    if device.name == stm32g071::device().name {
        // PWR_CR1's DBP.
        or(&mut mcu, 0x4000_7000, 1 << 8);
    }
    or(&mut mcu, RCC_CR, 1 << 16);
    or(&mut mcu, RCC_CSR1, 1);
    or(&mut mcu, RCC_CSR1, 0b01 << 8 | 1 << 15);
    or(&mut mcu, RCC_CSR2, 1);
    wait(&mut mcu, Time::from_ms(1));
    mcu
}

fn read(mcu: &mut Standalone, address: u32) -> u32 {
    mcu.read(address, Size::Word).unwrap()
}

fn try_write(mcu: &mut Standalone, address: u32, value: u32) -> Result<(), Fault> {
    mcu.write(address, Size::Word, value)
}

#[track_caller]
fn write(mcu: &mut Standalone, address: u32, value: u32) {
    try_write(mcu, address, value).unwrap();
}

#[track_caller]
fn or(mcu: &mut Standalone, address: u32, bits: u32) {
    let old = read(mcu, address);
    write(mcu, address, old | bits);
}

#[track_caller]
fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

/// Have the timer at `base` count freely and capture the source `select` of
/// TIMx_TISEL, at its rising edges, with `dier` in TIMx_DIER.
#[track_caller]
fn capture(mcu: &mut Standalone, base: u32, select: u32, dier: u32) {
    write(mcu, base + reg::TISEL, select);
    write(mcu, base + reg::CCMR1, 0b01);
    write(mcu, base + reg::DIER, dier);
    write(mcu, base + reg::CR1, CEN);
    write(mcu, base + reg::CCER, CC1E);
}

/// The clock, in hertz, that the timer at `base` finds at the source `select`,
/// on a chip of `hz`: from the counts it captures about 2 ms apart.
fn measured(mcu: &mut Standalone, hz: u64, base: u32, select: u32, expected: f64) -> f64 {
    capture(mcu, base, select, 0);
    wait(mcu, Time::from_us(100));
    let first = read(mcu, base + reg::CCR1);
    wait(mcu, Time::from_ms(2));
    let last = read(mcu, base + reg::CCR1);
    let counts = f64::from(last.wrapping_sub(first) & 0xFFFF);
    let periods = (counts * expected / hz as f64).round();
    write(mcu, base + reg::CCER, 0);
    periods * hz as f64 / counts
}

/// RM0490 rev 6 sections 19.4.12, 20.6.18 and 20.6.20, and RM0444 rev 6
/// sections 24.4.12, 25.6.18 and 25.6.20: what each value of TI1SEL selects.
#[test]
fn ti1sel_selects_the_clocks_of_rcc() {
    let hse_32 = 250_000.0;
    let (lse, lsi) = (32_768.0, 32_000.0);
    let c0 = [
        (TIM14, 0b0001, lse),
        (TIM14, 0b0010, hse_32),
        (TIM14, 0b0011, 375_000.0),
        (TIM14, 0b0100, lse),
        (TIM16, 0b0001, lsi),
        (TIM16, 0b0010, lse),
        (TIM16, 0b0100, lse),
        (TIM17, 0b0010, hse_32),
        (TIM17, 0b0011, 375_000.0),
        (TIM17, 0b0100, lse),
    ];
    let g0 = [
        (TIM14, 0b0001, lse),
        (TIM14, 0b0010, hse_32),
        (TIM14, 0b0011, 125_000.0),
        (TIM16, 0b0001, lsi),
        (TIM16, 0b0010, lse),
        (TIM17, 0b0010, hse_32),
        (TIM17, 0b0011, 125_000.0),
    ];
    for (device, hz, rows) in
        [(stm32c031::device(), 12_000_000, c0.as_slice()), (stm32g071::device(), 16_000_000, &g0)]
    {
        let mut mcu = with_all_clocks(device);
        // The HSI over 128 on MCO, and the LSE on the C0's MCO2.
        let mco2 = if hz == 12_000_000 { MCO_LSE << 16 } else { 0 };
        or(&mut mcu, RCC_CFGR, 0b111 << 28 | HSI << 24 | mco2);
        for &(base, select, expected) in rows {
            let found = measured(&mut mcu, hz, base, select, expected);
            let off = (found / expected - 1.0).abs();
            assert!(off < 1e-3, "{base:#x} {select:#06b}: {found} for {expected}");
        }
    }
}

/// The other values of TI1SEL are reserved: RM0490 rev 6 sections 20.6.18 and
/// 20.6.20 have HSIUSB48/256 on the STM32C071 only, and RM0444 rev 6 sections
/// 24.4.12 to 25.6.20 MCO2 and HSI48/256 on the STM32G0B1 and G0C1.
#[test]
fn ti1sel_refuses_what_the_chip_lacks() {
    let reserved = "a reserved TIMx_TISEL value";
    let refusals = |device, rows: &[(u32, u32, &str)]| {
        let mut mcu = chip(device);
        for &(base, select, why) in rows {
            let fault = try_write(&mut mcu, base + reg::TISEL, select).unwrap_err().to_string();
            assert!(fault.contains(why), "{base:#x} {select:#06b}: {fault}");
        }
    };
    refusals(
        stm32c031::device(),
        &[(TIM14, 0b0101, reserved), (TIM16, 0b0011, reserved), (TIM17, 0b0001, reserved)],
    );
    refusals(
        stm32g071::device(),
        &[(TIM14, 0b0100, reserved), (TIM16, 0b0100, reserved), (TIM17, 0b0001, reserved)],
    );
}

/// The net of the signal `name` inside the chip.
fn signal(mcu: &Standalone, name: &str) -> NetId {
    mcu.nets().ids().find(|&net| mcu.nets().name(net).ends_with(name)).unwrap()
}

/// What a chip shows of TIM14's channel 1 at each of `times`, from now, with a
/// clock on it: MCO, as a clock, or the edges of MCO one by one, on PA7.
fn captured(settings: [u32; 3], times: &[Time], as_clock: bool) -> Vec<[u32; 3]> {
    let [ccmr1, ccer, dier] = settings;
    let mut mcu = with_all_clocks(stm32c031::device());
    or(&mut mcu, 0x5000_0020, 4 << 28); // GPIOA_AFRL: PA7 AF4
    let moder = read(&mut mcu, 0x5000_0000);
    write(&mut mcu, 0x5000_0000, moder & !(0b11 << 14) | 0b10 << 14);
    let outside = mcu.sim.component_add("outside", None);
    mcu.sim.rails_set(outside, mcu.rails);
    let pa7 = mcu.pad("PA7").unwrap();
    let driver = mcu.nets_mut().driver_add(pa7, outside, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    // The HSE over 8, 1 MHz: high and low for 6 cycles each.
    or(&mut mcu, RCC_CFGR, 0b011 << 28 | HSE << 24);
    wait(&mut mcu, Time::from_us(1));
    let start = mcu.now();
    let mco = signal(&mcu, "RCC_MCO");
    let edges = mcu.nets().wave(mco).edges().unwrap();
    if as_clock {
        write(&mut mcu, TIM14 + reg::TISEL, 0b0011);
    } else {
        let mut high = mcu.nets().level(mco) == Level::High;
        mcu.drive(driver, if high { Drive::High } else { Drive::Low });
        for n in 1..=edges.between(start, start + *times.last().unwrap()) {
            high = !high;
            let time = edges.nth_after(start, n).unwrap();
            mcu.driver_schedule(driver, if high { Drive::High } else { Drive::Low }, time);
        }
    }
    wait(&mut mcu, Time::from_ns(1));
    for (offset, value) in
        [(reg::CCMR1, ccmr1), (reg::DIER, dier), (reg::CR1, CEN), (reg::CCER, ccer)]
    {
        write(&mut mcu, TIM14 + offset, value);
    }
    let mut seen = Vec::new();
    for (index, &time) in times.iter().enumerate() {
        mcu.advance_to(start + time).unwrap();
        let requested = mcu.chip.io.interrupts(mcu.cycles()).low() >> 19 & 1;
        let sr = read(&mut mcu, TIM14 + reg::SR);
        // Each second look clears the flags.
        let ccr = if index % 2 == 0 { 0 } else { read(&mut mcu, TIM14 + reg::CCR1) };
        if index % 4 == 3 {
            write(&mut mcu, TIM14 + reg::SR, 0);
        }
        seen.push([requested as u32, sr, ccr]);
    }
    seen
}

/// A clock leaves the flags, the interrupt request and CCR1 as its edges would
/// one by one, whatever ICPSC, CC1P and CC1NP (RM0490 rev 6 sections 19.3.5,
/// 19.4.6 and 19.4.7), and with a filter (IC1F).
#[test]
fn a_counted_clock_captures_as_its_edges_would() {
    // 20 to 280 µs, at gaps from under a period to many.
    let mut times = vec![Time::from_us(20)];
    let mut gap = 7;
    while times.len() < 60 {
        gap = gap * 31 % 97;
        times.push(*times.last().unwrap() + Time::from_ns(83 * gap + 41));
    }
    for polarity in [0, CC1P, CC1P | CC1NP] {
        for ccmr1 in [0b01, 0b01 | 0b01 << 2, 0b01 | 0b11 << 2, 0b01 | 0b0001 << 4] {
            for dier in [0, CC1IE] {
                let settings = [ccmr1, CC1E | polarity, dier];
                let [clock, edges] =
                    [true, false].map(|as_clock| captured(settings, &times, as_clock));
                assert_eq!(clock, edges, "{settings:x?}");
                assert!(clock.iter().any(|[_, sr, _]| sr & CC1IF != 0), "{settings:x?}");
            }
        }
    }
}

/// A capture that requests nothing costs nothing: the chip goes through 12
/// billion edges of a clock.
#[test]
fn a_captured_clock_costs_nothing_while_nobody_looks() {
    let mut mcu = chip(stm32c031::device());
    or(&mut mcu, RCC_CFGR, 0b001 << 28 | SYSCLK << 24);
    write(&mut mcu, TIM14 + reg::TISEL, 0b0011);
    write(&mut mcu, TIM14 + reg::CCMR1, 0b01);
    write(&mut mcu, TIM14 + reg::CCER, CC1E);
    wait(&mut mcu, Time::from_secs(1_000));
    assert_eq!(read(&mut mcu, TIM14 + reg::SR), CC1IF | ccof(1));
}

/// RM0490 rev 6 section 18.3.4 has an input resynchronised to the timer's
/// clock, which misses edges of a clock whose levels last less than a cycle.
#[test]
fn a_clock_too_fast_for_the_timer_is_a_fault() {
    for (prescaler, too_fast) in [(0b000, true), (0b001, false)] {
        let mut mcu = chip(stm32c031::device());
        or(&mut mcu, RCC_CFGR, prescaler << 28 | SYSCLK << 24);
        capture(&mut mcu, TIM14, 0b0011, 0);
        let until = mcu.now() + Time::from_us(10);
        let fault = mcu.advance_to(until).err().map(|fault| fault.to_string());
        let why = "a clock whose half period is shorter than a cycle of the timer's clock";
        assert_eq!(fault.is_some_and(|fault| fault.contains(why)), too_fast, "{prescaler}");
    }
}

/// With CC1IE each capture requests the interrupt at its edge, also after the
/// chip's clock has changed: RM0490 rev 6 section 6.4.3 has HPRE 1000 halve
/// HCLK.
#[test]
fn a_capture_of_a_clock_requests_the_interrupt_as_hclk_changes() {
    let mut mcu = with_all_clocks(stm32c031::device());
    capture(&mut mcu, TIM16, 0b0010, CC1IE);
    write(&mut mcu, TIM16 + reg::CR1, 0);
    let lse = signal(&mcu, "RCC_LSE");
    let edges = mcu.nets().wave(lse).edges_to(Level::High).unwrap();
    for hpre in [0b0000, 0b1000, 0b1010] {
        read(&mut mcu, TIM16 + reg::CCR1);
        let next = edges.nth_after(mcu.now(), 1).unwrap();
        write(&mut mcu, RCC_CFGR, hpre << 8);
        mcu.advance_to(next - Time::from_ns(1)).unwrap();
        let requested = |mcu: &Standalone| mcu.chip.io.interrupts(mcu.cycles()).low() >> 21 & 1;
        assert_eq!(requested(&mcu), 0, "HPRE {hpre:#06b}");
        // Two cycles of the slowest HCLK.
        mcu.advance_to(next + Time::from_us(1)).unwrap();
        assert_eq!(requested(&mcu), 1, "HPRE {hpre:#06b}");
    }
}

/// RM0490 rev 6 section 20.6.3: with CC1DE each capture requests the DMA, here
/// channel 1, for which table 46 of the DMAMUX gives TIM16_CH1 the input 44.
#[test]
fn each_capture_of_a_clock_requests_the_dma() {
    let mut mcu = with_all_clocks(stm32c031::device());
    or(&mut mcu, 0x4002_1038, 1); // RCC_AHBENR: DMA1
    write(&mut mcu, 0x4002_0800, 44);
    write(&mut mcu, 0x4002_000C, 8);
    write(&mut mcu, 0x4002_0010, TIM16 + reg::CCR1);
    write(&mut mcu, 0x4002_0014, 0x2000_0100);
    // Half-words, MINC, EN.
    write(&mut mcu, 0x4002_0008, 0b01 << 10 | 0b01 << 8 | 1 << 7 | 1);
    capture(&mut mcu, TIM16, 0b0010, ccde(1));
    wait(&mut mcu, Time::from_us(400));
    let counts: Vec<_> =
        (0..8).map(|n| mcu.read(0x2000_0100 + 2 * n, Size::Half).unwrap()).collect();
    for pair in counts.windows(2) {
        // 12 MHz over 32.768 kHz is 366.2.
        assert!((366..=367).contains(&(pair[1] - pair[0])), "{counts:?}");
    }
}

/// A clock that is off is at a level nobody knows, and capturing from it is a
/// finding. RM0490 rev 6 section 6.2.12: the independent watchdog forces the
/// LSI on, which TIM16 then captures without LSION.
#[test]
fn a_clock_that_is_off_is_a_finding_and_the_watchdog_starts_the_lsi() {
    let mut mcu = chip(stm32c031::device());
    mcu.sim.allow(FindingKind::UnknownInput);
    capture(&mut mcu, TIM16, 0b0001, 0);
    wait(&mut mcu, Time::from_us(10));
    let lsi = signal(&mcu, "RCC_LSI");
    assert!(mcu.sim.findings().iter().any(|finding| finding.net == Some(lsi)));
    assert_eq!(read(&mut mcu, TIM16 + reg::SR) & CC1IF, 0);
    write(&mut mcu, IWDG_KR, 0xCCCC);
    // It starts within 80 µs, typically (DS13867 rev 4 table 42).
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(read(&mut mcu, TIM16 + reg::SR) & CC1IF, CC1IF);
}

/// What a change of the source does to a capture is not documented.
#[test]
fn the_source_stays_while_the_channel_captures() {
    let mut mcu = with_all_clocks(stm32c031::device());
    capture(&mut mcu, TIM16, 0b0010, 0);
    write(&mut mcu, TIM16 + reg::TISEL, 0b0010);
    let fault = try_write(&mut mcu, TIM16 + reg::TISEL, 0b0001).unwrap_err().to_string();
    assert!(fault.contains("a change of a timer's TI1 source"), "{fault}");
    write(&mut mcu, TIM16 + reg::CCER, 0);
    write(&mut mcu, TIM16 + reg::TISEL, 0b0001);
}

/// RM0490 rev 6 section 19.4.3: CC1IF stays set until software clears it, so a
/// capture while it is set does not interrupt the request of the interrupt.
#[test]
fn a_second_capture_leaves_the_interrupt_requested() {
    let mut mcu = with_all_clocks(stm32c031::device());
    capture(&mut mcu, TIM16, 0b0010, CC1IE);
    let edges = mcu.nets().wave(signal(&mcu, "RCC_LSE")).edges_to(Level::High).unwrap();
    let second = edges.nth_after(mcu.now(), 2).unwrap();
    let second = mcu.chip.clock().edge_at_or_after(second);
    for cycle in second - 1..second + 3 {
        mcu.advance_to(mcu.time_of_cycle(cycle)).unwrap();
        let overcaptured = read(&mut mcu, TIM16 + reg::SR) & ccof(1) != 0;
        assert_eq!(overcaptured, cycle >= second);
        assert_eq!(mcu.chip.io.interrupts(cycle).low() >> 21 & 1, 1, "{cycle} of {second}");
    }
}

const RTC: u32 = 0x4000_2800;

/// TIM16's TI1 reads the RTC's wakeup timer: an edge as WUTF rises, and none
/// while WUTF stays set. WUTIE need not be set.
///
/// RM0444 rev 6 section 5.2.16: TI1SEL selects the "RTC wake-up interrupt
/// signal", which "requires to enable the RTC interrupt". A revision B
/// STM32G071 on a NUCLEO-G071RB captured each rise of WUTF with WUTIE clear
/// and EXTI's line 19 masked, and once only while WUTF stayed set (ENG-1147,
/// 2026-12-24).
#[test]
fn tim16_captures_the_rise_of_the_rtcs_wakeup_flag() {
    let mut mcu = chip(stm32g071::device());
    or(&mut mcu, 0x4000_7000, 1 << 8); // PWR_CR1's DBP
    or(&mut mcu, 0x4002_103C, 1 << 10); // RCC_APBENR1's RTCAPBEN
    or(&mut mcu, RCC_CSR2, 1); // LSION
    write(&mut mcu, RCC_CSR1, 0b10 << 8 | 1 << 15); // RTCCLK from the LSI
    wait(&mut mcu, Time::from_ms(1));
    write(&mut mcu, RTC + 0x24, 0xCA); // RTC_WPR
    write(&mut mcu, RTC + 0x24, 0x53);
    write(&mut mcu, RTC + 0x14, 3); // RTC_WUTR
    capture(&mut mcu, TIM16, 0b0011, 0);
    // WUTE, counting RTCCLK / 16: WUTF every 4 cycles of 2 kHz, 2 ms.
    write(&mut mcu, RTC + 0x18, 1 << 10);
    let mut captures = Vec::new();
    // Half a millisecond after each WUTF.
    for wait_for in [Time::from_us(2500), Time::from_ms(2), Time::from_ms(2)] {
        wait(&mut mcu, wait_for);
        assert_eq!(read(&mut mcu, TIM16 + reg::SR) & CC1IF, CC1IF, "a capture");
        captures.push(read(&mut mcu, TIM16 + reg::CCR1));
        write(&mut mcu, RTC + 0x5C, 1 << 2); // RTC_SCR's CWUTF
    }
    let periods: Vec<u32> = captures.windows(2).map(|w| w[1].wrapping_sub(w[0]) & 0xFFFF).collect();
    assert_eq!(periods, [32_000; 2], "{captures:?}");
    // The next WUTF, which stays set.
    wait(&mut mcu, Time::from_ms(2));
    read(&mut mcu, TIM16 + reg::CCR1);
    wait(&mut mcu, Time::from_ms(10));
    assert_eq!(read(&mut mcu, TIM16 + reg::SR) & CC1IF, 0);
}
