//! The timer T0 of a timer group, and the measurement of the RTC's clocks. TRM
//! 1.4 chapter 11.

use microsim_core::sim::Time;
use microsim_esp::esp32c3::Standalone;

use crate::chip::{Bus, assert_refuses, chip, idle, iram, pll_set, wait};

const TIMG0: u32 = 0x6001_F000;
const TIMG1: u32 = 0x6002_0000;
const T0CONFIG: u32 = 0x00;
const T0LO: u32 = 0x04;
const T0HI: u32 = 0x08;
const T0UPDATE: u32 = 0x0C;
const T0ALARMLO: u32 = 0x10;
const T0ALARMHI: u32 = 0x14;
const T0LOADLO: u32 = 0x18;
const T0LOADHI: u32 = 0x1C;
const T0LOAD: u32 = 0x20;
const RTCCALICFG: u32 = 0x68;
const RTCCALICFG1: u32 = 0x6C;
const INT_ENA: u32 = 0x70;
const INT_RAW: u32 = 0x74;
const INT_ST: u32 = 0x78;
const INT_CLR: u32 = 0x7C;
const RTCCALICFG2: u32 = 0x80;
const REGCLK: u32 = 0xFC;

const USE_XTAL: u32 = 1 << 9;
const ALARM_EN: u32 = 1 << 10;
const DIVCNT_RST: u32 = 1 << 12;
const INCREASE: u32 = 1 << 30;
const EN: u32 = 1 << 31;

/// A timer that counts up in microseconds.
const MICROSECONDS: u32 = EN | INCREASE | USE_XTAL | 40 << 13;

/// The count, by section 11.3.1.
fn count(mcu: &mut Standalone, group: u32) -> u64 {
    mcu.set(group + T0UPDATE, 1);
    while mcu.get(group + T0UPDATE) != 0 {
        mcu.run(1).unwrap();
    }
    let [low, high] = [T0LO, T0HI].map(|offset| mcu.get(group + offset));
    u64::from(high) << 32 | u64::from(low)
}

fn load(mcu: &mut Standalone, group: u32, count: u64) {
    mcu.set(group + T0LOADLO, count as u32);
    mcu.set(group + T0LOADHI, (count >> 32) as u32);
    mcu.set(group + T0LOAD, 1);
}

fn alarm(mcu: &mut Standalone, group: u32, count: u64) {
    mcu.set(group + T0ALARMLO, count as u32);
    mcu.set(group + T0ALARMHI, (count >> 32) as u32);
}

#[track_caller]
fn assert_near(value: u64, expected: u64) {
    assert!(value.abs_diff(expected) <= 1, "{value}, not {expected}");
}

/// Section 11.2.1: the clock is APB_CLK or XTAL_CLK, and the prescaler divides
/// by 2 to 65536, with 0 as 65536 and 1 as 2. APB_CLK is 20 MHz after a reset.
#[test]
fn the_prescaler_divides_the_clock_selected() {
    for (select, divider, per_ms) in
        [(USE_XTAL, 40, 1000), (0, 40, 500), (0, 2, 10_000), (0, 1, 10_000), (USE_XTAL, 1000, 40)]
    {
        for group in [TIMG0, TIMG1] {
            let mut mcu = idle();
            mcu.set(group + T0CONFIG, EN | INCREASE | select | divider << 13);
            wait(&mut mcu, Time::from_ms(1));
            let count = count(&mut mcu, group);
            assert!((per_ms..=per_ms + 4).contains(&count), "{count}, not {per_ms}");
        }
    }
    let mut mcu = idle();
    mcu.set(TIMG0 + T0CONFIG, EN | INCREASE | USE_XTAL);
    wait(&mut mcu, Time::from_ms(100));
    assert_eq!(count(&mut mcu, TIMG0), 4_000_000 / 65536);
}

/// Table 6.2-4: APB_CLK is 80 MHz with the PLL as the CPU's clock, and follows
/// the CPU's otherwise.
#[test]
fn the_timer_follows_apb_clk() {
    let mut mcu = idle();
    pll_set(&mut mcu, 480);
    mcu.set(TIMG0 + T0CONFIG, EN | INCREASE | 80 << 13);
    wait(&mut mcu, Time::from_ms(1));
    assert_near(count(&mut mcu, TIMG0), 250);
    mcu.set(0x600C_0058, 1 << 10);
    wait(&mut mcu, Time::from_ms(1));
    assert_near(count(&mut mcu, TIMG0), 1250);
    mcu.set(0x600C_0008, 1 << 3 | 1 << 2 | 1);
    wait(&mut mcu, Time::from_ms(1));
    assert_near(count(&mut mcu, TIMG0), 2250);
}

/// "Meanwhile, the timer must be disabled ... Otherwise, the result can be
/// unpredictable" (section 11.2.1).
#[test]
fn the_divider_cannot_change_while_the_timer_runs() {
    let mut mcu = idle();
    mcu.set(TIMG0 + T0CONFIG, MICROSECONDS);
    let other = MICROSECONDS & !(0xFFFF << 13) | 80 << 13;
    assert_refuses(mcu.try_set(TIMG0 + T0CONFIG, other), "another divider");
    let mut mcu = idle();
    mcu.set(TIMG0 + T0CONFIG, MICROSECONDS);
    let reset = mcu.try_set(TIMG0 + T0CONFIG, MICROSECONDS | DIVCNT_RST);
    assert_refuses(reset, "another divider");
}

/// Section 11.2.2: "when disabled, the time-base counter is essentially
/// frozen", and a change of the direction has it "change direction instantly".
#[test]
fn the_timer_counts_up_and_down_and_stands_still() {
    let mut mcu = idle();
    load(&mut mcu, TIMG0, 1 << 40);
    mcu.set(TIMG0 + T0CONFIG, MICROSECONDS);
    wait(&mut mcu, Time::from_ms(1));
    assert_near(count(&mut mcu, TIMG0), (1 << 40) + 1000);
    mcu.set(TIMG0 + T0CONFIG, MICROSECONDS & !INCREASE);
    wait(&mut mcu, Time::from_ms(3));
    assert_near(count(&mut mcu, TIMG0), (1 << 40) - 2000);
    mcu.set(TIMG0 + T0CONFIG, MICROSECONDS & !EN);
    wait(&mut mcu, Time::from_ms(3));
    assert_near(count(&mut mcu, TIMG0), (1 << 40) - 2000);
}

/// The timer has 54 bits, and goes on from 0 after its maximum.
#[test]
fn the_timer_overflows_after_54_bits() {
    let mut mcu = idle();
    load(&mut mcu, TIMG0, u64::MAX);
    assert_eq!(count(&mut mcu, TIMG0), (1 << 54) - 1);
    mcu.set(TIMG0 + T0CONFIG, MICROSECONDS);
    wait(&mut mcu, Time::from_us(10));
    assert_near(count(&mut mcu, TIMG0), 9);
}

/// Section 11.2.2: the count is latched by TIMG_T0UPDATE_REG, and the registers
/// "remain unchanged" until it is written again.
#[test]
fn the_count_is_read_as_it_was_latched() {
    let mut mcu = idle();
    mcu.set(TIMG0 + T0CONFIG, MICROSECONDS);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.get(TIMG0 + T0LO), 0);
    mcu.set(TIMG0 + T0UPDATE, 0);
    assert_eq!(mcu.get(TIMG0 + T0UPDATE), 1 << 31);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.get(TIMG0 + T0UPDATE), 0);
    assert_near(mcu.get(TIMG0 + T0LO).into(), 1000);
}

/// Section 11.2.3, scenarios 2 and 6 of tables 11.2-1 and 11.2-2: an alarm
/// comes as the timer gets there, and "the TIMG_T0_ALARM_EN field is
/// automatically cleared".
#[test]
fn an_alarm_comes_once() {
    for (direction, at) in [(INCREASE, 10_100), (0, 9_900)] {
        let mut mcu = idle();
        load(&mut mcu, TIMG0, 10_000);
        alarm(&mut mcu, TIMG0, at);
        let conf = MICROSECONDS & !INCREASE | direction;
        mcu.set(TIMG0 + T0CONFIG, conf | ALARM_EN);
        wait(&mut mcu, Time::from_us(99));
        assert_eq!(mcu.get(TIMG0 + INT_RAW), 0);
        wait(&mut mcu, Time::from_us(2));
        assert_eq!(mcu.get(TIMG0 + INT_RAW), 1);
        assert_eq!(mcu.get(TIMG0 + T0CONFIG), conf);
        mcu.set(TIMG0 + INT_CLR, 1);
        wait(&mut mcu, Time::from_ms(1));
        assert_eq!(mcu.get(TIMG0 + INT_RAW), 0);
        // "The timer's value will continue to increment or decrement past the
        // alarm value" (section 11.2.4).
        let expected = if direction == 0 { 10_000 - 1101 } else { 10_000 + 1101 };
        assert_near(count(&mut mcu, TIMG0), expected);
    }
}

/// Scenarios 1, 3 and 4 of table 11.2-1, and 5, 7 and 8 of table 11.2-2.
#[test]
fn an_alarm_that_is_enabled_too_late_comes_at_once() {
    const HALF: u64 = 1 << 53;
    let cases = [
        (INCREASE, 0, HALF + 1, true),
        (INCREASE, 1000, 1000, true),
        (INCREASE, HALF, 1, true),
        (INCREASE, HALF, 0, false),
        (INCREASE, 0, HALF, false),
        (0, HALF + 1, 0, true),
        (0, 1000, 1000, true),
        (0, 1, HALF, true),
        (0, 0, HALF, false),
        (0, HALF, 0, false),
    ];
    for (direction, value, at, is_alarm) in cases {
        let mut mcu = idle();
        load(&mut mcu, TIMG0, value);
        alarm(&mut mcu, TIMG0, at);
        mcu.set(TIMG0 + T0CONFIG, MICROSECONDS & !INCREASE | direction | ALARM_EN);
        assert_eq!(mcu.get(TIMG0 + INT_RAW), is_alarm.into(), "{value} {at}");
    }
}

/// Section 11.2.4: "to enable auto-reload at alarm, the TIMG_T0_AUTORELOAD
/// field should be set". The firmware enables each alarm again.
#[test]
fn a_timer_that_reloads_has_periodic_alarms() {
    let mut mcu = chip(iram!(
        "
        # Toggle GPIO0 at each alarm, every 100 us.
        lui s0, 0x6001F
        lui s1, 0x60004
        li s2, 1
        sw s2, 0x24(s1)
        li a0, 100
        sw a0, 0x10(s0)
        # Every bit but DIVCNT_RST and the divider of 40.
        li a0, 0xE0050600
        sw a0, 0(s0)
        1:
        lw a1, 0x74(s0)
        beqz a1, 1b
        sw a1, 0x7C(s0)
        lw a2, 4(s1)
        xori a2, a2, 1
        sw a2, 4(s1)
        sw a0, 0(s0)
        j 1b
        "
    ));
    let pad = mcu.pad("GPIO0").unwrap();
    wait(&mut mcu, Time::from_ms(10));
    let edges: Vec<_> = mcu.nets().history(pad).iter().map(|&(time, _)| time).collect();
    assert!(edges.len() > 90, "{}", edges.len());
    // The firmware sees an alarm within its loop of less than a microsecond.
    let [first, last] = [edges[2], edges[edges.len() - 1]];
    let period = (last - first).as_ps() / (edges.len() as u64 - 3);
    assert!(period.abs_diff(100_000_000) < 20_000, "{period}");
}

/// Section 11.2.6, and the sources 32 and 34 of table 8.3-1.
#[test]
fn the_timers_have_an_interrupt_each() {
    for (group, bit) in [(TIMG0, 0), (TIMG1, 2)] {
        let mut mcu = chip(iram!(
            "
            # The sources' status, in a0 and a1.
            lui s0, 0x600C2
            1:
            lw a0, 0xF8(s0)
            lw a1, 0xFC(s0)
            j 1b
            "
        ));
        mcu.set(group + T0CONFIG, MICROSECONDS | ALARM_EN);
        assert_eq!((mcu.get(group + INT_RAW), mcu.get(group + INT_ST)), (1, 0));
        mcu.set(group + INT_ENA, 1);
        mcu.run(30).unwrap();
        assert_eq!((mcu.get(group + INT_ST), mcu.cpu.x(11)), (1, 1 << bit));
        mcu.set(group + INT_CLR, 1);
        mcu.run(30).unwrap();
        assert_eq!((mcu.get(group + INT_ST), mcu.cpu.x(11)), (0, 0));
    }
}

/// TIMG_TIMER_CLK_IS_ACTIVE (section 11.2.1).
#[test]
fn the_timer_stands_still_without_its_clock() {
    let mut mcu = idle();
    mcu.set(TIMG0 + T0CONFIG, MICROSECONDS);
    wait(&mut mcu, Time::from_us(100));
    mcu.set(TIMG0 + REGCLK, 1 << 29);
    wait(&mut mcu, Time::from_us(100));
    mcu.set(TIMG0 + REGCLK, 3 << 29);
    assert_near(count(&mut mcu, TIMG0), 100);
}

#[test]
fn the_clock_of_a_group_whose_timer_runs_cannot_stop() {
    const PERIP_CLK_EN0: u32 = 0x600C_0010;
    let mut mcu = idle();
    let enables = mcu.get(PERIP_CLK_EN0);
    mcu.set(PERIP_CLK_EN0, enables & !(1 << 15));
    mcu.set(PERIP_CLK_EN0, enables);
    mcu.set(TIMG1 + T0CONFIG, MICROSECONDS);
    mcu.set(PERIP_CLK_EN0, enables & !(1 << 15));
    assert!(mcu.run(1).unwrap_err().to_string().contains("turned off while its timer"));
}

/// esp-hal 1.2.2 turns off the watchdog of TIMG1 as it starts, after the clock
/// of the group, and goes on. On an ESP32-C3 of revision 0.4 the write does
/// nothing, and a read gives what the register has.
#[test]
fn a_write_to_a_group_without_its_clock_does_nothing() {
    const PERIP_CLK_EN0: u32 = 0x600C_0010;
    const WDTWPROTECT: u32 = TIMG1 + 0x64;
    let mut mcu = idle();
    let enables = mcu.get(PERIP_CLK_EN0);
    let key = mcu.get(WDTWPROTECT);
    mcu.set(PERIP_CLK_EN0, enables & !(1 << 15));
    mcu.set(WDTWPROTECT, 0);
    assert_eq!(mcu.get(WDTWPROTECT), key);
    mcu.set(PERIP_CLK_EN0, enables);
    assert_eq!(mcu.get(WDTWPROTECT), key);
}

/// Section 11.3.4: one-shot, over RC_SLOW_CLK of 136 kHz.
#[test]
fn the_slow_clock_is_measured_in_cycles_of_the_crystal() {
    let mut mcu = idle();
    let conf = 100 << 16;
    mcu.set(TIMG0 + RTCCALICFG, conf);
    mcu.set(TIMG0 + RTCCALICFG, conf | 1 << 31);
    wait(&mut mcu, Time::from_us(700));
    assert_eq!(mcu.get(TIMG0 + RTCCALICFG) >> 15 & 1, 0);
    wait(&mut mcu, Time::from_us(50));
    assert_eq!(mcu.get(TIMG0 + RTCCALICFG) >> 15 & 1, 1);
    // f_rtc = C0 * f_XTAL / C1.
    let value = mcu.get(TIMG0 + RTCCALICFG1) >> 7;
    assert_near(value.into(), 100 * 40_000_000 / 136_000);
    assert_eq!(mcu.get(TIMG0 + RTCCALICFG2) & 1, 0);
    // Another one clears TIMG_RTC_CALI_RDY.
    mcu.set(TIMG0 + RTCCALICFG, conf);
    mcu.set(TIMG0 + RTCCALICFG, conf | 1 << 31);
    assert_eq!(mcu.get(TIMG0 + RTCCALICFG) >> 15 & 1, 0);
}

/// Section 11.3.4. The calculation is periodic after a reset (register 11.18),
/// over one cycle of RC_FAST_DIV_CLK, 17.5 MHz / 256 (section 6.2.3). ESP-IDF's
/// `rtc_time.c` has it on by default too.
#[test]
fn the_calculation_is_periodic_after_a_reset() {
    let mut mcu = idle();
    assert_eq!(mcu.get(TIMG0 + RTCCALICFG1), 0);
    wait(&mut mcu, Time::from_us(150));
    let value = mcu.get(TIMG0 + RTCCALICFG1);
    assert_eq!(value & 1, 1);
    // RTC_CNTL_FOSC_DIV_SEL is 3 after a reset, which divides by 4.
    assert_near((value >> 7).into(), 40_000_000 * 256 * 4 / 17_500_000);
}

/// TIMG_RTC_CALI_TIMEOUT: "if the timer's value exceeds this threshold, a
/// timeout is triggered" (register 11.20). XTAL32K_CLK does not run.
#[test]
fn a_clock_that_does_not_run_is_a_timeout() {
    let mut mcu = idle();
    mcu.set(TIMG0 + RTCCALICFG2, 4000 << 7);
    mcu.set(TIMG0 + RTCCALICFG, 10 << 16 | 2 << 13);
    mcu.set(TIMG0 + RTCCALICFG, 10 << 16 | 2 << 13 | 1 << 31);
    wait(&mut mcu, Time::from_us(99));
    assert_eq!(mcu.get(TIMG0 + RTCCALICFG2) & 1, 0);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(mcu.get(TIMG0 + RTCCALICFG2) & 1, 1);
    assert_eq!(mcu.get(TIMG0 + RTCCALICFG) >> 15 & 1, 0);
}

/// ESP-IDF sets one of its bits as a bit field, which reads it first. Were it
/// anything but 0, that would clear the other interrupt.
#[test]
fn the_register_that_clears_interrupts_reads_as_zero() {
    let mut mcu = idle();
    mcu.set(TIMG0 + INT_CLR, 3);
    assert_eq!(mcu.get(TIMG0 + INT_CLR), 0);
}
