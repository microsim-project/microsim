//! The system timer. TRM 1.4 chapter 10.

use microsim_core::sim::Time;
use microsim_esp::esp32c3::Standalone;

use crate::chip::{Bus, assert_refuses, chip, idle, iram, pll_set, wait};

const SYSTIMER: u32 = 0x6002_3000;
const CONF: u32 = SYSTIMER;
const INT_ENA: u32 = SYSTIMER + 0x64;
const INT_RAW: u32 = SYSTIMER + 0x68;
const INT_CLR: u32 = SYSTIMER + 0x6C;
const INT_ST: u32 = SYSTIMER + 0x70;

const SYSTEM: u32 = 0x600C_0000;
const PERIP_CLK_EN0: u32 = SYSTEM + 0x10;
const PERIP_RST_EN0: u32 = SYSTEM + 0x18;
const SYSTIMER_BIT: u32 = 1 << 29;

const CONF_RESET: u32 = 0x4600_0000;
const UNIT1_WORK_EN: u32 = 1 << 29;
const PERIOD_MODE: u32 = 1 << 30;
const UNIT1_SEL: u32 = 1 << 31;

const fn target_work_en(n: u32) -> u32 {
    1 << (24 - n)
}

/// The count of a unit, by section 10.5.1.
fn count(mcu: &mut Standalone, unit: u32) -> u64 {
    mcu.set(SYSTIMER + 0x04 + 4 * unit, 1 << 30);
    while mcu.get(SYSTIMER + 0x04 + 4 * unit) >> 29 & 1 == 0 {
        mcu.run(1).unwrap();
    }
    let [high, low] = [0x40, 0x44].map(|offset| mcu.get(SYSTIMER + offset + 8 * unit));
    u64::from(high) << 32 | u64::from(low)
}

/// Load a count into a unit.
fn load(mcu: &mut Standalone, unit: u32, count: u64) {
    mcu.set(SYSTIMER + 0x0C + 8 * unit, (count >> 32) as u32);
    mcu.set(SYSTIMER + 0x10 + 8 * unit, count as u32);
    mcu.set(SYSTIMER + 0x5C + 4 * unit, 1);
}

/// Set the target of a comparator, and start it with `conf`.
fn target(mcu: &mut Standalone, n: u32, count: u64, conf: u32) {
    mcu.set(SYSTIMER + 0x34 + 4 * n, conf);
    mcu.set(SYSTIMER + 0x1C + 8 * n, (count >> 32) as u32);
    mcu.set(SYSTIMER + 0x20 + 8 * n, count as u32);
    mcu.set(SYSTIMER + 0x50 + 4 * n, 1);
    let working = mcu.get(CONF);
    mcu.set(CONF, working | target_work_en(n));
}

/// Section 10.3: "The average clock frequency is fXTAL_CLK/2.5, which is 16
/// MHz".
#[test]
fn unit_0_counts_at_16_mhz_after_a_reset() {
    let mut mcu = idle();
    mcu.advance_to(Time::from_ms(1)).unwrap();
    let first = count(&mut mcu, 0);
    assert!((16_000..=16_004).contains(&first), "{first}");
    wait(&mut mcu, Time::from_ms(1));
    assert!((16_000..=16_004).contains(&(count(&mut mcu, 0) - first)));
    // UNIT1 does not work.
    assert_eq!(count(&mut mcu, 1), 0);
}

/// "Use 40 MHz XTAL_CLK as the clock source of CNT_CLK" (section 10.2).
#[test]
fn the_count_does_not_depend_on_the_clock_of_the_cpu() {
    let mut mcu = idle();
    pll_set(&mut mcu, 480);
    mcu.set(SYSTEM + 0x08, 1 << 3 | 1 << 2 | 1);
    mcu.set(SYSTEM + 0x58, 1 << 10);
    let first = count(&mut mcu, 0);
    wait(&mut mcu, Time::from_ms(1));
    assert!((16_000..=16_004).contains(&(count(&mut mcu, 0) - first)));
}

/// Section 10.4.1: VALUE_VALID "is asserted" when the count is logged, and
/// "before the next update event" the value does not change.
#[test]
fn an_update_logs_the_count() {
    let mut mcu = idle();
    assert_eq!(mcu.get(SYSTIMER + 0x04), 0);
    let first = count(&mut mcu, 0) as u32;
    wait(&mut mcu, Time::from_us(10));
    assert_eq!(mcu.get(SYSTIMER + 0x44), first);
    mcu.set(SYSTIMER + 0x04, 1 << 30);
    assert_eq!(mcu.get(SYSTIMER + 0x04), 0);
    assert_eq!(mcu.get(SYSTIMER + 0x44), first);
    // An ESP32-C3 of revision 0.4 took 130 to 260 ns.
    wait(&mut mcu, Time::from_ns(100));
    assert_eq!(mcu.get(SYSTIMER + 0x04), 0);
    wait(&mut mcu, Time::from_ns(150));
    assert_eq!(mcu.get(SYSTIMER + 0x04), 1 << 29);
    assert!(mcu.get(SYSTIMER + 0x44) > first);
}

/// "If UNITn is at work, the counter will continue to count up from the new
/// reloaded value" (section 10.4.1), and it overflows after 52 bits.
#[test]
fn a_counter_goes_on_from_the_value_loaded() {
    let mut mcu = idle();
    load(&mut mcu, 0, 0x1_2345_0000_0000);
    wait(&mut mcu, Time::from_us(1));
    assert!((0x1_2345_0000_0010..0x1_2345_0000_0014).contains(&count(&mut mcu, 0)));
    load(&mut mcu, 0, (1 << 52) - 1);
    wait(&mut mcu, Time::from_us(1));
    assert!((15..19).contains(&count(&mut mcu, 0)));
}

/// Table 10.4-1.
#[test]
fn a_counter_that_is_not_at_work_keeps_its_count() {
    let mut mcu = idle();
    load(&mut mcu, 1, 100);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(count(&mut mcu, 1), 100);
    mcu.set(CONF, CONF_RESET | UNIT1_WORK_EN);
    wait(&mut mcu, Time::from_us(1));
    mcu.set(CONF, CONF_RESET);
    let stopped = count(&mut mcu, 1);
    assert!((116..120).contains(&stopped), "{stopped}");
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(count(&mut mcu, 1), stopped);
}

/// Section 10.4.2: "only one alarm interrupt is generated in target mode".
#[test]
fn a_target_is_one_alarm() {
    let mut mcu = idle();
    target(&mut mcu, 1, 1600, 0);
    mcu.advance_to(Time::from_ns(99_900)).unwrap();
    assert_eq!(mcu.get(INT_RAW), 0);
    mcu.advance_to(Time::from_ns(100_100)).unwrap();
    assert_eq!(mcu.get(INT_RAW), 1 << 1);
    mcu.set(INT_CLR, 1 << 1);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.get(INT_RAW), 0);
}

/// Table 10.4-2: a target that the count has passed by less than 2^51 - 1 is an
/// alarm at once, and one that it has passed by more comes after the overflow.
#[test]
fn a_target_that_is_over_is_an_alarm_at_once() {
    let mut mcu = idle();
    load(&mut mcu, 0, 1 << 51);
    target(&mut mcu, 0, (1 << 51) - 1000, 0);
    assert_eq!(mcu.get(INT_RAW), 1);
    mcu.set(INT_CLR, 1);
    load(&mut mcu, 0, (1 << 52) - 160);
    target(&mut mcu, 0, 160, 0);
    assert_eq!(mcu.get(INT_RAW), 0);
    wait(&mut mcu, Time::from_us(19));
    assert_eq!(mcu.get(INT_RAW), 0);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(mcu.get(INT_RAW), 1);
}

/// Section 10.4.2: alarms come at "start value + n*alarm period".
#[test]
fn a_period_is_an_alarm_again_and_again() {
    let mut mcu = idle();
    mcu.set(CONF, CONF_RESET | UNIT1_WORK_EN);
    target(&mut mcu, 2, 0, UNIT1_SEL | 160);
    assert_eq!(mcu.get(INT_RAW), 1 << 2);
    mcu.set(INT_CLR, 1 << 2);
    mcu.set(SYSTIMER + 0x3C, UNIT1_SEL | PERIOD_MODE | 160);
    let start = mcu.sim.now();
    for n in 1..=5 {
        mcu.advance_to(start + Time::from_ns(10_000 * n - 200)).unwrap();
        assert_eq!(mcu.get(INT_RAW), 0);
        mcu.advance_to(start + Time::from_ns(10_000 * n + 200)).unwrap();
        assert_eq!(mcu.get(INT_RAW), 1 << 2);
        mcu.set(INT_CLR, 1 << 2);
    }
    mcu.set(CONF, CONF_RESET | UNIT1_WORK_EN);
    wait(&mut mcu, Time::from_us(50));
    assert_eq!(mcu.get(INT_RAW), 0);
}

/// Table 10.4-3: a target and a period take effect with COMPn_LOAD.
#[test]
fn a_target_waits_for_its_synchronisation() {
    let mut mcu = idle();
    target(&mut mcu, 0, 1600, 0);
    mcu.set(SYSTIMER + 0x20, 3200);
    mcu.advance_to(Time::from_us(101)).unwrap();
    assert_eq!(mcu.get(INT_RAW), 1);
    mcu.set(INT_CLR, 1);
    mcu.set(SYSTIMER + 0x50, 1);
    mcu.advance_to(Time::from_us(199)).unwrap();
    assert_eq!(mcu.get(INT_RAW), 0);
    mcu.advance_to(Time::from_us(201)).unwrap();
    assert_eq!(mcu.get(INT_RAW), 1);
}

#[test]
fn a_period_of_zero_is_refused() {
    let mut mcu = idle();
    mcu.set(SYSTIMER + 0x34, PERIOD_MODE);
    assert_refuses(mcu.try_set(CONF, CONF_RESET | target_work_en(0)), "a period of 0");
}

/// Section 10.4.4, and the sources 37 to 39 of table 8.3-1.
#[test]
fn each_comparator_has_an_interrupt() {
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
    mcu.set(INT_ENA, 7);
    for n in 0..3 {
        target(&mut mcu, n, 0, 0);
        mcu.run(30).unwrap();
        assert_eq!(mcu.get(INT_ST), 1 << n);
        assert_eq!(mcu.cpu.x(11), 1 << (5 + n));
        mcu.set(INT_CLR, 1 << n);
        mcu.run(30).unwrap();
        assert_eq!((mcu.get(INT_ST), mcu.cpu.x(11)), (0, 0));
    }
}

/// Section 10.3: SYSTEM_SYSTIMER_CLK_EN enables APB_CLK to the timer, and the
/// counters run from XTAL_CLK.
#[test]
fn the_registers_need_the_clock_and_the_counters_do_not() {
    let mut mcu = idle();
    let enables = mcu.get(PERIP_CLK_EN0);
    mcu.set(PERIP_CLK_EN0, enables & !SYSTIMER_BIT);
    assert_refuses(mcu.try_get(CONF), "clock is off");
    mcu.advance_to(Time::from_ms(1)).unwrap();
    mcu.set(PERIP_CLK_EN0, enables);
    assert!(count(&mut mcu, 0) >= 16_000);
}

/// Section 10.3: "if the timer is reset, its registers will be restored to
/// their default values".
#[test]
fn a_reset_of_the_timer_alone_starts_it_again() {
    let mut mcu = idle();
    target(&mut mcu, 0, 0, 0);
    mcu.advance_to(Time::from_ms(1)).unwrap();
    mcu.set(PERIP_RST_EN0, SYSTIMER_BIT);
    assert_refuses(mcu.try_get(CONF), "held in reset");
    mcu.advance_to(Time::from_ms(2)).unwrap();
    mcu.set(PERIP_RST_EN0, 0);
    assert_eq!((mcu.get(CONF), mcu.get(INT_RAW)), (CONF_RESET, 0));
    assert!(count(&mut mcu, 0) < 4);
}

/// ESP-IDF sets one of its bits with a read before the write. Were it anything
/// but 0, that would clear the other interrupts.
#[test]
fn the_register_that_clears_interrupts_reads_as_zero() {
    let mut mcu = idle();
    mcu.set(INT_CLR, 7);
    assert_eq!(mcu.get(INT_CLR), 0);
}
