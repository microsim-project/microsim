//! The watchdogs of the timer groups and of the RTC, and the super watchdog.
//! TRM 1.4 chapter 12.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_esp::esp32c3::Standalone;

use crate::chip::{Bus, assert_refuses, bench, chip, idle, iram, level, wait};

const TIMG0: u32 = 0x6001_F000;
const TIMG1: u32 = 0x6002_0000;
const WDTCONFIG0: u32 = 0x48;
const WDTCONFIG1: u32 = 0x4C;
const WDTCONFIG2: u32 = 0x50;
const WDTFEED: u32 = 0x60;
const WDTWPROTECT: u32 = 0x64;
const INT_RAW: u32 = 0x74;
const INT_CLR: u32 = 0x7C;

const RTC_CNTL: u32 = 0x6000_8000;
const RESET_STATE: u32 = RTC_CNTL + 0x38;
const RTC_INT_RAW: u32 = RTC_CNTL + 0x44;
const RTC_INT_CLR: u32 = RTC_CNTL + 0x4C;
const STORE0: u32 = RTC_CNTL + 0x50;
const RTC_WDTCONFIG0: u32 = RTC_CNTL + 0x90;
const RTC_WDTFEED: u32 = RTC_CNTL + 0xA4;
const RTC_WDTWPROTECT: u32 = RTC_CNTL + 0xA8;
const SWD_CONF: u32 = RTC_CNTL + 0xAC;
const SWD_WPROTECT: u32 = RTC_CNTL + 0xB0;
const GPIO_OUT: u32 = 0x6000_4004;

const KEY: u32 = 0x50D8_3AA1;
const SWD_KEY: u32 = 0x8F1D_312A;
const EN: u32 = 1 << 31;
const UPDATE: u32 = 1 << 22;
const PROCPU_RESET_EN: u32 = 1 << 13;
const RTC_PROCPU_RESET_EN: u32 = 1 << 11;

/// What the end of a stage does (section 12.2.2.2).
const OFF: u32 = 0;
const INTERRUPT: u32 = 1;
const CPU: u32 = 2;
const CORE: u32 = 3;
const SYSTEM: u32 = 4;

/// RTC_CNTL_RESET_CAUSE_PROCPU.
fn cause(mcu: &mut Standalone) -> u32 {
    mcu.get(RESET_STATE) & 0x3F
}

/// A chip whose watchdogs are all off.
fn quiet() -> Standalone {
    quieten(idle())
}

/// Turn the watchdogs of a chip off.
fn quieten(mut mcu: Standalone) -> Standalone {
    mcu.run(8).unwrap();
    mcu.set(TIMG0 + WDTCONFIG0, UPDATE);
    mcu.set(RTC_WDTWPROTECT, KEY);
    mcu.set(RTC_WDTCONFIG0, 0);
    mcu.set(SWD_WPROTECT, SWD_KEY);
    mcu.set(SWD_CONF, 1 << 30);
    mcu
}

/// Start the watchdog of `group` with a clock of 1 MHz.
fn start(mcu: &mut Standalone, group: u32, stages: [(u32, u32); 4]) {
    mcu.set(group + WDTCONFIG1, 20 << 16);
    mcu.set(group + WDTFEED, 1);
    let mut conf = PROCPU_RESET_EN | UPDATE | EN;
    for (stage, (action, hold)) in stages.into_iter().enumerate() {
        conf |= action << (29 - 2 * stage);
        mcu.set(group + WDTCONFIG2 + 4 * stage as u32, hold);
    }
    mcu.set(group + WDTCONFIG0, conf);
}

/// Start the watchdog of the RTC.
fn rtc_start(mcu: &mut Standalone, stages: [(u32, u32); 4]) {
    mcu.set(RTC_WDTFEED, 1 << 31);
    let mut conf = RTC_PROCPU_RESET_EN | EN;
    for (stage, (action, hold)) in stages.into_iter().enumerate() {
        conf |= action << (28 - 3 * stage);
        mcu.set(RTC_WDTCONFIG0 + 4 + 4 * stage as u32, hold);
    }
    mcu.set(RTC_WDTCONFIG0, conf);
}

/// Whether the interrupt with `bit` has come since the last look.
fn came(mcu: &mut Standalone, [raw, clear]: [u32; 2], bit: u32) -> bool {
    let came = mcu.get(raw) & bit != 0;
    mcu.set(clear, bit);
    came
}

/// Section 12.2.2.1: "the current counter value is reset to zero and the next
/// stage will become active", and section 12.2.2.2: "in a loop (i.e. from stage
/// 0 to 3, then back to stage 0)".
#[test]
fn the_stages_follow_each_other_in_a_loop() {
    for group in [TIMG0, TIMG1] {
        let mut mcu = quiet();
        start(&mut mcu, group, [(INTERRUPT, 100), (OFF, 200), (INTERRUPT, 300), (INTERRUPT, 400)]);
        let begin = mcu.sim.now();
        for at in [100, 600, 1000, 1100, 1600, 2000] {
            mcu.advance_to(begin + Time::from_us(at - 2)).unwrap();
            assert!(!came(&mut mcu, [group + INT_RAW, group + INT_CLR], 2), "{at}");
            mcu.advance_to(begin + Time::from_us(at + 2)).unwrap();
            assert!(came(&mut mcu, [group + INT_RAW, group + INT_CLR], 2), "{at}");
        }
        assert_eq!(cause(&mut mcu), 1);
    }
}

/// "If a watchdog timer is fed by software, the timer will return to stage 0
/// and reset its counter value to zero" (section 12.2.2.1).
#[test]
fn a_watchdog_that_is_fed_starts_again() {
    let mut mcu = quiet();
    start(&mut mcu, TIMG0, [(INTERRUPT, 100), (CORE, 100), (OFF, 1), (OFF, 1)]);
    for _ in 0..10 {
        wait(&mut mcu, Time::from_us(150));
        assert!(came(&mut mcu, [TIMG0 + INT_RAW, TIMG0 + INT_CLR], 2));
        mcu.set(TIMG0 + WDTFEED, 1);
    }
    assert_eq!(cause(&mut mcu), 1);
    wait(&mut mcu, Time::from_us(210));
    assert_eq!(cause(&mut mcu), 0x07);
}

/// The codes 0x07, 0x08, 0x0B and 0x11 of table 6.1-1. A reset of the CPU
/// leaves the peripherals alone, and a core reset does not.
#[test]
fn the_watchdogs_of_the_timer_groups_reset_the_cpu_or_the_core() {
    let cases = [(TIMG0, CPU, 0x0B), (TIMG0, CORE, 0x07), (TIMG1, CPU, 0x11), (TIMG1, CORE, 0x08)];
    for (group, action, code) in cases {
        let mut mcu = quiet();
        mcu.set(GPIO_OUT, 1);
        mcu.set(STORE0, 5);
        start(&mut mcu, group, [(action, 100), (OFF, 1000), (OFF, 1000), (OFF, 1000)]);
        wait(&mut mcu, Time::from_us(98));
        assert_eq!(cause(&mut mcu), 1);
        wait(&mut mcu, Time::from_us(4));
        assert_eq!(cause(&mut mcu), code);
        assert_eq!(mcu.get(GPIO_OUT), u32::from(action == CPU));
        assert_eq!(mcu.get(STORE0), 5);
    }
}

/// TIMG_WDT_SYS_RESET_LENGTH (register 11.10): 7 is 3.2 µs.
#[test]
fn a_reset_by_a_watchdog_lasts_as_long_as_it_says() {
    let mut mcu = quieten(chip(iram!(
        "
        lui s1, 0x60004
        li a0, 1
        sw a0, 0x24(s1)
        sw a0, 0x08(s1)
        j .
        "
    )));
    start(&mut mcu, TIMG1, [(CORE, 100), (OFF, 1), (OFF, 1), (OFF, 1)]);
    let begin = mcu.sim.now();
    let conf = mcu.get(TIMG1 + WDTCONFIG0);
    mcu.set(TIMG1 + WDTCONFIG0, conf | 7 << 15 | UPDATE);
    for (us, expected) in [(99, Level::High), (101, Level::Floating), (103, Level::Floating)] {
        mcu.advance_to(begin + Time::from_us(us)).unwrap();
        assert_eq!(level(&mcu, "GPIO0"), expected, "{us}");
    }
    mcu.advance_to(begin + Time::from_us(106)).unwrap();
    assert_eq!(level(&mcu, "GPIO0"), Level::High);
}

/// TIMG_WDT_CONF_UPDATE_EN "updates the WDT configuration registers" (register
/// 11.10). "Config registers are updated asynchronously", says ESP-IDF's
/// `mwdt_ll.h`, which writes WDT_EN without it.
#[test]
fn the_configuration_waits_for_its_update() {
    let mut mcu = quiet();
    start(&mut mcu, TIMG0, [(INTERRUPT, 100), (OFF, 1000), (OFF, 1000), (OFF, 1000)]);
    mcu.set(TIMG0 + WDTCONFIG2, 50);
    wait(&mut mcu, Time::from_us(75));
    assert_eq!(mcu.get(TIMG0 + INT_RAW), 0);
    let conf = mcu.get(TIMG0 + WDTCONFIG0);
    mcu.set(TIMG0 + WDTCONFIG0, conf | UPDATE);
    mcu.run(4).unwrap();
    assert_eq!(mcu.get(TIMG0 + INT_RAW), 2);
    // Off at once.
    mcu.set(TIMG0 + INT_CLR, 2);
    mcu.set(TIMG0 + WDTCONFIG0, conf & !EN);
    wait(&mut mcu, Time::from_ms(10));
    assert_eq!(mcu.get(TIMG0 + INT_RAW), 0);
}

/// Section 12.2.2.3: "any attempts to write to a watchdog timer's registers ...
/// will be ignored" without the key.
#[test]
fn the_registers_need_the_key() {
    let mut mcu = quiet();
    mcu.set(TIMG0 + WDTWPROTECT, 0);
    mcu.set(TIMG0 + WDTCONFIG2, 1234);
    assert_eq!(mcu.get(TIMG0 + WDTCONFIG2), 26_000_000);
    mcu.set(TIMG0 + WDTWPROTECT, KEY);
    mcu.set(TIMG0 + WDTCONFIG2, 1234);
    assert_eq!(mcu.get(TIMG0 + WDTCONFIG2), 1234);
    // The RTC's are protected after a reset (register 9.37).
    let mut mcu = idle();
    mcu.set(RTC_WDTCONFIG0, 0);
    assert_eq!(mcu.get(RTC_WDTCONFIG0), 0x0001_3214);
    mcu.set(RTC_WDTWPROTECT, KEY);
    mcu.set(RTC_WDTCONFIG0, 0);
    assert_eq!(mcu.get(RTC_WDTCONFIG0), 0);
}

/// Section 12.2.2.4: "during flash booting process, MWDT in timer group 0 ...
/// as well as RWDT, are automatically enabled". Stage 0 has 26000000 cycles of
/// APB_CLK, 20 MHz, by the reset values.
#[test]
fn the_flash_boot_protection_resets_a_chip_that_hangs() {
    let mut mcu = idle();
    mcu.set(SWD_WPROTECT, SWD_KEY);
    mcu.set(SWD_CONF, 1 << 31);
    mcu.advance_to(Time::from_us(1_299_990)).unwrap();
    assert_eq!(cause(&mut mcu), 1);
    mcu.advance_to(Time::from_us(1_300_010)).unwrap();
    assert_eq!(cause(&mut mcu), 0x07);
}

/// Stage 0 of the RTC watchdog has 200000 << 1 cycles of 136 kHz, by the reset
/// values, and is "configured to system reset". With TIMG_WDT_FLASHBOOT_MOD_EN
/// clear the other watchdog is off.
#[test]
fn the_flash_boot_protection_of_the_rtc_resets_the_system() {
    let mut mcu = idle();
    mcu.set(SWD_WPROTECT, SWD_KEY);
    mcu.set(SWD_CONF, 1 << 31);
    mcu.set(TIMG0 + WDTCONFIG0, UPDATE);
    mcu.advance_to(Time::from_ms(2941)).unwrap();
    assert_eq!(cause(&mut mcu), 1);
    mcu.advance_to(Time::from_ms(2942)).unwrap();
    assert_eq!(cause(&mut mcu), 0x10);
}

/// The chip does not boot from the flash with GPIO9 low (TRM table 7.1-2).
#[test]
fn there_is_no_flash_boot_protection_in_download_mode() {
    let mut mcu = idle();
    let [boot, other] = ["GPIO9", "GPIO8"].map(|pad| bench(&mut mcu, pad));
    mcu.drive(boot, Drive::Low);
    mcu.drive(other, Drive::High);
    mcu.reset(microsim_core::peripheral::Reset::External).unwrap();
    mcu.set(SWD_WPROTECT, SWD_KEY);
    mcu.set(SWD_CONF, 1 << 31);
    mcu.advance_to(Time::from_ms(4000)).unwrap();
    assert_eq!(cause(&mut mcu), 1);
}

/// The codes 0x0D, 0x09 and 0x10 of table 6.1-1, and Thold0 of section 12.2.2.2
/// with an EFUSE_WDT_DELAY_SEL of 0: 68 << 1 cycles of 136 kHz are 1 ms. A
/// system reset reaches the RTC, but not its timer (section 9.3.3).
#[test]
fn the_rtc_watchdog_resets_the_cpu_the_core_or_the_system() {
    for (action, code) in [(CPU, 0x0D), (CORE, 0x09), (SYSTEM, 0x10)] {
        let mut mcu = quiet();
        mcu.set(GPIO_OUT, 1);
        mcu.set(STORE0, 5);
        wait(&mut mcu, Time::from_ms(1));
        rtc_start(&mut mcu, [(action, 68), (OFF, 5000), (OFF, 5000), (OFF, 5000)]);
        wait(&mut mcu, Time::from_us(990));
        assert_eq!(cause(&mut mcu), 1);
        wait(&mut mcu, Time::from_us(20));
        assert_eq!(cause(&mut mcu), code);
        assert_eq!(mcu.get(GPIO_OUT), u32::from(action == CPU));
        assert_eq!(mcu.get(STORE0), if action == SYSTEM { 0 } else { 5 });
        mcu.set(RTC_CNTL + 0x0C, 1 << 31);
        assert!(mcu.get(RTC_CNTL + 0x10) >= 270);
    }
}

/// RTC_CNTL_WDT_INT, and the feed of register 9.36.
#[test]
fn the_rtc_watchdog_interrupts_and_is_fed() {
    let mut mcu = quiet();
    rtc_start(&mut mcu, [(INTERRUPT, 68), (CORE, 136), (OFF, 1), (OFF, 1)]);
    for _ in 0..5 {
        wait(&mut mcu, Time::from_us(1500));
        assert!(came(&mut mcu, [RTC_INT_RAW, RTC_INT_CLR], 1 << 3));
        mcu.set(RTC_WDTFEED, 1 << 31);
    }
    assert_eq!(cause(&mut mcu), 1);
    wait(&mut mcu, Time::from_us(2010));
    assert_eq!(cause(&mut mcu), 0x09);
}

#[test]
fn what_a_watchdog_has_no_model_for_is_refused() {
    let mut mcu = quiet();
    assert_refuses(mcu.try_set(RTC_WDTCONFIG0, 5 << 28), "above 4");
    assert_refuses(mcu.try_set(RTC_WDTCONFIG0, 1 << 8), "the chip reset");
    assert_refuses(mcu.try_set(TIMG0 + WDTCONFIG1, 0), "a WDT_CLK_PRESCALE of 0");
}

/// Section 12.3: it "needs to be fed for at least once during its timeout
/// period, which is slightly less than one second", with an interrupt "about
/// 100 ms before", and its reset has the code 0x12.
#[test]
fn the_super_watchdog_resets_a_chip_that_does_not_feed_it() {
    const SWD_INT: u32 = 1 << 15;
    let mut mcu = quiet();
    // The protection of its registers, and then on.
    mcu.set(SWD_WPROTECT, 0);
    mcu.set(SWD_CONF, 0);
    assert_eq!(mcu.get(SWD_CONF), 1 << 30);
    mcu.set(SWD_WPROTECT, SWD_KEY);
    mcu.set(SWD_CONF, 0);
    for _ in 0..3 {
        wait(&mut mcu, Time::from_ms(900));
        assert_eq!(mcu.get(SWD_CONF), 1 << 1);
        assert!(came(&mut mcu, [RTC_INT_RAW, RTC_INT_CLR], SWD_INT));
        mcu.set(SWD_CONF, 1 << 29);
        assert_eq!(mcu.get(SWD_CONF), 0);
    }
    assert_eq!(cause(&mut mcu), 1);
    wait(&mut mcu, Time::from_ms(1000));
    assert_eq!(cause(&mut mcu), 0x12);
    // RTC_CNTL_SWD_RESET_FLAG stays until RTC_CNTL_SWD_RST_FLAG_CLR.
    assert_eq!(mcu.get(SWD_CONF), 0x04B0_0001);
    mcu.set(SWD_WPROTECT, SWD_KEY);
    mcu.set(SWD_CONF, 0x04B0_0000 | 1 << 28);
    assert_eq!(mcu.get(SWD_CONF), 0x04B0_0000);
}

/// RTC_CNTL_SWD_AUTO_FEED_EN and RTC_CNTL_SWD_BYPASS_RST (register 9.38).
#[test]
fn the_super_watchdog_feeds_itself_or_does_not_reset() {
    for conf in [1 << 31, 1 << 17] {
        let mut mcu = quiet();
        mcu.set(SWD_CONF, conf);
        wait(&mut mcu, Time::from_ms(5000));
        assert_eq!(cause(&mut mcu), 1);
    }
}

/// "When enabled, the 32-bit counters of each watchdog will increment"
/// (section 12.2.2.1). ESP-IDF sets a timeout that is below the count of
/// before, and only then feeds and enables the watchdog.
#[test]
fn no_stage_of_a_watchdog_that_is_off_ends() {
    let mut mcu = quiet();
    start(&mut mcu, TIMG0, [(INTERRUPT, 10_000); 4]);
    rtc_start(&mut mcu, [(INTERRUPT, 1_000); 4]);
    wait(&mut mcu, Time::from_ms(1));
    mcu.set(TIMG0 + WDTCONFIG0, INTERRUPT << 29 | UPDATE);
    mcu.set(RTC_WDTCONFIG0, INTERRUPT << 28);
    mcu.set(TIMG0 + WDTCONFIG2, 100);
    mcu.set(TIMG0 + WDTCONFIG0, INTERRUPT << 29 | UPDATE);
    mcu.set(RTC_WDTCONFIG0 + 4, 10);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.get(TIMG0 + INT_RAW) & 2, 0);
    assert_eq!(mcu.get(RTC_INT_RAW) >> 3 & 1, 0);
}
