//! The RTC controller: resets, the clocks of the RTC and its timer. TRM 1.4
//! sections 6.1 and 9.3.3, and the registers of section 9.8.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_esp::esp32c3::Standalone;

use crate::chip::{Bus, DRAM, assert_refuses, bench, chip, idle, iram, level, pll_set, wait};

const RTC_CNTL: u32 = 0x6000_8000;
const OPTIONS0: u32 = RTC_CNTL;
const SLP_TIMER0: u32 = RTC_CNTL + 0x04;
const SLP_TIMER1: u32 = RTC_CNTL + 0x08;
const TIME_UPDATE: u32 = RTC_CNTL + 0x0C;
const TIME_LOW0: u32 = RTC_CNTL + 0x10;
const RESET_STATE: u32 = RTC_CNTL + 0x38;
const INT_ENA: u32 = RTC_CNTL + 0x40;
const INT_RAW: u32 = RTC_CNTL + 0x44;
const INT_ST: u32 = RTC_CNTL + 0x48;
const INT_CLR: u32 = RTC_CNTL + 0x4C;
const STORE0: u32 = RTC_CNTL + 0x50;
const CLK_CONF: u32 = RTC_CNTL + 0x70;
const SLOW_CLK_CONF: u32 = RTC_CNTL + 0x74;
const STORE4: u32 = RTC_CNTL + 0xB8;
const TIME_LOW1: u32 = RTC_CNTL + 0xDC;
const GPIO_OUT: u32 = 0x6000_4004;
const SYSCLK_CONF: u32 = 0x600C_0058;

const SW_PROCPU_RST: u32 = 1 << 5;
const SW_SYS_RST: u32 = 1 << 31;
const OPTIONS: u32 = 0x1C00_A000;

/// RTC_CNTL_RESET_CAUSE_PROCPU.
fn cause(mcu: &mut Standalone) -> u32 {
    mcu.get(RESET_STATE) & 0x3F
}

/// The RTC timer.
fn time(mcu: &mut Standalone) -> u32 {
    mcu.set(TIME_UPDATE, 1 << 31);
    mcu.get(TIME_LOW0)
}

/// Table 6.1-1: code 0x01.
#[test]
fn the_chip_starts_after_a_chip_reset() {
    assert_eq!(cause(&mut idle()), 0x01);
}

/// Table 6.1-1, code 0x03: RTC_CNTL_SW_SYS_RST is a core reset, which "resets
/// the whole digital system except RTC". Every reset but the chip's maintains
/// "the data stored in internal memory" (section 6.1.1).
#[test]
fn a_software_system_reset_leaves_the_rtc_and_the_memory() {
    let mut mcu = idle();
    wait(&mut mcu, Time::from_ms(1));
    mcu.set(GPIO_OUT, 1);
    mcu.set(SYSCLK_CONF, 0);
    for address in [STORE0, STORE4, DRAM + 0x1000] {
        mcu.set(address, address);
    }
    mcu.set(OPTIONS0, OPTIONS | SW_SYS_RST);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(cause(&mut mcu), 0x03);
    assert_eq!(mcu.get(GPIO_OUT), 0);
    // The CPU's clock is back to 20 MHz.
    assert_eq!(mcu.get(SYSCLK_CONF) & 0xFFF, 1);
    assert_eq!(mcu.chip.clock().hz(), 20_000_000);
    for address in [STORE0, STORE4, DRAM + 0x1000] {
        assert_eq!(mcu.get(address), address);
    }
    assert!(time(&mut mcu) >= 136);
}

/// Table 6.1-1, code 0x0C: RTC_CNTL_SW_PROCPU_RST is a CPU reset, which "only
/// resets CPU core".
#[test]
fn a_software_cpu_reset_leaves_the_peripherals() {
    let mut mcu = chip(iram!(
        "
        # Count the starts in the RTC's store, and go on from the second.
        lui s0, 0x60008
        lw a0, 0x50(s0)
        addi a0, a0, 1
        sw a0, 0x50(s0)
        li a1, 2
        bge a0, a1, 1f
        lui s1, 0x60004
        sw a0, 4(s1)
        li s2, 7
        lw a1, 0(s0)
        ori a1, a1, 1 << 5
        sw a1, 0(s0)
        1:
        j .
        "
    ));
    mcu.run(200).unwrap();
    assert_eq!(mcu.get(STORE0), 2);
    assert_eq!(cause(&mut mcu), 0x0C);
    assert_eq!(mcu.get(GPIO_OUT), 1);
    assert_eq!(mcu.cpu.x(18), 0);
    // The bits that reset clear themselves.
    assert_eq!(mcu.get(OPTIONS0), OPTIONS);
    mcu.set(OPTIONS0, OPTIONS | SW_PROCPU_RST);
    mcu.run(200).unwrap();
    assert_eq!(mcu.get(STORE0), 3);
}

/// An ESP32-C3 of revision 0.4 had 0xF0C3 after SW_SYS_RST, and 0xF54C after a
/// SW_PROCPU_RST that came after the reset by USB, whose cause is 0x15. The
/// bits that clear the flags are those of ESP-IDF v5.5.2's `rtc_cntl_reg.h`.
#[test]
fn the_reset_state_has_the_cause_of_the_last_reset_of_the_system_too() {
    let mut mcu = idle();
    assert_eq!(mcu.get(RESET_STATE), 0x3041);
    mcu.set(OPTIONS0, OPTIONS | SW_SYS_RST);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.get(RESET_STATE), 0xF0C3);
    mcu.set(RESET_STATE, 0x3000 | 3 << 16);
    assert_eq!(mcu.get(RESET_STATE), 0x30C3);
    mcu.set(OPTIONS0, OPTIONS | SW_PROCPU_RST);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.get(RESET_STATE), 0xF0CC);
}

/// What an ESP32-C3 of revision 0.4 kept through each: RTC_CNTL_STOREn_REG and
/// RTC_CNTL_OPTION1_REG through both, and what belongs to the digital system
/// through the reset of the CPU, but for the permission control.
#[test]
fn a_cpu_reset_reaches_the_permissions_and_no_peripheral() {
    const OPTION1: u32 = RTC_CNTL + 0xF4;
    const SPLIT_1: u32 = 0x600C_1094;
    const SYSTIMER_TARGET0_LO: u32 = 0x6002_3020;
    const TIMG1_ALARMLO: u32 = 0x6002_0010;
    const IO_MUX_GPIO4: u32 = 0x6000_9014;
    for (reset, is_kept) in [(SW_PROCPU_RST, true), (SW_SYS_RST, false)] {
        let mut mcu = idle();
        let drive = mcu.get(IO_MUX_GPIO4);
        mcu.set(STORE0, 0xA0);
        mcu.set(OPTION1, 1);
        mcu.set(SPLIT_1, 0xFFFD);
        mcu.set(GPIO_OUT, 0x30);
        mcu.set(SYSTIMER_TARGET0_LO, 0x123);
        mcu.set(TIMG1_ALARMLO, 0x123);
        mcu.set(IO_MUX_GPIO4, drive ^ 1 << 9);
        mcu.set(OPTIONS0, OPTIONS | reset);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!([mcu.get(STORE0), mcu.get(OPTION1)], [0xA0, 1]);
        assert_eq!(mcu.get(SPLIT_1), 0);
        let kept = [GPIO_OUT, SYSTIMER_TARGET0_LO, TIMG1_ALARMLO].map(|at| mcu.get(at));
        assert_eq!(kept, if is_kept { [0x30, 0x123, 0x123] } else { [0; 3] });
        assert_eq!(mcu.get(IO_MUX_GPIO4) != drive, is_kept);
    }
}

/// The PLL stays set up through a reset of the digital system.
#[test]
fn the_pll_stays_set_up_through_a_core_reset() {
    let mut mcu = idle();
    pll_set(&mut mcu, 480);
    mcu.set(OPTIONS0, OPTIONS | SW_SYS_RST);
    wait(&mut mcu, Time::from_us(1));
    mcu.set(SYSCLK_CONF, 1 << 10);
    mcu.run(20).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 80_000_000);
    mcu.reset(Reset::PowerOn).unwrap();
    assert_refuses(mcu.try_set(SYSCLK_CONF, 1 << 10), "while it is off");
}

/// Datasheet v2.5 table 2-8: "High: on, enables the chip (powered up). Low:
/// off, disables the chip (powered down)."
#[test]
fn chip_en_holds_the_chip_in_reset() {
    let mut mcu = chip(iram!(
        "
        lui s1, 0x60004
        li a0, 1
        sw a0, 0x24(s1)
        sw a0, 0x08(s1)
        j .
        "
    ));
    let enable = bench(&mut mcu, "CHIP_EN");
    mcu.drive(enable, Drive::High);
    mcu.advance_to(Time::from_us(10)).unwrap();
    assert_eq!(level(&mcu, "GPIO0"), Level::High);
    mcu.set(STORE0, 7);
    mcu.drive(enable, Drive::Low);
    mcu.advance_to(Time::from_us(100)).unwrap();
    assert_eq!(level(&mcu, "GPIO0"), Level::Floating);
    mcu.drive(enable, Drive::High);
    mcu.advance_to(Time::from_us(110)).unwrap();
    assert_eq!(level(&mcu, "GPIO0"), Level::High);
    assert_eq!(cause(&mut mcu), 0x01);
    // The RTC is reset too, and its timer: 10 µs are a cycle of RTC_SLOW_CLK.
    assert_eq!(mcu.get(STORE0), 0);
    assert!(time(&mut mcu) <= 2);
}

/// The strapping pins are sampled as the chip comes out of its reset (section
/// 7.1), and not as it goes into it.
#[test]
fn the_strapping_pins_are_sampled_at_the_end_of_a_chip_reset() {
    let mut mcu = idle();
    let [enable, boot, other] = ["CHIP_EN", "GPIO9", "GPIO8"].map(|pad| bench(&mut mcu, pad));
    mcu.drive(other, Drive::High);
    mcu.drive(boot, Drive::High);
    mcu.drive(enable, Drive::Low);
    mcu.advance_to(Time::from_us(100)).unwrap();
    mcu.drive(boot, Drive::Low);
    mcu.advance_to(Time::from_us(200)).unwrap();
    mcu.drive(enable, Drive::High);
    mcu.advance_to(Time::from_us(210)).unwrap();
    mcu.drive(boot, Drive::High);
    assert_eq!(mcu.get(0x6000_4038) & 1 << 3, 0);
    // No other reset samples them.
    mcu.set(OPTIONS0, OPTIONS | SW_SYS_RST);
    mcu.advance_to(Time::from_us(220)).unwrap();
    assert_eq!(mcu.get(0x6000_4038) & 1 << 3, 0);
}

/// Section 9.3.3: the RTC timer counts RTC_SLOW_CLK, 136 kHz after a reset. "On
/// a new trigger, information on previous trigger is moved from register group
/// 0 to register group 1".
#[test]
fn the_rtc_timer_logs_its_last_two_triggers() {
    let mut mcu = idle();
    mcu.advance_to(Time::from_ms(10)).unwrap();
    assert_eq!(time(&mut mcu), 1360);
    mcu.advance_to(Time::from_ms(20)).unwrap();
    assert_eq!(mcu.get(TIME_LOW0), 1360);
    assert_eq!(time(&mut mcu), 2720);
    assert_eq!(mcu.get(TIME_LOW1), 1360);
}

/// Table 9.3-2: RTC_CNTL_TIMER_SYS_RST logs the time when "resetting digital
/// system completes".
#[test]
fn the_rtc_timer_logs_the_end_of_a_reset() {
    let mut mcu = idle();
    mcu.advance_to(Time::from_ms(10)).unwrap();
    mcu.set(TIME_UPDATE, 1 << 29);
    mcu.set(OPTIONS0, OPTIONS | SW_SYS_RST);
    mcu.advance_to(Time::from_ms(20)).unwrap();
    assert_eq!(mcu.get(TIME_LOW0), 1360);
}

/// Registers 9.2 and 9.3, and RTC_CNTL_MAIN_TIMER_INT of registers 9.14 to
/// 9.17, with source 27 (table 8.3-1).
#[test]
fn the_rtc_timers_alarm_is_an_interrupt() {
    const MAIN_TIMER: u32 = 1 << 10;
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
    mcu.set(SLP_TIMER0, 136);
    mcu.set(SLP_TIMER1, 1 << 16);
    mcu.advance_to(Time::from_us(999)).unwrap();
    assert_eq!(mcu.get(INT_RAW), 0);
    mcu.advance_to(Time::from_us(1001)).unwrap();
    assert_eq!(mcu.get(INT_RAW), MAIN_TIMER);
    assert_eq!((mcu.get(INT_ST), mcu.cpu.x(10)), (0, 0));
    mcu.set(INT_ENA, MAIN_TIMER);
    mcu.run(30).unwrap();
    assert_eq!((mcu.get(INT_ST), mcu.cpu.x(10)), (MAIN_TIMER, 1 << 27));
    mcu.set(INT_CLR, MAIN_TIMER);
    mcu.run(30).unwrap();
    assert_eq!((mcu.get(INT_RAW), mcu.cpu.x(10)), (0, 0));
    assert_refuses(mcu.try_set(SLP_TIMER1, 1 << 16), "at a time that is over");
}

/// RTC_CNTL_INT_ENA_RTC_W1TS_REG and RTC_CNTL_INT_ENA_RTC_W1TC_REG.
#[test]
fn interrupts_are_enabled_and_disabled_by_bit() {
    let mut mcu = idle();
    mcu.set(RTC_CNTL + 0x100, 1 << 10 | 1 << 3);
    mcu.set(RTC_CNTL + 0x104, 1 << 3);
    assert_eq!(mcu.get(INT_ENA), 1 << 10);
}

/// RTC_CNTL_ANA_CLK_RTC_SEL (register 9.25): 2 selects RC_FAST_DIV_CLK, 17.5
/// MHz divided by 256.
#[test]
fn the_rtc_runs_from_the_fast_rc_oscillator_divided() {
    let mut mcu = idle();
    let conf = mcu.get(CLK_CONF) & !(1 << 3);
    mcu.set(CLK_CONF, conf);
    mcu.set(CLK_CONF, conf & !(7 << 12));
    let conf = conf & !(7 << 12) | 1 << 3 | 2 << 30;
    mcu.set(CLK_CONF, conf);
    let before = time(&mut mcu);
    wait(&mut mcu, Time::from_ms(100));
    assert!((6835..=6837).contains(&(time(&mut mcu) - before)));
    let what = "RC_FAST_DIV_CLK as the RTC's clock while it is off";
    assert_refuses(mcu.try_set(CLK_CONF, conf | 1 << 7), what);
}

/// RTC_CNTL_ANA_CLK_DIV (register 9.26): "you have to invalidate the bus before
/// modifying the frequency divider, and then validate the new divider clock".
#[test]
fn the_slow_clocks_divider_is_changed_while_it_is_not_valid() {
    let mut mcu = idle();
    let (valid, divider) = (1 << 22, 3 << 23);
    assert_refuses(mcu.try_set(SLOW_CLK_CONF, valid | divider), "while it is valid");
    mcu.set(SLOW_CLK_CONF, 0);
    mcu.set(SLOW_CLK_CONF, divider);
    mcu.set(SLOW_CLK_CONF, valid | divider);
    let before = time(&mut mcu);
    wait(&mut mcu, Time::from_ms(10));
    assert_eq!(time(&mut mcu) - before, 340);
}

/// RTC_CNTL_SLOW_CLK_NEXT_EDGE, which ESP-IDF's `rtc_clk_wait_for_slow_cycle`
/// sets and waits for to clear.
#[test]
fn the_next_edge_of_the_slow_clock_clears_its_bit() {
    let mut mcu = idle();
    mcu.set(SLOW_CLK_CONF, 1 << 22 | 1 << 31);
    assert_eq!(mcu.get(SLOW_CLK_CONF) >> 31, 1);
    wait(&mut mcu, Time::from_us(8));
    assert_eq!(mcu.get(SLOW_CLK_CONF), 1 << 22);
}

/// ESP-IDF's `rwdt_ll_feed` and `rwdt_ll_clear_intr_status` read these to set a
/// bit, though section 9.5 has them as write-only.
#[test]
fn the_write_only_registers_read_0() {
    let mut mcu = idle();
    for offset in [0x04C, 0x0A4, 0x100, 0x104] {
        assert_eq!(mcu.get(RTC_CNTL + offset), 0, "{offset:#x}");
    }
}

/// Register 9.61: the power of the SAR ADC, which ESP-IDF's
/// `bootloader_random_enable` forces on.
#[test]
fn the_power_of_the_sar_adc_keeps_what_is_written() {
    let mut mcu = idle();
    assert_eq!(mcu.get(RTC_CNTL + 0x11C), 0);
    mcu.set(RTC_CNTL + 0x11C, 3 << 30);
    assert_eq!(mcu.get(RTC_CNTL + 0x11C), 3 << 30);
}

/// Register 9.60. Its GPIO_WAKEUP_STATUS, bits 5 to 0, says which pin woke the
/// chip, and its GPIO_WAKEUP_STATUS_CLR clears that.
#[test]
fn no_pin_has_woken_the_chip() {
    let mut mcu = idle();
    assert_eq!(mcu.get(RTC_CNTL + 0x110), 0);
    mcu.set(RTC_CNTL + 0x110, u32::MAX);
    assert_eq!(mcu.get(RTC_CNTL + 0x110), 0xFFFF_FF80);
}

#[test]
fn what_has_no_model_is_refused() {
    let cases = [
        (0x000, OPTIONS | 1 << 12, "the crystal powered down"),
        (0x018, 1 << 31, "sleep"),
        (0x038, 0x1000, "another reset vector"),
        (0x060, 0x0006_6C80 | 1 << 16, "XTAL32K_CLK"),
        (0x070, 0x1158_3218 | 1 << 30, "XTAL32K_CLK as the clock of the RTC"),
        (0x080, 1 << 30, "the regulator of the RTC"),
        (0x084, 1 << 21, "pins that are held"),
        (0x088, 0x0055_5010 | 1 << 21, "powered down"),
        (0x08C, 0xAA80_5080 | 1 << 15, "held pins"),
        (0x0D4, 1, "pins that are held"),
        (0x06C, 0, "CPU_PERIOD_CONF is not modelled yet"),
        (0x010, 0, "a write to a read-only register"),
    ];
    for (offset, value, what) in cases {
        assert_refuses(idle().try_set(RTC_CNTL + offset, value), what);
    }
    // Registers 9.1 and 9.40: the two fields stall the CPU together.
    let mut mcu = idle();
    mcu.set(OPTIONS0, OPTIONS | 2 << 2);
    assert_refuses(mcu.try_set(RTC_CNTL + 0xB4, 0x21 << 26), "a CPU that is stalled");
}
