//! The clock of the CPU and the PLL. TRM 1.4 sections 6.2 and 16.4.

use microsim_core::sim::Time;
use microsim_esp::esp32c3::Standalone;

use crate::chip::{ANA_I2C, Bus, ana_write, assert_refuses, chip, idle, iram, pll_set, wait};

const SYSTEM: u32 = 0x600C_0000;
const CPU_PER_CONF: u32 = SYSTEM + 0x08;
const SYSCLK_CONF: u32 = SYSTEM + 0x58;
const RTC_CNTL: u32 = 0x6000_8000;
const OPTIONS0: u32 = RTC_CNTL;
/// RTC_CNTL_OPTIONS0_REG after a reset.
const OPTIONS: u32 = 0x1C00_A000;
const CLK_CONF: u32 = RTC_CNTL + 0x70;

const XTAL: u32 = 0 << 10;
const PLL: u32 = 1 << 10;
const RC_FAST: u32 = 2 << 10;

/// The frequency of the CPU, by its cycles.
#[track_caller]
fn assert_runs_at(mcu: &mut Standalone, hz: u64) {
    mcu.run(20).unwrap();
    let edge = mcu.cycles();
    let clock = mcu.chip.clock();
    let ps = (clock.time_of_edge(edge + 1000) - clock.time_of_edge(edge)).as_ps();
    let expected = 1_000_000_000_000_000 / hz;
    assert!(ps.abs_diff(expected) <= 1, "{ps} ps, not {expected}");
}

/// Section 6.2.4.1: "By default, the CPU clock is sourced from XTAL_CLK with a
/// divider of 2, i.e. the CPU clock is 20 MHz."
#[test]
fn the_cpu_starts_at_20_mhz() {
    assert_runs_at(&mut idle(), 20_000_000);
}

/// Table 6.2-2: "CPU_CLK = XTAL_CLK/(SYSTEM_PRE_DIV_CNT + 1)".
#[test]
fn the_cpu_runs_at_the_crystals_frequency_divided() {
    let mut mcu = idle();
    for (divider, hz) in [(1, 40_000_000), (4, 10_000_000), (3, 13_333_333), (1024, 39_063)] {
        mcu.set(SYSCLK_CONF, XTAL | (divider - 1));
        assert_runs_at(&mut mcu, hz);
    }
}

/// Table 6.2-2, with the PLL at 480 MHz and at 320 MHz.
#[test]
fn the_cpu_runs_from_the_pll_at_80_or_160_mhz() {
    for (mhz, select) in [(480, 1 << 2), (320, 0)] {
        let mut mcu = idle();
        pll_set(&mut mcu, mhz);
        mcu.set(CPU_PER_CONF, 1 << 3 | select);
        mcu.set(SYSCLK_CONF, PLL);
        assert_runs_at(&mut mcu, 80_000_000);
        mcu.set(CPU_PER_CONF, 1 << 3 | select | 1);
        assert_runs_at(&mut mcu, 160_000_000);
        // Back to the crystal, and the PLL can go.
        mcu.set(SYSCLK_CONF, XTAL);
        assert_runs_at(&mut mcu, 40_000_000);
        mcu.set(OPTIONS0, OPTIONS | 1 << 10);
    }
}

/// Table 6.2-2: "CPU_CLK = RC_FAST_CLK/(SYSTEM_PRE_DIV_CNT + 1)". The
/// oscillator has a divider of its own, which is 4 after a reset (register
/// 9.25).
#[test]
fn the_cpu_runs_from_the_fast_rc_oscillator() {
    let mut mcu = idle();
    assert_refuses(mcu.try_set(SYSCLK_CONF, RC_FAST), "a divided RC_FAST_CLK");
    let conf = mcu.get(CLK_CONF);
    mcu.set(CLK_CONF, conf & !(1 << 3));
    mcu.set(CLK_CONF, conf & !(1 << 3) & !(7 << 12));
    mcu.set(CLK_CONF, conf & !(7 << 12));
    mcu.set(SYSCLK_CONF, RC_FAST);
    assert_runs_at(&mut mcu, 17_500_000);
    mcu.set(SYSCLK_CONF, RC_FAST | 1);
    assert_runs_at(&mut mcu, 8_750_000);
    // The oscillator cannot be turned off then.
    assert_refuses(mcu.try_set(CLK_CONF, conf & !(7 << 12) | 1 << 6), "while the CPU runs from it");
}

/// The PLL that is off, or at another frequency than PLL_FREQ_SEL says, gives
/// no clock that the manual has.
#[test]
fn the_pll_has_to_run_before_the_cpu_uses_it() {
    let mut mcu = idle();
    assert_refuses(mcu.try_set(SYSCLK_CONF, PLL), "the PLL as the CPU's clock while it is off");
    pll_set(&mut mcu, 320);
    assert_refuses(mcu.try_set(SYSCLK_CONF, PLL), "not the PLL's frequency");
    pll_set(&mut mcu, 480);
    mcu.set(OPTIONS0, OPTIONS | 1 << 10);
    assert_refuses(mcu.try_set(SYSCLK_CONF, PLL), "the PLL as the CPU's clock while it is off");
    mcu.set(OPTIONS0, OPTIONS);
    mcu.set(SYSCLK_CONF, PLL);
    let what = "while the CPU runs from it";
    assert_refuses(mcu.try_set(OPTIONS0, OPTIONS | 1 << 10), what);
    assert_refuses(mcu.try_set(ANA_I2C, 1 << 24 | 9 << 16 | 3 << 8 | 0x66), what);
    assert_refuses(mcu.try_set(CPU_PER_CONF, 1 << 3 | 1 << 2 | 2), "a CPUPERIOD_SEL above 1");
}

/// esp-hal 1.2.2 sets the PLL up again as it starts, when the CPU already runs
/// from it.
#[test]
fn the_pll_can_be_set_up_again_while_the_cpu_runs_from_it() {
    let mut mcu = idle();
    pll_set(&mut mcu, 480);
    mcu.set(SYSCLK_CONF, PLL);
    pll_set(&mut mcu, 480);
}

/// "This field is used to read XTAL frequency in MHz" (register 16.10).
#[test]
fn the_frequency_of_the_crystal_reads_40() {
    // With the crystal divided by 2, as on an ESP32-C3 of revision 0.4.
    assert_eq!(idle().get(SYSCLK_CONF), 0xA_8001);
}

/// ESP-IDF's `esp_rom_regi2c_read`: the data is in bits 23 to 16.
#[test]
fn a_register_on_the_internal_i2c_bus_reads_back() {
    let mut mcu = idle();
    ana_write(&mut mcu, 0x6D, 4, 0x9A);
    mcu.set(ANA_I2C, 4 << 8 | 0x6D);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(mcu.get(ANA_I2C), 0x9A << 16 | 4 << 8 | 0x6D);
    assert_refuses(mcu.try_set(ANA_I2C, 3 << 8 | 0x6D), "a register on the internal I2C bus");
    assert_refuses(mcu.try_set(ANA_I2C, 0x42), "a block on the internal I2C bus");
    // ANA_I2C_BBPLL_M: "Clear to enable BBPLL".
    mcu.set(ANA_I2C + 0x44, 0x3FF << 8);
    assert_refuses(mcu.try_set(ANA_I2C, 3 << 8 | 0x66), "that ANA_CONFIG has off");
}

/// `I2C_RTC_BUSY`. A read took an ESP32-C3 of revision 0.4 1.5 µs.
#[test]
fn a_transfer_on_the_internal_i2c_bus_takes_its_time() {
    let mut mcu = idle();
    mcu.set(ANA_I2C, 4 << 8 | 0x6D);
    wait(&mut mcu, Time::from_ns(1_400));
    assert_eq!(mcu.get(ANA_I2C) >> 25 & 1, 1);
    assert_refuses(mcu.try_set(ANA_I2C, 4 << 8 | 0x6D), "during another");
    wait(&mut mcu, Time::from_ns(200));
    assert_eq!(mcu.get(ANA_I2C) >> 25 & 1, 0);
}

/// An ESP32-C3 of revision 0.4 took a write to a block that was off, and read
/// it back once the block was on. ESP-IDF v5.5.2 writes the registers of the
/// PLL once more as its app starts, with ANA_CONFIG left as the boot ROM has it
/// after another block.
#[test]
fn a_write_reaches_a_block_that_is_off() {
    let mut mcu = idle();
    let config = mcu.get(ANA_I2C + 0x44);
    mcu.set(ANA_I2C + 0x44, config | 1 << 18);
    ana_write(&mut mcu, 0x69, 4, 0x61);
    mcu.set(ANA_I2C + 0x44, config & !(1 << 18));
    mcu.set(ANA_I2C, 4 << 8 | 0x69);
    assert_eq!(mcu.get(ANA_I2C) >> 16 & 0xFF, 0x61);
}

/// `I2C_MST_BBPLL_CAL_DONE`, which ESP-IDF names, and the flags of the o-code
/// that its `calibrate_ocode` waits for.
#[test]
fn the_calibrations_of_the_analog_parts_finish() {
    let mut mcu = idle();
    let done = |mcu: &mut Standalone| mcu.get(ANA_I2C + 0x40) >> 24 & 1;
    mcu.set(ANA_I2C + 0x40, 1 << 3);
    assert_eq!(done(&mut mcu), 0);
    pll_set(&mut mcu, 480);
    assert_eq!(done(&mut mcu), 1);
    let flags = |mcu: &mut Standalone| {
        mcu.set(ANA_I2C, 3 << 8 | 0x61);
        wait(mcu, Time::from_us(2));
        mcu.get(ANA_I2C) >> 16 & 0xFF
    };
    ana_write(&mut mcu, 0x61, 0, 0);
    assert_eq!(flags(&mut mcu), 0);
    ana_write(&mut mcu, 0x61, 0, 1);
    assert_eq!(flags(&mut mcu), 9);
}

/// Registers 16.13 to 16.16, and table 8.3-1: the sources 50 to 53.
#[test]
fn the_software_requests_interrupts() {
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
    for n in 0..4 {
        mcu.set(SYSTEM + 0x28 + 4 * n, 1);
        mcu.run(30).unwrap();
        assert_eq!(mcu.cpu.x(11), 1 << (50 - 32 + n));
        mcu.set(SYSTEM + 0x28 + 4 * n, 0);
        mcu.run(30).unwrap();
        assert_eq!(mcu.cpu.x(11), 0);
    }
}

/// The firmware changes its own clock: a loop of the same length takes half the
/// time at twice the frequency.
#[test]
fn a_program_speeds_itself_up() {
    let mut mcu = chip(iram!(
        "
        lui s0, 0x600C0
        lui s1, 0x60004
        li a2, 1
        sw a2, 0x24(s1)
        sw zero, 0x58(s0)
        1:
        sw a2, 0x08(s1)
        sw a2, 0x0C(s1)
        j 1b
        "
    ));
    let pad = mcu.pad("GPIO0").unwrap();
    mcu.run(400).unwrap();
    let edges: Vec<_> = mcu.nets().history(pad).iter().map(|&(time, _)| time).collect();
    let period = edges[edges.len() - 1] - edges[edges.len() - 3];
    assert_eq!(period.as_ps() % 25_000, 0);
    assert_runs_at(&mut mcu, 40_000_000);
}
