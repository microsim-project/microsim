//! The RP2350's clock gates, its SLEEP and DORMANT states and what each core
//! tells the chip of its sleep.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_asm::{riscv_asm, thumb_asm};
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;
use microsim_loader::{EM_ARM, EM_RISCV, elf_parse};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::Architecture::{self, Arm, RiscV};
use microsim_rp::rp2350::Standalone;

use crate::rp2350::{CLR, SET, config, unmodelled};
use crate::rp2350_clocks::{looping, xosc_start};
use crate::rp2350_cores::{chip, r, riscv, thumb, x};
use crate::rp2350_gpio::host_add;

const RESETS: u32 = 0x4002_0000;
const CLK_REF_CTRL: u32 = 0x4001_0030;
const CLK_SYS_CTRL: u32 = 0x4001_003C;
const WAKE_EN0: u32 = 0x4001_00AC;
const WAKE_EN1: u32 = 0x4001_00B0;
const SLEEP_EN0: u32 = 0x4001_00B4;
const SLEEP_EN1: u32 = 0x4001_00B8;
const ENABLED0: u32 = 0x4001_00BC;
const ENABLED1: u32 = 0x4001_00C0;
const ALL0: u32 = 0xFFFF_FFFF;
const ALL1: u32 = 0x7FFF_FFFF;
/// Of SLEEP_EN0 (table 621) and SLEEP_EN1 (table 622).
const CLK_REF_POWMAN: u32 = 1 << 23;
const CLK_SYS_TIMER0: u32 = 1 << 19;
const CLK_REF_TICKS: u32 = 1 << 17;

const PWM: u32 = 0x400A_8000;
const PWM_COUNTER: u32 = PWM + 0x08;
const PWM_TOP: u32 = PWM + 0x10;
const TIMER0: u32 = 0x400B_0000;
const TIMERAWL: u32 = TIMER0 + 0x28;
const TICKS: u32 = 0x4010_8000;
const TIMER0_CTRL: u32 = TICKS + 0x18;
const TIMER0_CYCLES: u32 = TICKS + 0x1C;
const RISCV_CTRL: u32 = TICKS + 0x3C;
const RISCV_CYCLES: u32 = TICKS + 0x40;
const MTIME: u32 = 0xD000_01B0;

const POWMAN: u32 = 0x4010_0000;
const READ_TIME_LOWER: u32 = POWMAN + 0x74;
const ALARM_TIME_15TO0: u32 = POWMAN + 0x84;
const POWMAN_TIMER: u32 = POWMAN + 0x88;
const INTE: u32 = POWMAN + 0xE4;
const PASSWORD: u32 = 0x5AFE_0000;
const USE_XOSC: u32 = 1 << 9;
const ALARM: u32 = 1 << 6;
const ALARM_ENAB: u32 = 1 << 4;
const RUN: u32 = 1 << 1;

const XOSC_DORMANT: u32 = 0x4004_8008;
const ROSC_DORMANT: u32 = 0x400E_8010;
const DORMANT: u32 = 1_668_246_881;
const WAKE: u32 = 2_002_873_189;
/// STARTUP is 1 as [`xosc_start`] has it: 256 periods of 12 MHz.
const STARTUP: Time = Time::from_ps(21_333_333);

/// Both cores enable every interrupt without taking any, and sleep in a loop
/// that counts in r0 or a0.
const LOOPS: &[u8] = thumb!("b .");
const ARM_DEEP: &[u8] = thumb!(
    "
        cpsid i
        ldr r2, =0xE000ED10 // SCR
        movs r1, #4
        str r1, [r2]
        ldr r2, =0xE000E100 // NVIC_ISER0
        movs r1, #0
        mvns r1, r1
        str r1, [r2]
        str r1, [r2, #4]
        movs r0, #0
    1:  wfi
        adds r0, #1
        b 1b
    "
);
const ARM_LIGHT: &[u8] = thumb!(
    "
        cpsid i
        ldr r2, =0xE000E100 // NVIC_ISER0
        movs r1, #0
        mvns r1, r1
        str r1, [r2]
        str r1, [r2, #4]
        movs r0, #0
    1:  wfi
        adds r0, #1
        b 1b
    "
);
const RISCV_DEEP: &[u8] = riscv!(
    "
        csrwi 0xbf0, 2 // msleep.POWERDOWN
        li t0, 0xFFFF0000 // meiea
        csrw 0xbe0, t0
        addi t0, t0, 1
        csrw 0xbe0, t0
        addi t0, t0, 1
        csrw 0xbe0, t0
        li t0, 0x800
        csrw mie, t0
        li a0, 0
    1:  wfi
        addi a0, a0, 1
        j 1b
    "
);
const RISCV_STALLS: &[u8] = riscv!(
    "
        li a0, 0
    1:  wfi
        addi a0, a0, 1
        j 1b
    "
);

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

/// How often core `core` has woken, by the register that the programs count in.
fn wakes(mcu: &Standalone, core: usize) -> u32 {
    match mcu.core(core).architecture() {
        Arm => r(mcu, core)[0],
        RiscV => x(mcu, core, 10),
    }
}

/// A chip whose cores both run `elf`, with every peripheral out of reset.
fn both_running(architecture: Architecture, elf: &[u8]) -> Standalone {
    let mut mcu = chip(architecture);
    let machine = if architecture == Arm { EM_ARM } else { EM_RISCV };
    mcu.load(&elf_parse(elf, machine).unwrap()).unwrap();
    write(&mut mcu, RESETS + CLR, 0x1FFF_FFFF);
    wait(&mut mcu, Time::from_us(50));
    mcu
}

/// The chips of both architectures, with their cores asleep in the way that the
/// SLEEP state needs.
fn sleepers() -> [Standalone; 2] {
    [both_running(Arm, ARM_DEEP), both_running(RiscV, RISCV_DEEP)]
}

/// Start slice 0 of the PWM, which counts cycles.
fn pwm_start(mcu: &mut Standalone) {
    write(mcu, PWM_TOP, 0xFFFF);
    write(mcu, PWM, 1);
}

/// The fault of an access to the registers of `peripheral` without their clock.
fn gated(peripheral: &str) -> (String, &'static str) {
    (peripheral.into(), "an access while its clock is gated")
}

/// Write the low half of a register of POWMAN, with the password.
fn powman_write(mcu: &mut Standalone, addr: u32, value: u32) {
    write(mcu, addr, PASSWORD | value);
}

/// Start the always-on timer at 0, with its alarm at `alarm`.
fn alarm_set(mcu: &mut Standalone, alarm: u32) {
    powman_write(mcu, ALARM_TIME_15TO0, alarm);
    powman_write(mcu, POWMAN_TIMER, RUN | ALARM_ENAB);
}

// ---- the gates ----

/// Tables 619 to 624: every bit of the enables but bit 31 of the second
/// registers resets to 1 and is RW.
#[test]
fn the_enables_are_all_set_after_reset_and_hold_what_is_written() {
    let mut mcu = both_running(Arm, LOOPS);
    for (first, second) in [(WAKE_EN0, WAKE_EN1), (SLEEP_EN0, SLEEP_EN1)] {
        assert_eq!([read(&mut mcu, first), read(&mut mcu, second)], [ALL0, ALL1]);
    }
    for (addr, all) in [(SLEEP_EN0, ALL0), (SLEEP_EN1, ALL1)] {
        write(&mut mcu, addr, 0);
        assert_eq!(read(&mut mcu, addr), 0);
        write(&mut mcu, addr, 0xFFFF_FFFF);
        assert_eq!(read(&mut mcu, addr), all);
    }
}

/// Tables 619 and 620: the bit of each peripheral's `clk_sys`. What an access
/// does without that, the datasheet does not say.
#[test]
fn a_peripheral_without_its_clock_cannot_be_accessed() {
    let mut mcu = both_running(Arm, LOOPS);
    // CTRL of the XOSC, which is undefined before: disabled, with a range.
    write(&mut mcu, 0x4004_8000, 0xD1E << 12 | 0xAA0);
    for (register, bit, name, address) in [
        (0, 1, "ACCESSCTRL", 0x4006_0008),
        (0, 3, "ADC", 0x400A_0000),
        (0, 7, "DMA", 0x5000_0000),
        (0, 11, "I2C0", 0x4009_0000),
        (0, 12, "I2C1", 0x4009_8000),
        (0, 13, "IO_BANK0", 0x4002_8004),
        (0, 13, "IO_QSPI", 0x4003_0014),
        (0, 17, "PADS_BANK0", 0x4003_8004),
        (0, 17, "PADS_QSPI", 0x4004_0004),
        (0, 18, "PIO0", 0x5020_0000),
        (0, 19, "PIO1", 0x5030_0000),
        (0, 20, "PIO2", 0x5040_0000),
        (0, 21, "PLL_SYS", 0x4005_0000),
        (0, 22, "PLL_USB", 0x4005_8000),
        (0, 23, "POWMAN", POWMAN),
        (0, 24, "POWMAN", POWMAN),
        (0, 25, "PWM", PWM),
        (0, 26, "RESETS", RESETS),
        (0, 28, "ROSC", 0x400E_8000),
        (0, 29, "PSM", 0x4001_8000),
        (0, 30, "SHA256", 0x400F_8000),
        (0, 31, "SIO", 0xD000_0000),
        (1, 1, "SPI0", 0x4008_0000),
        (1, 3, "SPI1", 0x4008_8000),
        (1, 14, "SYSCFG", 0x4000_8000 + 0x14),
        (1, 15, "SYSINFO", 0x4000_0000),
        (1, 17, "TICKS", TICKS),
        (1, 18, "TICKS", TICKS),
        (1, 19, "TIMER0", TIMERAWL),
        (1, 20, "TIMER1", 0x400B_8028),
        (1, 21, "TRNG", 0x400F_0100),
        (1, 23, "UART0", 0x4007_0018),
        (1, 25, "UART1", 0x4007_8018),
        (1, 26, "USBCTRL_REGS", 0x5011_0000),
        (1, 28, "WATCHDOG", 0x400D_8000),
        (1, 30, "XOSC", 0x4004_8000),
    ] {
        // The other PIO blocks would keep their clock.
        let bits = if name.starts_with("PIO") { 0b111 << 18 } else { 1 << bit };
        let register = WAKE_EN0 + 4 * register;
        let before = mcu.read(address, Word);
        assert!(before.is_ok(), "{name}: {before:?}");
        write(&mut mcu, register + CLR, bits);
        assert_eq!(unmodelled(mcu.read(address, Word)), gated(name));
        write(&mut mcu, register + SET, bits);
        assert!(mcu.read(address, Word).is_ok(), "{name}");
    }
}

/// Section 8.1.3.5.1: the clocks of the bus fabric and of CLOCKS have no enable
/// while the system is awake. The registers hold what is written all the same.
#[test]
fn the_clocks_of_clocks_and_the_bus_fabric_stay_on_while_awake() {
    let mut mcu = both_running(Arm, LOOPS);
    write(&mut mcu, WAKE_EN0, ALL0 & !(1 << 0 | 1 << 6));
    assert_eq!(read(&mut mcu, WAKE_EN0), ALL0 & !(1 << 0 | 1 << 6));
    assert_eq!(read(&mut mcu, ENABLED0) & (1 << 0 | 1 << 6), 1 << 0 | 1 << 6);
}

/// The model has no memory without its clock while the system is awake: those
/// of the boot RAM, the OTP, the ROM, an SRAM bank and the XIP.
#[test]
fn gating_the_clock_of_a_memory_while_awake_is_not_modelled() {
    for (register, bit) in
        [(WAKE_EN0, 4), (WAKE_EN0, 16), (WAKE_EN0, 27), (WAKE_EN1, 13), (WAKE_EN1, 29)]
    {
        let mut mcu = both_running(Arm, LOOPS);
        let what = "the clock of a memory disabled in wake mode (WAKE_EN0, WAKE_EN1)";
        let closed = mcu.write(register + CLR, Word, 1 << bit);
        assert_eq!(unmodelled(closed), ("CLOCKS".into(), what));
    }
}

/// Tables 623 and 624: ENABLED0 and ENABLED1 "indicate the state of the clock
/// enable". The clocks whose generators are off after reset are `clk_adc`,
/// `clk_hstx`, `clk_usb` and those of `clk_peri`.
#[test]
fn the_enabled_registers_read_which_clocks_are_enabled() {
    let mut mcu = both_running(Arm, LOOPS);
    let off = (1 << 2 | 1 << 9, 1 << 0 | 1 << 2 | 1 << 22 | 1 << 24 | 1 << 27);
    let enabled = |mcu: &mut Standalone| (read(mcu, ENABLED0), read(mcu, ENABLED1));
    assert_eq!(enabled(&mut mcu), (ALL0 & !off.0, ALL1 & !off.1));
    write(&mut mcu, WAKE_EN0 + CLR, 1 << 25);
    write(&mut mcu, WAKE_EN1 + CLR, 1 << 21);
    assert_eq!(enabled(&mut mcu), (ALL0 & !off.0 & !(1 << 25), ALL1 & !off.1 & !(1 << 21)));
}

/// Section 6.5.1: "the peripheral will be in the same state as prior to the
/// clock being disabled".
#[test]
fn the_pwm_goes_on_from_where_its_clock_stopped() {
    let mut mcu = both_running(Arm, LOOPS);
    pwm_start(&mut mcu);
    wait(&mut mcu, Time::from_us(20));
    write(&mut mcu, WAKE_EN0 + CLR, 1 << 25);
    let before = mcu.cycles();
    wait(&mut mcu, Time::from_us(500));
    write(&mut mcu, WAKE_EN0 + SET, 1 << 25);
    assert!(mcu.cycles() - before > 5000);
    assert!(read(&mut mcu, PWM_COUNTER) < 400);
}

/// The tick generators divide `clk_ref`, which has a gate there
/// (CLK_REF_TICKS). Without it the timers stand still.
#[test]
fn the_timer_stands_still_without_the_clock_of_the_ticks() {
    let mut mcu = both_running(Arm, LOOPS);
    write(&mut mcu, TIMER0_CYCLES, 11);
    write(&mut mcu, TIMER0_CTRL, 1);
    wait(&mut mcu, Time::from_us(100));
    let before = read(&mut mcu, TIMERAWL);
    write(&mut mcu, WAKE_EN1 + CLR, CLK_REF_TICKS);
    wait(&mut mcu, Time::from_us(100));
    let after = read(&mut mcu, TIMERAWL);
    assert!(before > 90 && after - before <= 1, "{before} {after}");
    write(&mut mcu, WAKE_EN1 + SET, CLK_REF_TICKS);
    wait(&mut mcu, Time::from_us(100));
    let since = read(&mut mcu, TIMERAWL) - after;
    assert!((98..=102).contains(&since), "{since}");
}

/// The PIO blocks are one peripheral here. One in reset does not matter.
#[test]
fn gating_one_pio_block_is_not_modelled_unless_it_is_in_reset() {
    let mut mcu = both_running(Arm, LOOPS);
    let what = "a PIO block without its clock while another has it";
    let closed = mcu.write(WAKE_EN0 + CLR, Word, 1 << 19);
    assert_eq!(unmodelled(closed), ("CLOCKS".into(), what));
    // PIO1 (table 545).
    write(&mut mcu, RESETS + SET, 1 << 12);
    write(&mut mcu, WAKE_EN0 + CLR, 1 << 19);
}

// ---- the SLEEP state ----

/// Section 6.5.2: in the SLEEP state "the top-level clock gates are masked by
/// the SLEEP_ENx registers", and both "processors are asleep" for it.
#[test]
fn both_cores_asleep_give_the_sleep_state() {
    let light = both_running(Arm, ARM_LIGHT);
    for mut mcu in sleepers().into_iter().chain([light]) {
        pwm_start(&mut mcu);
        write(&mut mcu, SLEEP_EN0, ALL0 & !(1 << 25));
        wait(&mut mcu, Time::from_us(10));
        assert_eq!(unmodelled(mcu.read(PWM_COUNTER, Word)), gated("PWM"));
        assert_eq!([0, 1].map(|core| wakes(&mcu, core)), [0, 0]);
        assert_eq!(read(&mut mcu, ENABLED0) >> 25 & 1, 0);
    }
}

/// Table 433 has what msleep.POWERDOWN does as "platform-defined". Whether the
/// SLEEP state needs it, the datasheet does not say, and the Pico SDK sets it.
#[test]
fn hazard3s_that_only_stall_with_sleep_enables_of_their_own_are_not_modelled() {
    let mut mcu = both_running(RiscV, RISCV_STALLS);
    // Nothing would change before this.
    let until = mcu.now() + Time::from_us(10);
    write(&mut mcu, SLEEP_EN1, 0);
    let what = "the SLEEP state with a Hazard3 that sleeps without msleep.POWERDOWN";
    assert_eq!(unmodelled(mcu.advance_to(until)), ("CLOCKS".into(), what));
}

/// Section 6.5.6.1: the clock of the always-on timer is "the only clock running
/// in sleep mode", and its alarm wakes the cores. "RP2350 leaves SLEEP mode and
/// switches back to the WAKE_ENx clock mask" (section 6.5.2).
///
/// The "handshake holds the processors off the bus until the clocks are
/// re-enabled", so the SRAM that they run from can be without its clock.
#[test]
fn the_always_on_timer_wakes_the_cores_with_only_its_clock() {
    for mut mcu in sleepers() {
        powman_write(&mut mcu, INTE, 0);
        write(&mut mcu, INTE, 1 << 1);
        alarm_set(&mut mcu, 20);
        let start = mcu.now();
        write(&mut mcu, SLEEP_EN1, 0);
        write(&mut mcu, SLEEP_EN0, CLK_REF_POWMAN);
        mcu.advance_to(start + Time::from_ms(19)).unwrap();
        assert_eq!([0, 1].map(|core| wakes(&mcu, core)), [0, 0]);
        mcu.advance_to(start + Time::from_ms(21)).unwrap();
        assert!([0, 1].iter().all(|&core| wakes(&mcu, core) > 100));
        assert_eq!(read(&mut mcu, READ_TIME_LOWER), 20);
        assert!(mcu.sim.findings().is_empty());
    }
}

/// An alarm of TIMER0 wakes the cores if that keeps its clock and the ticks
/// theirs, as `low_power_sleep_until_timer` of the Pico SDK has it. An armed
/// alarm of a timer without them waits until they are back.
#[test]
fn a_timer_wakes_the_cores_if_it_and_the_ticks_keep_their_clocks() {
    for (enable1, woken) in [(CLK_SYS_TIMER0 | CLK_REF_TICKS, true), (0, false)] {
        for mut mcu in sleepers() {
            write(&mut mcu, TIMER0_CYCLES, 11);
            write(&mut mcu, TIMER0_CTRL, 1);
            // INTE, and ALARM0, 200 µs ahead.
            write(&mut mcu, TIMER0 + 0x40, 1);
            let alarm = read(&mut mcu, TIMERAWL) + 200;
            write(&mut mcu, TIMER0 + 0x10, alarm);
            write(&mut mcu, SLEEP_EN1, enable1);
            write(&mut mcu, SLEEP_EN0, 0);
            wait(&mut mcu, Time::from_us(190));
            assert_eq!(wakes(&mcu, 0), 0);
            wait(&mut mcu, Time::from_us(20));
            assert_eq!(wakes(&mcu, 0) > 0, woken, "{enable1:#x}");
        }
    }
}

/// The platform timer is in the SIO and counts the ticks of a generator of its
/// own, and stands still without the clock of either.
#[test]
fn the_platform_timer_stands_still_without_its_clocks() {
    for (register, bit) in [(SLEEP_EN0, 1 << 31), (SLEEP_EN1, CLK_REF_TICKS)] {
        let mut mcu = both_running(RiscV, RISCV_DEEP);
        write(&mut mcu, RISCV_CYCLES, 11);
        write(&mut mcu, RISCV_CTRL, 1);
        wait(&mut mcu, Time::from_us(50));
        let before = read(&mut mcu, MTIME);
        write(&mut mcu, register + CLR, bit);
        wait(&mut mcu, Time::from_us(500));
        write(&mut mcu, register + SET, bit);
        let after = read(&mut mcu, MTIME);
        assert!(before > 40 && after - before <= 3, "{before} {after}");
        wait(&mut mcu, Time::from_us(50));
        assert!((49..=51).contains(&(read(&mut mcu, MTIME) - after)));
    }
}

// ---- the DORMANT state ----

/// A chip in a loop on a crystal of 12 MHz, which `clk_ref` and `clk_sys` run
/// from.
fn on_crystal() -> Standalone {
    let mut mcu = looping(config(), 12);
    write(&mut mcu, RESETS + CLR, 1 << 6 | 1 << 7 | 1 << 9 | 1 << 10);
    xosc_start(&mut mcu, 0xAA0);
    write(&mut mcu, CLK_REF_CTRL, 2);
    write(&mut mcu, CLK_SYS_CTRL, 0);
    wait(&mut mcu, Time::from_us(10));
    mcu
}

/// Assert that the chip, which went dormant at `cycle`, runs from `start` on.
#[track_caller]
fn assert_starts(mcu: &mut Standalone, cycle: u64, start: Time) {
    mcu.advance_to(start - Time::from_ns(200)).unwrap();
    assert!(mcu.cycles() <= cycle + 3, "{} cycles", mcu.cycles() - cycle);
    mcu.advance_to(start + Time::from_us(20)).unwrap();
    assert!(mcu.cycles() > cycle + 100, "{} cycles", mcu.cycles() - cycle);
}

/// Section 6.5.3.1: the system exits the DORMANT state on "an alarm from the
/// AON Timer", and "you do not have to enable the IRQ output from POWMAN". The
/// crystal oscillator takes its startup delay again (section 8.2.6).
///
/// The alarm is at the 30th tick of 1000.005 µs, 32.768 periods of 32.768 kHz.
#[test]
fn the_always_on_timer_wakes_the_chip_from_the_dormant_state() {
    let mut mcu = on_crystal();
    let start = mcu.now();
    alarm_set(&mut mcu, 30);
    let cycle = mcu.cycles();
    write(&mut mcu, XOSC_DORMANT, DORMANT);
    let alarm = start + Time::from_ps(984 * 1_000_000_000_000_u64.div_ceil(32_768));
    assert_starts(&mut mcu, cycle, alarm + STARTUP);
    assert_eq!(read(&mut mcu, READ_TIME_LOWER), 30);
    assert_eq!(read(&mut mcu, POWMAN_TIMER) & ALARM, ALARM);
}

/// `low_power_dormant_until_aon_timer` of the Pico SDK has `clk_ref` on the
/// low-power oscillator and `clk_sys` on the ring oscillator, which it stops.
/// That takes "approximately 1μs" to start again (section 8.3.10).
#[test]
fn the_ring_oscillator_stops_with_clk_ref_on_the_low_power_one() {
    let mut mcu = looping(config(), 12);
    write(&mut mcu, CLK_REF_CTRL, 3);
    // The ring oscillator, by way of AUXSRC.
    write(&mut mcu, CLK_SYS_CTRL, 2 << 5);
    write(&mut mcu, CLK_SYS_CTRL, 2 << 5 | 1);
    let start = mcu.now();
    alarm_set(&mut mcu, 10);
    let cycle = mcu.cycles();
    write(&mut mcu, ROSC_DORMANT, DORMANT);
    // 328 periods.
    let alarm = start + Time::from_ps(328 * 1_000_000_000_000_u64.div_ceil(32_768));
    assert_starts(&mut mcu, cycle, alarm + Time::from_us(1));
}

/// Section 6.5.3.1: "the assertion of an interrupt from GPIO Bank 0 to the
/// DORMANT_WAKE interrupt destination", and from Bank 1. Tables 833 and 880
/// have EDGE_HIGH of GPIO9 in bit 7 and EDGE_LOW of SS in bit 14. Tables 786
/// and 871 are the summaries.
#[test]
fn a_pin_of_either_bank_wakes_the_chip_from_the_dormant_state() {
    for (pin, pad, inte, bit, from, to) in [
        ("GPIO9", 0x4003_8028, 0x4002_82DC, 7, Drive::Low, Drive::High),
        ("QSPI_SS", 0x4004_0018, 0x4003_0234, 14, Drive::High, Drive::Low),
    ] {
        let mut mcu = on_crystal();
        let host = host_add(&mut mcu, pin);
        mcu.sim.drive(host, from);
        // The input is enabled, and not isolated.
        write(&mut mcu, pad, 1 << 6);
        wait(&mut mcu, Time::from_us(10));
        write(&mut mcu, inte, 1 << bit);
        assert_eq!(read(&mut mcu, inte), 1 << bit);
        let cycle = mcu.cycles();
        write(&mut mcu, XOSC_DORMANT, DORMANT);
        wait(&mut mcu, Time::from_ms(5));
        mcu.sim.drive(host, to);
        let woken = mcu.now();
        assert_starts(&mut mcu, cycle, woken + STARTUP);
        let (ints, summary) = match pin {
            "GPIO9" => (0x4002_830C, 0x4002_8220),
            _ => (0x4003_023C, 0x4003_0210),
        };
        assert_eq!(read(&mut mcu, ints), 1 << bit);
        assert_ne!(read(&mut mcu, summary), 0, "{pin}");
    }
}

/// Section 6.5.3: "the AON Timer must run from the LPOSC or an external clock
/// source". What an alarm that has fired does as the chip goes dormant, the
/// datasheet does not say.
#[test]
fn the_dormant_state_needs_the_timer_on_the_lposc_and_its_alarm_ahead() {
    let on_xosc = (RUN | USE_XOSC, 100, "does not run from the LPOSC");
    let fired = (RUN | ALARM_ENAB, 1, "has fired");
    for (control, alarm, why) in [on_xosc, fired] {
        let mut mcu = on_crystal();
        powman_write(&mut mcu, ALARM_TIME_15TO0, alarm);
        powman_write(&mut mcu, POWMAN_TIMER, control);
        wait(&mut mcu, Time::from_ms(5));
        let until = mcu.now() + Time::from_ms(1);
        let written = mcu.write(XOSC_DORMANT, Word, DORMANT);
        let (name, what) = unmodelled(written.and_then(|()| mcu.advance_to(until)));
        assert_eq!(name, "POWMAN");
        assert!(what.ends_with(why), "{what}");
    }
}

/// Tables 633 and 642: "An invalid write will also select WAKE".
#[test]
fn another_value_in_dormant_leaves_the_oscillators_running() {
    let mut mcu = on_crystal();
    for value in [WAKE, 0, 1] {
        write(&mut mcu, XOSC_DORMANT, value);
        write(&mut mcu, ROSC_DORMANT, value);
        let cycle = mcu.cycles();
        wait(&mut mcu, Time::from_us(10));
        assert!(mcu.cycles() > cycle + 100);
    }
}
