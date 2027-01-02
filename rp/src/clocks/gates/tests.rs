//! Tests of the clock gates and of the SLEEP state. Tables and sections are
//! those of RP2040-datasheet build 4c5ccacb2c2f.

use microsim_arm::mcu::Standalone;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use crate::tests::{both_running, chip_running, crystal_add, in_u1, release};

const CLOCKS: u32 = 0x4000_8000;
const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
const CLK_PERI_CTRL: u32 = CLOCKS + 0x48;
const CLK_RTC_CTRL: u32 = CLOCKS + 0x6C;
const FC0_SRC: u32 = CLOCKS + 0x94;
const WAKE_EN0: u32 = CLOCKS + 0xA0;
const WAKE_EN1: u32 = CLOCKS + 0xA4;
const SLEEP_EN0: u32 = CLOCKS + 0xA8;
const SLEEP_EN1: u32 = CLOCKS + 0xAC;
const ENABLED0: u32 = CLOCKS + 0xB0;
const ENABLED1: u32 = CLOCKS + 0xB4;

const IO_BANK0: u32 = 0x4001_4000;
const PSM_FRCE_OFF: u32 = 0x4001_0004;
const XOSC: u32 = 0x4002_4000;
const UART0: u32 = 0x4003_4000;
const PWM: u32 = 0x4005_0000;
const TIMER: u32 = 0x4005_4000;
const TIMERAWL: u32 = TIMER + 0x28;
const WATCHDOG: u32 = 0x4005_8000;
const DMA: u32 = 0x5000_0000;
const PIO0: u32 = 0x5020_0000;
const SRAM: u32 = 0x2000_0000;

const ALL0: u32 = 0xFFFF_FFFF;
const ALL1: u32 = 0x7FFF;

/// nop, and a branch back to it.
const LOOP: &[u8] = &[0xC0, 0x46, 0xFD, 0xE7];

/// Mask interrupts (cpsid i), set SLEEPDEEP in SCR, enable every interrupt in
/// the NVIC, and then wfi, again and again.
///
/// An interrupt that pends wakes the core, and its handler does not run.
const DEEP_SLEEP: &[u8] = &[
    0x72, 0xB6, 0x04, 0x48, 0x04, 0x21, 0x01, 0x60, 0x03, 0x48, 0x00, 0x21, 0xC9, 0x43, 0x01, 0x60,
    0x30, 0xBF, 0xFD, 0xE7, 0x10, 0xED, 0x00, 0xE0, 0x00, 0xE1, 0x00, 0xE0,
];

fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

fn read(chip: &mut Standalone, address: u32) -> u32 {
    chip.read(address, Size::Word).unwrap()
}

fn cycles(chip: &mut Standalone, cycles: u64) {
    let to = chip.time_of_cycle(chip.cycles() + cycles);
    chip.advance_to(to).unwrap();
}

fn run(chip: &mut Standalone, time: Time) {
    let to = chip.now() + time;
    chip.advance_to(to).unwrap();
}

fn unmodelled(peripheral: &str, what: &'static str) -> Fault {
    let fault = PeripheralFault::Unmodelled { what };
    in_u1(ComponentFault::Peripheral { peripheral: peripheral.into(), fault })
}

/// The fault of an access to `peripheral` without its clock.
fn gated(peripheral: &str) -> Fault {
    unmodelled(peripheral, "an access while its clock is gated")
}

/// Check that the read of a register of `peripheral` that gave `read` found it
/// without its clock.
#[track_caller]
fn assert_gated(read: Result<u32, Fault>, peripheral: &str) {
    let fault = read.expect_err(peripheral);
    match (super::RP2040.without_clock(super::RP2040.of_registers(peripheral)), &fault) {
        (
            Some((by, _)),
            Fault::Component { fault: ComponentFault::Finding { kind, by: named, .. }, .. },
        ) => {
            assert_eq!((*kind, *named), (FindingKind::ClockStopped, by));
        }
        _ => assert_eq!(fault, gated(peripheral)),
    }
}

/// Have the chip run from a 12 MHz crystal, with a tick every microsecond.
fn tick_start(chip: &mut Standalone) {
    use microsim_core::sim::net::Crystal;
    use microsim_core::units::Frequency;
    crystal_add(chip, Crystal::new(Frequency::from_mhz(12)));
    write(chip, XOSC + 0xC, 1);
    write(chip, XOSC, 0xFAB_AA0);
    run(chip, Time::from_us(22));
    write(chip, CLK_REF_CTRL, 2);
    write(chip, WATCHDOG + 0x2C, 1 << 9 | 12);
}

/// Start slice 0 of the PWM, which counts cycles, high for the first 100 of
/// every 1000, with A on GPIO0.
fn pwm_start(chip: &mut Standalone) {
    for name in ["PWM", "IO_BANK0", "PADS_BANK0"] {
        release(chip, name);
    }
    write(chip, IO_BANK0 + 4, 4);
    write(chip, PWM + 0x10, 999);
    write(chip, PWM + 0x0C, 100);
    write(chip, PWM, 1);
}

const PWM_COUNTER: u32 = PWM + 8;

/// A chip whose cores go into deep sleep at once, with the timer out of reset.
fn sleeper() -> Standalone {
    let mut chip = both_running(DEEP_SLEEP);
    release(&mut chip, "TIMER");
    chip
}

/// Every clock is enabled in the SLEEP state after reset, and SLEEP_EN0 and
/// SLEEP_EN1 hold what is written.
///
/// Tables 250 and 251: every bit of SLEEP_EN0, at offset 0x0a8, and bits 14 to
/// 0 of SLEEP_EN1, at 0x0ac, reset to 1, and are RW.
#[test]
fn the_sleep_enables_are_all_set_after_reset_and_hold_what_is_written() {
    let mut chip = chip_running(LOOP);
    assert_eq!((read(&mut chip, SLEEP_EN0), read(&mut chip, SLEEP_EN1)), (ALL0, ALL1));
    write(&mut chip, SLEEP_EN0, 1 << 21);
    write(&mut chip, SLEEP_EN1, ALL0 ^ 1);
    assert_eq!((read(&mut chip, SLEEP_EN0), read(&mut chip, SLEEP_EN1)), (1 << 21, ALL1 ^ 1));
}

/// Each peripheral with a gate cannot be accessed while that is closed, and can
/// again once it is open. An access is a fault, or a finding for those of
/// [`an_access_without_the_clock_does_what_it_does_on_the_chip`].
///
/// Tables 248 and 249 have the bits. What an access does without the clock, the
/// datasheet does not say.
#[test]
fn a_peripheral_without_its_clock_cannot_be_accessed() {
    // Registers that read without a side effect, by the bits of WAKE_EN0 and
    // WAKE_EN1.
    let peripherals = [
        (0, 2, "ADC", 0x4004_C000),
        (0, 3, "BUSCTRL", 0x4003_0000),
        (0, 5, "DMA", DMA),
        (0, 6, "I2C0", 0x4004_4000),
        (0, 7, "I2C1", 0x4004_8000),
        (0, 8, "IO_BANK0", IO_BANK0 + 4),
        (0, 8, "IO_QSPI", 0x4001_8004),
        (0, 10, "VREG_AND_CHIP_RESET", 0x4006_4000),
        (0, 11, "PADS_BANK0", 0x4001_C004),
        (0, 11, "PADS_QSPI", 0x4002_0004),
        (0, 12, "PIO0", PIO0),
        (0, 13, "PIO1", 0x5030_0000),
        (0, 14, "PLL_SYS", 0x4002_8004),
        (0, 15, "PLL_USB", 0x4002_C004),
        (0, 16, "PSM", 0x4001_0000),
        (0, 17, "PWM", PWM),
        (0, 18, "RESETS", 0x4000_C000),
        (0, 20, "ROSC", 0x4006_0000),
        (0, 22, "RTC", 0x4005_C000),
        (0, 23, "SIO", 0xD000_0000),
        (0, 25, "SPI0", 0x4003_C000),
        (0, 27, "SPI1", 0x4004_0000),
        (1, 2, "SYSCFG", 0x4000_4000),
        (1, 3, "SYSINFO", 0x4000_0000),
        (1, 4, "TBMAN", 0x4006_C000),
        (1, 5, "TIMER", TIMERAWL),
        (1, 7, "UART0", UART0 + 0x18),
        (1, 9, "UART1", 0x4003_8018),
        (1, 10, "USBCTRL_REGS", 0x5011_0000),
        (1, 12, "WATCHDOG", WATCHDOG),
        (1, 14, "XOSC", XOSC),
    ];
    for (register, bit, name, address) in peripherals {
        // A finding stops a chip only once.
        let mut chip = chip_running(LOOP);
        tick_start(&mut chip);
        write(&mut chip, 0x4000_F000, 0x01FF_FFFF);
        let register = WAKE_EN0 + 4 * register;
        let before = chip.read(address, Size::Word);
        assert!(before.is_ok(), "{name}: {before:?}");
        // The atomic clear and set.
        write(&mut chip, register + 0x3000, 1 << bit);
        assert_gated(chip.read(address, Size::Word), name);
        if super::RP2040.without_clock(super::RP2040.of_registers(name)).is_none() {
            assert_eq!(chip.write(address, Size::Word, 0), Err(gated(name)));
        }
        write(&mut chip, register + 0x2000, 1 << bit);
        assert!(chip.read(address, Size::Word).is_ok(), "{name}");
    }
}

/// Without the clock a write is lost, and a read gives the register or 0.
///
/// The datasheet does not say so. These are the registers and the values of a
/// program that showed it on an RP2040 B1.
#[test]
fn an_access_without_the_clock_does_what_it_does_on_the_chip() {
    let peripherals = [
        (0, 17, PWM + 0x10, 0x1234, 0x5678, true),
        (0, 6, 0x4004_4004, 0x55, 0x2A, true),
        (0, 22, 0x4005_C004, 0x1214, 0x5618, true),
        (0, 11, 0x4001_C00C, 0x56, 0x5A, true),
        (0, 8, IO_BANK0 + 0x14, 5, 6, true),
        (1, 5, TIMER + 0x38, 1, 2, true),
        (0, 23, 0xD000_0010, 4, 8, true),
        (0, 12, PIO0 + 0xDC, 0x1234, 0x5678, false),
        (0, 25, 0x4003_C010, 0x12, 0x34, false),
        (0, 2, 0x4004_C010, 0x1200, 0x3400, false),
        (1, 9, 0x4003_8024, 0x12, 0x34, false),
    ];
    let mut chip = chip_running(LOOP);
    chip.sim.allow(FindingKind::ClockStopped);
    write(&mut chip, 0x4000_F000, 0x01FF_FFFF);
    for (register, bit, address, first, second, reads) in peripherals {
        let register = WAKE_EN0 + 4 * register;
        write(&mut chip, address, first);
        write(&mut chip, register + 0x3000, 1 << bit);
        cycles(&mut chip, 100);
        let value = if reads { first } else { 0 };
        assert_eq!(read(&mut chip, address), value, "{address:#x}");
        write(&mut chip, address, second);
        assert_eq!(read(&mut chip, address), value, "{address:#x}");
        write(&mut chip, register + 0x2000, 1 << bit);
        cycles(&mut chip, 100);
        assert_eq!(read(&mut chip, address), first, "{address:#x}");
    }
}

/// The USB controller's DPSRAM cannot be accessed without its clock either.
#[test]
fn the_dpsram_cannot_be_accessed_without_its_clock() {
    let mut chip = chip_running(LOOP);
    release(&mut chip, "USBCTRL_REGS");
    write(&mut chip, WAKE_EN1, ALL1 & !(1 << 10));
    assert_eq!(chip.read(0x5010_0000, Size::Word), Err(gated("USBCTRL_REGS")));
    assert_eq!(chip.write(0x5010_0000, Size::Word, 1), Err(gated("USBCTRL_REGS")));
}

/// The clocks of CLOCKS and of the bus fabric stay on while the system is
/// awake, whatever WAKE_EN0 has.
///
/// Section 2.15.3.5.1: "clk_sys_busfabric cannot be disabled in wake mode" and
/// "clk_sys_clocks does not have a wake mode enable".
#[test]
fn the_clocks_of_clocks_and_the_bus_fabric_stay_on_while_awake() {
    let mut chip = chip_running(LOOP);
    write(&mut chip, WAKE_EN0, ALL0 & !(1 << 0 | 1 << 4));
    assert_eq!(read(&mut chip, WAKE_EN0), ALL0 & !(1 << 0 | 1 << 4));
}

/// Gating a memory's clock while the system is awake is a fault: the ROM's, one
/// of an SRAM bank and the XIP's.
#[test]
fn gating_the_clock_of_a_memory_while_awake_is_not_modelled() {
    let fault =
        unmodelled("CLOCKS", "the clock of a memory disabled in wake mode (WAKE_EN0, WAKE_EN1)");
    for (register, bit) in [(WAKE_EN0, 19), (WAKE_EN0, 28), (WAKE_EN1, 1), (WAKE_EN1, 13)] {
        let mut chip = chip_running(LOOP);
        assert_eq!(chip.write(register, Size::Word, !(1 << bit)), Err(fault.clone()));
    }
}

/// ENABLED0 and ENABLED1 read which clocks are enabled: "indicates the state of
/// the clock enable" (tables 252 and 253).
///
/// They reset to 0. What the bit of a clock reads whose generator stops, the
/// datasheet does not say: on an RP2040 B1 it stayed set.
#[test]
fn the_enabled_registers_read_which_clocks_are_enabled() {
    let mut chip = chip_running(LOOP);
    // No generator but those of clk_ref and clk_sys has run.
    let others = (1 << 1 | 1 << 21 | 1 << 24 | 1 << 26, 1 << 6 | 1 << 8 | 1 << 11);
    let enabled = |chip: &mut Standalone| (read(chip, ENABLED0), read(chip, ENABLED1));
    assert_eq!(enabled(&mut chip), (ALL0 & !others.0, ALL1 & !others.1));
    // The ring oscillator is a source of each generator: clk_peri has it as
    // AUXSRC 3, and the others as 2.
    write(&mut chip, CLK_PERI_CTRL, 1 << 11 | 3 << 5);
    for ctrl in [0x54, 0x60, 0x6C] {
        write(&mut chip, CLOCKS + ctrl, 1 << 11 | 2 << 5);
    }
    assert_eq!((read(&mut chip, ENABLED0), read(&mut chip, ENABLED1)), (ALL0, ALL1));
    write(&mut chip, WAKE_EN0, ALL0 & !(1 << 12));
    write(&mut chip, WAKE_EN1, ALL1 & !(1 << 5));
    assert_eq!(read(&mut chip, ENABLED0), ALL0 & !(1 << 12));
    assert_eq!(read(&mut chip, ENABLED1), ALL1 & !(1 << 5));
    assert!(chip.write(ENABLED0, Size::Word, 0).is_err());
    write(&mut chip, WAKE_EN0, ALL0);
    write(&mut chip, WAKE_EN1, ALL1);
    for ctrl in [CLK_PERI_CTRL - CLOCKS, 0x54, 0x60, 0x6C] {
        write(&mut chip, CLOCKS + ctrl, 0);
        assert_eq!(enabled(&mut chip), (ALL0, ALL1));
    }
}

/// The PWM stands still while its clock is gated, and goes on from there.
///
/// Section 2.11.1: "the peripheral will be in the same state as prior to the
/// clock being disabled."
#[test]
fn the_pwm_goes_on_from_where_its_clock_stopped() {
    let mut chip = chip_running(LOOP);
    pwm_start(&mut chip);
    let pin = chip.pad("GPIO0").unwrap();
    cycles(&mut chip, 50);
    let before = read(&mut chip, PWM_COUNTER);
    assert!(before < 100, "the pulse is not over");
    write(&mut chip, WAKE_EN0, ALL0 & !(1 << 17));
    for _ in 0..5 {
        cycles(&mut chip, 300);
        assert_eq!(chip.sim.nets().level(pin), Level::High);
    }
    write(&mut chip, WAKE_EN0, ALL0);
    let after = read(&mut chip, PWM_COUNTER);
    assert!((before..=before + 2).contains(&after), "{before} and then {after}");
    cycles(&mut chip, 100);
    assert_eq!(chip.sim.nets().level(pin), Level::Low);
    assert_eq!(read(&mut chip, PWM_COUNTER), after + 100);
}

/// A PIO block stands still while its clock is gated, and goes on from there.
#[test]
fn a_pio_block_goes_on_from_where_its_clock_stopped() {
    let mut chip = chip_running(LOOP);
    release(&mut chip, "PIO0");
    // mov y, y [31]: each takes 32 cycles, and SM0_ADDR says how far it is.
    for index in 0..32 {
        write(&mut chip, PIO0 + 0x48 + 4 * index, 0xBF42);
    }
    write(&mut chip, PIO0, 1);
    let address = |chip: &mut Standalone| read(chip, PIO0 + 0xD4);
    cycles(&mut chip, 32 * 4 + 10);
    let before = address(&mut chip);
    write(&mut chip, WAKE_EN0, ALL0 & !(1 << 12));
    cycles(&mut chip, 1000);
    write(&mut chip, WAKE_EN0, ALL0);
    assert_eq!(address(&mut chip), before);
    cycles(&mut chip, 32);
    assert_eq!(address(&mut chip), before + 1);
}

/// The timer does not count the ticks that come while it has no clock, and an
/// alarm comes that much later.
#[test]
fn the_timer_does_not_count_without_its_clock() {
    let mut chip = chip_running(LOOP);
    tick_start(&mut chip);
    release(&mut chip, "TIMER");
    write(&mut chip, TIMER + 0x10, 100);
    run(&mut chip, Time::from_us(40));
    let before = read(&mut chip, TIMERAWL);
    write(&mut chip, WAKE_EN1, ALL1 & !(1 << 5));
    run(&mut chip, Time::from_us(500));
    write(&mut chip, WAKE_EN1, ALL1);
    let after = read(&mut chip, TIMERAWL);
    assert!((before..=before + 1).contains(&after), "{before} and then {after}");
    run(&mut chip, Time::from_us(u64::from(100 - after) - 2));
    assert_eq!(read(&mut chip, TIMER + 0x20), 1, "the alarm is armed");
    run(&mut chip, Time::from_us(3));
    assert_eq!(read(&mut chip, TIMER + 0x20), 0);
    assert_eq!(read(&mut chip, TIMER + 0x34), 1, "the alarm has fired");
}

/// A UART whose clocks are gated in the middle of a character goes on with it
/// later. That is reported, as whoever receives it gets another.
#[test]
fn a_uart_goes_on_with_a_character_once_its_clocks_run_again() {
    let mut chip = chip_running(LOOP);
    chip.sim.allow(FindingKind::ClockStopped);
    write(&mut chip, CLK_PERI_CTRL, 1 << 11);
    release(&mut chip, "UART0");
    // A divisor of 4, so a bit of 64 cycles, and 8 bits with FIFOs.
    for (register, value) in [(0x24, 4), (0x2C, 0x70), (0x30, 0x301)] {
        write(&mut chip, UART0 + register, value);
    }
    write(&mut chip, UART0, 0x55);
    let busy = |chip: &mut Standalone| read(chip, UART0 + 0x18) & 1 << 3 != 0;
    cycles(&mut chip, 300);
    let gates = 1 << 6 | 1 << 7;
    write(&mut chip, WAKE_EN1, ALL1 & !gates);
    cycles(&mut chip, 5000);
    write(&mut chip, WAKE_EN1, ALL1);
    cycles(&mut chip, 250);
    assert!(busy(&mut chip), "550 of 640 cycles are over");
    cycles(&mut chip, 120);
    assert!(!busy(&mut chip));
    let found: Vec<_> = chip.sim.findings().iter().map(|found| (found.kind, found.by)).collect();
    assert!(found.contains(&(FindingKind::ClockStopped, "UART0")), "{found:?}");
}

/// The gate of `clk_peri` to one UART leaves the other its clock.
#[test]
fn each_uart_has_its_own_gate_of_the_peripheral_clock() {
    let mut chip = chip_running(LOOP);
    chip.sim.allow(FindingKind::ClockStopped);
    write(&mut chip, CLK_PERI_CTRL, 1 << 11);
    write(&mut chip, WAKE_EN1, ALL1 & !(1 << 8));
    let mut busy = Vec::new();
    for (name, base) in [("UART0", UART0), ("UART1", UART0 + 0x4000)] {
        release(&mut chip, name);
        for (register, value) in [(0x24, 4), (0x2C, 0x70), (0x30, 0x301), (0, 0x55)] {
            write(&mut chip, base + register, value);
        }
        cycles(&mut chip, 700);
        busy.push(read(&mut chip, base + 0x18) & 1 << 3 != 0);
    }
    assert_eq!(busy, [false, true]);
}

/// A UART that is enabled and has `clk_peri` but not `clk_sys` is a fault, as
/// its FIFOs are between the two.
#[test]
fn a_uart_with_only_its_peripheral_clock_is_not_modelled() {
    let mut chip = chip_running(LOOP);
    write(&mut chip, CLK_PERI_CTRL, 1 << 11);
    release(&mut chip, "UART0");
    for (register, value) in [(0x24, 4), (0x2C, 0x70), (0x30, 0x301)] {
        write(&mut chip, UART0 + register, value);
    }
    let what = "a UART that is enabled and has clk_peri without clk_sys";
    let half = chip.write(WAKE_EN1, Size::Word, ALL1 & !(1 << 7));
    assert_eq!(half, Err(unmodelled("CLOCKS", what)));
}

/// The watchdog without its clock is a fault while it is enabled: the datasheet
/// does not say which of its parts `clk_sys` runs.
#[test]
fn the_watchdog_without_its_clock_is_not_modelled_while_it_is_enabled() {
    let mut chip = chip_running(LOOP);
    tick_start(&mut chip);
    write(&mut chip, WATCHDOG + 4, 0xFF_FFFF);
    write(&mut chip, WATCHDOG, 1 << 30);
    let what = "the watchdog without its clock while it is enabled";
    write(&mut chip, WAKE_EN1, ALL1 & !(1 << 12));
    let to = chip.now() + Time::from_us(1);
    assert_eq!(chip.advance_to(to), Err(unmodelled("WATCHDOG", what)));
}

/// The DMA without its clock is a fault while a channel is busy.
#[test]
fn the_dma_without_its_clock_is_not_modelled_while_a_channel_is_busy() {
    let mut chip = chip_running(LOOP);
    release(&mut chip, "DMA");
    dma_start(&mut chip);
    let what = "the DMA without its clock while a channel is busy";
    let closed = chip.write(WAKE_EN0, Size::Word, ALL0 & !(1 << 5));
    assert_eq!(closed, Err(unmodelled("CLOCKS", what)));
}

/// Start a transfer of 10 words in SRAM, one each 600 cycles, as pacing timer 0
/// has it.
fn dma_start(chip: &mut Standalone) {
    write(chip, DMA + 0x420, 1 << 16 | 600);
    write(chip, DMA, SRAM);
    write(chip, DMA + 4, SRAM + 0x100);
    write(chip, DMA + 8, 10);
    write(chip, DMA + 0xC, 0x3B << 15 | 2 << 2 | 1);
}

/// The system is in the SLEEP state while both cores are in deep sleep: the
/// clocks that the sleep enables leave out are off.
///
/// Section 2.11.2: "When in the SLEEP state, the top-level clock gates are
/// masked by the SLEEP_ENx registers". Section 2.11.5.1: "It is necessary to
/// enable deep sleep on both proc0 and proc1 and call __wfi".
#[test]
fn both_cores_in_deep_sleep_give_the_sleep_state() {
    let mut chip = both_running(DEEP_SLEEP);
    write(&mut chip, SLEEP_EN0, ALL0 & !(1 << 17));
    pwm_start(&mut chip);
    assert!(chip.read(PWM_COUNTER, Size::Word).is_ok(), "the cores have not started");
    cycles(&mut chip, 200);
    assert_gated(chip.read(PWM_COUNTER, Size::Word), "PWM");
    assert!(chip.read(PSM_FRCE_OFF, Size::Word).is_ok(), "the PSM has its clock");
}

/// Sleep without SLEEPDEEP gives the SLEEP state too.
///
/// Section 2.11.2 only says "Both processors are asleep". Measured on an RP2040
/// B1, whose PWM stood still while both cores were in WFI with SLEEPDEEP clear.
#[test]
fn both_cores_in_light_sleep_give_the_sleep_state() {
    let mut program = DEEP_SLEEP.to_vec();
    // movs r1, #0 in place of #4.
    program[4] = 0;
    let mut chip = both_running(&program);
    write(&mut chip, SLEEP_EN0, ALL0 & !(1 << 17));
    pwm_start(&mut chip);
    cycles(&mut chip, 200);
    assert_gated(chip.read(PWM_COUNTER, Size::Word), "PWM");
}

/// A core that wakes with its code in the SRAM is a finding if that or the bus
/// fabric had no clock in the SLEEP state, and not if it is another bank.
///
/// Measured on an RP2040 B1: without the clock of all banks the core had a
/// HardFault, and without that of the bus fabric it did not execute the first
/// two instructions that it fetched.
#[test]
fn waking_in_the_sram_without_its_clock_is_a_finding() {
    let (sram_5, fabric) = (1 << 1, 1 << 4);
    for (enable0, enable1, found) in [
        (ALL0, ALL1, 0),
        (ALL0, ALL1 & !sram_5, 0),
        (ALL0 & !(0xF << 28), ALL1, 1),
        (ALL0 & !fabric, ALL1, 1),
    ] {
        // ldr r0, [pc, #0], bx r0 and the address of the program.
        let mut chip = both_running(&[0x00, 0x48, 0x00, 0x47, 0x01, 0x00, 0x00, 0x20]);
        chip.sim.allow(FindingKind::ClockStopped);
        for (address, word) in (SRAM..).step_by(4).zip(DEEP_SLEEP.chunks(4)) {
            write(&mut chip, address, u32::from_le_bytes(word.try_into().unwrap()));
        }
        write(&mut chip, SLEEP_EN0, enable0);
        write(&mut chip, SLEEP_EN1, enable1);
        release(&mut chip, "TIMER");
        cycles(&mut chip, 200);
        assert_eq!(chip.sim.findings().len(), 0);
        // The timer's interrupt, forced.
        write(&mut chip, TIMER + 0x3C, 1);
        cycles(&mut chip, 200);
        let kinds: Vec<_> = chip.sim.findings().iter().map(|finding| finding.kind).collect();
        assert_eq!(kinds, vec![FindingKind::ClockStopped; found], "{enable0:x} {enable1:x}");
    }
}

/// One core in deep sleep does not: "Both processors are asleep" (section
/// 2.11.2).
#[test]
fn one_core_in_deep_sleep_leaves_the_system_awake() {
    // Core 1 goes on: ldr r0, [pc, #...] of SIO_BASE, whose CPUID is the core's
    // number, and a loop if it is not 0.
    let mut program = vec![0x02, 0x48, 0x00, 0x68, 0x00, 0x28, 0xFE, 0xD1, 0x01, 0xE0, 0x00, 0xBF];
    program.extend(0xD000_0000_u32.to_le_bytes());
    // The branch at 8 goes to 0xE, and the program starts at 0x10.
    program[8..10].copy_from_slice(&[0x02, 0xE0]);
    program.extend(DEEP_SLEEP);
    let mut chip = both_running(&program);
    write(&mut chip, SLEEP_EN0, ALL0 & !(1 << 17));
    pwm_start(&mut chip);
    cycles(&mut chip, 200);
    assert!(chip.read(PWM_COUNTER, Size::Word).is_ok());
}

/// A channel of the DMA that is busy keeps the system awake: the SLEEP state
/// needs that "The system DMA has no outstanding transfers on any channel"
/// (section 2.11.2). It comes once the channel is done.
#[test]
fn a_busy_dma_channel_keeps_the_system_awake() {
    let mut chip = both_running(DEEP_SLEEP);
    write(&mut chip, SLEEP_EN0, 0);
    write(&mut chip, SLEEP_EN1, 0);
    release(&mut chip, "DMA");
    dma_start(&mut chip);
    cycles(&mut chip, 3000);
    assert!(read(&mut chip, DMA + 8) > 0, "the transfer is not over");
    cycles(&mut chip, 4000);
    assert_eq!(chip.read(DMA + 8, Size::Word), Err(gated("DMA")));
}

/// An interrupt that wakes a core ends the SLEEP state: "RP2040 exits the SLEEP
/// state when either processor is awoken by an interrupt" (section 2.11.2), and
/// the clocks are those of the wake enables again.
#[test]
fn an_interrupt_ends_the_sleep_state() {
    let mut chip = sleeper();
    tick_start(&mut chip);
    // The timer alone keeps its clock, with its tick.
    write(&mut chip, TIMER + 0x38, 1);
    write(&mut chip, TIMER + 0x10, 1000);
    pwm_start(&mut chip);
    // The cores were in the SLEEP state already, with every clock.
    write(&mut chip, SLEEP_EN0, 1);
    write(&mut chip, SLEEP_EN1, 1 << 5);
    run(&mut chip, Time::from_us(900));
    assert_gated(chip.read(PWM_COUNTER, Size::Word), "PWM");
    run(&mut chip, Time::from_us(200));
    assert!(chip.read(PWM_COUNTER, Size::Word).is_ok());
    assert_eq!(read(&mut chip, TIMER + 0x34), 1, "the alarm has fired");
}

/// An interrupt of a pin ends the SLEEP state without IO_BANK0's clock, as
/// `low_power_sleep_until_gpio_pin_state` of the Pico SDK needs.
#[test]
fn a_pin_ends_the_sleep_state_without_the_clock_of_its_bank() {
    use microsim_core::sim::net::{Drive, Electrical};
    let mut chip = both_running(DEEP_SLEEP);
    pwm_start(&mut chip);
    let pin = chip.pad("GPIO5").unwrap();
    let rails = chip.rails;
    let bench = chip.sim.component_build("bench", None);
    let host = bench.on(rails).driver_add(pin, Electrical::PLACEHOLDER);
    chip.sim.drive(host, Drive::Low);
    // PROC0_INTE0, with EDGE_HIGH of GPIO5, in bits 23 to 20.
    write(&mut chip, IO_BANK0 + 0x100, 1 << 23);
    write(&mut chip, SLEEP_EN0, 0);
    write(&mut chip, SLEEP_EN1, 0);
    cycles(&mut chip, 300);
    assert_gated(chip.read(PWM_COUNTER, Size::Word), "PWM");
    chip.sim.drive(host, Drive::High);
    cycles(&mut chip, 10);
    assert!(chip.read(PWM_COUNTER, Size::Word).is_ok());
}

/// Sleep while the power-on state machine holds processor 1 in reset is a
/// fault if the sleep enables matter: whether a core in reset counts as asleep,
/// the datasheet does not say.
#[test]
fn sleep_with_processor_1_in_reset_is_not_modelled() {
    let mut chip = both_running(DEEP_SLEEP);
    write(&mut chip, PSM_FRCE_OFF, 1 << 16);
    cycles(&mut chip, 100);
    // Every sleep enable is set until here, so that nothing would change.
    let what = "sleep while processor 1 is held in reset";
    write(&mut chip, SLEEP_EN0, 0);
    let to = chip.now() + Time::from_us(1);
    assert_eq!(chip.advance_to(to), Err(unmodelled("CLOCKS", what)));
}

/// The SLEEP state without the clock of CLOCKS is a fault while the frequency
/// counter counts.
#[test]
fn the_sleep_state_during_a_frequency_count_is_not_modelled() {
    let mut chip = both_running(DEEP_SLEEP);
    write(&mut chip, CLOCKS + 0x80, 6500);
    write(&mut chip, CLOCKS + 0x90, 15);
    write(&mut chip, FC0_SRC, 3);
    write(&mut chip, SLEEP_EN0, !1);
    let to = chip.now() + Time::from_us(100);
    let what = "the frequency counter in the SLEEP state without the clock of CLOCKS";
    assert_eq!(chip.advance_to(to), Err(unmodelled("CLOCKS", what)));
}

/// The RTC without `clk_rtc` is a fault while it is enabled.
#[test]
fn gating_the_clock_of_an_enabled_rtc_is_not_modelled() {
    let mut chip = chip_running(LOOP);
    write(&mut chip, CLOCKS + 0x70, 65_000 << 8);
    write(&mut chip, CLK_RTC_CTRL, 1 << 11 | 2 << 5);
    release(&mut chip, "RTC");
    write(&mut chip, 0x4005_C000, 99);
    write(&mut chip, 0x4005_C00C, 1);
    let what = "a change of clk_rtc while the RTC is enabled or a write is on its way to it";
    let closed = chip.write(WAKE_EN0, Size::Word, ALL0 & !(1 << 21));
    assert_eq!(closed, Err(unmodelled("CLOCKS", what)));
}

/// A reset opens every gate again, as the registers reset to all ones (tables
/// 248 to 251).
#[test]
fn a_reset_opens_every_gate() {
    let mut chip = chip_running(LOOP);
    pwm_start(&mut chip);
    write(&mut chip, WAKE_EN0, ALL0 & !(1 << 17));
    write(&mut chip, SLEEP_EN0, 0);
    chip.reset(Reset::External).unwrap();
    cycles(&mut chip, 10);
    assert_eq!((read(&mut chip, WAKE_EN0), read(&mut chip, SLEEP_EN0)), (ALL0, ALL0));
    pwm_start(&mut chip);
    let before = read(&mut chip, PWM_COUNTER);
    cycles(&mut chip, 100);
    assert!(read(&mut chip, PWM_COUNTER) >= before + 100);
}
