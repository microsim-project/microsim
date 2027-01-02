//! The low-power modes of the LPC55S69 against the user manual, UM11126 rev 2.8
//! chapters 13 and 14.
//!
//! The tests call the boot ROM's `set_lowpower_mode` as NXP's `fsl_power.c`
//! does.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::{ANACTRL, Bench, PMC, RTC, SYSCON};
use crate::cpu1;
use crate::pll::{PLL1, bandwidth, configure};

/// The second word of the tree of the ROM's functions for the power, by
/// `fsl_power.c`.
const SET_LOWPOWER_MODE: u32 = 0x1300_1208;

/// The mailbox of the program below: the function to call, how often it has
/// returned, the last interrupt, and what its handler writes where, to clear
/// the request.
const CALL: u32 = 0x2000_0000;
const RETURNS: u32 = CALL + 4;
const LAST: u32 = CALL + 8;
const CLEAR_ADDR: u32 = CALL + 12;
const CLEAR_VALUE: u32 = CALL + 16;
/// `LPC_LOWPOWER_T`.
const CONFIG: u32 = 0x2000_0100;

/// The words of `LPC_LOWPOWER_T`.
const PDCTRL0: usize = 1;
const SRAMRETCTRL: usize = 2;
const WAKEUPSRC: usize = 6;
const WAKEUPINT: usize = 8;
const HWWAKE: usize = 10;
/// LPMODE of CFG.
const DEEP_SLEEP: u32 = 1;
/// All blocks off but the DC-DC converter, the bias and the LDO of the
/// memories, as `POWER_EnterDeepSleep` has it with nothing excluded.
const ALL_OFF: u32 = !(1 << 0 | 1 << 1 | 1 << 16);
/// Bits of PDCTRL0 and of `exclude_from_pd` (table 321).
const PD_FRO1M: u32 = 1 << 4;
const PD_FRO192M: u32 = 1 << 5;
const PD_FRO32K: u32 = 1 << 6;
const PD_XTAL32K: u32 = 1 << 7;

const STATUS: u32 = PMC + 0x04;
const PDRUNCFG0: u32 = PMC + 0xB8;
const PDRUNCFGCLR0: u32 = PMC + 0xC8;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const CLOCK_CTRL: u32 = SYSCON + 0xA18;
const CTIMERCLKSEL0: u32 = SYSCON + 0x26C;

const FLASH: u32 = 0x4003_4000;
const PINT: u32 = 0x4000_4000;
const PINT_IRQ: u32 = 4;
const UTICK: u32 = 0x4000_E000;
const UTICK_IRQ: u32 = 8;
const CTIMER0: u32 = 0x4000_8000;
const RTC_IRQ: u32 = 29;
const OSTIMER_IRQ: u32 = 38;
const RTC_EN: u32 = 1 << 7;
const ALARM1HZ: u32 = 1 << 2;

/// The pin that wakes the chip, by PINT, and the one that the handler toggles.
const BUTTON: u32 = 1;

/// A chip at 12 MHz that calls the function whose address a test writes to
/// CALL, with CONFIG, and whose handler of any interrupt toggles PIO0_0.
/// PIO0_1 is the first input of PINT, which a rising edge triggers.
fn chip() -> (Bench, DriverId) {
    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 14, 4, 0
            .rept 60
            .word handler
            .endr
            .thumb_func
        main:
            ldr r7, =0x20000000
        wait:
            ldr r6, [r7]
            cmp r6, #0
            beq wait
            add r0, r7, #0x100
            ldr r6, [r6]
            blx r6
            ldr r0, [r7, #4]
            adds r0, #1
            str r0, [r7, #4]
            movs r0, #0
            str r0, [r7]
            b wait
            .thumb_func
        handler:
            ldr r1, =0x4008E300
            movs r0, #1
            str r0, [r1]
            ldr r1, =0x20000000
            mrs r0, ipsr
            subs r0, #16
            str r0, [r1, #8]
            ldrd r2, r3, [r1, #12]
            str r3, [r2]
            dsb
            bx lr
        "
    ));
    // INPUTMUX, IOCON, both ports and PINT.
    b.write(AHBCLKCTRLSET0, 1 << 11 | 1 << 13 | 3 << 14 | 1 << 18);
    b.write(0x4008_E000, 1);
    let button = b.driver_add("PIO0_1");
    b.drive(button, Drive::Low);
    b.write(0x4000_1000 + 4 * BUTTON, 1 << 8);
    b.write(0x4000_60C0, BUTTON);
    b.write(PINT + 0x08, 1);
    (b, button)
}

/// Have the chip go into deep-sleep mode with the blocks `off` powered down,
/// until the interrupt `irq`, whose handler writes `value` to `addr`.
fn deep_sleep(b: &mut Bench, off: u32, irq: u32, [addr, value]: [u32; 2]) {
    let source = 1 << (irq % 32);
    let word = irq as usize / 32;
    b.write(CLEAR_ADDR, addr);
    b.write(CLEAR_VALUE, value);
    let words =
        [(0, DEEP_SLEEP), (PDCTRL0, off), (WAKEUPSRC + word, source), (WAKEUPINT + word, source)];
    call(b, &words);
}

/// Call the ROM with a configuration of `words`, and let it run for a while.
fn call(b: &mut Bench, words: &[(usize, u32)]) {
    for at in 0..15 {
        b.write(CONFIG + 4 * at, 0);
    }
    for &(at, value) in words {
        b.write(CONFIG + 4 * at as u32, value);
    }
    b.write(CALL, SET_LOWPOWER_MODE);
    b.wait(Time::from_us(50)).unwrap();
}

/// What a call of the ROM with `words` stops the run with.
fn call_refusal(b: &mut Bench, words: &[(usize, u32)]) -> String {
    for &(at, value) in words {
        b.write(CONFIG + 4 * at as u32, value);
    }
    b.write(CALL, SET_LOWPOWER_MODE);
    b.wait(Time::from_us(50)).unwrap_err().to_string()
}

const PINT_CLEAR: [u32; 2] = [PINT + 0x24, 1];

/// The words of deep-sleep mode until PIO0_1 rises.
const UNTIL_BUTTON: [(usize, u32); 4] =
    [(0, DEEP_SLEEP), (PDCTRL0, ALL_OFF), (WAKEUPSRC, 1 << PINT_IRQ), (WAKEUPINT, 1 << PINT_IRQ)];

fn until_button(b: &mut Bench) {
    deep_sleep(b, ALL_OFF, PINT_IRQ, PINT_CLEAR);
    assert_eq!(b.read(RETURNS), 0);
}

fn press(b: &mut Bench, button: DriverId) {
    b.drive(button, Drive::High);
    b.wait(Time::from_us(100)).unwrap();
}

/// Section 13.3.4.3, and the data sheet rev 2.5 table 28: 64 us, typically,
/// from a pin interrupt to the first instructions of its handler.
#[test]
fn a_pin_interrupt_wakes_the_chip_from_deep_sleep_mode_in_64_us() {
    let (mut b, button) = chip();
    until_button(&mut b);
    b.wait(Time::from_ms(10)).unwrap();
    assert_eq!((b.read(RETURNS), b.level("PIO0_0")), (0, Level::Low));
    let pressed = b.0.now();
    press(&mut b, button);
    assert_eq!((b.read(RETURNS), b.read(LAST)), (1, PINT_IRQ));
    let pad = b.0.pad("PIO0_0").unwrap();
    let edge = b.0.sim.nets().changes_in(pad, pressed..).next().unwrap().time;
    let us = (edge - pressed).as_ps() / 1_000_000;
    assert!((64..=68).contains(&us), "{us} us");
    assert_eq!(b.findings(), []);
}

/// Section 13.3.4: "The CPUs state and registers, peripheral registers, and
/// internal SRAM values are maintained, and the GPIO logic levels of the pins
/// are maintained."
#[test]
fn deep_sleep_mode_keeps_the_rams_the_registers_and_the_pins() {
    let (mut b, button) = chip();
    for (addr, value) in [(0x0400_0000, 1), (0x2003_0000, 2), (0x2004_3000, 3)] {
        b.write(addr, value);
    }
    b.write(0x4008_E200, 1);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!(b.level("PIO0_0"), Level::High);
    until_button(&mut b);
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.level("PIO0_0"), Level::High);
    press(&mut b, button);
    assert_eq!(b.read(RETURNS), 1);
    for (addr, value) in [(0x0400_0000, 1), (0x2003_0000, 2), (0x2004_3000, 3)] {
        assert_eq!(b.read(addr), value);
    }
    assert_eq!(b.read(0x4000_60C0), BUTTON);
}

/// Table 296: BOOTMODE.
#[test]
fn status_has_that_the_chip_woke_from_deep_sleep_mode() {
    let (mut b, button) = chip();
    assert_eq!(b.read(STATUS), 1);
    until_button(&mut b);
    press(&mut b, button);
    assert_eq!(b.read(STATUS), 1 << 18 | 1);
    b.0.reset(Reset::External).unwrap();
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.read(STATUS), 1);
}

/// Section 13.3.4.3: "Using a reset from the RESET pin". The clocks run as
/// after any reset.
#[test]
fn a_reset_ends_deep_sleep_mode() {
    let (mut b, _) = chip();
    until_button(&mut b);
    // The RAM keeps what it holds, and the program is not to sleep again.
    b.write(CALL, 0);
    b.0.reset(Reset::External).unwrap();
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.read(STATUS), b.read(RETURNS)), (1, 0));
    b.write(AHBCLKCTRLSET1, 1 << 10);
    b.write(CLOCK_CTRL, 1 << 2);
    b.write(UTICK, 100);
    b.wait(Time::from_us(200)).unwrap();
    assert_eq!(b.read(UTICK + 0x04) & 1, 1);
}

/// Table 323: "the associated peripheral cannot be a wake up source during
/// deep-sleep", and section 14.4: the interrupts that the NVIC has enabled are
/// those of the wake-up sources.
#[test]
fn only_an_interrupt_that_is_a_wake_up_source_ends_deep_sleep_mode() {
    let (mut b, button) = chip();
    deep_sleep(&mut b, ALL_OFF, RTC_IRQ, PINT_CLEAR);
    press(&mut b, button);
    assert_eq!(b.read(RETURNS), 0);
}

/// An interrupt that is requested already keeps the chip out of the mode, as
/// WFI does not wait then.
#[test]
fn a_pending_wake_up_source_keeps_the_chip_out_of_deep_sleep_mode() {
    let (mut b, button) = chip();
    press(&mut b, button);
    deep_sleep(&mut b, ALL_OFF, PINT_IRQ, PINT_CLEAR);
    assert_eq!((b.read(RETURNS), b.read(LAST)), (1, PINT_IRQ));
    assert_eq!(b.read(STATUS), 1);
}

/// `b` with the alarm of the RTC a second from now.
fn alarm_set(b: &mut Bench) {
    b.write(AHBCLKCTRLSET0, 1 << 23);
    b.write(RTC, 0);
    b.write(RTC + 0x04, 1);
    b.write(RTC, RTC_EN);
}

/// Sections 13.3.4.3 and 14.5.1.1: the RTC's alarm is a wake-up source, with
/// the 32 kHz FRO left on.
#[test]
fn the_alarm_of_the_rtc_wakes_the_chip_from_deep_sleep_mode() {
    let (mut b, _) = chip();
    alarm_set(&mut b);
    deep_sleep(&mut b, ALL_OFF & !PD_FRO32K, RTC_IRQ, [RTC, RTC_EN | ALARM1HZ]);
    b.wait(Time::from_ms(990)).unwrap();
    assert_eq!(b.read(RETURNS), 0);
    b.wait(Time::from_ms(20)).unwrap();
    assert_eq!((b.read(RETURNS), b.read(LAST)), (1, RTC_IRQ));
    assert_eq!(b.findings(), []);
}

/// The timer on the 32 kHz FRO, which neither OSC32KPD, nor the RTC nor
/// `exclude_from_pd` has run.
#[test]
fn the_os_event_timer_without_its_oscillator_in_deep_sleep_mode_is_a_finding() {
    let (mut b, _) = chip();
    b.rtc_oscillator_off();
    b.write(PDRUNCFGCLR0, PD_FRO32K);
    b.write(AHBCLKCTRLSET1, 1 << 1);
    b.write(PMC + 0x9C, 1 << 3 | 1 << 1);
    b.write(0x4002_D01C, 1 << 1);
    b.0.sim.allow(FindingKind::ClockStopped);
    until_button(&mut b);
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "OSTIMER")]);
}

/// Table 323: bit 38. The timer's OSC32KPD has the oscillator run.
#[test]
fn the_os_event_timer_wakes_the_chip_from_deep_sleep_mode() {
    let (mut b, _) = chip();
    b.write(AHBCLKCTRLSET1, 1 << 1);
    b.write(PMC + 0x9C, 1 << 1);
    // The count 328 in Gray code.
    b.write(0x4002_D010, 328 ^ 328 >> 1);
    b.write(0x4002_D014, 0);
    b.wait(Time::from_us(1)).unwrap();
    b.write(0x4002_D01C, 1 << 1);
    deep_sleep(&mut b, ALL_OFF & !PD_FRO32K, OSTIMER_IRQ, [0x4002_D01C, 3]);
    b.wait(Time::from_ms(9)).unwrap();
    assert_eq!(b.read(RETURNS), 0);
    b.wait(Time::from_ms(2)).unwrap();
    assert_eq!((b.read(RETURNS), b.read(LAST)), (1, OSTIMER_IRQ));
}

/// Table 321: the 1 MHz FRO is a block that deep-sleep mode can leave on. The
/// micro-tick timer then counts on, and otherwise goes on after the mode.
#[test]
fn the_micro_tick_timer_runs_in_deep_sleep_mode_if_its_oscillator_does() {
    for (off, wakes) in [(ALL_OFF & !PD_FRO1M, true), (ALL_OFF, false)] {
        let (mut b, _) = chip();
        b.write(AHBCLKCTRLSET1, 1 << 10);
        b.write(CLOCK_CTRL, 1 << 2);
        b.write(UTICK, 1000);
        deep_sleep(&mut b, off, UTICK_IRQ, [UTICK + 0x04, 1]);
        b.wait(Time::from_ms(5)).unwrap();
        assert_eq!(b.read(RETURNS), u32::from(wakes), "{off:#x}");
    }
}

/// Section 13.3.4: "The main clock and all peripheral clocks are disabled", and
/// "standard Counter/Timers [...] can be left running", from an oscillator
/// that stays on.
#[test]
fn a_ctimer_stands_still_in_deep_sleep_mode_but_on_an_oscillator_that_runs() {
    const FRO_96M: u32 = 3;
    for (select, off, runs) in [
        (0, ALL_OFF & !PD_FRO192M, false),
        (FRO_96M, ALL_OFF, false),
        (FRO_96M, ALL_OFF & !PD_FRO192M, true),
    ] {
        let (mut b, button) = chip();
        b.write(AHBCLKCTRLSET1, 1 << 26);
        b.write(ANACTRL + 0x10, 0x4080_D01A);
        b.write(CTIMERCLKSEL0, select);
        b.write(CTIMER0 + 0x04, 1);
        deep_sleep(&mut b, off, PINT_IRQ, PINT_CLEAR);
        b.wait(Time::from_ms(10)).unwrap();
        press(&mut b, button);
        assert_eq!(b.read(RETURNS), 1);
        let count = b.read(CTIMER0 + 0x08);
        assert_eq!(count > 900_000, runs, "{select} {off:#x}: {count}");
    }
}

/// Table 321: the PLLs are powered down. PDRUNCFG0 is as before after the mode,
/// and the PLL locks again.
#[test]
fn a_pll_is_off_in_deep_sleep_mode_and_locks_again_after_it() {
    const PLL1STAT: u32 = SYSCON + 0x564;
    let (mut b, button) = chip();
    configure(&mut b, PLL1, 0, (1, 30, 2), bandwidth(17, 8));
    b.write(PDRUNCFGCLR0, PLL1.power);
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.read(PLL1STAT) & 1, 1);
    let powered = b.read(PDRUNCFG0);
    until_button(&mut b);
    b.wait(Time::from_ms(1)).unwrap();
    b.drive(button, Drive::High);
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!(b.read(PLL1STAT) & 1, 0);
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.read(PLL1STAT) & 1, 1);
    assert_eq!(b.read(PDRUNCFG0), powered);
}

/// The 32 kHz crystal goes on if `exclude_from_pd` has it, and starts anew
/// otherwise.
#[test]
fn a_crystal_that_deep_sleep_mode_powers_down_starts_anew() {
    for (off, runs) in [(ALL_OFF & !PD_XTAL32K, true), (ALL_OFF, false)] {
        let (mut b, button) = chip();
        b.crystal_add("XTAL32K", 32_768, Some(Time::from_ms(5)));
        b.rtc_oscillator_off();
        b.write(PDRUNCFGCLR0, PD_XTAL32K);
        b.wait(Time::from_ms(6)).unwrap();
        assert_eq!(b.read(PMC + 0x74) & 1, 1);
        deep_sleep(&mut b, off, PINT_IRQ, PINT_CLEAR);
        press(&mut b, button);
        assert_eq!(b.read(PMC + 0x74) & 1, u32::from(runs));
        b.wait(Time::from_ms(6)).unwrap();
        assert_eq!(b.read(PMC + 0x74) & 1, 1);
    }
}

/// Section 26.3: "It is recommended that the MRT counters are stopped before
/// entering in deep-sleep low power mode". Here they stand still in it.
#[test]
fn the_mrt_counting_in_deep_sleep_mode_is_a_finding() {
    let (mut b, _) = chip();
    b.write(AHBCLKCTRLSET1, 1);
    b.write(0x4000_D008, 1);
    b.write(0x4000_D000, 12_000);
    b.0.sim.allow(FindingKind::ClockStopped);
    until_button(&mut b);
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "MRT")]);
}

#[test]
fn the_sctimer_counting_in_deep_sleep_mode_is_a_finding() {
    let (mut b, _) = chip();
    b.write(AHBCLKCTRLSET1, 1 << 2);
    // CTRL_L and CTRL_H without HALT.
    b.write(0x4008_5004, 0);
    b.0.sim.allow(FindingKind::ClockStopped);
    until_button(&mut b);
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "SCT")]);
}

/// Section 13.2.3: "Power modes are controlled exclusively via a power API".
#[test]
fn deep_sleep_without_the_boot_rom_is_a_fault() {
    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 14, 4, 0
            .thumb_func
        main:
            ldr r0, =0xE000ED10
            movs r1, #4
            str r1, [r0]
            dsb
            wfi
            b .
        "
    ));
    let fault = b.wait(Time::from_us(10)).unwrap_err().to_string();
    assert!(fault.contains("without the boot ROM's set_lowpower_mode"), "{fault}");
}

#[test]
fn the_modes_and_options_without_a_model_are_faults() {
    for (change, why) in [
        ((0, 2), "power-down mode"),
        ((0, 3), "deep power-down mode"),
        ((HWWAKE, 1), "hardware_wake_ctrl"),
        ((SRAMRETCTRL, 1 << 15), "a reserved bit"),
        ((WAKEUPSRC, 1 << 12), "a wake-up source that deep-sleep mode does not have"),
    ] {
        let (mut b, _) = chip();
        let words: Vec<_> = UNTIL_BUTTON.into_iter().chain([change]).collect();
        let fault = call_refusal(&mut b, &words);
        assert!(fault.contains(why), "{fault}");
    }
}

/// "The main clock to FRO12M" is what `POWER_EnterLowPower` sets before the
/// call.
#[test]
fn deep_sleep_mode_on_another_clock_than_the_12_mhz_fro_is_a_fault() {
    let (mut b, _) = chip();
    b.write(SYSCON + 0x380, 1);
    let fault = call_refusal(&mut b, &UNTIL_BUTTON);
    assert!(fault.contains("on another system clock than the 12 MHz FRO"), "{fault}");
}

/// What the manual does not say, or what the model does not have.
#[test]
fn deep_sleep_mode_with_something_at_work_is_a_fault() {
    /// What starts it, before the call or just after it, and what the fault
    /// says.
    type Case<'a> = (bool, &'a [(u32, u32)], &'a str);
    const TABLE: u32 = 0x2000_1000;
    let cases: [Case; 6] = [
        // CPU1 at "b .".
        (
            false,
            &[
                (TABLE, 0x2000_A000),
                (TABLE + 4, TABLE + 0x101),
                (TABLE + 0x100, 0xE7FE_E7FE),
                (cpu1::CPUCFG, 6),
                (cpu1::CPBOOT, TABLE),
                (cpu1::CPUCTRL, 0xC0C4_0008),
            ],
            "while CPU1 is out of reset",
        ),
        // DMA0 has a channel that waits for its trigger.
        (
            false,
            &[
                (AHBCLKCTRLSET0, 1 << 20),
                (0x4008_2000, 1),
                (0x4008_2008, 0x2000_0400),
                (0x4008_2020, 1),
                (0x4008_2400, 0),
                (0x4008_2408, 1),
            ],
            "with a transfer of a DMA to come",
        ),
        // The flash controller erases a page.
        (
            true,
            &[(FLASH + 0x10, 0x4000), (FLASH + 0x14, 0x4000), (FLASH, 4)],
            "during a flash command",
        ),
        // The PUF starts its SRAM.
        (false, &[(AHBCLKCTRLSET2, 1 << 23), (0x4003_B108, 1)], "PUF"),
        // The hash engine reads 100 blocks.
        (
            true,
            &[
                (AHBCLKCTRLSET2, 1 << 18),
                (0x400A_4000, 2 | 1 << 4),
                (0x400A_4014, TABLE),
                (0x400A_4010, 100 << 16 | 1),
            ],
            "HASH",
        ),
        // A device on USB0 with its pull-up on.
        (
            false,
            &[
                (0x4000_1000 + 4 * 22, 1 << 8 | 7),
                (AHBCLKCTRLSET1, 1 << 25),
                (AHBCLKCTRLSET2, 1 << 17 | 1 << 27),
                (0x400A_205C, 1 << 16),
                (PDRUNCFGCLR0, 1 << 11),
                (ANACTRL + 0x10, 0x4080_D01A),
                (SYSCON + 0x398, 1),
                (SYSCON + 0x2A8, 3),
                (0x4008_4000, 1 << 16 | 1 << 7),
            ],
            "the device is connected",
        ),
    ];
    for (is_late, writes, why) in cases {
        let (mut b, _) = chip();
        let _ = b.usb_host();
        for &(at, value) in &UNTIL_BUTTON {
            b.write(CONFIG + 4 * at as u32, value);
        }
        if is_late {
            // The CPU is in the ROM by then, and has not come to its WFI.
            b.write(CALL, SET_LOWPOWER_MODE);
            b.wait(Time::from_us(3)).unwrap();
        }
        for &(addr, value) in writes {
            b.write(addr, value);
        }
        b.write(CALL, SET_LOWPOWER_MODE);
        let fault = b.wait(Time::from_us(50)).expect_err(why).to_string();
        assert!(fault.contains(why), "{fault}");
    }
}

/// Tables 302, 308 and 314, and sections 4.5.6 and 4.5.70: the registers that
/// `fsl_power.c` sets around a low-power mode.
#[test]
fn the_registers_for_the_low_power_modes_hold_what_the_power_library_writes() {
    let (mut b, _) = chip();
    for (addr, reset, value) in [
        (PMC + 0x40, 1, 3),
        (PMC + 0x90, 0, 1 << 12 | 3 << 1),
        (PMC + 0xD4, 1, 0x1FF),
        (SYSCON + 0x48, 0, 0x3F3F),
    ] {
        assert_eq!(b.read(addr), reset, "{addr:#x}");
        b.write(addr, value);
        assert_eq!(b.read(addr), value, "{addr:#x}");
        b.refusal(addr, 1 << 20);
    }
    assert_eq!(b.read(SYSCON + 0x704), 0x0050_C000);
    assert!(b.refusal(SYSCON + 0x48, 1 << 31).contains("NMI"));
    b.0.reset(Reset::External).unwrap();
    b.wait(Time::from_us(10)).unwrap();
    // REFFASTWKUP is "Reset by: PoR".
    assert_eq!(b.read(PMC + 0x40), 3);
    for (addr, reset) in [(PMC + 0x90, 0), (PMC + 0xD4, 1), (SYSCON + 0x48, 0)] {
        assert_eq!(b.read(addr), reset, "{addr:#x}");
    }
}
