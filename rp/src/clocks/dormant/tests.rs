//! Tests of the DORMANT state on a whole chip, whose registers the test reads
//! and writes, as a debugger would. Quotes, sections and tables are of
//! RP2040-datasheet build 4c5ccacb2c2f.

use microsim_arm::mcu::Standalone;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::units::Frequency;

use crate::tests::{chip_with_xosc, release};

const CLOCKS: u32 = 0x4000_8000;
const CLK_GPOUT0_CTRL: u32 = CLOCKS;
const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
const CLK_PERI_CTRL: u32 = CLOCKS + 0x48;
const CLK_RTC_CTRL: u32 = CLOCKS + 0x6C;
const RESUS_CTRL: u32 = CLOCKS + 0x78;
const FC0_SRC: u32 = CLOCKS + 0x94;
const IO_BANK0: u32 = 0x4001_4000;
const INTR1: u32 = IO_BANK0 + 0xF4;
const WAKE_INTE1: u32 = IO_BANK0 + 0x164;
const WAKE_INTF1: u32 = IO_BANK0 + 0x174;
const WAKE_INTS1: u32 = IO_BANK0 + 0x184;
const XOSC: u32 = 0x4002_4000;
const XOSC_STATUS: u32 = XOSC + 0x04;
const XOSC_DORMANT: u32 = XOSC + 0x08;
const PLL_SYS: u32 = 0x4002_8000;
const PWM: u32 = 0x4005_0000;
const TIMER: u32 = 0x4005_4000;
const ALARM0: u32 = TIMER + 0x10;
const TIMERAWL: u32 = TIMER + 0x28;
const TIMER_INTR: u32 = TIMER + 0x34;
const WATCHDOG: u32 = 0x4005_8000;
const RTC: u32 = 0x4005_C000;
const ROSC_DORMANT: u32 = 0x4006_000C;
const PIO0: u32 = 0x5020_0000;

const DORMANT: u32 = 1_668_246_881;
const WAKE: u32 = 2_002_873_189;

/// The bits of GPIO15 in the registers of its interrupts.
const LEVEL_LOW: u32 = 1 << 28;
const LEVEL_HIGH: u32 = 1 << 29;
const EDGE_LOW: u32 = 1 << 30;
const EDGE_HIGH: u32 = 1 << 31;

/// The delay that the chips here have in STARTUP: 256 periods of 12 MHz.
const DELAY: Time = Time::from_ps(21_333_333);

const MS: Time = Time::from_ms(1);

#[track_caller]
fn read(chip: &mut Standalone, address: u32) -> u32 {
    chip.read(address, Size::Word).unwrap()
}

#[track_caller]
fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

/// Assert that going dormant raises a fault with `text`, at once or as the
/// chip goes on.
#[track_caller]
fn assert_refused(mut chip: Standalone, address: u32, text: &str) {
    let written = chip.write(address, Size::Word, DORMANT);
    let fault = written.and_then(|()| chip.advance_to(chip.sim.now() + MS).map(drop));
    let fault = fault.unwrap_err().to_string();
    assert!(fault.contains(text), "{fault}");
}

fn wait(chip: &mut Standalone, time: Time) {
    let until = chip.sim.now() + time;
    chip.advance_to(until).unwrap();
}

/// A driver of the pin `name`, which drives it low.
fn host(chip: &mut Standalone, name: &str) -> DriverId {
    let (rails, net) = (chip.rails, chip.pad(name).unwrap());
    let mut host = chip.sim.component_build("host", None).on(rails);
    let driver = host.driver_add(net, Electrical::PLACEHOLDER);
    chip.sim.drive(driver, Drive::Low);
    driver
}

/// A chip whose ROM loops and whose clk_ref and clk_sys run from a crystal of
/// 12 MHz, with a tick every microsecond, and a host that has GPIO15 low.
fn chip() -> (Standalone, DriverId) {
    let mut chip = chip_with_xosc();
    write(&mut chip, CLK_REF_CTRL, 2);
    write(&mut chip, WATCHDOG + 0x2C, 1 << 9 | 12);
    let driver = host(&mut chip, "GPIO15");
    for name in ["IO_BANK0", "PADS_BANK0", "TIMER"] {
        release(&mut chip, name);
    }
    wait(&mut chip, Time::from_us(10));
    (chip, driver)
}

/// Have the chip go dormant for 50 ms, until the host drives GPIO15 high.
/// Returns when it does.
fn sleep(chip: &mut Standalone, host: DriverId) -> Time {
    write(chip, XOSC_DORMANT, DORMANT);
    wait(chip, MS * 50);
    let at = chip.sim.now();
    chip.sim.drive(host, Drive::High);
    at
}

/// Assert that the chip, which went dormant at `cycle`, runs from `start` on.
#[track_caller]
fn assert_starts(chip: &mut Standalone, cycle: u64, start: Time) {
    chip.advance_to(start - Time::from_ns(2)).unwrap();
    assert!(chip.cycles() <= cycle + 3, "{} cycles", chip.cycles() - cycle);
    chip.advance_to(start + Time::from_us(1)).unwrap();
    assert!((cycle + 9..cycle + 18).contains(&chip.cycles()), "{}", chip.cycles() - cycle);
}

/// Section 2.16.5: the chip "is woken from DORMANT mode by an interrupt either
/// from an external event such as an edge on a GPIO pin". Section 2.11.3: "GPIO
/// event (high/low level or rising/falling edge)", which restarts the
/// oscillator "and ungates the oscillator output once it is stable". Section
/// 2.16.5: "the restart time is longer due to the startup delay".
#[test]
fn a_pin_wakes_the_chip_by_any_of_its_events_after_the_startup_delay() {
    for (from, event) in [
        (Drive::Low, EDGE_HIGH),
        (Drive::Low, LEVEL_HIGH),
        (Drive::High, EDGE_LOW),
        (Drive::High, LEVEL_LOW),
    ] {
        let (mut chip, host) = chip();
        chip.sim.drive(host, from);
        wait(&mut chip, Time::from_us(1));
        write(&mut chip, INTR1, EDGE_LOW | EDGE_HIGH);
        write(&mut chip, WAKE_INTE1, event);
        let cycle = chip.cycles();
        write(&mut chip, XOSC_DORMANT, DORMANT);
        wait(&mut chip, MS * 50);
        let woken = chip.sim.now();
        chip.sim.drive(host, if from == Drive::Low { Drive::High } else { Drive::Low });
        assert_starts(&mut chip, cycle, woken + DELAY);
        assert_eq!(read(&mut chip, XOSC_STATUS), 1 << 31 | 1 << 12 | 1);
        // An edge is held, and a level is as it is.
        assert_eq!(read(&mut chip, WAKE_INTS1), event);
    }
}

/// Section 2.17.7: "If ROSC is chosen then the frequency is less precise but
/// the start-up time is very short (approximately 1 μs)". Section 2.17.2: "It
/// will retain the frequency setting when entering and exiting the DORMANT
/// state".
#[test]
fn a_chip_on_the_ring_oscillator_restarts_after_a_microsecond() {
    let (mut chip, host) = chip();
    write(&mut chip, CLK_REF_CTRL, 0);
    write(&mut chip, 0x4006_0000, 0xFAB_FA7);
    wait(&mut chip, Time::from_us(1));
    write(&mut chip, WAKE_INTE1, EDGE_HIGH);
    let cycle = chip.cycles();
    write(&mut chip, ROSC_DORMANT, DORMANT);
    wait(&mut chip, MS * 50);
    let woken = chip.sim.now();
    chip.sim.drive(host, Drive::High);
    assert_starts(&mut chip, cycle, woken + Time::from_us(1));
    assert_eq!(chip.chip.clock().hz(), 10_660_000);
}

/// Section 2.16.5: "If no IRQ is configured before going into DORMANT mode the
/// XOSC or ROSC will never restart". An interrupt for a processor is none.
#[test]
fn a_chip_without_a_wake_stands_still() {
    let (mut chip, host) = chip();
    // PROC0_INTE1.
    write(&mut chip, IO_BANK0 + 0x104, EDGE_HIGH);
    let cycle = chip.cycles();
    sleep(&mut chip, host);
    wait(&mut chip, MS * 100_000);
    assert!(chip.cycles() <= cycle + 3);
}

/// A pulse that is over before the oscillator runs wakes the chip for good.
///
/// Section 2.19.3: "The edge interrupts are stored in the INTR register".
#[test]
fn a_short_pulse_wakes_the_chip() {
    let (mut chip, host) = chip();
    write(&mut chip, WAKE_INTE1, EDGE_HIGH);
    let cycle = chip.cycles();
    let woken = sleep(&mut chip, host);
    chip.driver_schedule(host, Drive::Low, woken + Time::from_ns(50));
    assert_starts(&mut chip, cycle, woken + DELAY);
    assert_eq!(read(&mut chip, INTR1) & 0xF << 28, EDGE_HIGH | EDGE_LOW | LEVEL_LOW);
}

/// Tables 315 to 326: DORMANT_WAKE_INTE, DORMANT_WAKE_INTF and
/// DORMANT_WAKE_INTS have GPIO15 in the bits that the processors' have it. They
/// reset to 0. Embassy clears a pin's bits when it lets go of the pin, in
/// `drop` of `Flex` in embassy-rp 0.9.0.
#[test]
fn the_wake_has_enables_forces_and_a_status_of_its_own() {
    let (mut chip, host) = chip();
    for register in (0x160..0x190).step_by(4) {
        assert_eq!(read(&mut chip, IO_BANK0 + register), 0);
    }
    write(&mut chip, WAKE_INTE1, EDGE_HIGH | LEVEL_HIGH);
    chip.sim.drive(host, Drive::High);
    wait(&mut chip, Time::from_us(1));
    assert_eq!(read(&mut chip, WAKE_INTS1), EDGE_HIGH | LEVEL_HIGH);
    // PROC0_INTS1 and PROC1_INTS1.
    assert_eq!([0x124, 0x154].map(|status| read(&mut chip, IO_BANK0 + status)), [0; 2]);
    write(&mut chip, INTR1, EDGE_HIGH);
    assert_eq!(read(&mut chip, WAKE_INTS1), LEVEL_HIGH);
    // The alias for the atomic clear.
    write(&mut chip, WAKE_INTE1 + 0x3000, 0xF << 28);
    assert_eq!(read(&mut chip, WAKE_INTS1), 0);
    write(&mut chip, WAKE_INTF1, EDGE_LOW);
    assert_eq!(read(&mut chip, WAKE_INTS1), EDGE_LOW);
}

/// Section 2.11.3: in the DORMANT state "all clocks (and all oscillators) are
/// disabled", so the tick generator makes no ticks for the timer. "System state
/// is retained", and so an alarm comes as much later.
#[test]
fn the_timer_and_its_alarms_lose_the_time() {
    let (mut chip, host) = chip();
    write(&mut chip, WAKE_INTE1, EDGE_HIGH);
    for _ in 0..3 {
        write(&mut chip, INTR1, EDGE_HIGH | EDGE_LOW);
        write(&mut chip, TIMER_INTR, 1);
        let (before, at) = (read(&mut chip, TIMERAWL), chip.sim.now());
        write(&mut chip, ALARM0, before + 100);
        sleep(&mut chip, host);
        // The edge after the write is the one that waits.
        let awake = Time::from_ps(83_333);
        let start = at + awake + MS * 50 + DELAY;
        chip.advance_to(start + Time::from_us(90)).unwrap();
        let time = read(&mut chip, TIMERAWL);
        assert!((before + 89..=before + 91).contains(&time), "{}", time - before);
        assert_eq!(read(&mut chip, TIMER_INTR), 0);
        wait(&mut chip, Time::from_us(11));
        assert_eq!(read(&mut chip, TIMER_INTR), 1);
        chip.sim.drive(host, Drive::Low);
        wait(&mut chip, Time::from_us(1));
    }
}

/// As above. The watchdog counts the same ticks.
#[test]
fn the_watchdog_loses_the_time() {
    let (mut chip, host) = chip();
    write(&mut chip, WAKE_INTE1, EDGE_HIGH);
    // LOAD, twice 1000 µs by erratum RP2040-E1, and ENABLE of CTRL.
    write(&mut chip, WATCHDOG + 4, 2000);
    write(&mut chip, WATCHDOG, 1 << 30);
    let woken = sleep(&mut chip, host);
    // Nothing is selected, so it only sets TIMER in REASON as it fires.
    chip.advance_to(woken + DELAY + Time::from_us(997)).unwrap();
    assert_eq!(read(&mut chip, WATCHDOG + 8), 0);
    wait(&mut chip, Time::from_us(6));
    assert_eq!(read(&mut chip, WATCHDOG + 8), 1);
}

/// Section 2.11.3: the DORMANT state stops all clocks, so the PWM and the PIO
/// hold what they drive, and go on from there.
#[test]
fn the_pwm_and_the_pio_stand_still() {
    let (mut chip, host) = chip();
    for name in ["PWM", "PIO0"] {
        release(&mut chip, name);
    }
    // Slice 0, high for the first 6 of every 12 cycles, with A on GPIO0.
    write(&mut chip, IO_BANK0 + 4, 4);
    write(&mut chip, PWM + 0x10, 11);
    write(&mut chip, PWM + 0x0C, 6);
    write(&mut chip, PWM, 1);
    // set pins, 1 [5] and set pins, 0 [5], on GPIO1.
    write(&mut chip, IO_BANK0 + 0xC, 6);
    write(&mut chip, PIO0 + 0x48, 0xE501);
    write(&mut chip, PIO0 + 0x4C, 0xE500);
    write(&mut chip, PIO0 + 0xCC, 1 << 12);
    write(&mut chip, PIO0 + 0xDC, 1 << 26 | 1 << 5);
    write(&mut chip, PIO0 + 0xD8, 0xE081);
    write(&mut chip, PIO0, 1);
    wait(&mut chip, Time::from_us(10));
    write(&mut chip, WAKE_INTE1, EDGE_HIGH);
    let pins = ["GPIO0", "GPIO1"].map(|name| chip.pad(name).unwrap());
    let edges =
        |chip: &Standalone| pins.map(|pin| chip.nets().changes_in(pin, ..=chip.sim.now()).count());
    write(&mut chip, XOSC_DORMANT, DORMANT);
    wait(&mut chip, Time::from_us(1));
    let before = edges(&chip);
    wait(&mut chip, MS * 50);
    assert_eq!(edges(&chip), before);
    chip.sim.drive(host, Drive::High);
    wait(&mut chip, DELAY);
    let started = edges(&chip);
    for (started, before) in started.into_iter().zip(before) {
        assert!(started <= before + 1);
    }
    // One period of 12 cycles each microsecond.
    wait(&mut chip, Time::from_us(10));
    for (after, started) in edges(&chip).into_iter().zip(started) {
        assert!((19..=21).contains(&(after - started)), "{}", after - started);
    }
}

/// Start the RTC on a clock of 1 Hz on GPIO20, at one second to midnight, with
/// an alarm when its seconds are `sec`.
fn rtc_start(chip: &mut Standalone, sec: u32) {
    let clock = host(chip, "GPIO20");
    let from = chip.sim.now();
    chip.sim.drive(clock, Drive::Clock(Square::new(Frequency::from_hz(1), from)));
    release(chip, "RTC");
    write(chip, IO_BANK0 + 4 + 8 * 20, 8);
    write(chip, CLK_RTC_CTRL, 1 << 11 | 4 << 5);
    write(chip, RTC + 0x04, 2026 << 12 | 12 << 8 | 31);
    write(chip, RTC + 0x08, 4 << 24 | 23 << 16 | 59 << 8 | 59);
    write(chip, RTC + 0x0C, 1 << 4 | 1);
    write(chip, RTC + 0x14, 1 << 28 | sec);
    write(chip, RTC + 0x10, 1 << 28);
    write(chip, RTC + 0x24, 1);
}

/// Section 2.11.3: "if relying on the RTC (Section 4.8. RTC) to wake from the
/// DORMANT state, the RTC must have some external clock source. The RTC accepts
/// clock frequencies as low as 1 Hz". It counts on meanwhile, as section
/// 2.15.2.3 has it: external clocks "are not affected by SLEEP mode or DORMANT
/// mode".
#[test]
fn an_alarm_of_the_rtc_wakes_the_chip() {
    let (mut chip, _) = chip();
    let from = chip.sim.now();
    rtc_start(&mut chip, 3);
    let cycle = chip.cycles();
    write(&mut chip, XOSC_DORMANT, DORMANT);
    // The writes arrive with the clock's second edge after them. The first
    // second ends with the fourth, and three later it is three past midnight.
    let edge = from + MS * 7000;
    chip.advance_to(edge - MS).unwrap();
    assert!(chip.cycles() <= cycle + 3);
    chip.advance_to(edge + Time::from_us(30)).unwrap();
    assert!((cycle + 9..cycle + 120).contains(&chip.cycles()), "{}", chip.cycles() - cycle);
    assert_eq!(read(&mut chip, RTC + 0x1C), 5 << 24 | 3);
    assert_eq!(read(&mut chip, RTC + 0x18), 2027 << 12 | 1 << 8 | 1);
}

/// As above. The RTC's interrupt wakes, and not its alarm alone, and a pin that
/// comes first does.
#[test]
fn a_pin_wakes_the_chip_before_an_alarm_of_the_rtc_does() {
    for enabled in [0, 1] {
        let (mut chip, host) = chip();
        rtc_start(&mut chip, 3);
        write(&mut chip, RTC + 0x24, enabled);
        write(&mut chip, WAKE_INTE1, LEVEL_HIGH);
        let cycle = chip.cycles();
        write(&mut chip, XOSC_DORMANT, DORMANT);
        wait(&mut chip, MS * if enabled == 1 { 2000 } else { 9000 });
        let woken = chip.sim.now();
        chip.sim.drive(host, Drive::High);
        assert_starts(&mut chip, cycle, woken + DELAY);
    }
}

/// Table 192: HAD_RUN, bit 16 of CHIP_RESET. Section 2.12.1.1 has RUN hold the
/// chip in reset, after which it runs from the ring oscillator.
#[test]
fn a_low_run_pin_resets_a_dormant_chip() {
    let (mut chip, _) = chip();
    let run = host(&mut chip, "RUN");
    chip.sim.drive(run, Drive::High);
    wait(&mut chip, Time::from_us(1));
    write(&mut chip, XOSC_DORMANT, DORMANT);
    wait(&mut chip, MS * 50);
    let cycle = chip.cycles();
    chip.sim.drive(run, Drive::Low);
    wait(&mut chip, MS);
    assert!(chip.chip.held_in_reset());
    chip.sim.drive(run, Drive::High);
    wait(&mut chip, Time::from_us(10));
    assert_eq!(chip.chip.clock().hz(), 6_500_000);
    assert!(chip.cycles() > cycle + 50);
    assert_eq!(read(&mut chip, 0x4006_4008) >> 16 & 1, 1);
}

/// Tables 262 and 269: "An invalid write will also select WAKE". The value
/// after a write is not given, and the reset value is "undef".
#[test]
fn any_other_value_in_dormant_leaves_the_oscillator_running() {
    for register in [XOSC_DORMANT, ROSC_DORMANT] {
        let (mut chip, _) = chip();
        for value in [WAKE, 0, DORMANT ^ 1] {
            let cycle = chip.cycles();
            write(&mut chip, register, value);
            wait(&mut chip, Time::from_us(1));
            assert!(chip.cycles() > cycle + 9);
        }
        assert!(chip.read(register, Size::Word).is_err());
    }
}

/// Section 2.11.3: "the one providing the processor clock must be stopped last
/// because it will stop software from executing". The model has only the last.
#[test]
fn stopping_an_oscillator_that_the_chip_does_not_run_from_is_not_modelled() {
    let other = "DORMANT of an oscillator that clk_ref and clk_sys do not both run from";
    assert_refused(chip().0, ROSC_DORMANT, other);
    assert_refused(crate::tests::chip(), XOSC_DORMANT, other);
}

/// Section 2.15.2.4: PLLs that are left running "will be corrupted and will
/// generate out of control clocks".
#[test]
fn a_pll_that_runs_on_entry_is_not_modelled() {
    let (mut chip, _) = chip();
    write(&mut chip, PLL_SYS + 0x8, 125);
    write(&mut chip, PLL_SYS + 0x4, 0x0C);
    assert_refused(chip, XOSC_DORMANT, "a PLL running");
}

/// What else runs from the clocks that stop, or needs them, is a fault.
#[test]
fn what_is_at_work_on_other_clocks_on_entry_is_not_modelled() {
    for (writes, text) in [
        (&[(CLK_PERI_CTRL, 1 << 11 | 4 << 5)][..], "a clock generator enabled"),
        (&[(CLK_GPOUT0_CTRL, 1 << 11 | 5 << 5)], "a clock generator enabled"),
        (&[(RESUS_CTRL, 1 << 8 | 0xFF)], "the resus circuit enabled"),
        // FC0_REF_KHZ, and the count of clk_sys.
        (&[(CLOCKS + 0x80, 12_000), (FC0_SRC, 9)], "while the frequency counter counts"),
    ] {
        let (mut chip, _) = chip();
        for &(register, value) in writes {
            write(&mut chip, register, value);
        }
        assert_refused(chip, XOSC_DORMANT, text);
    }
    // clk_peri from clk_sys stands still with it.
    let (mut chip, _) = chip();
    write(&mut chip, CLK_PERI_CTRL, 1 << 11);
    write(&mut chip, XOSC_DORMANT, DORMANT);
    wait(&mut chip, MS);
}

/// A chip does not stop while a pin requests the wake already, by its level or
/// as it is forced. It does once the pin no longer does.
///
/// The datasheet does not say so. It is as on an RP2040 B1, for both
/// oscillators.
#[test]
fn a_chip_whose_wake_is_requested_already_runs_on() {
    for ring in [false, true] {
        for (register, event) in [(WAKE_INTE1, LEVEL_LOW), (WAKE_INTF1, EDGE_LOW)] {
            let (mut chip, _) = chip();
            let dormant = if ring { ROSC_DORMANT } else { XOSC_DORMANT };
            if ring {
                write(&mut chip, CLK_REF_CTRL, 0);
                wait(&mut chip, Time::from_us(1));
            }
            write(&mut chip, register, event);
            let cycle = chip.cycles();
            write(&mut chip, dormant, DORMANT);
            wait(&mut chip, MS);
            assert!(chip.cycles() > cycle + 1000, "{}", chip.cycles() - cycle);
            // STABLE, bit 31 of STATUS.
            assert_eq!(read(&mut chip, XOSC_STATUS) >> 31, 1);
            write(&mut chip, register, 0);
            let cycle = chip.cycles();
            write(&mut chip, dormant, DORMANT);
            wait(&mut chip, MS);
            assert!(chip.cycles() <= cycle + 3, "{}", chip.cycles() - cycle);
        }
    }
}

/// Section 2.11.3: "the RTC must have some external clock source".
#[test]
fn an_rtc_on_a_clock_of_the_chip_is_not_modelled() {
    let (mut chip, _) = chip();
    release(&mut chip, "RTC");
    // CLK_RTC_DIV for 46875 Hz, CLK_RTC_CTRL for the crystal, and RTC_ENABLE.
    write(&mut chip, CLOCKS + 0x70, 256 << 8);
    write(&mut chip, CLK_RTC_CTRL, 1 << 11 | 3 << 5);
    write(&mut chip, RTC, 46_874);
    write(&mut chip, RTC + 0x0C, 1);
    assert_refused(chip, XOSC_DORMANT, "while the RTC runs from a clock that is not a pin's");
}

/// The datasheet does not say whether an interrupt that is requested already
/// wakes the chip.
#[test]
fn an_rtc_that_requests_its_interrupt_on_entry_is_not_modelled() {
    let (mut chip, _) = chip();
    rtc_start(&mut chip, 3);
    write(&mut chip, RTC + 0x28, 1);
    assert_refused(chip, XOSC_DORMANT, "while the RTC requests its interrupt");
}

/// Section 2.16.5: "the startup delay" is that of STARTUP, with X4 (table 263).
#[test]
fn the_restart_takes_the_delay_that_startup_has() {
    let mut chip = crate::tests::chip_with_crystal();
    write(&mut chip, XOSC + 0xC, 1 << 20 | 47);
    write(&mut chip, XOSC, 0xFAB_AA0);
    wait(&mut chip, MS * 5);
    write(&mut chip, CLK_REF_CTRL, 2);
    let driver = host(&mut chip, "GPIO15");
    for name in ["IO_BANK0", "PADS_BANK0"] {
        release(&mut chip, name);
    }
    write(&mut chip, WAKE_INTE1, LEVEL_HIGH);
    let cycle = chip.cycles();
    let woken = sleep(&mut chip, driver);
    // 47 * 256 * 4 periods.
    assert_starts(&mut chip, cycle, woken + Time::from_ps(4_010_666_666));
    assert_eq!(chip.nets().level(chip.pad("GPIO15").unwrap()), Level::High);
}
