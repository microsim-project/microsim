//! Tests of the frequency counter on a whole chip, whose registers the test
//! reads and writes, as a debugger would. Quotes, sections and tables are of
//! RP2040-datasheet build 4c5ccacb2c2f.

use microsim_arm::mcu::Standalone;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Square};
use microsim_core::units::Frequency;

use crate::tests::{chip_with_xosc, release};

const CLOCKS: u32 = 0x4000_8000;
const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
const CLK_REF_DIV: u32 = CLOCKS + 0x34;
const CLK_SYS_CTRL: u32 = CLOCKS + 0x3C;
const CLK_PERI_CTRL: u32 = CLOCKS + 0x48;
const CLK_USB_CTRL: u32 = CLOCKS + 0x54;
const CLK_ADC_CTRL: u32 = CLOCKS + 0x60;
const CLK_RTC_CTRL: u32 = CLOCKS + 0x6C;
const CLK_RTC_DIV: u32 = CLOCKS + 0x70;
const FC0_REF_KHZ: u32 = CLOCKS + 0x80;
const FC0_MIN_KHZ: u32 = CLOCKS + 0x84;
const FC0_MAX_KHZ: u32 = CLOCKS + 0x88;
const FC0_DELAY: u32 = CLOCKS + 0x8C;
const FC0_INTERVAL: u32 = CLOCKS + 0x90;
const FC0_SRC: u32 = CLOCKS + 0x94;
const FC0_STATUS: u32 = CLOCKS + 0x98;
const FC0_RESULT: u32 = CLOCKS + 0x9C;
const PLL_SYS: u32 = 0x4002_8000;
const PLL_USB: u32 = 0x4002_C000;
const PLL_PWR: u32 = 0x4;
const XOSC_CTRL: u32 = 0x4002_4000;
const ROSC_DIV: u32 = 0x4006_0010;
const GPIO20_CTRL: u32 = 0x4001_40A4;
const GPIO22_CTRL: u32 = 0x4001_40B4;

/// The bits of FC0_STATUS (table 246).
const PASS: u32 = 1 << 0;
const DONE: u32 = 1 << 4;
const RUNNING: u32 = 1 << 8;
const WAITING: u32 = 1 << 12;
const FAIL: u32 = 1 << 16;
const SLOW: u32 = 1 << 20;
const FAST: u32 = 1 << 24;
const DIED: u32 = 1 << 28;

const ENABLE: u32 = 1 << 11;

/// The sources that the tests count (table 245).
const NULL: u32 = 0;
const SRC_PLL_SYS: u32 = 1;
const SRC_XOSC: u32 = 5;
const SRC_GPIN0: u32 = 6;
const SRC_SYS: u32 = 9;

#[track_caller]
fn read(chip: &mut Standalone, address: u32) -> u32 {
    chip.read(address, Size::Word).unwrap()
}

#[track_caller]
fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

/// The text of the fault that the write raises.
#[track_caller]
fn refusal(chip: &mut Standalone, address: u32, value: u32) -> String {
    chip.write(address, Size::Word, value).unwrap_err().to_string()
}

fn wait(chip: &mut Standalone, time: Time) -> Result<(), String> {
    let until = chip.now() + time;
    chip.advance_to(until).map(|_| ()).map_err(|fault| fault.to_string())
}

/// Start the PLL at `base`, whose VCO is at 12 MHz times `fbdiv`, with the post
/// dividers `post`.
fn pll_start(chip: &mut Standalone, base: u32, fbdiv: u32, post: [u32; 2]) {
    write(chip, base + 0x8, fbdiv);
    write(chip, base + 0xC, post[0] << 16 | post[1] << 12);
    write(chip, base + PLL_PWR, 0x04);
    crate::tests::pll_lock(chip);
}

/// A chip whose clk_ref is the crystal's 12 MHz and whose clk_sys is the ring
/// oscillator's 6.5 MHz, with FC0_REF_KHZ as clk_ref is.
fn chip() -> Standalone {
    let mut chip = chip_with_xosc();
    write(&mut chip, CLK_SYS_CTRL, 2 << 5 | 1);
    write(&mut chip, CLK_REF_CTRL, 2);
    write(&mut chip, FC0_REF_KHZ, 12_000);
    chip
}

/// [`chip`], with an oscillator of `hz` on GPIN0, which is GPIO20.
fn chip_with_gpin0(hz: u64) -> (Standalone, DriverId) {
    let mut chip = chip();
    release(&mut chip, "IO_BANK0");
    release(&mut chip, "PADS_BANK0");
    write(&mut chip, GPIO20_CTRL, 8);
    write(&mut chip, GPIO22_CTRL, 8);
    let (net, rails) = (chip.pad("GPIO20").unwrap(), chip.rails);
    let mut u2 = chip.sim.component_build("U2", None).on(rails);
    let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
    let clock = Square::new(Frequency::from_hz(hz), chip.now() + Time::from_ns(30));
    chip.sim.drive(driver, Drive::Clock(clock));
    (chip, driver)
}

/// Count `src` over the interval that `interval` selects, and return FC0_RESULT
/// in units of 1/32 kHz.
#[track_caller]
fn count(chip: &mut Standalone, src: u32, interval: u32) -> u32 {
    write(chip, FC0_INTERVAL, interval);
    write(chip, FC0_SRC, src);
    wait(chip, Time::from_us((1 << interval) + 2)).unwrap();
    assert_eq!(read(chip, FC0_STATUS) & DONE, DONE);
    read(chip, FC0_RESULT)
}

/// Tables 240 to 247 have the registers after reset: FC0_MAX_KHZ at 0x1ffffff,
/// FC0_DELAY at 1, FC0_INTERVAL at 8 and the others at 0.
#[test]
fn nothing_has_been_counted_after_reset() {
    let mut chip = crate::tests::chip();
    let expected = [0, 0, 0x01FF_FFFF, 1, 8, 0, 0, 0];
    for (register, value) in (FC0_REF_KHZ..=FC0_RESULT).step_by(4).zip(expected) {
        assert_eq!(read(&mut chip, register), value, "{register:#x}");
    }
}

/// Tables 240 to 244: FC0_REF_KHZ has 20 bits, FC0_MIN_KHZ and FC0_MAX_KHZ 25,
/// FC0_DELAY 3 and FC0_INTERVAL 4. The Pico SDK writes 0xffffffff to
/// FC0_MAX_KHZ.
#[test]
fn the_settings_keep_the_bits_that_they_have() {
    let mut chip = crate::tests::chip();
    let expected = [0x000F_FFFF, 0x01FF_FFFF, 0x01FF_FFFF, 7, 15];
    for (register, value) in (FC0_REF_KHZ..).step_by(4).zip(expected) {
        write(&mut chip, register, 0xFFFF_FFFF);
        assert_eq!(read(&mut chip, register), value, "{register:#x}");
    }
}

/// Table 245 has the clock of each value of FC0_SRC. Table 247: KHZ is bits 29
/// to 5 of FC0_RESULT. Over 1 ms, an edge is 1 kHz.
///
/// The PLLs are at 125 MHz and 48 MHz, and clk_rtc is the crystal oscillator's
/// 12 MHz over 256.
#[test]
fn every_clock_of_the_chip_can_be_counted() {
    let (mut chip, _) = chip_with_gpin0(25_000_000);
    pll_start(&mut chip, PLL_SYS, 125, [6, 2]);
    pll_start(&mut chip, PLL_USB, 100, [5, 5]);
    write(&mut chip, CLK_PERI_CTRL, ENABLE | 1 << 5);
    write(&mut chip, CLK_USB_CTRL, ENABLE);
    write(&mut chip, CLK_ADC_CTRL, ENABLE | 3 << 5);
    write(&mut chip, CLK_RTC_DIV, 256 << 8);
    write(&mut chip, CLK_RTC_CTRL, ENABLE | 3 << 5);
    let expected = [
        (SRC_PLL_SYS, 125_000),
        (2, 48_000),
        (3, 6_500),
        (4, 6_500),
        (SRC_XOSC, 12_000),
        (SRC_GPIN0, 25_000),
        (8, 12_000),
        (SRC_SYS, 6_500),
        (10, 125_000),
        (11, 48_000),
        (12, 12_000),
        (13, 46),
    ];
    for (src, khz) in expected {
        assert_eq!(count(&mut chip, src, 10), khz << 5, "{src}");
        assert_eq!(read(&mut chip, FC0_SRC), src);
    }
    assert!(chip.sim.findings().is_empty());
}

/// Table 207: the longer the interval, the better the accuracy, from 2048 kHz
/// at an INTERVAL of 0 to 62.5 Hz at 15. Each is two edges over the interval of
/// 2^INTERVAL / 1024 ms. Table 247: FRAC is the lowest 5 bits of FC0_RESULT.
///
/// The clock on the pin is at 12.345678 MHz.
#[test]
fn a_longer_interval_gives_a_better_accuracy() {
    let (mut chip, _) = chip_with_gpin0(12_345_678);
    write(&mut chip, FC0_REF_KHZ, 12_000);
    // At the shorter intervals 12000 kHz have no whole number of cycles.
    for interval in 5..=15 {
        let hz = f64::from(count(&mut chip, SRC_GPIN0, interval)) / 32.0 * 1_000.0;
        let accuracy = 2_048_000.0 / f64::from(1 << interval);
        let error = 12_345_678.0 - hz;
        assert!((0.0..accuracy / 2.0).contains(&error), "{interval}: {hz}");
    }
}

/// Section 2.15.4: "The interval is defined by counting cycles of clk_ref".
/// Table 243: the delay is "measured in multiples of the reference clock
/// period". Table 246: RUNNING is bit 8 of FC0_STATUS and DONE bit 4.
///
/// Over an INTERVAL of 10 that is FC0_REF_KHZ cycles: 1 ms of 12 MHz, and 2 ms
/// of 6 MHz with the same FC0_REF_KHZ.
#[test]
fn a_count_takes_its_delay_and_its_interval_in_cycles_of_clk_ref() {
    for (divider, us) in [(1, 1_000), (2, 2_000)] {
        for delay in [0, 7] {
            let mut chip = chip();
            write(&mut chip, CLK_REF_DIV, divider << 8);
            write(&mut chip, FC0_DELAY, delay);
            write(&mut chip, FC0_INTERVAL, 10);
            write(&mut chip, FC0_SRC, SRC_XOSC);
            let delayed = Time::from_ns(u64::from(delay * divider) * 1_000 / 12);
            let end = chip.now() + Time::from_us(us) + delayed;
            assert_eq!(read(&mut chip, FC0_STATUS), RUNNING);
            chip.advance_to(end - Time::from_ns(400)).unwrap();
            assert_eq!(read(&mut chip, FC0_STATUS), RUNNING, "{divider} {delay}");
            chip.advance_to(end + Time::from_ns(400)).unwrap();
            assert_eq!(read(&mut chip, FC0_STATUS), DONE | PASS, "{divider} {delay}");
            // With a reference that is half as fast as FC0_REF_KHZ says, the
            // result is twice as high.
            assert_eq!(read(&mut chip, FC0_RESULT) >> 5, 12_000 * divider);
        }
    }
}

/// Section 2.15.6.2: "the PASS bit in FC0_STATUS will be set when DONE is set
/// if the frequency is within the specified range. Otherwise, either the FAST
/// or SLOW bit will be set", and "If any of DIED, FAST, or SLOW are set then
/// FAIL will be set".
#[test]
fn a_clock_passes_if_it_is_within_the_range() {
    for (min, max, status) in [
        (0, 0x01FF_FFFF, PASS),
        (12_000, 12_000, PASS),
        (12_001, 13_000, SLOW | FAIL),
        (11_000, 11_999, FAST | FAIL),
    ] {
        let mut chip = chip();
        write(&mut chip, FC0_MIN_KHZ, min);
        write(&mut chip, FC0_MAX_KHZ, max);
        count(&mut chip, SRC_XOSC, 10);
        assert_eq!(read(&mut chip, FC0_STATUS), DONE | status, "{min} {max}");
    }
}

/// Section 2.15.6.2: "If the programmer attempts to count a stopped clock, or
/// the clock stops running then the DIED bit will be set". Table 246: WAITING
/// is "Waiting for test clock to start". The Pico SDK has of the counter that
/// "It runs even if the source is NULL".
///
/// The PLLs are off, GPIN1 has no clock and clk_peri is disabled.
#[test]
fn a_stopped_clock_has_died() {
    let (mut chip, _) = chip_with_gpin0(25_000_000);
    for src in [NULL, SRC_PLL_SYS, 2, 7, 10] {
        write(&mut chip, FC0_SRC, src);
        assert_eq!(read(&mut chip, FC0_STATUS), RUNNING | WAITING, "{src}");
        wait(&mut chip, Time::from_us(260)).unwrap();
        assert_eq!(read(&mut chip, FC0_STATUS), DONE | DIED | FAIL, "{src}");
        assert_eq!(read(&mut chip, FC0_RESULT), 0, "{src}");
    }
}

/// The crystal oscillator gives no clock while it is disabled.
#[test]
fn the_disabled_crystal_oscillator_has_died() {
    let mut chip = chip();
    write(&mut chip, CLK_REF_CTRL, 0);
    write(&mut chip, XOSC_CTRL, 0xD1_EAA0);
    write(&mut chip, FC0_REF_KHZ, 6_500);
    count(&mut chip, SRC_XOSC, 10);
    assert_eq!(read(&mut chip, FC0_STATUS), DONE | DIED | FAIL);
}

/// Section 2.15.6.2, as above: a PLL that is powered down, and a clock on a pin
/// that stops, half way through the interval of 1 ms.
#[test]
fn a_clock_that_stops_during_the_count_has_died() {
    let (mut chip, driver) = chip_with_gpin0(25_000_000);
    pll_start(&mut chip, PLL_SYS, 125, [6, 2]);
    write(&mut chip, FC0_INTERVAL, 10);
    for src in [SRC_PLL_SYS, SRC_GPIN0] {
        write(&mut chip, FC0_SRC, src);
        wait(&mut chip, Time::from_us(500)).unwrap();
        match src {
            SRC_PLL_SYS => write(&mut chip, PLL_SYS + PLL_PWR, 0x2D),
            _ => chip.sim.drive(driver, Drive::Low),
        }
        wait(&mut chip, Time::from_us(510)).unwrap();
        assert_eq!(read(&mut chip, FC0_STATUS), DONE | DIED | FAIL, "{src}");
    }
}

/// The datasheet does not say what the counter makes of a clock that changes.
#[test]
fn a_change_of_either_clock_during_the_count_stops_the_run() {
    let counted = "a change of the clock that the frequency counter counts";
    let (mut chip, driver) = chip_with_gpin0(25_000_000);
    write(&mut chip, FC0_SRC, SRC_GPIN0);
    let clock = Square::new(Frequency::from_mhz(20), chip.now() + Time::from_us(2));
    chip.sim.drive(driver, Drive::Clock(clock));
    let fault = wait(&mut chip, Time::from_us(10)).unwrap_err();
    assert!(fault.contains(counted), "{fault}");

    let mut chip = self::chip();
    write(&mut chip, FC0_SRC, SRC_SYS);
    write(&mut chip, ROSC_DIV, 0xAA0 + 8);
    let fault = wait(&mut chip, Time::from_us(10)).unwrap_err();
    assert!(fault.contains(counted), "{fault}");

    let mut chip = self::chip();
    write(&mut chip, FC0_SRC, SRC_SYS);
    write(&mut chip, CLK_REF_DIV, 2 << 8);
    let fault = wait(&mut chip, Time::from_us(10)).unwrap_err();
    assert!(fault.contains("a change of clk_ref during a frequency count"), "{fault}");
}

/// A change after the count is over does nothing to its result.
#[test]
fn a_change_of_the_clock_after_the_count_leaves_its_result() {
    let (mut chip, driver) = chip_with_gpin0(25_000_000);
    assert_eq!(count(&mut chip, SRC_GPIN0, 10) >> 5, 25_000);
    chip.sim.drive(driver, Drive::Low);
    write(&mut chip, CLK_REF_DIV, 2 << 8);
    wait(&mut chip, Time::from_us(10)).unwrap();
    assert_eq!(read(&mut chip, FC0_STATUS), DONE | PASS);
    assert_eq!(read(&mut chip, FC0_RESULT) >> 5, 25_000);
}

/// Table 247: FC0_RESULT is "only valid when status_done=1". The Pico SDK waits
/// for RUNNING to clear before it writes to the counter.
#[test]
fn the_counter_cannot_be_used_while_it_counts() {
    let mut chip = chip();
    write(&mut chip, FC0_SRC, SRC_XOSC);
    for register in (FC0_REF_KHZ..=FC0_SRC).step_by(4) {
        let fault = refusal(&mut chip, register, 1);
        assert!(fault.contains("a write to the frequency counter while it counts"), "{fault}");
    }
    let fault = chip.read(FC0_RESULT, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("a read of FC0_RESULT before"), "{fault}");
}

/// Table 245 has sources up to 13. FC0_REF_KHZ is 0 after reset, for which
/// there is no interval. Tables 246 and 247: the status and the result are
/// read-only.
#[test]
fn what_the_datasheet_does_not_have_stops_the_run() {
    let mut chip = chip();
    let fault = refusal(&mut chip, FC0_SRC, 14);
    assert!(fault.contains("a source that FC0_SRC does not have"), "{fault}");
    for register in [FC0_STATUS, FC0_RESULT] {
        let fault = refusal(&mut chip, register, 0);
        assert!(fault.contains("a write to a read-only register"), "{fault}");
    }
    write(&mut chip, FC0_REF_KHZ, 0);
    let fault = refusal(&mut chip, FC0_SRC, SRC_XOSC);
    assert!(fault.contains("a frequency count over no cycle of clk_ref"), "{fault}");
}

/// Section 2.15.4, and tables 240 to 247: the registers after reset.
#[test]
fn a_reset_ends_a_count() {
    let mut chip = chip();
    write(&mut chip, FC0_SRC, SRC_XOSC);
    chip.reset(Reset::External).unwrap();
    wait(&mut chip, Time::from_us(10)).unwrap();
    assert_eq!(read(&mut chip, FC0_STATUS), 0);
    assert_eq!(read(&mut chip, FC0_REF_KHZ), 0);
}
