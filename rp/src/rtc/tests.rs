use microsim_arm::mcu::Standalone;
use microsim_arm::scs::exception::IRQ0;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, Square};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use crate::tests::{config, in_u1, release, rom_with};

const RTC: u32 = 0x4005_C000;
const CLK_RTC_CTRL: u32 = 0x4000_806C;
const CLK_RTC_DIV: u32 = 0x4000_8070;
const RESETS: u32 = 0x4000_C000;

const CLKDIV_M1: u32 = 0x00;
const SETUP_0: u32 = 0x04;
const SETUP_1: u32 = 0x08;
const CTRL: u32 = 0x0C;
const IRQ_SETUP_0: u32 = 0x10;
const IRQ_SETUP_1: u32 = 0x14;
const RTC_1: u32 = 0x18;
const RTC_0: u32 = 0x1C;
const INTR: u32 = 0x20;
const INTE: u32 = 0x24;
const INTF: u32 = 0x28;
const INTS: u32 = 0x2C;

// CTRL (table 577).
const FORCE_NOTLEAPYEAR: u32 = 1 << 8;
const LOAD: u32 = 1 << 4;
const RTC_ACTIVE: u32 = 1 << 1;
const RTC_ENABLE: u32 = 1 << 0;
// IRQ_SETUP_0 and IRQ_SETUP_1 (tables 578 and 579).
const MATCH_ACTIVE: u32 = 1 << 29;
const MATCH_ENA: u32 = 1 << 28;
const DAY_ENA: u32 = 1 << 24;
const MIN_ENA: u32 = 1 << 29;
const SEC_ENA: u32 = 1 << 28;

/// RTC_IRQ (table 81).
const IRQ: u32 = 25;
/// The cycles of the 6.5 MHz system clock in a period of `clk_rtc`, which
/// runs at 1 kHz, and in a second of the RTC, with CLKDIV_M1 9.
const PERIOD: u64 = 6_500;
const SECOND: u64 = 10 * PERIOD;

/// A chip whose ROM sleeps in WFI, so that time passes and a run can end
/// at any edge, at 6.5 MHz.
fn bare() -> Standalone {
    // wfi, and a branch back to it.
    let rom = rom_with(&[0x30, 0xBF, 0xFD, 0xE7]);
    Standalone::new(config(&rom)).unwrap()
}

/// [`bare`], with `clk_rtc` from the ring oscillator, 6.5 MHz, divided by
/// 6500, and the RTC out of reset with CLKDIV_M1 9.
fn chip() -> Standalone {
    let mut chip = bare();
    write(&mut chip, CLK_RTC_DIV, 6500 << 8);
    // ENABLE, and AUXSRC 2, the ring oscillator (table 235).
    write(&mut chip, CLK_RTC_CTRL, 1 << 11 | 2 << 5);
    release(&mut chip, "RTC");
    write(&mut chip, RTC + CLKDIV_M1, 9);
    chip
}

/// SETUP_0 for a date.
fn date(year: u32, month: u32, day: u32) -> u32 {
    year << 12 | month << 8 | day
}

/// SETUP_1 for a time on the day of the week `dotw`.
fn time(dotw: u32, hour: u32, min: u32, sec: u32) -> u32 {
    dotw << 24 | hour << 16 | min << 8 | sec
}

/// Load `date` and `time` with `ctrl` besides, and enable the RTC. Returns
/// the cycle that the first second ends at: two periods of `clk_rtc` for the
/// write to arrive, and two more.
fn start(chip: &mut Standalone, date: u32, time: u32, ctrl: u32) -> u64 {
    write(chip, RTC + SETUP_0, date);
    write(chip, RTC + SETUP_1, time);
    write(chip, RTC + CTRL, LOAD | ctrl);
    write(chip, RTC + CTRL, RTC_ENABLE | ctrl);
    chip.cycles() + 4 * PERIOD
}

fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

fn read(chip: &mut Standalone, address: u32) -> u32 {
    chip.read(address, Size::Word).unwrap()
}

/// Run the chip until the edge `cycle`.
fn run_to(chip: &mut Standalone, cycle: u64) {
    let time = chip.time_of_cycle(cycle);
    chip.advance_to(time).unwrap();
}

/// RTC_1 and RTC_0, read in the order section 4.8.5.3 asks for.
fn now(chip: &mut Standalone) -> (u32, u32) {
    let time = read(chip, RTC + RTC_0);
    (read(chip, RTC + RTC_1), time)
}

fn unmodelled(what: &'static str) -> Fault {
    let fault = PeripheralFault::Unmodelled { what };
    in_u1(ComponentFault::Peripheral { peripheral: "RTC".into(), fault })
}

/// The registers after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 574 to 585: those with a
/// reset value reset to 0.
#[test]
fn after_reset_the_registers_have_their_reset_values() {
    let mut chip = chip();
    write(&mut chip, RTC + CLKDIV_M1, 0);
    let registers = [CLKDIV_M1, SETUP_0, SETUP_1, CTRL, IRQ_SETUP_0, IRQ_SETUP_1, INTR, INTE]
        .map(|register| read(&mut chip, RTC + register));
    assert_eq!(registers, [0; 8]);
    assert_eq!([INTF, INTS].map(|register| read(&mut chip, RTC + register)), [0, 0]);
}

/// The setup registers keep the bits of their fields.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 574 to 576: CLKDIV_M1 is
/// bits 15 to 0, SETUP_0 has YEAR in bits 23 to 12, MONTH in 11 to 8 and
/// DAY in 4 to 0, and SETUP_1 DOTW in 26 to 24, HOUR in 20 to 16, MIN in
/// 13 to 8 and SEC in 5 to 0.
#[test]
fn the_setup_registers_keep_their_fields() {
    let mut chip = chip();
    for (register, kept) in [(CLKDIV_M1, 0xFFFF), (SETUP_0, 0xFF_FF1F), (SETUP_1, 0x71F_3F3F)] {
        write(&mut chip, RTC + register, !0);
        assert_eq!(read(&mut chip, RTC + register), kept, "{register:#x}");
    }
}

/// RTC_ACTIVE follows RTC_ENABLE two periods of `clk_rtc` after the write.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.4: "Writing to the RTC
/// will take 2 clk_rtc clock periods to arrive". Table 577: RTC_ACTIVE is
/// "RTC enabled (running)".
#[test]
fn rtc_active_follows_rtc_enable_two_clk_rtc_periods_later() {
    let mut chip = chip();
    let at = chip.cycles();
    write(&mut chip, RTC + CTRL, RTC_ENABLE);
    run_to(&mut chip, at + 2 * PERIOD - 1);
    assert_eq!(read(&mut chip, RTC + CTRL), RTC_ENABLE);
    run_to(&mut chip, at + 2 * PERIOD);
    assert_eq!(read(&mut chip, RTC + CTRL), RTC_ENABLE | RTC_ACTIVE);
    let at = chip.cycles();
    write(&mut chip, RTC + CTRL, 0);
    run_to(&mut chip, at + 2 * PERIOD - 1);
    assert_eq!(read(&mut chip, RTC + CTRL), RTC_ACTIVE);
    run_to(&mut chip, at + 2 * PERIOD);
    assert_eq!(read(&mut chip, RTC + CTRL), 0);
}

/// The time counts a second every CLKDIV_M1 + 1 periods of `clk_rtc`, and the
/// first ends two periods after the RTC starts.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.4: "The internal 1 Hz
/// reference is created by an internal clock divider which divides
/// clk_rtc by an integer value. The divide value minus 1 is set in
/// CLKDIV_M1." It does not say when the first ends. On an RP2040 B1 with a
/// CLKDIV_M1 of 47, it was 3.1 to 3.9 periods of `clk_rtc` after the write of
/// RTC_ENABLE, which takes two to arrive, and the next ones were 48 periods
/// each.
#[test]
fn a_second_is_clkdiv_m1_plus_1_periods_of_clk_rtc() {
    let mut chip = chip();
    let first = start(&mut chip, date(2026, 12, 16), time(3, 17, 30, 10), 0);
    run_to(&mut chip, first - 1);
    assert_eq!(now(&mut chip), (date(2026, 12, 16), time(3, 17, 30, 10)));
    run_to(&mut chip, first);
    assert_eq!(now(&mut chip), (date(2026, 12, 16), time(3, 17, 30, 11)));
    run_to(&mut chip, first + 49 * SECOND);
    assert_eq!(now(&mut chip), (date(2026, 12, 16), time(3, 17, 31, 0)));
}

/// The time carries from the seconds to the year, and the day of the week
/// counts on with the day.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 572: the fields' legal
/// values, the day 1 to 28, 29, 30 or 31 "depending on the month". Section
/// 4.8.1.1: the RTC "will only increment the existing value" of the day of
/// the week.
#[test]
fn the_time_carries_into_the_next_day_month_and_year() {
    let cases = [
        (date(2026, 4, 30), time(4, 23, 59, 59), date(2026, 5, 1), time(5, 0, 0, 0)),
        (date(2026, 1, 31), time(6, 23, 59, 59), date(2026, 2, 1), time(0, 0, 0, 0)),
        (date(2026, 12, 31), time(4, 23, 59, 59), date(2027, 1, 1), time(5, 0, 0, 0)),
        (date(2026, 12, 16), time(3, 12, 59, 59), date(2026, 12, 16), time(3, 13, 0, 0)),
    ];
    for (date, time, next_date, next_time) in cases {
        let mut chip = chip();
        let first = start(&mut chip, date, time, 0);
        run_to(&mut chip, first);
        assert_eq!(now(&mut chip), (next_date, next_time), "from {date:#x} {time:#x}");
    }
}

/// A year divisible by 4 is a leap year, unless FORCE_NOTLEAPYEAR.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.2: "If the current
/// value of YEAR in SETUP_0 is evenly divisible by 4, a leap year is
/// detected, and Feb 28th is followed by Feb 29th instead of March 1st",
/// and "the leap year checking can be forced off by setting
/// CTRL.FORCE_NOTLEAPYEAR".
#[test]
fn february_has_29_days_in_a_year_divisible_by_4() {
    let cases = [
        (2024, 0, date(2024, 2, 29)),
        (2026, 0, date(2026, 3, 1)),
        (2100, 0, date(2100, 2, 29)),
        (2100, FORCE_NOTLEAPYEAR, date(2100, 3, 1)),
    ];
    for (year, ctrl, next) in cases {
        let mut chip = chip();
        let first = start(&mut chip, date(year, 2, 28), time(1, 23, 59, 59), ctrl);
        run_to(&mut chip, first);
        assert_eq!(now(&mut chip), (next, time(2, 0, 0, 0)), "{year} {ctrl:#x}");
    }
}

/// Reading RTC_0 latches the date for RTC_1.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.5.3: "To ensure a
/// consistent value, RTC_0 should be read before RTC_1. Reading RTC_0
/// latches the value of RTC_1."
#[test]
fn reading_rtc_0_latches_rtc_1() {
    let mut chip = chip();
    let first = start(&mut chip, date(2026, 12, 31), time(4, 23, 59, 59), 0);
    run_to(&mut chip, first - 1);
    assert_eq!(read(&mut chip, RTC + RTC_0), time(4, 23, 59, 59));
    run_to(&mut chip, first);
    assert_eq!(read(&mut chip, RTC + RTC_1), date(2026, 12, 31), "latched");
    assert_eq!(now(&mut chip), (date(2027, 1, 1), time(5, 0, 0, 0)));
}

/// A LOAD while the RTC runs sets the time within three periods of `clk_rtc`,
/// and the seconds end when they did before.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.5.2: "It is possible to
/// change the current time while the RTC is running. Write the desired
/// values, then set the LOAD bit in the CTRL register." On an RP2040 B1, the
/// time changed 2.2 to 2.9 periods after the write, and the next second ended
/// the sooner, the later in the second the LOAD was.
#[test]
fn a_load_while_running_sets_the_time() {
    let mut chip = chip();
    let first = start(&mut chip, date(2026, 12, 16), time(3, 8, 0, 0), 0);
    run_to(&mut chip, first + SECOND / 2);
    write(&mut chip, RTC + SETUP_1, time(3, 9, 0, 0));
    let loaded = chip.cycles() + 3 * PERIOD;
    write(&mut chip, RTC + CTRL, LOAD | RTC_ENABLE);
    assert_eq!(read(&mut chip, RTC + CTRL), RTC_ENABLE | RTC_ACTIVE, "LOAD clears itself");
    run_to(&mut chip, loaded - 1);
    assert_eq!(now(&mut chip).1, time(3, 8, 0, 1));
    run_to(&mut chip, loaded);
    assert_eq!(now(&mut chip).1, time(3, 9, 0, 0));
    run_to(&mut chip, first + SECOND - 1);
    assert_eq!(now(&mut chip).1, time(3, 9, 0, 0));
    run_to(&mut chip, first + SECOND);
    assert_eq!(now(&mut chip).1, time(3, 9, 0, 1));
}

/// A LOAD takes the setup registers as they are when it arrives.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.5.2 has the LOAD bit set
/// after the values are written, and does not say what a later write does. An
/// RP2040 B1 loaded the seconds that were written to SETUP_1 right after LOAD.
#[test]
fn a_load_takes_the_setup_registers_as_it_arrives() {
    let mut chip = chip();
    write(&mut chip, RTC + SETUP_0, date(2026, 1, 1));
    write(&mut chip, RTC + SETUP_1, time(4, 0, 0, 5));
    write(&mut chip, RTC + CTRL, LOAD);
    write(&mut chip, RTC + SETUP_1, time(4, 0, 0, 40));
    let at = chip.cycles();
    run_to(&mut chip, at + 3 * PERIOD);
    assert_eq!(now(&mut chip), (date(2026, 1, 1), time(4, 0, 0, 40)));
}

/// A disabled RTC holds its time.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 577: RTC_ENABLE is "Enable
/// RTC".
#[test]
fn a_disabled_rtc_holds_its_time() {
    let mut chip = chip();
    let first = start(&mut chip, date(2026, 12, 16), time(3, 8, 0, 0), 0);
    run_to(&mut chip, first + SECOND);
    write(&mut chip, RTC + CTRL, 0);
    let at = chip.cycles();
    run_to(&mut chip, at + 3 * SECOND);
    assert_eq!(now(&mut chip).1, time(3, 8, 0, 2));
}

/// The alarm raises INTR while the time matches the enabled fields and
/// MATCH_ACTIVE, which follows MATCH_ENA two periods of `clk_rtc` later,
/// and INTS requests RTC_IRQ.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.3: "There is a global
/// bit, MATCH_ENA in IRQ_SETUP_0 to enable this feature, and individual
/// enables for each time field". Section 4.8.5.4: "if you only matched on
/// seconds and the second was configured as 54 then the alarm interrupt
/// would fire once a minute when the second was 54". Table 81: RTC_IRQ is
/// 25.
#[test]
fn the_alarm_interrupts_while_the_time_matches() {
    let mut chip = chip();
    let first = start(&mut chip, date(2026, 12, 16), time(3, 8, 0, 0), 0);
    write(&mut chip, RTC + IRQ_SETUP_1, SEC_ENA | 2);
    write(&mut chip, RTC + INTE, 1);
    let at = chip.cycles();
    write(&mut chip, RTC + IRQ_SETUP_0, MATCH_ENA);
    run_to(&mut chip, at + 2 * PERIOD - 1);
    assert_eq!(read(&mut chip, RTC + IRQ_SETUP_0), MATCH_ENA);
    run_to(&mut chip, at + 2 * PERIOD);
    assert_eq!(read(&mut chip, RTC + IRQ_SETUP_0), MATCH_ENA | MATCH_ACTIVE);
    run_to(&mut chip, first + SECOND - 1);
    assert_eq!(read(&mut chip, RTC + INTR), 0);
    assert!(!chip.cpu.scs.is_pending(IRQ0 + IRQ));
    run_to(&mut chip, first + SECOND + 2);
    assert!(chip.cpu.scs.is_pending(IRQ0 + IRQ));
    assert_eq!([INTR, INTS].map(|register| read(&mut chip, RTC + register)), [1, 1]);
    run_to(&mut chip, first + 2 * SECOND);
    assert_eq!(read(&mut chip, RTC + INTR), 0, "the second after");
    run_to(&mut chip, first + 61 * SECOND);
    assert_eq!(read(&mut chip, RTC + INTR), 1, "a minute later");
}

/// The alarm matches only when every enabled field does.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 578 and 579: DAY_ENA, "Enable
/// day matching", and MIN_ENA, "Enable minute matching".
#[test]
fn the_alarm_matches_every_enabled_field() {
    let mut chip = chip();
    let first = start(&mut chip, date(2026, 12, 16), time(3, 8, 0, 58), 0);
    write(&mut chip, RTC + IRQ_SETUP_1, MIN_ENA | 1 << 8);
    write(&mut chip, RTC + IRQ_SETUP_0, MATCH_ENA | DAY_ENA | 17);
    run_to(&mut chip, first + 2 * SECOND);
    assert_eq!(read(&mut chip, RTC + INTR), 0, "the wrong day");
    // Clear MATCH_ENA alone, then change the day.
    write(&mut chip, RTC + IRQ_SETUP_0, DAY_ENA | 17);
    let at = chip.cycles();
    run_to(&mut chip, at + 2 * PERIOD);
    write(&mut chip, RTC + IRQ_SETUP_0, MATCH_ENA | DAY_ENA | 16);
    run_to(&mut chip, at + 4 * PERIOD);
    assert_eq!(read(&mut chip, RTC + INTR), 1, "the day and the minute");
}

/// INTF forces the interrupt, and INTE masks it.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 584 and 585: INTF is
/// "Interrupt Force", and INTS the "Interrupt status after masking &
/// forcing".
#[test]
fn intf_forces_the_interrupt_and_inte_masks_it() {
    let mut chip = chip();
    write(&mut chip, RTC + INTF, 1);
    assert_eq!(read(&mut chip, RTC + INTS), 0);
    write(&mut chip, RTC + INTE, 1);
    assert_eq!(read(&mut chip, RTC + INTS), 1);
    let at = chip.cycles();
    run_to(&mut chip, at + 200);
    assert!(chip.cpu.scs.is_pending(IRQ0 + IRQ));
}

/// RESETS putting the RTC into reset resets it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.14: a peripheral in
/// reset is as after reset.
#[test]
fn a_reset_resets_the_rtc() {
    let mut chip = chip();
    let first = start(&mut chip, date(2026, 12, 16), time(3, 8, 0, 0), 0);
    run_to(&mut chip, first);
    let bit = 1 << 15;
    write(&mut chip, RESETS + 0x2000, bit);
    write(&mut chip, RESETS + 0x3000, bit);
    assert_eq!(read(&mut chip, RTC + CTRL), 0);
    assert_eq!(read(&mut chip, RTC + CLKDIV_M1), 0);
    let what = "a read of the RTC's time before a LOAD";
    assert_eq!(chip.read(RTC + RTC_0, Size::Word), Err(unmodelled(what)));
}

/// A read of the time before a LOAD, or of RTC_1 before RTC_0 latched it,
/// faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 580 and 581: RTC_1 and RTC_0
/// reset to "undef".
#[test]
fn a_read_of_an_undefined_time_is_not_modelled() {
    let mut chip = chip();
    let what = "a read of the RTC's time before a LOAD";
    assert_eq!(chip.read(RTC + RTC_0, Size::Word), Err(unmodelled(what)));
    let what = "a read of RTC_1 before a read of RTC_0 latched it";
    assert_eq!(chip.read(RTC + RTC_1, Size::Word), Err(unmodelled(what)));
}

/// A LOAD of a value out of range faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.1: "The RTC does not
/// check that the programmed values are in range. Illegal values may cause
/// unexpected behaviour."
#[test]
fn a_load_out_of_range_is_not_modelled() {
    let cases = [
        (date(2026, 13, 1), time(0, 0, 0, 0), 0),
        (date(2026, 0, 1), time(0, 0, 0, 0), 0),
        (date(2026, 4, 31), time(0, 0, 0, 0), 0),
        (date(2026, 2, 29), time(0, 0, 0, 0), 0),
        (date(2024, 2, 29), time(0, 0, 0, 0), FORCE_NOTLEAPYEAR),
        (date(2026, 1, 0), time(0, 0, 0, 0), 0),
        (date(2026, 1, 1), time(7, 0, 0, 0), 0),
        (date(2026, 1, 1), time(0, 24, 0, 0), 0),
        (date(2026, 1, 1), time(0, 0, 60, 0), 0),
        (date(2026, 1, 1), time(0, 0, 0, 60), 0),
    ];
    let what = "a LOAD of the RTC with a value out of range";
    for (date, time, ctrl) in cases {
        let mut chip = chip();
        write(&mut chip, RTC + SETUP_0, date);
        write(&mut chip, RTC + SETUP_1, time);
        write(&mut chip, RTC + CTRL, LOAD | ctrl);
        let loaded = chip.time_of_cycle(chip.cycles() + 3 * PERIOD + 1);
        assert_eq!(chip.advance_to(loaded), Err(unmodelled(what)), "{date:#x} {time:#x}");
    }
}

/// The year past 4095 faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 572: the year has 12 bits,
/// "0..4095".
#[test]
fn the_year_past_4095_is_not_modelled() {
    let mut chip = chip();
    let first = start(&mut chip, date(4095, 12, 31), time(0, 23, 59, 59), 0);
    run_to(&mut chip, first);
    let read = chip.read(RTC + RTC_0, Size::Word);
    assert_eq!(read, Err(unmodelled("the RTC's year past 4095")));
}

/// Changing CLKDIV_M1 while the RTC is enabled faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.4: "While it is
/// possible to change CLKDIV_M1 while the RTC is enabled, it is not
/// recommended."
#[test]
fn a_change_of_clkdiv_m1_while_enabled_is_not_modelled() {
    let mut chip = chip();
    write(&mut chip, RTC + CTRL, RTC_ENABLE);
    let what = "a change of CLKDIV_M1 while the RTC is enabled";
    assert_eq!(chip.write(RTC + CLKDIV_M1, Size::Word, 99), Err(unmodelled(what)));
}

/// Changing the alarm while MATCH_ENA is set faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 578: MATCH_ENA, "Global match
/// enable. Don't change any other value while this one is enabled".
#[test]
fn a_change_of_the_alarm_while_match_ena_is_not_modelled() {
    let mut chip = chip();
    write(&mut chip, RTC + IRQ_SETUP_0, MATCH_ENA);
    let what = "a change of the RTC's alarm while MATCH_ENA is set";
    assert_eq!(chip.write(RTC + IRQ_SETUP_1, Size::Word, SEC_ENA), Err(unmodelled(what)));
    assert_eq!(chip.write(RTC + IRQ_SETUP_0, Size::Word, MATCH_ENA | 5), Err(unmodelled(what)));
    write(&mut chip, RTC + IRQ_SETUP_0, 0);
}

/// A write that has to reach the RTC while `clk_rtc` does not run faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.4: a write takes "2
/// clk_rtc clock periods to arrive".
#[test]
fn a_write_to_the_rtc_without_clk_rtc_is_not_modelled() {
    let mut chip = bare();
    release(&mut chip, "RTC");
    let what = "a write to the RTC while clk_rtc does not run";
    assert_eq!(chip.write(RTC + CTRL, Size::Word, RTC_ENABLE), Err(unmodelled(what)));
}

/// Enabling the RTC with a `clk_rtc` above 65536 Hz faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.4: `clk_rtc` "should be
/// any integer frequency in the range 1…65536 Hz".
#[test]
fn a_clk_rtc_above_65536_hz_is_not_modelled() {
    let mut chip = chip();
    write(&mut chip, CLK_RTC_CTRL, 0);
    write(&mut chip, CLK_RTC_DIV, 99 << 8);
    write(&mut chip, CLK_RTC_CTRL, 1 << 11 | 2 << 5);
    let what = "a clk_rtc above 65536 Hz";
    assert_eq!(chip.write(RTC + CTRL, Size::Word, RTC_ENABLE), Err(unmodelled(what)));
}

/// Changing `clk_rtc` while the RTC is enabled faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.4: the second is a
/// whole number of periods of `clk_rtc`.
#[test]
fn a_change_of_clk_rtc_while_enabled_is_not_modelled() {
    let mut chip = chip();
    write(&mut chip, RTC + CTRL, RTC_ENABLE);
    let refused = chip.write(CLK_RTC_DIV, Size::Word, 3250 << 8);
    let what = "a change of clk_rtc while the RTC is enabled or a write is on its way to it";
    assert_eq!(
        refused,
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "CLOCKS".into(),
            fault: PeripheralFault::Unmodelled { what }
        }))
    );
}

/// With a clock of 1 Hz on GPIN0, a second ends at each of its rising edges.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.8.4: "An external reference
/// from a GPS, which generates one pulse per second. Configure clk_rtc to run
/// from the GPIN0 clock source from GPIO pin 20. In this case, the clk_rtc
/// divider is 1 and the internal RTC clock divider is also 1 (i.e. CLKDIV_M1 =
/// 0)". A write takes "2 clk_rtc clock periods to arrive".
#[test]
fn the_rtc_counts_the_pulses_of_a_gps_on_gpin0() {
    let ms = Time::from_ms;
    let mut chip = bare();
    let (rails, net) = (chip.rails, chip.pad("GPIO20").unwrap());
    let mut u2 = chip.sim.component_build("U2", None).on(rails);
    let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
    chip.sim.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(1), ms(250))));
    for name in ["IO_BANK0", "PADS_BANK0", "RTC"] {
        release(&mut chip, name);
    }
    // GPIO20_CTRL, and AUXSRC 4, GPIN0 (table 235).
    write(&mut chip, 0x4001_4004 + 8 * 20, 8);
    write(&mut chip, CLK_RTC_CTRL, 1 << 11 | 4 << 5);
    start(&mut chip, date(2026, 12, 23), time(3, 11, 59, 58), 0);
    // The writes arrive at 1.25 s.
    chip.advance_to(ms(1_249)).unwrap();
    assert_eq!(read(&mut chip, RTC + CTRL), RTC_ENABLE);
    chip.advance_to(ms(1_251)).unwrap();
    assert_eq!(read(&mut chip, RTC + CTRL), RTC_ENABLE | RTC_ACTIVE);
    for (at, expected) in [
        (2_251, time(3, 11, 59, 58)),
        (3_249, time(3, 11, 59, 58)),
        (3_251, time(3, 11, 59, 59)),
        (4_249, time(3, 11, 59, 59)),
        (4_251, time(3, 12, 0, 0)),
    ] {
        chip.advance_to(ms(at)).unwrap();
        assert_eq!(read(&mut chip, RTC + RTC_0), expected, "{at} ms");
    }
}
