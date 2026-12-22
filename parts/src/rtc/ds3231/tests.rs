//! Tests cite Maxim's DS3231 data sheet, 19-5170 rev 10, by its section
//! headings.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Quantity, Sim, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{DateTime, Pins, Rtc, Supplies, Timing, add};
use microsim_logic::i2c;
use microsim_logic::i2c::testing::Controller;

mod power;

const SECONDS: u8 = 0x00;
const HOURS: u8 = 0x02;
const DATE: u8 = 0x04;
const ALARM_1: u8 = 0x07;
const ALARM_2: u8 = 0x0B;
const CONTROL: u8 = 0x0E;
const STATUS: u8 = 0x0F;
const AGING: u8 = 0x10;
const TEMPERATURE: u8 = 0x11;

/// The controller's address for the chip: `1101000`.
const WRITE: u8 = 0xD0;
const READ: u8 = 0xD1;

/// The control register with INTCN set and RS2 and RS1 at their power-on
/// 1s, and the alarm interrupts given.
const INTERRUPTS: u8 = 0x1C;

/// Mask bits for alarm registers.
const M: u8 = 0x80;

/// Wednesday 15 December 2026, 09:30:00, as day 4.
const TIME: DateTime =
    DateTime { year: 2026, month: 12, date: 15, day: 4, hour: 9, minute: 30, second: 0 };

struct Bench {
    /// The bench's component, which holds its drivers and tasks.
    bench: ComponentId,
    controller: Controller,
    pins: Pins,
    rtc: Rtc,
    /// What the chip measures, at 25 °C from the start.
    temperature: Quantity<f64>,
    /// The bench's driver on RST, not driving.
    button: DriverId,
}

/// One DS3231 on `rails` that has kept `time`, with pull-ups on INT/SQW and
/// 32kHz.
fn bench(sim: &mut Sim, time: DateTime, rails: Rails) -> Bench {
    let pins = Pins {
        scl: sim.add_net("SCL"),
        sda: sim.add_net("SDA"),
        int_sqw: sim.add_net("INT/SQW"),
        out_32khz: sim.add_net("32kHz"),
        rst: sim.add_net("RST"),
        // Without a battery, VBAT is on ground (Pin Description).
        supplies: Supplies { vcc: rails.vcc, vbat: rails.gnd, gnd: rails.gnd },
    };
    let temperature = Quantity::new(sim, 25.0);
    let u1 = sim.add_component("U1", Some("DS3231"));
    let rtc = add(&mut sim.build(u1), pins, Timing::FAST_MODE, -40.0..=85.0, temperature.clone());
    rtc.set_time(sim, time);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller =
        Controller::on(&mut sim.build(bench), i2c::Pins { scl: pins.scl, sda: pins.sda });
    for net in [pins.int_sqw, pins.out_32khz] {
        let pull_up = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(pull_up, Drive::PullUp);
    }
    let button = sim.build(bench).add_driver(pins.rst, Electrical::PLACEHOLDER);
    Bench { bench, controller, pins, rtc, temperature, button }
}

/// Write `data` from register `address` (figure 3).
async fn write(controller: Controller, address: u8, data: &[u8]) {
    controller.start().await;
    for &byte in [WRITE, address].iter().chain(data) {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.stop().await;
}

/// Set the pointer, then a repeated START and the control byte of a read
/// (figure 5).
async fn set_pointer(controller: Controller, address: u8) {
    controller.start().await;
    for byte in [WRITE, address] {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.start().await;
    assert!(controller.send(READ).await, "the chip acknowledges the read");
}

/// Read `count` bytes from register `address` (figure 5).
async fn read(controller: Controller, address: u8, count: usize) -> Vec<u8> {
    set_pointer(controller, address).await;
    controller.receive_all(count).await
}

/// Read one byte from register `address` as the levels of its bits.
async fn read_levels(controller: Controller, address: u8) -> [Level; 8] {
    set_pointer(controller, address).await;
    let levels = controller.receive_levels(false).await;
    controller.stop().await;
    levels
}

/// A1F and A2F, as levels: BSY is unknown, so the status register does
/// not read as a byte.
async fn flags(controller: Controller) -> (Level, Level) {
    let status = read_levels(controller, STATUS).await;
    (status[7], status[6])
}

/// Turn off the 32kHz output, which keeps the simulation busy.
async fn quiet(controller: Controller) {
    write(controller, STATUS, &[0x00]).await;
}

/// Run the simulation until `until` and return the bench's result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>, until: Time) -> T {
    assert_eq!(sim.run_until(until), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// Run the simulation until it stops on a fault.
fn fault(sim: &mut Sim) -> Fault {
    sim.run_until(Time::from_ms(10)).expect_err("the run stops")
}

/// The changes of a net from time zero on.
fn changes(sim: &Sim, net: NetId, from: Time, to: Time) -> Vec<(Time, Level)> {
    let history = sim.nets().history(net).iter().copied();
    history.filter(|&(time, _)| from <= time && time < to).collect()
}

fn level_at(sim: &Sim, net: NetId, time: Time) -> Level {
    sim.nets().level_at(net, time)
}

fn at(year: u16, month: u8, date: u8, day: u8, hms: (u8, u8, u8)) -> DateTime {
    let (hour, minute, second) = hms;
    DateTime { year, month, date, day, hour, minute, second }
}

/// The timekeeping registers hold the date and time in BCD.
///
/// Figure 1 and Clock and Calendar. The slave address is `1101000` (Slave
/// receiver mode).
#[test]
fn the_timekeeping_registers_hold_the_time_in_bcd() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        quiet(controller).await;
        read(controller, SECONDS, 7).await
    });
    let expected = vec![0x00, 0x30, 0x09, 0x04, 0x15, 0x12, 0x26];
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), expected);
}

/// The chip answers to `1101000` and to no other address.
///
/// Slave receiver mode.
#[test]
fn the_chip_answers_only_to_1101000() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let mut answered = Vec::new();
        for address in [0x68, 0x69, 0x48, 0x50] {
            controller.start().await;
            answered.push(controller.send(address << 1).await);
            controller.stop().await;
        }
        answered
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), [true, false, false, false]);
}

/// The seconds count once a second.
///
/// Real-Time Clock.
#[test]
fn the_seconds_count_once_a_second() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, rtc, .. } = bench(&mut sim, TIME, rails);
    sim.build(bench).spawn(move |_| quiet(controller));
    assert_eq!(sim.run_until(Time::from_ms(999)), Ok(Stop::Deadline));
    assert_eq!(rtc.time(&mut sim), Some(TIME));
    assert_eq!(sim.run_until(Time::from_ms(2500)), Ok(Stop::Deadline));
    assert_eq!(rtc.time(&mut sim), Some(DateTime { second: 2, ..TIME }));
}

/// Runs the clock for a second from `from` and returns what it holds.
fn a_second_after(from: DateTime) -> DateTime {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, rtc, .. } = bench(&mut sim, from, rails);
    sim.build(bench).spawn(move |_| quiet(controller));
    assert_eq!(sim.run_until(Time::from_ms(1500)), Ok(Stop::Deadline));
    rtc.time(&mut sim).expect("the time is logical")
}

/// The seconds carry into the minutes, hours, date, month and year, and the day
/// of the week increments at midnight.
///
/// Real-Time Clock and Clock and Calendar.
#[test]
fn the_time_carries_into_minutes_hours_days_months_and_years() {
    let cases = [
        (at(2026, 12, 15, 4, (9, 30, 59)), at(2026, 12, 15, 4, (9, 31, 0))),
        (at(2026, 12, 15, 4, (9, 59, 59)), at(2026, 12, 15, 4, (10, 0, 0))),
        (at(2026, 12, 15, 4, (23, 59, 59)), at(2026, 12, 16, 5, (0, 0, 0))),
        (at(2026, 12, 19, 7, (23, 59, 59)), at(2026, 12, 20, 1, (0, 0, 0))),
        (at(2026, 4, 30, 5, (23, 59, 59)), at(2026, 5, 1, 6, (0, 0, 0))),
        (at(2026, 12, 31, 5, (23, 59, 59)), at(2027, 1, 1, 6, (0, 0, 0))),
    ];
    for (from, to) in cases {
        assert_eq!(a_second_after(from), to, "from {from:?}");
    }
}

/// February has 29 days in leap years and 28 otherwise.
///
/// General Description: "The date at the end of the month is automatically
/// adjusted for months with fewer than 31 days, including corrections for leap
/// year."
#[test]
fn february_has_29_days_in_leap_years_and_28_otherwise() {
    let leap = a_second_after(at(2028, 2, 28, 1, (23, 59, 59)));
    assert_eq!((leap.month, leap.date), (2, 29));
    let common = a_second_after(at(2027, 2, 28, 1, (23, 59, 59)));
    assert_eq!((common.month, common.date), (3, 1));
}

/// The chip takes 2100 as a leap year, as every year whose last two digits
/// divide by 4.
///
/// Benefits and Features: leap-year compensation is "Valid Up to 2100". The
/// data sheet gives no rule for the centuries.
#[test]
fn the_year_2100_is_a_leap_year_to_the_chip() {
    let after = a_second_after(at(2100, 2, 28, 1, (23, 59, 59)));
    assert_eq!((after.month, after.date), (2, 29));
}

/// The century bit toggles when the year overflows from 99 to 00.
///
/// Clock and Calendar: "The century bit (bit 7 of the month register) is
/// toggled when the years register overflows from 99 to 00."
#[test]
fn the_century_bit_toggles_when_the_year_overflows() {
    let after = a_second_after(at(2099, 12, 31, 1, (23, 59, 59)));
    assert_eq!(after.year, 2100);
    assert_eq!(after.encode(false)[5], 0x81);
    let after = a_second_after(at(2199, 12, 31, 1, (23, 59, 59)));
    assert_eq!(after.year, 2000);
}

/// In 12-hour mode the hours count from 11 PM to 12 AM and from 11 AM to 12 PM.
///
/// Clock and Calendar: bit 6 of the hours register selects 12-hour mode, where
/// bit 5 is PM. Figure 1: hours run 1 to 12 with AM/PM.
#[test]
fn twelve_hour_mode_counts_from_11_pm_to_12_am_and_from_11_am_to_12_pm() {
    for (hours, next) in [(0x71, 0x52), (0x51, 0x72), (0x52, 0x41), (0x72, 0x61)] {
        let mut sim = Sim::new();
        let rails = sim.add_supply("VCC", "GND", 3.3);
        let Bench { bench, controller, .. } =
            bench(&mut sim, at(2026, 12, 15, 4, (0, 59, 59)), rails);
        let task = sim.build(bench).spawn(move |cx| async move {
            quiet(controller).await;
            // 11:59:59 and so on, written at once after a second began.
            write(controller, SECONDS, &[0x59, 0x59, hours]).await;
            cx.delay(Time::from_ms(1100)).await;
            read(controller, SECONDS, 3).await
        });
        let read = finish(&mut sim, &task, Time::from_ms(1200));
        assert_eq!(read, [0x00, 0x00, next], "from {hours:#04x}");
    }
}

/// A read that a second's update interrupts gives the time at its START.
///
/// Address Map and Clock and Calendar: the user buffers are synchronized on any
/// START, and the clock runs on.
#[test]
fn a_read_gives_the_time_at_its_start_while_the_clock_runs_on() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, at(2026, 12, 15, 4, (9, 30, 59)), rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        // The repeated START comes 100 µs before the update, and the bytes
        // take 90 µs each.
        cx.until(Time::from_ms(1) * 999).await;
        controller.start().await;
        controller.send(WRITE).await;
        controller.send(SECONDS).await;
        cx.until(Time::from_us(999_900)).await;
        controller.start().await;
        controller.send(READ).await;
        let during = controller.receive_all(3).await;
        let after = read(controller, SECONDS, 3).await;
        (during, after)
    });
    let (during, after) = finish(&mut sim, &task, Time::from_ms(1010));
    assert_eq!(during, [0x59, 0x30, 0x09]);
    assert_eq!(after, [0x00, 0x31, 0x09]);
}

/// Writing the seconds restarts the countdown chain.
///
/// Clock and Calendar: "The countdown chain is reset whenever the seconds
/// register is written."
#[test]
fn writing_the_seconds_restarts_the_countdown_chain() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, rtc, .. } = bench(&mut sim, TIME, rails);
    sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        cx.until(Time::from_ms(700)).await;
        write(controller, SECONDS, &[0x10]).await;
    });
    assert_eq!(sim.run_until(Time::from_ms(1600)), Ok(Stop::Deadline));
    assert_eq!(rtc.time(&mut sim), Some(DateTime { second: 10, ..TIME }));
    assert_eq!(sim.run_until(Time::from_ms(1800)), Ok(Stop::Deadline));
    assert_eq!(rtc.time(&mut sim), Some(DateTime { second: 11, ..TIME }));
}

/// The 1 Hz square wave rises 500 ms after the seconds are written.
///
/// Clock and Calendar: the 1 Hz square wave "transitions high 500ms after the
/// seconds data transfer". Control Register: INTCN = 0 selects the square wave,
/// and RS2 = RS1 = 0 1 Hz.
///
/// Not settled: Clock and Calendar has "Write transfers occur on the
/// acknowledge from the DS3231", and the model writes at the eighth clock of
/// the data byte, a clock earlier.
#[test]
fn the_1_hz_square_wave_rises_500_ms_after_the_seconds_are_written() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, pins, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        write(controller, CONTROL, &[0x00]).await;
        cx.until(Time::from_ms(300)).await;
        controller.start().await;
        controller.send(WRITE).await;
        controller.send(SECONDS).await;
        controller.send(0x00).await;
        controller.stop().await;
    });
    finish(&mut sim, &task, Time::from_ms(2400));
    // The write takes effect at the eighth clock of its data byte.
    let written = changes(&sim, pins.scl, Time::from_ms(300), Time::from_ms(301))
        .into_iter()
        .filter(|&(_, level)| level == Level::High)
        .nth(9 + 9 + 7)
        .expect("eight clocks of data")
        .0;
    let edges = changes(&sim, pins.int_sqw, Time::from_ms(300), Time::from_ms(2400));
    let half = Time::from_ms(500);
    let expected = vec![
        (written + half, Level::High),
        (written + half * 2, Level::Low),
        (written + half * 3, Level::High),
        (written + half * 4, Level::Low),
    ];
    assert_eq!(edges, expected);
}

/// RS2 and RS1 select a square wave of 1.024 kHz, 4.096 kHz or 8.192 kHz.
///
/// Control Register.
#[test]
fn rs2_and_rs1_select_the_frequency_of_the_square_wave() {
    for (control, hz) in [(0x08, 1024), (0x10, 4096), (0x18, 8192)] {
        let mut sim = Sim::new();
        let rails = sim.add_supply("VCC", "GND", 3.3);
        let Bench { bench, controller, pins, .. } = bench(&mut sim, TIME, rails);
        let task = sim.build(bench).spawn(move |_| async move {
            quiet(controller).await;
            write(controller, CONTROL, &[control]).await;
        });
        finish(&mut sim, &task, Time::from_ms(1) * 1000);
        let rises = changes(&sim, pins.int_sqw, Time::from_ms(500), Time::from_ms(1000))
            .into_iter()
            .filter(|&(_, level)| level == Level::High)
            .count();
        assert_eq!(rises, hz / 2, "RS = {control:#04x}");
    }
}

/// The 32kHz pin outputs 32.768 kHz at power-on.
///
/// Status Register: EN32kHz is 1 at power-on, when the 32kHz pin "outputs a
/// 32.768kHz square-wave signal".
#[test]
fn the_32khz_pin_outputs_32768_hz_at_power_on() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let pins = bench(&mut sim, TIME, rails).pins;
    assert_eq!(sim.run_until(Time::from_ms(1001)), Ok(Stop::Deadline));
    let rises = changes(&sim, pins.out_32khz, Time::ZERO, Time::from_ms(1000))
        .into_iter()
        .filter(|&(_, level)| level == Level::High)
        .count();
    assert_eq!(rises, 32_768);
    assert_eq!(level_at(&sim, pins.out_32khz, Time::from_ns(10_000)), Level::Low);
    assert_eq!(level_at(&sim, pins.out_32khz, Time::from_ns(20_000)), Level::High);
}

/// Clearing EN32kHz lets the 32kHz pin go.
///
/// Status Register: "When set to logic 0, the 32kHz pin goes to a
/// high-impedance state."
#[test]
fn clearing_en32khz_lets_the_32khz_pin_go() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, pins, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        cx.now()
    });
    let cleared = finish(&mut sim, &task, Time::from_ms(10));
    assert_eq!(changes(&sim, pins.out_32khz, cleared, Time::from_ms(10)), []);
    assert_eq!(sim.nets().level(pins.out_32khz), Level::High);
}

/// The control register powers on as 1Ch: INTCN, RS2 and RS1 set, the rest
/// clear.
///
/// Control Register.
#[test]
fn the_control_register_powers_on_as_1ch() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |_| async move { read(controller, CONTROL, 1).await });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), [0x1C]);
}

/// BSY, A2F and A1F read as unknown at power-on.
///
/// Status Register: they are "X" at power-on, and EN32kHz is 1. OSF, 1 at
/// power-on, reads 0, as the chip comes onto VCC after keeping the time the
/// test set on its battery.
#[test]
fn bsy_a2f_and_a1f_read_as_unknown_at_power_on() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |_| read_levels(controller, STATUS));
    let (low, high, x) = (Level::Low, Level::High, Level::Unknown);
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), [low, low, low, low, high, x, x, x]);
}

/// The alarm registers read as unknown until they are written.
///
/// Figure 1: "Unless otherwise specified, the registers' state is not defined
/// when power is first applied." The alarm registers have no power-on value.
#[test]
fn the_alarm_registers_read_as_unknown_until_written() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let before = read_levels(controller, ALARM_1).await;
        write(controller, ALARM_1, &[0x42]).await;
        (before, read(controller, ALARM_1, 1).await)
    });
    let (before, after) = finish(&mut sim, &task, Time::from_ms(10));
    assert_eq!(before, [Level::Unknown; 8]);
    assert_eq!(after, [0x42]);
}

/// The aging offset powers on as 0 and holds what is written.
///
/// Aging Offset.
#[test]
fn the_aging_offset_holds_what_is_written() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let before = read(controller, AGING, 1).await;
        write(controller, AGING, &[0xF6]).await;
        (before, read(controller, AGING, 1).await)
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), (vec![0x00], vec![0xF6]));
}

/// Write alarm 1's registers, clear the flags, and enable `interrupts`.
async fn alarm_1(controller: Controller, registers: [u8; 4], interrupts: u8) {
    quiet(controller).await;
    write(controller, ALARM_1, &registers).await;
    write(controller, ALARM_2, &[M, M, M]).await;
    write(controller, CONTROL, &[interrupts]).await;
    write(controller, STATUS, &[0x00]).await;
}

/// Alarm 1 sets A1F when the seconds match, and with A1IE and INTCN set pulls
/// INT/SQW low.
///
/// Table 2 and Alarms: with A1M1 clear and the other mask bits set, alarm 1
/// goes off when the seconds match.
#[test]
fn alarm_1_sets_a1f_and_pulls_int_low_when_the_seconds_match() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, pins, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        alarm_1(controller, [0x02, M, M, M], INTERRUPTS | 0x01).await;
        cx.until(Time::from_ms(1500)).await;
        let before = flags(controller).await;
        cx.until(Time::from_ms(2500)).await;
        let after = flags(controller).await;
        // Status Register: "A1F is cleared when written to logic 0."
        write(controller, STATUS, &[0x00]).await;
        (before, after, cx.now())
    });
    let (before, after, cleared) = finish(&mut sim, &task, Time::from_ms(3500));
    assert_eq!(before, (Level::Low, Level::Low));
    assert_eq!(after, (Level::High, Level::Low));
    let int = changes(&sim, pins.int_sqw, Time::from_ms(1), Time::from_ms(3500));
    let cleared_at = int[1].0;
    assert_eq!(int[0], (Time::from_secs(2), Level::Low));
    assert!(cleared_at <= cleared && int[1].1 == Level::High, "{int:?}");
}

/// Alarm 1 with all of A1M4 to A1M1 set goes off once per second.
///
/// Table 2.
#[test]
fn alarm_1_with_all_masks_set_is_once_per_second() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, pins, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        alarm_1(controller, [M, M, M, M], INTERRUPTS | 0x01).await;
        cx.until(Time::from_ms(1500)).await;
        write(controller, STATUS, &[0x00]).await;
    });
    finish(&mut sim, &task, Time::from_ms(2500));
    let lows: Vec<Time> = changes(&sim, pins.int_sqw, Time::from_ms(1), Time::from_ms(2500))
        .into_iter()
        .filter(|&(_, level)| level == Level::Low)
        .map(|(time, _)| time)
        .collect();
    assert_eq!(lows, [Time::from_secs(1), Time::from_secs(2)]);
}

/// DY/DT chooses whether alarm 1 matches the day of the week or the date.
///
/// Table 2 and Alarms: with all mask bits clear and DY/DT set, alarm 1 matches
/// the day of the week, hours, minutes and seconds. With DY/DT clear it matches
/// the date instead.
#[test]
fn dy_dt_chooses_between_the_day_and_the_date() {
    for (day_date, matches) in [(0x44, true), (0x45, false), (0x15, true), (0x16, false)] {
        let mut sim = Sim::new();
        let rails = sim.add_supply("VCC", "GND", 3.3);
        let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
        let task = sim.build(bench).spawn(move |cx| async move {
            alarm_1(controller, [0x01, 0x30, 0x09, day_date], INTERRUPTS).await;
            cx.until(Time::from_ms(1500)).await;
            flags(controller).await.0
        });
        let a1f = finish(&mut sim, &task, Time::from_ms(1600));
        assert_eq!(a1f == Level::High, matches, "day/date {day_date:#04x}");
    }
}

/// Alarm 2 sets A2F at 00 seconds of every minute, and with A2IE clear leaves
/// INT/SQW alone.
///
/// Table 2: with all of A2M4 to A2M2 set, alarm 2 is "once per minute (00
/// seconds of every minute)". Control Register: "The corresponding alarm flag
/// is always set regardless of the state of the INTCN bit", and with A2IE clear
/// A2F does not assert INT/SQW.
#[test]
fn alarm_2_sets_a2f_at_00_seconds_without_its_interrupt() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, pins, .. } =
        bench(&mut sim, at(2026, 12, 15, 4, (9, 30, 58)), rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        write(controller, ALARM_1, &[M, M, M, M, M, M, M]).await;
        write(controller, STATUS, &[0x00]).await;
        cx.until(Time::from_ms(1500)).await;
        let before = flags(controller).await.1;
        cx.until(Time::from_ms(2500)).await;
        (before, flags(controller).await.1)
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(2600)), (Level::Low, Level::High));
    assert_eq!(changes(&sim, pins.int_sqw, Time::from_ms(1), Time::from_ms(2600)), []);
}

/// Writing 1 to an alarm flag leaves it unchanged.
///
/// Status Register: A1F "can only be written to logic 0. Attempting to write to
/// logic 1 leaves the value unchanged."
#[test]
fn writing_1_to_an_alarm_flag_leaves_it_unchanged() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        alarm_1(controller, [0x05, M, M, M], INTERRUPTS).await;
        write(controller, STATUS, &[0x03]).await;
        flags(controller).await
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), (Level::Low, Level::Low));
}

/// An alarm mask that table 2 does not list makes the alarm flag unknown.
///
/// Alarms: "Configurations not listed in the table will result in illogical
/// operation." A1M1 set with A1M2 clear is not in table 2, so A1F is unknown
/// after the next check, and INT/SQW with it.
#[test]
fn an_alarm_mask_table_2_does_not_list_makes_the_flag_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, pins, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        alarm_1(controller, [M, 0x30, M, M], INTERRUPTS | 0x01).await;
        cx.until(Time::from_ms(1500)).await;
        read_levels(controller, STATUS).await
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(1600))[7], Level::Unknown);
    assert_eq!(level_at(&sim, pins.int_sqw, Time::from_ms(1500)), Level::Unknown);
}

/// Alarm hours in the other of 12-hour and 24-hour mode from the clock's make
/// the alarm flag unknown.
///
/// Figure 1 gives alarm 1's hours a 12/24 bit of their own. Which hours match
/// the clock's in the other mode, the data sheet does not say.
#[test]
fn alarm_hours_in_the_other_mode_from_the_clock_make_the_flag_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        alarm_1(controller, [0x01, 0x30, 0x49, M], INTERRUPTS).await;
        cx.until(Time::from_ms(1500)).await;
        read_levels(controller, STATUS).await
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(1600))[7], Level::Unknown);
}

/// The register pointer wraps from 12h to 00h.
///
/// Address Map: "when the address pointer reaches the end of the register space
/// (12h), it wraps around to location 00h". Temperature Registers: 11h and 12h
/// are read-only.
#[test]
fn the_pointer_wraps_from_12h_to_00h() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, AGING, &[0x01, 0xFF, 0xFF, 0x42]).await;
        read(controller, SECONDS, 1).await
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), [0x42]);
}

/// A read before anything sets the register pointer is undefined.
///
/// Slave transmitter mode: "If the register pointer is not written to before
/// the initiation of a read mode, the first address that is read is the last
/// one stored in the register pointer." At power-on, nothing is.
#[test]
fn a_read_before_the_pointer_is_set_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    sim.build(bench).spawn(move |_| async move {
        controller.start().await;
        controller.send(READ).await;
        controller.receive_all(1).await;
    });
    let what = "what a DS3231 reads before its register pointer is set";
    assert_eq!(fault(&mut sim), in_u1(ComponentFault::Undefined { what }));
}

/// An access to a register past 12h is undefined.
///
/// Figure 1: the register space ends at 12h.
#[test]
fn an_access_past_12h_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    sim.build(bench).spawn(move |_| read(controller, 0x13, 1));
    let what = "a DS3231 register address past 12h";
    assert_eq!(fault(&mut sim), in_u1(ComponentFault::Undefined { what }));
}

/// Counting from an illogical date is undefined.
///
/// Clock and Calendar: "Illogical time and date entries result in undefined
/// operation." 31 April is one, once the clock counts from it.
#[test]
fn counting_from_an_illogical_date_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, at(2026, 4, 1, 4, (9, 30, 0)), rails);
    sim.build(bench).spawn(move |_| async move {
        quiet(controller).await;
        write(controller, DATE, &[0x31]).await;
    });
    let what = "the DS3231 counting from an illogical time or date";
    assert_eq!(sim.run_until(Time::from_ms(1500)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// A 1 written to a bit that figure 1 gives as 0 is undefined.
///
/// Figure 1: bit 7 of the hours register is 0.
#[test]
fn a_1_written_to_a_bit_figure_1_gives_as_0_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    sim.build(bench).spawn(move |_| write(controller, HOURS, &[0x89]));
    let what = "a 1 written to a bit the DS3231 gives as 0";
    assert_eq!(fault(&mut sim), in_u1(ComponentFault::Undefined { what }));
}

/// A 1 written to OSF while it is clear is undefined.
///
/// Status Register: OSF "remains at logic 1 until written to logic 0". What a 1
/// written to it while clear does, the data sheet does not say.
#[test]
fn a_1_written_to_a_clear_osf_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    sim.build(bench).spawn(move |_| write(controller, STATUS, &[0x88]));
    let what = "a 1 written to the DS3231's OSF while clear";
    assert_eq!(fault(&mut sim), in_u1(ComponentFault::Undefined { what }));
}

/// Read the temperature registers 11h and 12h as levels, at `at`.
async fn temperature(controller: Controller, at: Time) -> [Level; 16] {
    controller.cx.until(at).await;
    set_pointer(controller, TEMPERATURE).await;
    let high = controller.receive_levels(true).await;
    let low = controller.receive_levels(false).await;
    controller.stop().await;
    let mut levels = [Level::Low; 16];
    levels[..8].copy_from_slice(&high);
    levels[8..].copy_from_slice(&low);
    levels
}

/// The levels of the 16 bits of `value`, with those in `unknown` unknown.
fn levels(value: u16, unknown: u16) -> [Level; 16] {
    std::array::from_fn(|index| {
        let bit = 15 - index;
        match (unknown >> bit & 1, value >> bit & 1) {
            (1, _) => Level::Unknown,
            (_, 1) => Level::High,
            _ => Level::Low,
        }
    })
}

/// Runs a bench that reads the temperature registers at `at`.
fn read_temperature(sim: &mut Sim, bench: &Bench, at: Time) -> [Level; 16] {
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| async move {
        quiet(controller).await;
        temperature(controller, at).await
    });
    finish(sim, &task, at + Time::from_ms(1))
}

/// The temperature reads in quarters of a degree, in two's complement.
///
/// Temperature Registers: a 10-bit code, the integer part in 11h and the
/// fraction in the top of 12h. "For example, 00011001 01b = +25.25°C."
#[test]
fn the_temperature_reads_in_quarters_of_a_degree_in_twos_complement() {
    for (celsius, registers) in [(25.25, 0x1940), (-10.5, 0xF580), (0.0, 0x0000)] {
        let mut sim = Sim::new();
        let rails = sim.add_supply("VCC", "GND", 3.3);
        let bench = bench(&mut sim, TIME, rails);
        bench.temperature.set(&mut sim, Time::from_ns(1), celsius);
        let read = read_temperature(&mut sim, &bench, Time::from_secs(66));
        assert_eq!(read, levels(registers, 0), "{celsius} °C");
    }
}

/// A temperature between quarters reads with the bits that differ unknown.
///
/// Temperature Registers: the resolution is 0.25 °C. Which way the sensor
/// rounds, the data sheet does not say.
#[test]
fn a_temperature_between_quarters_reads_with_the_bits_that_differ_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let bench = bench(&mut sim, TIME, rails);
    bench.temperature.set(&mut sim, Time::from_ns(1), 25.1);
    let read = read_temperature(&mut sim, &bench, Time::from_secs(66));
    assert_eq!(read, levels(0x1900, 0x0040));
}

/// The temperature registers hold a temperature from the last 64 seconds.
///
/// 32kHz TCXO: "Temperature conversion occurs on initial application of VCC and
/// once every 64 seconds afterwards", from a time the data sheet does not give.
/// The registers may hold any temperature from the last 64 seconds and tCONV of
/// up to 200 ms (AC Electrical Characteristics).
#[test]
fn the_registers_hold_a_temperature_from_the_last_64_seconds() {
    // 25 °C is 0x1900 and 30 °C 0x1E00.
    for (read_at, registers, unknown) in [(2_000, 0x1900, 0x0700), (65_300, 0x1E00, 0)] {
        let mut sim = Sim::new();
        let rails = sim.add_supply("VCC", "GND", 3.3);
        let bench = bench(&mut sim, TIME, rails);
        bench.temperature.set(&mut sim, Time::from_secs(1), 30.0);
        let read = read_temperature(&mut sim, &bench, Time::from_ms(read_at));
        assert_eq!(read, levels(registers, unknown), "at {read_at} ms");
    }
}

/// CONV reads 1 until its conversion is over, and then the temperature
/// registers hold the new temperature.
///
/// Control Register: CONV starts a conversion and "remains at a 1 from the time
/// it is written until the conversion is finished". AC Electrical
/// Characteristics: tCONV is 125 ms typical and 200 ms at most. Temperature
/// Registers: they "are updated after each user-initiated conversion".
#[test]
fn conv_reads_1_until_its_conversion_is_over_and_the_registers_follow() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, temperature: celsius, .. } = bench(&mut sim, TIME, rails);
    celsius.set(&mut sim, Time::from_secs(1), 30.0);
    let task = sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        cx.until(Time::from_secs(2)).await;
        write(controller, CONTROL, &[0x3C]).await;
        let mut conv = Vec::new();
        for at in [100, 150, 210] {
            cx.until(Time::from_ms(2000 + at)).await;
            conv.push(read_levels(controller, CONTROL).await[2]);
        }
        (conv, temperature(controller, Time::from_ms(2220)).await)
    });
    let (conv, read) = finish(&mut sim, &task, Time::from_ms(2300));
    assert_eq!(conv, [Level::High, Level::Unknown, Level::Low]);
    assert_eq!(read, levels(0x1E00, 0));
}

/// Setting CONV while its conversion may still run is undefined.
///
/// Control Register: a conversion "can only happen when a conversion is not
/// already in progress".
#[test]
fn setting_conv_while_its_conversion_may_still_run_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    sim.build(bench).spawn(move |cx| async move {
        write(controller, CONTROL, &[0x3C]).await;
        cx.delay(Time::from_ms(150)).await;
        write(controller, CONTROL, &[0x3C]).await;
    });
    let what = "CONV set while a DS3231 conversion may still run";
    assert_eq!(sim.run_until(Time::from_ms(300)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// A temperature outside the operating range is undefined.
///
/// Absolute Maximum Ratings: the DS3231SN operates from -40 °C to +85 °C.
#[test]
fn a_temperature_outside_the_operating_range_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, temperature: celsius, .. } = bench(&mut sim, TIME, rails);
    celsius.set(&mut sim, Time::from_ms(1), 90.0);
    sim.build(bench).spawn(move |_| temperature(controller, Time::from_ms(2)));
    let what = "a DS3231 temperature outside its operating range";
    assert_eq!(fault(&mut sim), in_u1(ComponentFault::Undefined { what }));
}

/// A read that rolls over from 12h to 00h gives the time at the rollover.
///
/// Clock and Calendar: "the user buffers are synchronized to the internal
/// registers on any START and when the register pointer rolls over to zero".
#[test]
fn a_read_that_rolls_over_from_12h_gives_the_time_at_the_rollover() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, .. } = bench(&mut sim, at(2026, 12, 15, 4, (9, 30, 59)), rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        // The repeated START comes 100 µs before the update, and 12h is
        // over 80 µs after it.
        cx.until(Time::from_ms(999)).await;
        controller.start().await;
        controller.send(WRITE).await;
        controller.send(0x12).await;
        cx.until(Time::from_us(999_900)).await;
        controller.start().await;
        controller.send(READ).await;
        controller.receive_all(3).await
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(1010)), [0x00, 0x00, 0x31]);
}

/// RST is held low for tREC after power-on, then let go.
///
/// Pushbutton Reset Function and Power-Switch Timing: RST is held low for tREC
/// after VCC comes up. Power-Switch Characteristics: tREC is 250 ms typical and
/// 300 ms at most, which the model takes.
#[test]
fn rst_is_held_low_for_trec_after_power_on() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let pins = bench(&mut sim, TIME, rails).pins;
    assert_eq!(sim.run_until(Time::from_ms(400)), Ok(Stop::Deadline));
    let rst = changes(&sim, pins.rst, Time::ZERO, Time::from_ms(400));
    assert_eq!(rst, [(Time::ZERO, Level::Low), (Time::from_ms(300), Level::High)]);
}

/// A press on RST is debounced by holding RST low for PBDB, and its release is
/// followed by tRST.
///
/// Pushbutton Reset Function and Pushbutton Reset Timing. AC Electrical
/// Characteristics: PBDB and tRST are 250 ms typical, which the model takes.
#[test]
fn a_pushbutton_on_rst_is_debounced_then_followed_by_trst() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, pins, button, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        cx.until(Time::from_ms(400)).await;
        cx.drive(button, Drive::Low);
        cx.until(Time::from_ms(1000)).await;
        cx.drive(button, Drive::HighZ);
    });
    finish(&mut sim, &task, Time::from_ms(1500));
    let rst = changes(&sim, pins.rst, Time::from_ms(1), Time::from_ms(1500));
    let expected = [
        (Time::from_ms(300), Level::High),
        (Time::from_ms(400), Level::Low),
        (Time::from_ms(1250), Level::High),
    ];
    assert_eq!(rst, expected);
}

/// A press on RST let go before PBDB ends is followed by tRST as soon as PBDB
/// ends.
///
/// Pushbutton Reset Function: once PBDB is over, the chip monitors RST, and
/// "Upon detecting release" holds it low for tRST.
#[test]
fn a_short_press_on_rst_is_followed_by_trst_after_pbdb() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let Bench { bench, controller, pins, button, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        quiet(controller).await;
        cx.until(Time::from_ms(400)).await;
        cx.drive(button, Drive::Low);
        cx.until(Time::from_ms(410)).await;
        cx.drive(button, Drive::HighZ);
    });
    finish(&mut sim, &task, Time::from_ms(1500));
    let rst = changes(&sim, pins.rst, Time::from_ms(1), Time::from_ms(1500));
    let expected = [
        (Time::from_ms(300), Level::High),
        (Time::from_ms(400), Level::Low),
        (Time::from_ms(900), Level::High),
    ];
    assert_eq!(rst, expected);
}

/// A STOP too soon after SCL rises is a setup-time finding.
///
/// AC Electrical Characteristics: the bus is checked against the Fast-mode
/// limits, such as tSU:STO of 0.6 µs.
#[test]
fn a_stop_too_soon_after_scl_rises_is_a_setup_time_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    sim.allow(FindingKind::SetupTime);
    let Bench { bench, controller, .. } = bench(&mut sim, TIME, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        controller.send(WRITE).await;
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        cx.delay(Time::from_ns(599)).await;
        controller.sda(true);
    });
    finish(&mut sim, &task, Time::from_ms(10));
    let by: Vec<_> = sim.findings().iter().map(|finding| finding.by).collect();
    assert_eq!(by, ["tSU:STO, SCL rising to STOP"]);
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("DS3231".into()) }
}

/// `fault` as U1 stops the run with it.
fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: u1(), fault }
}
