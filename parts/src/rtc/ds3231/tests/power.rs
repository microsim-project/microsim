//! The supplies of a DS3231, which is placed from its description.

use std::future::Future;

use microsim_core::chip::Wiring;
use microsim_core::param::{Param, Parameters};
use microsim_core::part::Part;
use microsim_core::sim::net::SourceId;

use super::super::{DS3231S, DS3231SN};
use super::*;
use crate::description::Description;

const MS: fn(u64) -> Time = Time::from_ms;
const SECS: fn(u64) -> Time = Time::from_secs;

/// A DS3231 whose supplies can be switched, with a controller and pull-ups on
/// a supply of 3.3 V that stays on.
struct Board {
    sim: Sim,
    u1: Part,
    rtc: Rtc,
    vcc: SourceId,
    vbat: SourceId,
    bench: ComponentId,
    controller: Controller,
}

impl Board {
    /// A DS3231SN that gets power for the first time, `vcc` and `vbat` volts.
    fn new(vcc: f64, vbat: f64) -> Board {
        Board::with(&DS3231SN, vcc, vbat)
    }

    fn with(description: &'static Description, vcc: f64, vbat: f64) -> Board {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let [battery, on] = ["VBAT", "+3V3"].map(|name| sim.add_net(name));
        let [vcc, vbat, _] = [(rails.vcc, vcc), (battery, vbat), (on, 3.3)]
            .map(|(net, volts)| sim.add_source(net, rails.gnd, volts));
        let supplies = [("14".to_owned(), battery)].into();
        let wiring = Wiring { rails: Some(rails), supplies, ..Wiring::default() };
        let column = description.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(description.parameters(column)).params(Param::Maximum);
        let u1 = description.place(&mut sim, "U1", "DS3231", &wiring, &parameters, None).unwrap();
        let rtc = u1.handle::<Rtc>().unwrap().clone();
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, Rails { vcc: on, gnd: rails.gnd });
        let [scl, sda, int_sqw, out_32khz] =
            ["SCL", "SDA", "INT/SQW", "32kHz"].map(|pin| u1.pad(pin).unwrap());
        let controller = Controller::on(&mut sim.build(bench), i2c::Pins { scl, sda });
        for net in [int_sqw, out_32khz] {
            let pull_up = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
            sim.drive(pull_up, Drive::PullUp);
        }
        Board { sim, u1, rtc, vcc, vbat, bench, controller }
    }

    /// One on 3.3 V and a battery of 3 V, which has kept [`TIME`].
    fn kept() -> Board {
        let mut board = Board::new(3.3, 3.0);
        board.rtc.set_time(&mut board.sim, TIME);
        board
    }

    /// Set VCC, and run for `span`.
    fn vcc(&mut self, volts: f64, span: Time) {
        self.sim.set_source(self.vcc, volts);
        self.run(span);
    }

    fn run(&mut self, span: Time) {
        assert_eq!(self.sim.run_until(self.sim.now() + span), Ok(Stop::Deadline));
    }

    /// Run `transfer` on the bus, which takes less than 1 ms.
    fn transfer<T: Send + 'static, F>(&mut self, transfer: impl FnOnce(Controller) -> F) -> T
    where
        F: Future<Output = T> + Send + 'static,
    {
        let controller = self.controller;
        let task = self.sim.build(self.bench).spawn(move |_| transfer(controller));
        self.run(MS(1));
        self.sim.take_result(&task).expect("the transfer is done")
    }

    fn level(&self, pin: &str) -> Level {
        self.sim.nets().level(self.u1.pad(pin).unwrap())
    }

    fn time(&mut self) -> DateTime {
        self.rtc.time(&mut self.sim).unwrap()
    }

    fn osf(&mut self) -> Level {
        self.transfer(|controller| read_levels(controller, STATUS))[0]
    }

    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.by)).collect()
    }
}

/// The start of a chip's time (Power Control), with the seconds `second`.
fn first(second: u8) -> DateTime {
    at(2000, 1, 1, 1, (0, 0, second))
}

/// Pin Configuration.
#[test]
fn the_pins_are_where_the_datasheet_has_them() {
    for description in [&DS3231S, &DS3231SN] {
        let pins = description.pins;
        assert_eq!(pins[..4], ["32kHz", "VCC", "INT/SQW", "RST"]);
        assert_eq!(pins[4..12], ["NC"; 8]);
        assert_eq!(pins[12..], ["GND", "VBAT", "SDA", "SCL"]);
    }
}

/// Power Control: "On the first application of power (VCC) ... the time and
/// date registers are reset to 01/01/00 01 00:00:00". Status Register: OSF is
/// set "the first time power is applied".
#[test]
fn a_new_chip_starts_at_the_beginning_of_2000_with_osf_set() {
    let mut board = Board::new(3.3, 0.0);
    board.run(MS(500));
    assert_eq!((board.time(), board.osf()), (first(0), Level::High));
    board.run(SECS(2));
    assert_eq!(board.time(), first(2));
}

/// Power Control: "If the oscillator is not running ... when VCC is applied,
/// tREC is bypassed and RST immediately goes high."
#[test]
fn a_new_chip_lets_rst_go_at_once() {
    let mut board = Board::new(3.3, 0.0);
    board.run(MS(1));
    assert_eq!(board.level("RST"), Level::High);
}

/// Table 1: below VPF and VBAT, VBAT is the active supply. Power Control: RST
/// is low while VCC is below VPF, and for tREC after it returns, which is at
/// most 300 ms.
#[test]
fn a_battery_keeps_the_time_while_vcc_is_off() {
    let mut board = Board::kept();
    board.run(MS(500));
    assert_eq!(board.level("RST"), Level::High);
    board.vcc(0.0, SECS(10));
    assert_eq!(board.level("RST"), Level::Low);
    board.vcc(3.3, MS(299));
    assert_eq!(board.level("RST"), Level::Low);
    board.run(MS(2));
    assert_eq!(board.level("RST"), Level::High);
    assert_eq!(board.time(), DateTime { second: 10, ..TIME });
    assert_eq!(board.osf(), Level::Low);
    assert_eq!(board.findings(), []);
}

/// Table 1: without VBAT too, nothing powers the chip.
#[test]
fn a_chip_without_a_battery_forgets_the_time_without_vcc() {
    let mut board = Board::new(3.3, 0.0);
    board.rtc.set_time(&mut board.sim, TIME);
    board.sim.allow(FindingKind::Unpowered);
    board.run(SECS(1));
    board.vcc(0.0, SECS(1));
    let pins = ["RST", "SDA"].map(|pin| board.level(pin));
    assert_eq!(pins, [Level::Floating, Level::High], "SDA has a pull-up");
    board.vcc(3.3, MS(500));
    assert_eq!((board.time(), board.osf()), (first(0), Level::High));
    assert_eq!(board.findings(), [(FindingKind::Unpowered, "VCC")]);
}

/// Table 1: a chip on its battery has nothing else.
#[test]
fn a_chip_whose_battery_is_taken_out_without_vcc_forgets_the_time() {
    let mut board = Board::kept();
    board.sim.allow(FindingKind::Unpowered);
    board.vcc(0.0, SECS(1));
    assert_eq!(board.findings(), []);
    board.sim.set_source(board.vbat, 0.0);
    board.run(SECS(1));
    assert_eq!(board.findings(), [(FindingKind::Unpowered, "VCC")]);
    board.sim.set_source(board.vbat, 3.0);
    board.vcc(3.3, MS(1));
    assert_eq!(board.time(), first(0));
}

/// Table 1: below VPF but above VBAT, VCC is the active supply, and RST is low
/// (Power Control). VPF is 2.45 V to 2.70 V.
#[test]
fn a_vcc_below_vpf_still_powers_a_chip_without_a_battery() {
    let mut board = Board::new(3.3, 0.0);
    board.rtc.set_time(&mut board.sim, TIME);
    board.run(MS(500));
    board.vcc(2.4, SECS(1));
    assert_eq!(board.level("RST"), Level::Low);
    let control = board.transfer(|controller| read(controller, CONTROL, 1));
    assert_eq!(control, [0x1C]);
    assert_eq!(board.time(), DateTime { second: 1, ..TIME });
    assert_eq!(board.findings(), []);
}

/// Electrical Characteristics: VPF is 2.45 V to 2.70 V, so nobody can say
/// whether a chip on 2.6 V has a power failure.
#[test]
fn a_vcc_that_may_be_below_vpf_or_above_stops_the_run() {
    let mut board = Board::new(2.6, 3.0);
    let what = "a DS3231 whose VCC is between the lowest and the highest VPF";
    let fault = ComponentFault::Undefined { what };
    assert_eq!(board.sim.run_until(MS(1)), Err(in_u1(fault)));
}

/// Power Control: "the first time VBAT is applied to the device, the oscillator
/// will not start up until VCC exceeds VPF, or until a valid I2C address is
/// written to the part." The bus works on VBAT (I2C Interface).
#[test]
fn a_new_chip_on_its_battery_waits_for_vcc_or_its_address() {
    for on_vcc in [true, false] {
        let mut board = Board::new(0.0, 3.0);
        board.run(SECS(5));
        assert_eq!((board.time(), board.level("32kHz")), (first(0), Level::Unknown));
        if on_vcc {
            board.vcc(3.3, MS(1));
        } else {
            board.transfer(|controller| read(controller, CONTROL, 1));
        }
        board.run(MS(2500));
        assert_eq!(board.time(), first(2), "on VCC: {on_vcc}");
        assert_eq!(board.findings(), []);
    }
}

/// Control Register: with EOSC set, "the oscillator is stopped when the DS3231
/// switches to VBAT", and "all register data is static". AC Electrical
/// Characteristics: OSF is set after a stop of tOSF, typically 100 ms. Note 13:
/// "If the EOSC bit is a 1, tREC is bypassed and RST immediately goes high."
#[test]
fn eosc_stops_the_clock_on_the_battery() {
    for (stopped, osf) in [(SECS(10), Level::High), (MS(50), Level::Unknown)] {
        let mut board = Board::kept();
        board.transfer(|controller| write(controller, CONTROL, &[0x9C]));
        board.run(MS(1500));
        assert_eq!(board.time(), DateTime { second: 1, ..TIME }, "it runs on VCC");
        board.vcc(0.0, stopped);
        assert_eq!(board.time(), DateTime { second: 1, ..TIME });
        board.vcc(3.3, MS(1));
        assert_eq!(board.level("RST"), Level::High);
        assert_eq!(board.osf(), osf);
        board.run(MS(1100));
        assert_eq!(board.time(), DateTime { second: 2, ..TIME });
    }
}

/// Control Register: "When BBSQW is logic 0, the INT/SQW pin goes high
/// impedance when VCC < VPF", and with BBSQW set the square wave is enabled.
#[test]
fn the_square_wave_goes_on_below_vpf_only_with_bbsqw_set() {
    // RS2 and RS1 clear, for 1 Hz, and INTCN clear.
    for (control, changes) in [(0x00, 0), (0x40, 4)] {
        let mut board = Board::kept();
        board.transfer(move |controller| async move {
            write(controller, CONTROL, &[control]).await;
        });
        board.run(MS(600));
        board.vcc(0.0, SECS(2));
        let int = board.u1.pad("INT/SQW").unwrap();
        let since = super::changes(&board.sim, int, MS(602), MS(2601));
        assert_eq!(since.len(), changes, "{since:?}");
        assert_eq!(board.sim.nets().level_at(int, MS(700)), Level::High);
    }
}

/// Control Register: INT/SQW is high impedance below VPF without BBSQW. With it
/// the data sheet enables the square wave, and says nothing of alarms. Alarm 1
/// is once per second here (table 2).
#[test]
fn an_alarm_below_vpf_pulls_int_low_only_as_far_as_the_datasheet_says() {
    for (control, int) in [(0x1D, Level::High), (0x5D, Level::Unknown)] {
        let mut board = Board::kept();
        board.transfer(|controller| write(controller, ALARM_1, &[M; 4]));
        board.transfer(|controller| write(controller, STATUS, &[0x00]));
        board.transfer(move |controller| async move {
            write(controller, CONTROL, &[control]).await;
        });
        board.vcc(0.0, SECS(2));
        assert_eq!(board.level("INT/SQW"), int);
        board.vcc(3.3, MS(1));
        assert_eq!(board.level("INT/SQW"), Level::Low);
    }
}

/// Recommended Operating Conditions: VCC and VBAT are 2.3 V to 5.5 V. Pin
/// Description: either may be on ground.
#[test]
fn a_supply_out_of_range_is_a_finding_and_one_that_is_off_only_without_the_other() {
    let findings = |vcc, vbat| {
        let mut board = Board::new(vcc, vbat);
        board.sim.allow(FindingKind::SupplyRange);
        board.sim.allow(FindingKind::Unpowered);
        board.run(MS(1));
        board.findings()
    };
    for (vcc, vbat) in [(3.3, 0.0), (0.0, 3.0), (5.5, 5.5)] {
        assert_eq!(findings(vcc, vbat), []);
    }
    assert_eq!(findings(0.0, 0.0), [(FindingKind::Unpowered, "VCC")]);
    let range = |by| (FindingKind::SupplyRange, by);
    assert_eq!(findings(3.3, 2.2), [range("VBAT (2.3 V to 5.5 V)")]);
    assert_eq!(findings(5.6, 3.0), [range("VCC (2.3 V to 5.5 V)")]);
}

/// Temperature Registers: they "are set to a default temperature of 0°C" on
/// power reset. Power Control: the first measurement is approximately 2 seconds
/// after VCC is applied, and tCONV is at most 200 ms. 25 °C is 0x1900.
#[test]
fn a_new_chip_reads_0_degrees_until_its_first_conversion() {
    let read_at = |time| {
        let mut board = Board::new(3.3, 0.0);
        board.rtc.set_temperature(&mut board.sim, 25.0);
        board.transfer(move |controller| write(controller, STATUS, &[0x80]));
        board.run(time);
        let now = board.sim.now();
        board.transfer(move |controller| temperature(controller, now))
    };
    assert_eq!(read_at(MS(100)), levels(0, 0));
    assert_eq!(read_at(SECS(1)), levels(0, 0x1900));
    assert_eq!(read_at(MS(2200)), levels(0x1900, 0));
}

/// Nothing says what a chip measures that the test has set no temperature for.
#[test]
fn a_temperature_that_nobody_has_set_stops_the_run() {
    let mut board = Board::kept();
    let controller = board.controller;
    board.sim.build(board.bench).spawn(move |_| read(controller, TEMPERATURE, 1));
    let what = "the temperature of a DS3231 for which the test has set none";
    assert_eq!(fault(&mut board.sim), in_u1(ComponentFault::Undefined { what }));
}

/// Absolute Maximum Ratings: the DS3231S operates at 0 °C to +70 °C, and the
/// DS3231SN at -40 °C to +85 °C.
#[test]
fn a_ds3231s_operates_in_a_smaller_range_than_a_ds3231sn() {
    let runs = |description, celsius| {
        let mut board = Board::with(description, 3.3, 0.0);
        board.rtc.set_time(&mut board.sim, TIME);
        board.rtc.set_temperature(&mut board.sim, celsius);
        let controller = board.controller;
        board.sim.build(board.bench).spawn(move |_| read(controller, TEMPERATURE, 1));
        board.sim.run_until(MS(1)).is_ok()
    };
    assert_eq!([-1.0, 0.0, 70.0, 71.0].map(|at| runs(&DS3231S, at)), [false, true, true, false]);
    assert_eq!(
        [-41.0, -40.0, 85.0, 86.0].map(|at| runs(&DS3231SN, at)),
        [false, true, true, false]
    );
}
