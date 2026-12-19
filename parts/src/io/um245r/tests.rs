//! Tests cite FTDI's FT245R datasheet, FT_000052 version 2.15, and its UM245R
//! datasheet, FT_000202 version 1.05, by section.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, Level, NetId, Resistances};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_logic::testing::contenders;

use super::{Pins, Timing, Usb, add};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// The bench's inputs.
#[derive(Clone, Copy)]
enum Pin {
    Data(usize),
    Rd,
    Wr,
}

/// An event of a bench: at a time, a pin driven to a level.
type Event = (Time, Pin, Drive);

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive D0 to D7 to `byte` at `at`, or stop driving them.
fn data(at: Time, byte: Option<u8>) -> Vec<Event> {
    (0..8)
        .map(|bit| {
            (at, Pin::Data(bit), byte.map_or(Drive::HighZ, |byte| level(byte >> bit & 1 != 0)))
        })
        .collect()
}

/// A read at `at`: RD# low for 100 ns.
fn read(at: Time) -> Vec<Event> {
    vec![(at, Pin::Rd, Drive::Low), (at + ns(100), Pin::Rd, Drive::High)]
}

/// A write of `byte` at `at`, within every limit of table 3.10: the data from
/// `at`, WR high from 50 ns to 150 ns, and the data released at 200 ns.
fn write(at: Time, byte: u8) -> Vec<Event> {
    let mut events = data(at, Some(byte));
    events.extend([(at + ns(50), Pin::Wr, Drive::High), (at + ns(150), Pin::Wr, Drive::Low)]);
    events.extend(data(at + ns(200), None));
    events
}

/// A bench: the module, and what drives its inputs.
struct Bench {
    sim: Sim,
    pins: Pins,
    usb: Usb,
}

impl Bench {
    /// A UM245R with RD# high, WR low and D0 to D7 not driven, from the start.
    /// Then `events`.
    fn new(events: Vec<Event>) -> Bench {
        Bench::with_wr(Drive::Low, events)
    }

    /// A UM245R with RD# high, WR at `wr` and D0 to D7 not driven, from the
    /// start. Then `events`.
    fn with_wr(wr: Drive, events: Vec<Event>) -> Bench {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let pins = Pins {
            data: std::array::from_fn(|bit| sim.add_net(format!("D{bit}"))),
            rd: sim.add_net("RD#"),
            wr: sim.add_net("WR"),
            txe: sim.add_net("TXE#"),
            rxf: sim.add_net("RXF#"),
        };
        let u1 = sim.add_component("U1", Some("UM245R"));
        sim.set_rails(u1, rails);
        let usb = add(&mut sim.build(u1), pins, Timing::UM245R);
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, rails);
        let mut driver = |net, drive| {
            let driver = sim.build(bench).add_driver(net, Resistances::PLACEHOLDER);
            sim.drive(driver, drive);
            driver
        };
        let data = pins.data.map(|net| driver(net, Drive::HighZ));
        let rd = driver(pins.rd, Drive::High);
        let wr = driver(pins.wr, wr);
        sim.build(bench).spawn(move |cx| async move {
            let mut events = events;
            events.sort_by_key(|&(at, _, _)| at);
            for (at, pin, drive) in events {
                cx.delay(at - cx.now()).await;
                let driver = match pin {
                    Pin::Data(bit) => data[bit],
                    Pin::Rd => rd,
                    Pin::Wr => wr,
                };
                cx.drive(driver, drive);
            }
        });
        Bench { sim, pins, usb }
    }

    fn level(&self, net: NetId, at: Time) -> Level {
        self.sim.nets().level_at(net, at)
    }

    /// What D0 to D7 show at `at`, if every one is a plain 0 or 1.
    fn byte(&self, at: Time) -> Option<u8> {
        self.pins.data.iter().enumerate().try_fold(0, |byte, (bit, &net)| {
            Some(byte | u8::from(self.level(net, at).bit()?) << bit)
        })
    }

    /// What every one of D0 to D7 is at at `at`, if they all agree.
    fn all(&self, at: Time) -> Option<Level> {
        let levels = self.pins.data.map(|net| self.level(net, at));
        levels.iter().all(|&level| level == levels[0]).then_some(levels[0])
    }
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("UM245R".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

/// A [`Busy`](FindingKind::Busy) finding, which names no net.
fn busy(time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind: FindingKind::Busy, net: None, time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

// ---- reads: FT245R sections 3.2 and 3.5 ----

/// RXF# is high while there is nothing to read, and goes low as soon as the
/// host sends a byte.
///
/// FT245R table 3.4, RXF#: "When high, do not read data from the FIFO. When
/// low, there is data available in the FIFO".
#[test]
fn rxf_goes_low_when_the_host_sends_a_byte() {
    let mut bench = Bench::new(vec![]);
    assert_eq!(bench.sim.run_until(ns(1000)), OK);
    bench.usb.send(&mut bench.sim, b"A");
    assert_eq!(bench.sim.run_until(ns(2000)), OK);
    assert_eq!(bench.level(bench.pins.rxf, ns(999)), Level::High);
    assert_eq!(bench.level(bench.pins.rxf, ns(1000)), Level::Low);
}

/// RD# falling fetches the byte, which the outputs show from T3 after it until
/// RD# rises. Then RXF# is unclear for T5 and high for T6, and goes low again
/// for the next byte. When RD# rises, the outputs are unclear, and float 25 ns
/// later, the model's time, so that the pull-ups hold the data high.
///
/// FT245R figure 3.3 and table 3.9: T3, RD# active to valid data, 20 to 50 ns.
/// T4, valid data hold time from RD# inactive, at least 0. T5, RD# inactive to
/// RXF#, 0 to 25 ns. T6, RXF# inactive after RD cycle, at least 80 ns.
#[test]
fn a_read_shows_the_byte_and_turns_rxf_high_for_t6() {
    let mut events = read(ns(100));
    events.extend(read(ns(400)));
    let mut bench = Bench::new(events);
    bench.usb.send(&mut bench.sim, b"AB");
    assert_eq!(bench.sim.run_until(ns(1000)), OK);
    assert_eq!(bench.all(ns(99)), Some(Level::High));
    assert_eq!(bench.all(ns(100)), Some(Level::Unknown));
    assert_eq!(bench.all(ns(149)), Some(Level::Unknown));
    assert_eq!(bench.byte(ns(150)), Some(b'A'));
    assert_eq!(bench.byte(ns(199)), Some(b'A'));
    assert_eq!(bench.all(ns(200)), Some(Level::Unknown));
    assert_eq!(bench.all(ns(225)), Some(Level::High));
    let rxf = |at| bench.level(bench.pins.rxf, ns(at));
    assert_eq!(
        [rxf(199), rxf(200), rxf(224), rxf(225), rxf(304), rxf(305)],
        [Level::Low, Level::Unknown, Level::Unknown, Level::High, Level::High, Level::Low]
    );
    assert_eq!(bench.byte(ns(450)), Some(b'B'));
    assert_eq!(rxf(605), Level::High);
    assert_eq!(rxf(1000), Level::High);
}

/// A read while RXF# is high is a finding.
///
/// FT245R table 3.4, RXF#: "When high, do not read data from the FIFO."
#[test]
fn a_read_while_rxf_is_high_is_a_finding() {
    let mut bench = Bench::new(read(ns(100)));
    let end = bench.sim.run_until(ns(1000));
    assert_eq!(end, busy(ns(100), "RD# while RXF# is high"));
}

/// RD# low for less than T1 is a finding.
///
/// FT245R table 3.9: T1, RD# active pulse width, at least 50 ns.
#[test]
fn rd_low_for_less_than_t1_is_a_finding() {
    let events = vec![(ns(100), Pin::Rd, Drive::Low), (ns(149), Pin::Rd, Drive::High)];
    let mut bench = Bench::new(events);
    bench.usb.send(&mut bench.sim, b"A");
    let by = "T1, RD# active pulse width";
    assert_eq!(
        bench.sim.run_until(ns(1000)),
        found(FindingKind::PulseDuration, "RD#", ns(149), by)
    );
}

/// RD# high for less than T2 between reads is a finding.
///
/// FT245R table 3.9: T2, RD# to RD# pre-charge time, at least 50 ns plus T6.
#[test]
fn rd_high_for_less_than_t2_is_a_finding() {
    let mut events = read(ns(100));
    events.extend(read(ns(329)));
    let mut bench = Bench::new(events);
    bench.usb.send(&mut bench.sim, b"AB");
    let by = "T2, RD# to RD# pre-charge";
    assert_eq!(
        bench.sim.run_until(ns(1000)),
        found(FindingKind::PulseDuration, "RD#", ns(329), by)
    );
}

/// While RD# is at a level nobody knows and RXF# is low, it may hide an edge
/// that fetches a byte, which is a finding. From power-up, before it has had a
/// plain level, it is not.
///
/// FT245R table 3.4, RD#: "Fetched the next FIFO data byte (if available) from
/// the receive FIFO buffer when RD# goes from high to low."
#[test]
fn an_unclear_rd_with_a_byte_to_read_is_a_finding() {
    let mut bench = Bench::new(vec![(ns(100), Pin::Rd, Drive::Unknown)]);
    bench.usb.send(&mut bench.sim, b"A");
    let end = bench.sim.run_until(ns(1000));
    assert_eq!(end, found(FindingKind::UnknownInput, "RD#", ns(100), "RD#"));

    let mut bench = Bench::new(vec![(ns(100), Pin::Rd, Drive::Unknown)]);
    assert_eq!(bench.sim.run_until(ns(1000)), OK);
    assert_eq!(bench.all(ns(1000)), Some(Level::Unknown));
}

// ---- writes: FT245R sections 3.2 and 3.6 ----

/// A strobe on WR, high then low, writes the byte on D0 to D7 when it falls.
/// TXE# is then unclear for T11 and high for T12, and goes low again.
///
/// FT245R table 3.4, WR: "Writes the data byte on the D0...D7 pins into the
/// transmit FIFO buffer when WR goes from high to low." Figure 3.4 and table
/// 3.10: T11, WR inactive to TXE#, 5 to 25 ns, and 0 to 25 ns in UM245R table
/// 4.5. T12, TXE# inactive after WR cycle, at least 80 ns.
#[test]
fn a_write_sends_the_byte_and_turns_txe_high_for_t12() {
    let mut events = write(ns(0), 0x5a);
    events.extend(write(ns(300), 0xa5));
    let mut bench = Bench::new(events);
    assert_eq!(bench.sim.run_until(ns(1000)), OK);
    assert_eq!(bench.usb.received(&mut bench.sim), [0x5a, 0xa5]);
    assert_eq!(bench.usb.received(&mut bench.sim), []);
    let txe = |at| bench.level(bench.pins.txe, ns(at));
    assert_eq!(
        [txe(149), txe(150), txe(174), txe(175), txe(254), txe(255)],
        [Level::Low, Level::Unknown, Level::Unknown, Level::High, Level::High, Level::Low]
    );
}

/// WR high from power-up is no strobe, so WR falling then writes nothing.
///
/// FT245R table 3.4, TXE#: "data can be written into the FIFO by strobing WR
/// high, then low."
#[test]
fn wr_high_from_power_up_writes_nothing() {
    let mut events = vec![(ns(100), Pin::Wr, Drive::Low)];
    events.extend(data(ns(0), Some(1)));
    let mut bench = Bench::with_wr(Drive::High, events);
    assert_eq!(bench.sim.run_until(ns(1000)), OK);
    assert_eq!(bench.usb.received(&mut bench.sim), []);
}

/// A write while TXE# is high is a finding, and writes nothing.
///
/// FT245R table 3.4, TXE#: "When high, do not write data into the FIFO."
#[test]
fn a_write_while_txe_is_high_is_a_finding() {
    let mut events = write(ns(0), 1);
    events.extend([(ns(200), Pin::Wr, Drive::High), (ns(250), Pin::Wr, Drive::Low)]);
    events.extend(data(ns(200), Some(2)));
    let mut bench = Bench::new(events);
    let end = bench.sim.run_until(ns(1000));
    assert_eq!(end, busy(ns(250), "WR while TXE# is high"));
    assert_eq!(bench.usb.received(&mut bench.sim), [1]);
}

/// WR high for less than T7 is a finding.
///
/// FT245R table 3.10: T7, WR active pulse width, at least 50 ns.
#[test]
fn wr_high_for_less_than_t7_is_a_finding() {
    let mut events = data(ns(0), Some(1));
    events.extend([(ns(50), Pin::Wr, Drive::High), (ns(99), Pin::Wr, Drive::Low)]);
    let mut bench = Bench::new(events);
    let by = "T7, WR active pulse width";
    assert_eq!(bench.sim.run_until(ns(1000)), found(FindingKind::PulseDuration, "WR", ns(99), by));
}

/// WR low for less than T8 between strobes is a finding.
///
/// FT245R table 3.10: T8, WR to WR pre-charge time, at least 50 ns.
#[test]
fn wr_low_for_less_than_t8_is_a_finding() {
    let mut events = write(ns(0), 1);
    events.push((ns(199), Pin::Wr, Drive::High));
    let mut bench = Bench::new(events);
    let by = "T8, WR to WR pre-charge";
    assert_eq!(bench.sim.run_until(ns(1000)), found(FindingKind::PulseDuration, "WR", ns(199), by));
}

/// Data that changes less than T9 before WR falls is a finding.
///
/// FT245R table 3.10: T9, valid data setup to WR falling edge, at least 20 ns.
#[test]
fn data_set_up_for_less_than_t9_is_a_finding() {
    let mut events = write(ns(0), 0);
    events.push((ns(131), Pin::Data(2), Drive::High));
    let mut bench = Bench::new(events);
    let by = "T9, data before WR falls";
    assert_eq!(bench.sim.run_until(ns(1000)), found(FindingKind::SetupTime, "D2", ns(150), by));
}

/// Data at a level nobody knows when WR writes it is a finding.
///
/// FT245R table 3.4, WR: the byte on D0 to D7 is written when WR falls.
#[test]
fn unclear_data_at_a_write_is_a_finding() {
    let mut events = write(ns(0), 0);
    events.push((ns(10), Pin::Data(7), Drive::Unknown));
    let mut bench = Bench::new(events);
    let end = bench.sim.run_until(ns(1000));
    assert_eq!(end, found(FindingKind::UnknownInput, "D7", ns(150), "DB7"));
}

/// While WR is at a level nobody knows and TXE# is low, it may hide a strobe,
/// which is a finding.
///
/// FT245R table 3.4, TXE#: "When low, data can be written into the FIFO by
/// strobing WR high, then low."
#[test]
fn an_unclear_wr_that_could_write_is_a_finding() {
    let mut bench = Bench::new(vec![(ns(100), Pin::Wr, Drive::Unknown)]);
    let end = bench.sim.run_until(ns(1000));
    assert_eq!(end, found(FindingKind::UnknownInput, "WR", ns(100), "WR"));
}

// ---- pins ----

/// D0 to D7, RD# and WR are pulled up inside the chip.
///
/// FT245R table 3.4, note 3: "When used in Input Mode, the input pins are
/// pulled to VCCIO via internal 200kΩ resistors."
#[test]
fn the_inputs_are_pulled_up() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let pins = Pins {
        data: std::array::from_fn(|bit| sim.add_net(format!("D{bit}"))),
        rd: sim.add_net("RD#"),
        wr: sim.add_net("WR"),
        txe: sim.add_net("TXE#"),
        rxf: sim.add_net("RXF#"),
    };
    let u1 = sim.add_component("U1", Some("UM245R"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, Timing::UM245R);
    assert_eq!(sim.run_until(ns(1000)), OK);
    for net in pins.data.into_iter().chain([pins.rd, pins.wr]) {
        assert_eq!(sim.nets().level(net), Level::High);
    }
}

/// Another driver on TXE# or RXF# is a contention, as the module drives both
/// levels.
///
/// UM245R table 6.3: VOH and VOL, driven.
#[test]
fn another_driver_on_txe_or_rxf_is_a_contention() {
    let chip = |sim: &mut Builder, [rd, wr]: [NetId; 2], [txe, rxf]: [NetId; 2]| {
        let data = std::array::from_fn(|bit| sim.add_net(format!("D{bit}")));
        add(sim, Pins { data, rd, wr, txe, rxf }, Timing::UM245R);
    };
    assert_eq!(contenders(chip, [Drive::High, Drive::Low]), ["TXE#", "RXF#"]);
}

/// The module's 24-pin DIP puts DB0 on pin 1, DB4 on 2, DB2 on 3, DB1 on 5, DB7
/// on 6, DB5 on 8, DB6 on 9, DB3 on 10, RD# on 12, WR on 18, TXE# on 22 and
/// RXF# on 23, with GND on 7 and 24 and VCC on 15 and 21.
///
/// UM245R section 4.1, figure 4.1, and table 4.1.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{PACKAGE, pinout};

    let pin = package_nets(PACKAGE.pins);
    let pins = pinout(&pin);
    assert_eq!(pins.data.map(pin_number), [1, 5, 3, 10, 2, 8, 9, 6]);
    assert_eq!([pins.rd, pins.wr, pins.txe, pins.rxf].map(pin_number), [12, 18, 22, 23]);
    assert_eq!(PACKAGE.vcc_pins().collect::<Vec<_>>(), [15, 21]);
    assert_eq!(PACKAGE.gnd_pins().collect::<Vec<_>>(), [7, 24]);
    // VIO, PWE#, SLD, USB, PU2, PU1, 3V3 and RST#, which the model does not
    // use.
    let unused = [4, 11, 13, 14, 16, 17, 19, 20].map(&pin);
    check_pinout(
        PACKAGE,
        pins.data.into_iter().chain([pins.rd, pins.wr, pins.txe, pins.rxf]).chain(unused),
    );
}
