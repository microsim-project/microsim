//! Tests cite FTDI's FT245R datasheet, FT_000052 version 2.15, and its UM245R
//! datasheet, FT_000202 version 1.05, by section.

use microsim_core::chip::Wiring;
use microsim_core::param::{Param, Parameters};
use microsim_core::part::Part;
use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Rails, SourceId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_logic::testing::contenders;

use super::{Pins, Timing, UM245R, Usb, add};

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

/// A net for each pin.
fn nets(sim: &mut Sim) -> Pins {
    Pins {
        data: std::array::from_fn(|bit| sim.add_net(format!("D{bit}"))),
        rd: sim.add_net("RD#"),
        wr: sim.add_net("WR"),
        txe: sim.add_net("TXE#"),
        rxf: sim.add_net("RXF#"),
        pwe: sim.add_net("PWE#"),
        rst: sim.add_net("RST#"),
        regulated: sim.add_net("3V3"),
    }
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
        let pins = nets(&mut sim);
        let u1 = sim.add_component("U1", Some("UM245R"));
        sim.set_rails(u1, rails);
        let usb = add(&mut sim.build(u1), pins, Timing::UM245R);
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, rails);
        let mut driver = |net, drive| {
            let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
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
    let pins = nets(&mut sim);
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
        let pins = Pins { rd, wr, txe, rxf, ..nets(sim) };
        add(sim, pins, Timing::UM245R);
    };
    assert_eq!(contenders(chip, [Drive::High, Drive::Low]), ["TXE#", "RXF#"]);
}

/// UM245R section 4.1, figure 4.1, and table 4.1.
#[test]
fn the_pinout_follows_the_datasheet() {
    let numbers = |name| -> Vec<usize> {
        let pins = (1..).zip(UM245R.pins);
        pins.filter(|(_, pin)| **pin == name).map(|(number, _)| number).collect()
    };
    let data = ["DB0", "DB1", "DB2", "DB3", "DB4", "DB5", "DB6", "DB7"];
    assert_eq!(data.map(numbers).concat(), [1, 5, 3, 10, 2, 8, 9, 6]);
    assert_eq!(["RD", "WR", "TXE", "RXF"].map(numbers).concat(), [12, 18, 22, 23]);
    assert_eq!(["PWE", "RST", "3V3", "VIO"].map(numbers).concat(), [11, 20, 19, 4]);
    assert_eq!(["SLD", "USB", "PU2", "PU1"].map(numbers).concat(), [13, 14, 16, 17]);
    assert_eq!((numbers("VCC"), numbers("GND")), (vec![15, 21], vec![7, 24]));
    assert_eq!(UM245R.pins.len(), 24);
}

/// Table 4.1, PWE#: "Goes low after the device is configured by USB".
#[test]
fn pwe_is_low_while_the_module_is_configured() {
    let mut bench = Bench::new(vec![]);
    assert_eq!(bench.sim.run_until(ns(100)), OK);
    assert_eq!(bench.level(bench.pins.pwe, ns(100)), Level::Low);
}

/// Table 4.1, RST#: "Can be used by an external device to reset the FT245R. If
/// not required can be left unconnected, or pulled up to VCCIO."
#[test]
fn a_low_on_rst_stops_the_run_and_a_high_does_not() {
    let run = |drive| {
        let mut bench = Bench::new(vec![]);
        let other = bench.sim.add_component("SW1", None);
        let rails = bench.sim.add_supply("+5V", "0V", 5.0);
        let mut other = bench.sim.build(other).on(rails);
        let driver = other.add_driver(bench.pins.rst, Electrical::PLACEHOLDER);
        bench.sim.drive(driver, drive);
        bench.sim.run_until(ns(100))
    };
    assert_eq!(run(Drive::High), OK);
    let what = "a reset of the UM245R by RST#";
    let fault = ComponentFault::Unmodelled { what };
    assert_eq!(run(Drive::Low), Err(Fault::Component { component: u1(), fault }));
}

// ---- power ----

/// A UM245R whose VCC is 5 V.
struct Powered {
    sim: Sim,
    part: Part,
    vcc: SourceId,
}

/// What a UM245R's VIO is on.
#[derive(Clone, Copy)]
enum Vio {
    /// A supply of this voltage.
    Volts(f64),
    /// The module's own 3V3, as with J1 on 1 and 2.
    Regulator,
}

impl Powered {
    fn new(vio: Vio) -> Powered {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let vcc = sim.add_source(rails.vcc, rails.gnd, 5.0);
        let io = sim.add_net("VIO");
        let mut wiring = Wiring { rails: Some(rails), ..Wiring::default() };
        wiring.supplies.insert("4".into(), io);
        match vio {
            Vio::Volts(volts) => _ = sim.add_source(io, rails.gnd, volts),
            Vio::Regulator => _ = wiring.pins.insert("3V3".into(), io),
        }
        let column = UM245R.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(column.parameters).params(Param::Maximum);
        let part = UM245R.place(&mut sim, "U1", "UM245R", &wiring, &parameters, None).unwrap();
        Powered { sim, part, vcc }
    }

    /// The voltage of a pin above GND.
    fn volts(&self, pin: &str) -> Option<f64> {
        let Rails { gnd, .. } = self.sim.rails(self.part.component()).unwrap();
        self.sim.nets().voltage(self.part.pin(pin).unwrap(), gnd)
    }
}

/// Table 4.1, VIO: "+1.8V to +5.25V supply to the FIFO Interface and Control
/// group pins".
#[test]
fn the_interface_is_at_the_levels_of_vio() {
    for volts in [1.8, 3.3, 5.25] {
        let mut module = Powered::new(Vio::Volts(volts));
        assert_eq!(module.sim.run_until(ns(100)), OK);
        for pin in ["RXF", "DB0"] {
            assert!((module.volts(pin).unwrap() - volts).abs() < 1e-6, "{pin}");
        }
    }
}

/// Table 4.1, 3V3: "This pin can also be used to supply the FT245RL's VCCIO pin
/// by connecting this pin to pin 4 (VIO)". FT245R table 5.2: it is typically
/// 3.3 V.
#[test]
fn the_regulator_can_supply_vio() {
    let mut module = Powered::new(Vio::Regulator);
    assert_eq!(module.sim.run_until(ns(100)), OK);
    assert!((module.volts("RXF").unwrap() - 3.3).abs() < 1e-3);
}

/// Table 6.2: VCCIO is 1.8 V to 5.25 V.
#[test]
fn a_vio_that_is_off_or_out_of_range_is_a_finding() {
    let range = "VIO (1.8 V to 5.25 V)";
    let supply = |volts| Powered::new(Vio::Volts(volts)).sim.run_until(ns(100));
    assert_eq!(supply(0.0), found(FindingKind::Unpowered, "VIO", ns(0), "VIO"));
    assert_eq!(supply(1.7), found(FindingKind::SupplyRange, "VIO", ns(0), range));
    assert_eq!(supply(5.3), found(FindingKind::SupplyRange, "VIO", ns(0), range));
}

/// No document says what the host does with bytes for a module that is
/// unplugged. They wait, as they do for any other board that is not reading.
#[test]
fn a_module_without_power_releases_its_pins_and_leaves_bytes_with_the_host() {
    for vio in [Vio::Volts(3.3), Vio::Regulator] {
        let mut module = Powered::new(vio);
        module.sim.allow(FindingKind::Unpowered);
        assert_eq!(module.sim.run_until(ns(100)), OK);
        module.sim.set_source(module.vcc, 0.0);
        let usb = module.part.handle::<Usb>().unwrap().clone();
        usb.send(&mut module.sim, &[1]);
        assert_eq!(module.sim.run_until(ns(200)), OK);
        let level = |module: &Powered, pin| module.sim.nets().level(module.part.pin(pin).unwrap());
        for pin in ["RXF", "TXE", "PWE", "DB0", "WR"] {
            assert_eq!(level(&module, pin), Level::Floating, "{pin}");
        }
        module.sim.set_source(module.vcc, 5.0);
        assert_eq!(module.sim.run_until(ns(300)), OK);
        assert_eq!(level(&module, "RXF"), Level::Low);
    }
}
