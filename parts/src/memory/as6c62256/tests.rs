//! Tests cite Alliance Memory's AS6C62256 datasheet, revision 1.2, by page, as
//! it has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_logic::testing::contenders;

use super::{BYTES, Pins, Ram, Timing, add};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// The bench's inputs.
#[derive(Clone, Copy)]
enum Pin {
    Address(usize),
    Data(usize),
    Ce,
    Oe,
    We,
}

/// An event of a bench: at a time, a pin driven to a level.
type Event = (Time, Pin, Drive);

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive A0 to A14 to `address` at `at`.
fn address(at: Time, address: usize) -> Vec<Event> {
    (0..15).map(|bit| (at, Pin::Address(bit), level(address >> bit & 1 != 0))).collect()
}

/// Drive DQ0 to DQ7 to `byte` at `at`, or stop driving them.
fn data(at: Time, byte: Option<u8>) -> Vec<Event> {
    (0..8)
        .map(|bit| {
            (at, Pin::Data(bit), byte.map_or(Drive::HighZ, |byte| level(byte >> bit & 1 != 0)))
        })
        .collect()
}

/// A write controlled by WE#, within every limit on page 4, at `at`: the
/// address 10 ns before WE# falls, with CE# low throughout, the data 20 ns
/// after, WE# low for 60 ns, and the data released 10 ns after WE# rises. It
/// takes 100 ns. CE# is left low.
fn write(at: Time, to: usize, byte: u8) -> Vec<Event> {
    let mut events = address(at, to);
    events.push((at, Pin::Ce, Drive::Low));
    events.push((at + ns(10), Pin::We, Drive::Low));
    events.extend(data(at + ns(30), Some(byte)));
    events.push((at + ns(70), Pin::We, Drive::High));
    events.extend(data(at + ns(80), None));
    events
}

/// The outcome of a bench: the run's end, and what the bench needs to look at.
struct Run {
    sim: Sim,
    pins: Pins,
    ram: Ram,
    end: Result<Stop, Fault>,
}

/// An AS6C62256-55 with its inputs driven from a bench: A0 to A14 low, DQ0 to
/// DQ7 not driven, and CE#, OE# and WE# high from the start. Then `events`,
/// until 2 µs.
fn run(events: Vec<Event>) -> Run {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("DQ{bit}"))),
        ce: sim.add_net("CE#"),
        oe: sim.add_net("OE#"),
        we: sim.add_net("WE#"),
    };
    let u1 = sim.add_component("U1", Some("AS6C62256"));
    sim.set_rails(u1, rails);
    let ram = add(&mut sim.build(u1), pins, Timing::AS6C62256_55);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut driver = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let address = pins.address.map(|net| driver(net, Drive::Low));
    let data = pins.data.map(|net| driver(net, Drive::HighZ));
    let ce = driver(pins.ce, Drive::High);
    let oe = driver(pins.oe, Drive::High);
    let we = driver(pins.we, Drive::High);
    sim.build(bench).spawn(move |cx| async move {
        let mut events = events;
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            let driver = match pin {
                Pin::Address(bit) => address[bit],
                Pin::Data(bit) => data[bit],
                Pin::Ce => ce,
                Pin::Oe => oe,
                Pin::We => we,
            };
            cx.drive(driver, drive);
        }
    });
    let end = sim.run_until(Time::from_us(2));
    Run { sim, pins, ram, end }
}

impl Run {
    /// What DQ0 to DQ7 show at `at`, if every one is a plain 0 or 1.
    fn byte(&self, at: Time) -> Option<u8> {
        self.pins.data.iter().enumerate().try_fold(0, |byte, (bit, &net)| {
            Some(byte | u8::from(self.sim.nets().level_at(net, at).bit()?) << bit)
        })
    }

    /// What every one of DQ0 to DQ7 is at at `at`, if they all agree.
    fn all(&self, at: Time) -> Option<Level> {
        let levels = self.pins.data.map(|net| self.sim.nets().level_at(net, at));
        levels.iter().all(|&level| level == levels[0]).then_some(levels[0])
    }
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("AS6C62256".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

// ---- reads: pages 2, 4 and 5 ----

/// A byte never written reads as levels nobody knows.
///
/// The datasheet does not say what the RAM holds at power-up.
#[test]
fn an_unwritten_byte_reads_as_levels_nobody_knows() {
    let mut run = run(vec![(ns(0), Pin::Ce, Drive::Low), (ns(0), Pin::Oe, Drive::Low)]);
    assert_eq!(run.end, OK);
    assert_eq!(run.all(Time::from_us(1)), Some(Level::Unknown));
    assert!(run.ram.memory(&mut run.sim).iter().all(Option::is_none));
    assert_eq!(run.ram.memory(&mut run.sim).len(), BYTES);
}

/// While CE# and OE# are low and WE# is high, a new address shows its byte
/// after tAA. The old byte holds for tOH, and the outputs are at levels nobody
/// knows in between.
///
/// Page 2, truth table: read with CE# L, OE# L and WE# H. Page 4: tAA at most
/// 55 ns, tOH at least 10 ns. Page 5, read cycle 1.
#[test]
fn a_new_address_shows_its_byte_after_taa() {
    let mut events = write(ns(0), 1, 0x11);
    events.extend(write(ns(200), 2, 0x22));
    events.extend(address(ns(400), 1));
    events.push((ns(400), Pin::Oe, Drive::Low));
    events.extend(address(ns(600), 2));
    let run = run(events);
    assert_eq!(run.end, OK);
    assert_eq!(run.byte(ns(609)), Some(0x11));
    assert_eq!(run.all(ns(610)), Some(Level::Unknown));
    assert_eq!(run.all(ns(654)), Some(Level::Unknown));
    assert_eq!(run.byte(ns(655)), Some(0x22));
}

/// When the outputs are turned on, they float until tCLZ has passed since CE#
/// fell and tOLZ since OE# fell, and show the byte once tACE and tOE have
/// passed too.
///
/// Page 4: tACE at most 55 ns, tOE at most 30 ns, tCLZ at least 10 ns and tOLZ
/// at least 5 ns. Page 5, read cycle 2.
#[test]
fn turned_on_outputs_start_to_drive_after_tclz_and_tolz() {
    // When CE# and OE# fall, when the outputs leave high impedance, and when
    // the byte shows.
    for (ce, oe, drives, shows) in [(400, 400, 410, 455), (400, 450, 455, 480)] {
        let mut events = write(ns(0), 3, 0x5a);
        events.push((ns(100), Pin::Ce, Drive::High));
        events.push((ns(ce), Pin::Ce, Drive::Low));
        events.push((ns(oe), Pin::Oe, Drive::Low));
        let run = run(events);
        assert_eq!(run.end, OK);
        assert_eq!(run.all(ns(drives - 1)), Some(Level::Floating), "{ce} {oe}");
        assert_eq!(run.all(ns(drives)), Some(Level::Unknown), "{ce} {oe}");
        assert_eq!(run.all(ns(shows - 1)), Some(Level::Unknown), "{ce} {oe}");
        assert_eq!(run.byte(ns(shows)), Some(0x5a), "{ce} {oe}");
    }
}

/// When CE# or OE# rises, or WE# falls, the outputs are at levels nobody knows
/// until tCHZ, tOHZ or tWHZ has passed, and then float.
///
/// Page 2, truth table: standby with CE# H, output disable with OE# H, and DIN
/// with WE# L. Page 4: tCHZ, tOHZ and tWHZ at most 20 ns, with no minimum.
#[test]
fn turned_off_outputs_float_after_tchz_tohz_or_twhz() {
    for (pin, drive) in [(Pin::Ce, Drive::High), (Pin::Oe, Drive::High), (Pin::We, Drive::Low)] {
        let mut events = write(ns(0), 0, 0xc3);
        events.push((ns(100), Pin::Oe, Drive::Low));
        events.push((ns(300), pin, drive));
        let run = run(events);
        assert_eq!(run.end, OK);
        assert_eq!(run.byte(ns(299)), Some(0xc3));
        assert_eq!(run.all(ns(300)), Some(Level::Unknown));
        assert_eq!(run.all(ns(319)), Some(Level::Unknown));
        assert_eq!(run.all(ns(320)), Some(Level::Floating));
    }
}

/// While CE#, OE# or WE# is not a plain 0 or 1, and none of the others turns
/// the outputs off, the outputs are at levels nobody knows.
///
/// Page 2: the truth table gives modes for H and L only.
#[test]
fn an_unclear_oe_gives_levels_nobody_knows() {
    let mut events = write(ns(0), 0, 0xc3);
    events.push((ns(100), Pin::Oe, Drive::HighZ));
    let run = run(events);
    assert_eq!(run.end, OK);
    assert_eq!(run.all(ns(1000)), Some(Level::Unknown));
}

/// While an address input floats, the byte the outputs show is at levels nobody
/// knows.
///
/// Page 2: the inputs have levels VIH and VIL only.
#[test]
fn an_unclear_address_reads_as_levels_nobody_knows() {
    let mut events = write(ns(0), 0, 0xc3);
    events.push((ns(100), Pin::Oe, Drive::Low));
    events.push((ns(300), Pin::Address(9), Drive::HighZ));
    let run = run(events);
    assert_eq!(run.end, OK);
    assert_eq!(run.byte(ns(299)), Some(0xc3));
    assert_eq!(run.all(ns(1000)), Some(Level::Unknown));
}

// ---- writes: pages 4 and 6 ----

/// A write controlled by WE# stores the data at the end of the write, and a
/// read shows it.
///
/// Page 6, write cycle 1, and note 2: "A write occurs during the overlap of a
/// low CE#, low WE#."
#[test]
fn a_write_controlled_by_we_stores_the_byte() {
    let mut events = write(ns(0), 0x7fff, 0xa5);
    events.extend(write(ns(200), 0x0001, 0x3c));
    let mut run = run(events);
    assert_eq!(run.end, OK);
    let memory = run.ram.memory(&mut run.sim);
    assert_eq!((memory[0x7fff], memory[0x0001], memory[0]), (Some(0xa5), Some(0x3c), None));
}

/// A write controlled by CE# stores the data too, and the outputs, turned off
/// by WE#, stay at high impedance throughout.
///
/// Page 6, write cycle 2, and note 5: "If the CE# low transition occurs
/// simultaneously with or after WE# low transition, the outputs remain in a
/// high impedance state."
#[test]
fn a_write_controlled_by_ce_stores_the_byte() {
    let mut events = address(ns(0), 0x1234);
    events.extend([
        (ns(0), Pin::Oe, Drive::Low),
        (ns(50), Pin::We, Drive::Low),
        (ns(100), Pin::Ce, Drive::Low),
        (ns(160), Pin::Ce, Drive::High),
        (ns(200), Pin::We, Drive::High),
    ]);
    events.extend(data(ns(110), Some(0x96)));
    events.extend(data(ns(170), None));
    let mut run = run(events);
    assert_eq!(run.end, OK);
    assert_eq!(run.ram.memory(&mut run.sim)[0x1234], Some(0x96));
    assert_eq!(run.all(ns(105)), Some(Level::Floating));
    assert_eq!(run.all(ns(180)), Some(Level::Floating));
}

/// A WE# pulse shorter than tWP is a finding.
///
/// Page 4: tWP, write pulse width, at least 45 ns.
#[test]
fn a_write_pulse_shorter_than_twp_is_a_finding() {
    let mut events = address(ns(0), 5);
    events.extend([(ns(0), Pin::Ce, Drive::Low), (ns(100), Pin::We, Drive::Low)]);
    events.extend(data(ns(100), Some(1)));
    events.push((ns(144), Pin::We, Drive::High));
    let end = run(events).end;
    let by = "tWP, write pulse";
    assert_eq!(end, found(FindingKind::PulseDuration, "WE#", ns(144), by));
}

/// CE# low for less than tCW before the end of a write is a finding.
///
/// Page 4: tCW, chip enable to end of write, at least 50 ns.
#[test]
fn ce_low_for_less_than_tcw_is_a_finding() {
    let mut events = address(ns(0), 5);
    events.extend([(ns(0), Pin::We, Drive::Low), (ns(100), Pin::Ce, Drive::Low)]);
    events.extend(data(ns(100), Some(1)));
    events.push((ns(149), Pin::Ce, Drive::High));
    let end = run(events).end;
    let by = "tCW, CE# low before the end of write";
    assert_eq!(end, found(FindingKind::PulseDuration, "CE#", ns(149), by));
}

/// An address steady for less than tAW before the end of a write is a finding.
///
/// Page 4: tAW, address valid to end of write, at least 50 ns, and tAS, address
/// set-up time, 0.
#[test]
fn an_address_steady_for_less_than_taw_is_a_finding() {
    let mut events = address(ns(99), 0x4000);
    events.extend([(ns(0), Pin::Ce, Drive::Low), (ns(100), Pin::We, Drive::Low)]);
    events.extend(data(ns(100), Some(1)));
    events.push((ns(148), Pin::We, Drive::High));
    let end = run(events).end;
    let by = "tAW, address before the end of write";
    assert_eq!(end, found(FindingKind::SetupTime, "A14", ns(148), by));
}

/// Data steady for less than tDW before the end of a write is a finding.
///
/// Page 4: tDW, data to write time overlap, at least 25 ns.
#[test]
fn data_steady_for_less_than_tdw_is_a_finding() {
    let mut events = write(ns(0), 0, 0);
    events.push((ns(46), Pin::Data(3), Drive::High));
    let end = run(events).end;
    let by = "tDW, data before the end of write";
    assert_eq!(end, found(FindingKind::SetupTime, "DQ3", ns(70), by));
}

/// An address change while CE# and WE# are low is a finding.
///
/// Page 6, note 1: "WE#, CE# must be high during all address transitions." Read
/// with note 2, a write takes place while both are low.
#[test]
fn an_address_change_during_a_write_is_a_finding() {
    let mut events = write(ns(0), 0, 0x42);
    events.push((ns(50), Pin::Address(7), Drive::High));
    let end = run(events).end;
    let by = "address while CE# and WE# are low";
    assert_eq!(end, found(FindingKind::HoldTime, "A7", ns(50), by));
}

/// An address that changes less than tWC after it last changed, with a write in
/// between, is a finding.
///
/// Page 4: tWC, write cycle time, at least 55 ns, and tWR, write recovery time,
/// 0.
#[test]
fn a_write_cycle_shorter_than_twc_is_a_finding() {
    // The address is steady from 95 ns to 147 ns, 52 ns, with a write from 100
    // ns to 145 ns.
    let mut events = address(ns(95), 1);
    events.extend([
        (ns(0), Pin::Ce, Drive::Low),
        (ns(100), Pin::We, Drive::Low),
        (ns(145), Pin::We, Drive::High),
    ]);
    events.extend(data(ns(100), Some(1)));
    events.extend(address(ns(147), 2));
    let end = run(events).end;
    let by = "tWC, write cycle";
    assert_eq!(end, found(FindingKind::PulseDuration, "A0", ns(147), by));
}

/// Data that floats at the end of a write is a finding.
///
/// Page 2: the inputs have levels VIH and VIL only.
#[test]
fn floating_data_at_the_end_of_a_write_is_a_finding() {
    let mut events = write(ns(0), 0, 0);
    events.push((ns(40), Pin::Data(6), Drive::HighZ));
    let end = run(events).end;
    assert_eq!(end, found(FindingKind::FloatingInput, "DQ6", ns(70), "DQ6"));
}

/// An address input that floats when a write starts is a finding.
///
/// Page 2: the inputs have levels VIH and VIL only.
#[test]
fn a_floating_address_at_the_start_of_a_write_is_a_finding() {
    let mut events = vec![(ns(0), Pin::Ce, Drive::Low), (ns(50), Pin::Address(2), Drive::HighZ)];
    events.push((ns(100), Pin::We, Drive::Low));
    let end = run(events).end;
    assert_eq!(end, found(FindingKind::FloatingInput, "A2", ns(100), "A2"));
}

/// A WE# that floats while CE# is low is a finding, as it could make a write.
///
/// Page 6, note 2: "A write occurs during the overlap of a low CE#, low WE#."
#[test]
fn a_floating_we_while_ce_is_low_is_a_finding() {
    let events = vec![(ns(0), Pin::Ce, Drive::Low), (ns(100), Pin::We, Drive::HighZ)];
    let end = run(events).end;
    assert_eq!(end, found(FindingKind::FloatingInput, "WE#", ns(100), "WE#"));
}

/// Data driven before the outputs turn off in a write with OE# low is a
/// contention.
///
/// Page 6, note 3: "During a WE# controlled write cycle with OE# low, tWP must
/// be greater than tWHZ + tDW to allow the drivers to turn off and data to be
/// placed on the bus." Note 4: "During this period, I/O pins are in the output
/// state, and input signals must not be applied."
#[test]
fn data_driven_before_twhz_in_a_write_is_a_contention() {
    let mut events = write(ns(0), 0, 0xff);
    events.extend(write(ns(200), 0, 0x00));
    events.push((ns(150), Pin::Oe, Drive::Low));
    // The second write drives its data 20 ns after WE# falls, at 230 ns, and
    // tWHZ is 20 ns.
    events.retain(|&(at, pin, _)| !(at == ns(230) && matches!(pin, Pin::Data(_))));
    events.extend(data(ns(225), Some(0)));
    let end = run(events).end;
    assert!(
        matches!(
            end,
            Err(Fault::Component {
                fault: ComponentFault::Finding { kind: FindingKind::Contention, time, .. },
                ..
            }) if time == ns(225)
        ),
        "{end:?}"
    );
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 3: each output has a VOH while sourcing current and a VOL while sinking
/// it.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, inputs: [NetId; 18], data: [NetId; 8]| {
        let address = std::array::from_fn(|bit| inputs[bit]);
        let pins = Pins { address, data, ce: inputs[15], oe: inputs[16], we: inputs[17] };
        add(sim, pins, Timing::AS6C62256_55);
    };
    let mut drives = [Drive::Low; 18];
    drives[17] = Drive::High;
    let expected: Vec<String> = (0..8).map(|bit| format!("DQ{bit}")).collect();
    assert_eq!(contenders(chip, drives).to_vec(), expected);
}

/// The 28-pin PDIP and SOP put A14 on pin 1, A12 on 2, A7 to A0 on 3 to 10, DQ0
/// to DQ2 on 11 to 13, DQ3 to DQ7 on 15 to 19, CE# on 20, A10 on 21, OE# on 22,
/// A11 on 23, A9 on 24, A8 on 25, A13 on 26 and WE# on 27, with VSS on 14 and
/// VCC on 28.
///
/// Page 2, pin configuration, PDIP/SOP.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{AS6C62256_55, pinout};

    let package = AS6C62256_55.package();
    let wiring = AS6C62256_55.wiring(package_nets(package.pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.address.map(pin_number), [10, 9, 8, 7, 6, 5, 4, 3, 25, 24, 21, 23, 2, 26, 1]);
    assert_eq!(pins.data.map(pin_number), [11, 12, 13, 15, 16, 17, 18, 19]);
    assert_eq!([pins.ce, pins.oe, pins.we].map(pin_number), [20, 22, 27]);
    assert_eq!((package.vcc, package.gnd), (Some(28), Some(14)));
    check_pinout(
        package,
        pins.address.into_iter().chain(pins.data).chain([pins.ce, pins.oe, pins.we]),
    );
}

/// Page 4: each of the delays, which has either a minimum or a maximum.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters};

    use super::AS6C62256_55;

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let parameters = Parameters::new(AS6C62256_55.columns[0].parameters);
    for param in [Param::Minimum, Param::Maximum] {
        let timing = Timing::of(&parameters.clone().params(param), &sim);
        assert_eq!(timing, Timing::AS6C62256_55);
    }
}

/// The datasheet does not say what the memory holds at power-up. Page 4: tAA
/// and tACE, 55 ns at most.
#[test]
fn the_memory_forgets_its_bytes_without_power() {
    use super::{ADDRESS, AS6C62256_55, DATA, Ram};
    use crate::description::testing::Bench;

    let mut bench = Bench::new(&AS6C62256_55, None);
    bench.set(&ADDRESS, false);
    bench.set(&["CE#", "OE#", "WE#"], true);
    bench.set(&DATA, true);
    for (pin, high) in [("CE#", false), ("WE#", false), ("WE#", true)] {
        bench.run(ns(100));
        bench.set(&[pin], high);
    }
    bench.run(ns(10));
    bench.release(&DATA);
    bench.set(&["OE#"], false);
    bench.run(ns(100));
    assert_eq!(bench.shown(&DATA), Some(0xff));
    let ram = bench.part.handle::<Ram>().unwrap().clone();
    assert_eq!(ram.memory(&mut bench.sim)[0], Some(0xff));
    bench.power(false);
    bench.run(ns(100));
    assert_eq!(DATA.map(|pin| bench.level(pin)), [Level::Floating; 8]);
    bench.power(true);
    bench.run(ns(100));
    assert_eq!(DATA.map(|pin| bench.level(pin)), [Level::Unknown; 8]);
    assert_eq!(ram.memory(&mut bench.sim)[0], None);
}
