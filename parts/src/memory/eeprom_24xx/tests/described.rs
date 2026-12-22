//! Tests of the descriptions, and of what a loss of power does.

use microsim_core::chip::Wiring;
use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Drive, Electrical, Level, SourceId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_logic::i2c;
use microsim_logic::i2c::testing::Controller;
use microsim_logic::testing::{check_pinout, package_nets, pin_number};

use super::super::described::pinout;
use super::super::*;
use super::{finish, read, us, write};
use crate::description::Description;

/// Contents for a 24XX256.
static BLANK: [u8; Size::Kbit256.bytes()] = [0; Size::Kbit256.bytes()];

/// The descriptions of this module.
fn described() -> impl Iterator<Item = &'static Description> {
    crate::DESCRIBED.iter().copied().filter(|part| part.names[0].0.starts_with("24"))
}

/// A part from its description, on a supply that can be switched. A0 to A2
/// and WP are low, and a controller with pull-ups is on the bus.
struct Bench {
    sim: Sim,
    supply: SourceId,
    bench: microsim_core::ComponentId,
    controller: Controller,
    eeprom: Eeprom,
    sda: NetId,
}

impl Bench {
    fn new(part: &'static Description, volts: f64, contents: Option<&[u8]>) -> Bench {
        let mut sim = Sim::new();
        sim.allow(FindingKind::Unpowered);
        let rails = sim.add_rails("VCC", "GND");
        let supply = sim.add_source(rails.vcc, rails.gnd, volts);
        let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
        let column = part.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(column.parameters).params(Param::Maximum);
        let name = part.names[0].0;
        let u1 = part.place(&mut sim, "U1", name, &wiring, &parameters, contents).unwrap();
        let on = sim.add_supply("bench VCC", "bench GND", volts);
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, on);
        let pin = |name| u1.pin(name).unwrap();
        for (net, drive) in [
            (pin("A0"), Drive::Low),
            (pin("A1"), Drive::Low),
            (pin("A2"), Drive::Low),
            (pin("WP"), Drive::Low),
        ] {
            let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
            sim.drive(driver, drive);
        }
        let pins = i2c::Pins { scl: pin("SCL"), sda: pin("SDA") };
        let controller = Controller::on(&mut sim.build(bench), pins);
        let eeprom = u1.handle::<Eeprom>().unwrap().clone();
        Bench { sim, supply, bench, controller, eeprom, sda: pins.sda }
    }

    /// The kinds of the findings so far, each once, but for the loss of power.
    fn kinds(&self) -> Vec<FindingKind> {
        let mut kinds: Vec<_> = self.sim.findings().iter().map(|found| found.kind).collect();
        kinds.retain(|kind| *kind != FindingKind::Unpowered);
        kinds.dedup();
        kinds
    }
}

/// A0 is on pin 1, A1 on 2, A2 on 3, SDA on 5, SCL on 6 and WP on 7, with VSS
/// on 4 and VCC on 8.
///
/// DS20001203W table 2-1, and the tables 2-1 of the other data sheets for the
/// packages that are described.
#[test]
fn the_pinout_follows_the_datasheet() {
    for part in described() {
        let package = part.package();
        let wiring = part.wiring(package_nets(package.pins));
        let Pins { a0, a1, a2, scl, sda, wp } = pinout(&|pin| wiring.pins[pin]);
        let pins = [a0, a1, a2, sda, scl, wp];
        assert_eq!(pins.map(pin_number), [1, 2, 3, 5, 6, 7]);
        check_pinout(package, pins);
    }
}

/// The ordering codes have the device, the temperature range and the package,
/// such as "24LC256-I/P".
///
/// DS20001203W, product identification system: the 24FC256 comes in the
/// industrial range only.
#[test]
fn the_names_are_ordering_codes() {
    let names = |part: &Description| part.names.iter().map(|(name, _)| *name).collect::<Vec<_>>();
    assert!(names(&EEPROM_24LC256).contains(&"24LC256-I/P"));
    assert!(names(&EEPROM_24LC256).contains(&"24LC256-E/SN"));
    assert!(names(&EEPROM_24FC256).contains(&"24FC256-I/ST"));
    assert!(!names(&EEPROM_24FC256).iter().any(|name| name.contains("-E/")));
    assert_eq!(described().count(), 33);
}

/// The timing that `part` has at `volts`, as its longest times.
fn times(part: &'static Description, volts: f64) -> [Time; 2] {
    let mut sim = Sim::new();
    let rails = Some(sim.add_supply("VCC", "GND", volts));
    let column = part.column("U1", &Wiring { rails, ..Wiring::default() }, &sim).unwrap();
    let parameters = Parameters::new(column.parameters).params(Param::Maximum);
    let u1 = sim.add_component("U1", None);
    ["TAA", "TWC"].map(|symbol| parameters.time(symbol, &sim.build(u1)))
}

/// Table 1-2 of each data sheet: TAA is 3500 ns below 2.5 V and 900 ns from
/// there. The 24FC parts have 900 ns and 400 ns, and up to 16 Kbit 450 ns
/// throughout. The 24LC1025 has 3500 ns up to 4.5 V in the extended range. TWC
/// is 5 ms for all.
#[test]
fn a_part_has_the_output_delay_and_write_cycle_of_its_supply() {
    let taa = |part, volts| {
        let [taa, twc] = times(part, volts);
        assert_eq!(twc, Time::from_ms(5));
        taa.as_ps() / 1000
    };
    for (part, delays) in [
        (&EEPROM_24AA01, [3500, 900]),
        (&EEPROM_24AA256, [3500, 900]),
        (&EEPROM_24AA1025, [3500, 900]),
        (&EEPROM_24FC01, [450, 450]),
        (&EEPROM_24FC16, [450, 450]),
        (&EEPROM_24FC256, [900, 400]),
        (&EEPROM_24FC1025, [900, 400]),
    ] {
        assert_eq!([1.8, 2.5].map(|volts| taa(part, volts)), delays, "{}", part.names[0].0);
    }
    assert_eq!([2.5, 4.5].map(|volts| taa(&EEPROM_24LC256, volts)), [900, 900]);
    assert_eq!([2.5, 4.5].map(|volts| taa(&EEPROM_24LC1025_I, volts)), [900, 900]);
    assert_eq!([2.5, 4.4, 4.5].map(|volts| taa(&EEPROM_24LC1025_E, volts)), [3500, 3500, 900]);
}

/// The controller runs SCL at 200 kHz.
///
/// DS20001203W table 1-2: FCLK is at most 100 kHz below 2.5 V, and 400 kHz
/// from there. A 24FC256 has 400 kHz below 2.5 V too.
#[test]
fn a_clock_too_fast_for_the_supply_is_a_finding() {
    let clocked = |part, volts| {
        let mut bench = Bench::new(part, volts, Some(&BLANK));
        for kind in [FindingKind::PulseDuration, FindingKind::SetupTime, FindingKind::HoldTime] {
            bench.sim.allow(kind);
        }
        let controller = Controller { quarter: Time::from_ns(1250), ..bench.controller };
        bench.sim.build(bench.bench).spawn(move |_| write(controller, 0, &[1]));
        bench.sim.run_until(us(500)).unwrap();
        bench.sim.findings().iter().any(|found| found.by == LABELS.clock_period)
    };
    assert!(clocked(&EEPROM_24AA256, 1.8));
    assert!(!clocked(&EEPROM_24AA256, 2.5));
    assert!(!clocked(&EEPROM_24FC256, 1.8));
}

/// DS20001711P section 3.1: "The 24XX01 is shipped to the customer with the
/// EEPROM array set to FFh data pattern". The same is in the data sheets up to 16 Kbit. DS20001203W does
/// not say what a new 24XX256 holds.
#[test]
fn a_new_part_holds_ff_where_the_datasheet_says_so() {
    for part in described() {
        let contents = part.contents.unwrap();
        let new = (contents.bytes <= 2048).then_some(0xff);
        assert_eq!(contents.new, new, "{}", part.names[0].0);
    }
    let mut bench = Bench::new(&EEPROM_24LC01B, 5.0, None);
    assert_eq!(bench.eeprom.memory(&mut bench.sim), [0xff; 128]);
}

/// DS20001203W page 1: "Data Retention >200 years".
#[test]
fn the_memory_keeps_what_was_written_without_power() {
    let mut bench = Bench::new(&EEPROM_24LC256, 5.0, Some(&BLANK));
    let controller = bench.controller;
    let task = bench.sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, 0x100, &[0x99, 0x5a]).await;
        cx.until(Time::from_ms(20)).await;
        read(controller, 0x100, 2).await
    });
    bench.sim.run_until(Time::from_ms(10)).unwrap();
    bench.sim.set_source(bench.supply, 0.0);
    bench.sim.run_until(Time::from_ms(11)).unwrap();
    bench.sim.set_source(bench.supply, 5.0);
    assert_eq!(finish(&mut bench.sim, &task), [0x99, 0x5a]);
    assert_eq!(bench.kinds(), []);
}

/// No data sheet gives the address counter a value at power-up.
#[test]
fn a_loss_of_power_forgets_the_address_counter() {
    let mut bench = Bench::new(&EEPROM_24LC256, 5.0, Some(&BLANK));
    let controller = bench.controller;
    bench.sim.build(bench.bench).spawn(move |cx| async move {
        read(controller, 0, 1).await;
        cx.until(Time::from_ms(3)).await;
        controller.start().await;
        controller.send(0b1010_0001).await;
        controller.receive(false).await;
    });
    bench.sim.run_until(Time::from_ms(1)).unwrap();
    bench.sim.set_source(bench.supply, 0.0);
    bench.sim.run_until(Time::from_ms(2)).unwrap();
    bench.sim.set_source(bench.supply, 5.0);
    let what = "what a 24XX EEPROM reads before its address counter is set";
    let Err(Fault::Component { fault, .. }) = bench.sim.run_until(Time::from_ms(4)) else {
        panic!("the read is defined");
    };
    assert_eq!(fault, ComponentFault::Undefined { what });
}

/// A write cycle lasts 5 ms from the STOP. The data sheets do not say what a
/// loss of power in it leaves in the memory.
#[test]
fn a_write_cycle_cut_short_stops_the_run() {
    let run = |off| {
        let mut bench = Bench::new(&EEPROM_24LC256, 5.0, Some(&BLANK));
        let controller = bench.controller;
        bench.sim.build(bench.bench).spawn(move |_| write(controller, 0, &[1]));
        bench.sim.run_until(off).unwrap();
        bench.sim.set_source(bench.supply, 0.0);
        bench.sim.run_until(Time::from_ms(20)).unwrap();
        bench.sim.set_source(bench.supply, 5.0);
        bench.sim.run_until(Time::from_ms(21))
    };
    assert_eq!(run(Time::from_ms(8)), Ok(Stop::Deadline));
    let Err(Fault::Component { fault, .. }) = run(Time::from_ms(3)) else {
        panic!("the write cycle was over");
    };
    let what = "a write that a loss of power cut short";
    assert_eq!(fault, ComponentFault::Unmodelled { what });
}

/// The part holds SDA low for its acknowledge when the power goes.
#[test]
fn a_part_without_power_releases_sda() {
    let mut bench = Bench::new(&EEPROM_24LC256, 5.0, Some(&BLANK));
    let controller = bench.controller;
    let task = bench.sim.build(bench.bench).spawn(move |_| async move {
        controller.start().await;
        for bit in [1, 0, 1, 0, 0, 0, 0, 0] {
            controller.clock(bit == 1).await;
        }
        controller.sda(true);
        controller.wait().await;
        controller.wait().await;
    });
    finish(&mut bench.sim, &task);
    assert_eq!(bench.sim.nets().level(bench.sda), Level::Low);
    bench.sim.set_source(bench.supply, 0.0);
    bench.sim.run_until(bench.sim.now() + us(1)).unwrap();
    assert_eq!(bench.sim.nets().level(bench.sda), Level::High);
}
