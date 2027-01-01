//! What a chip does with the air: its radio sends and listens, and a reset or a
//! lost supply takes its carrier off.

use std::collections::BTreeMap;

use microsim_core::chip::{Machine, SharedState, Supply, SupplyPin};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{AddressMap, BusCx, MemoryMapped, Peripherals, Reset, Size};
use microsim_core::sim::air::{AirChange, Carrier, Modulation, Run};
use microsim_core::sim::net::SourceId;
use microsim_core::sim::{Builder, Id, Sim, Time};
use microsim_core::units::Frequency;
use microsim_core::{FindingKind, PeripheralFault};

use crate::toy::{self, Config, Op, Toy};

/// Where the [`Radio`] is on the bus.
const SEND: u32 = 0x4000_0000;

const CARRIER: Carrier = Carrier {
    frequency: Frequency::from_mhz(2_402),
    power: 0,
    modulation: Modulation::Gfsk { deviation: Frequency::from_khz(250) },
    rate: Frequency::from_mhz(1),
};

/// A radio that sends 0xA5 when it is written, with a bit in a cycle.
#[derive(Clone, Default)]
struct Radio {
    asked: bool,
    /// The cycles at which the air changed, with the bits that were on it.
    heard: Vec<(u64, usize)>,
}

impl MemoryMapped for Radio {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("no test reads it")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.asked = true;
        Ok(())
    }
}

impl Registers for Radio {}

async fn run(cx: Cx<Radio>) {
    let change = |change| cx.access(|_, bus| bus.air_change(change));
    let time = || cx.access(|_, bus| bus.time());
    let send = async {
        while !cx.regs(|radio| radio.asked) {
            cx.written().await;
        }
        change(AirChange::Start(CARRIER));
        let from = time();
        cx.clocks(8).await;
        change(AirChange::Bits { bits: 0xA5, count: 8, from });
        cx.clocks(8).await;
        change(AirChange::End);
    };
    let listen = async {
        let mut changed = cx.air_changed();
        loop {
            (&mut changed).await;
            changed.renew();
            let bits = cx.air(|air| air.transmissions()[0].runs.iter().map(Run::count).sum());
            let now = cx.now();
            cx.regs(|radio| radio.heard.push((now, bits)));
        }
    };
    microsim_core::sim::join(send, listen).await;
}

/// A chip of 1 MHz that runs `ops`, on a supply of its own.
fn chip(sim: &mut Sim, name: &str, ops: &[Op]) -> (Id<Machine<Toy>>, SourceId) {
    let rails = sim.supply_add(format!("{name}_VCC"), format!("{name}_GND"), 3.3);
    let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
    let pin = |pin: &str, name: &str, kind| SupplyPin {
        pin: pin.to_owned(),
        name: name.to_owned(),
        kind,
        range: None,
        speed: None,
        from: None,
    };
    let config = Config {
        rate: 1_000_000.into(),
        ops: ops.to_vec(),
        second: None,
        peripherals: Box::new(|_: &mut Builder| {
            let mut peripherals = Peripherals::new();
            let radio = peripherals.push("RADIO", Async::new(Radio::default(), run));
            let mut map = AddressMap::new();
            map.claim(SEND, SEND + 3, radio);
            (peripherals, map)
        }),
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: vec![pin("1", "VCC", Supply::Positive), pin("2", "GND", Supply::Ground)],
        setup: toy::as_built(),
    };
    let id = Machine::<Toy>::builder(name, config).rails(rails).build(sim).expect("it builds");
    (id, source)
}

/// What the radio of a chip heard.
fn heard(sim: &Sim, chip: Id<Machine<Toy>>) -> Vec<(u64, usize)> {
    let radio = sim.get(chip).chip.io.peripherals.find("RADIO").unwrap();
    let peripherals = &sim.get(chip).chip.io.peripherals;
    peripherals.typed::<Async<Radio>>(radio).regs(|radio| radio.heard.clone())
}

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// The write at the end of cycle 10 has U1 send.
const SENDS: [Op; 2] = [Op::Run(9), Op::Write(SEND)];

#[test]
fn a_chip_hears_what_another_sends() {
    let mut sim = Sim::new();
    let (sender, _) = chip(&mut sim, "U1", &SENDS);
    let (receiver, _) = chip(&mut sim, "U2", &[]);
    sim.run_until(us(50)).unwrap();
    let [sent] = sim.air().transmissions() else { panic!("one was sent") };
    assert_eq!((sent.from, sent.carrier), (sim.component_of(sender.device()), CARRIER));
    assert_eq!((sent.start, sent.end), (us(10), Some(us(26))));
    assert_eq!((sent.runs.len(), sent.runs[0].bytes()), (1, &[0xA5][..]));
    assert_eq!((sent.runs[0].start, sent.runs[0].end), (us(10), us(18)));
    let changes = [(10, 0), (18, 8), (26, 8)];
    assert_eq!([heard(&sim, sender), heard(&sim, receiver)], [changes, changes]);
}

#[test]
fn a_reset_takes_the_carrier_of_a_chip_off_the_air() {
    let mut sim = Sim::new();
    let (id, _) = chip(&mut sim, "U1", &SENDS);
    sim.run_until(us(15)).unwrap();
    let at = sim.get(id).chip.clock().time_of_edge(0) + sim.now();
    Machine::reset_in(&mut sim, id, Reset::External).unwrap();
    sim.run_until(us(20)).unwrap();
    let sent = &sim.air().transmissions()[0];
    assert!(sent.end.is_some_and(|end| (at..at + us(2)).contains(&end)), "{sent:?}");
    assert_eq!(sent.runs, []);
}

#[test]
fn a_chip_that_loses_its_supply_goes_off_the_air() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::Unpowered);
    let (_, source) = chip(&mut sim, "U1", &SENDS);
    sim.run_until(us(15)).unwrap();
    let off = sim.now();
    sim.source_set(source, 0.0);
    sim.run_until(us(40)).unwrap();
    let sent = &sim.air().transmissions()[0];
    assert_eq!((sent.end, sent.runs.len()), (Some(off), 0));
}
