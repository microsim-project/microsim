//! Benches that test a part at its pins, as a test bench would.
//!
//! Each bench puts the part on a board of its own, drives its inputs and
//! reads its outputs. They panic where a test would fail.

use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Sim, Stop, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};

use crate::description::{Description, Supply};
use crate::gate::{OneInput, TwoInputs};

/// How long a bench waits for outputs to settle: longer than any delay.
const SETTLE: Time = Time::from_us(1);

/// A simulation with two components: U1, the chip under test, and the
/// bench that drives its inputs.
fn board() -> (Sim, ComponentId, ComponentId) {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let chip = sim.component_add("U1", None);
    sim.rails_set(chip, rails);
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    (sim, chip, bench)
}

/// Drive `net` from a new driver of the bench's own.
fn drive(bench: &mut Builder, net: NetId, high: bool) {
    let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
    bench.drive(driver, if high { Drive::High } else { Drive::Low });
}

/// The four gates of a chip, each on nets of its own.
pub fn four_gates(sim: &mut Sim) -> [TwoInputs; 4] {
    std::array::from_fn(|gate| TwoInputs {
        a: sim.net_add(format!("{}A", gate + 1)),
        b: sim.net_add(format!("{}B", gate + 1)),
        y: sim.net_add(format!("{}Y", gate + 1)),
    })
}

/// The six inverters of a chip, each on nets of its own.
fn six_inverters(sim: &mut Sim) -> [OneInput; 6] {
    std::array::from_fn(|index| OneInput {
        a: sim.net_add(format!("{}A", index + 1)),
        y: sim.net_add(format!("{}Y", index + 1)),
    })
}

/// What the contention names when another driver forces `net` to the
/// level the chip drives it to, a while after power-up. The other driver
/// is `bench`'s.
///
/// The same level isolates the contention: opposite levels would be a
/// short circuit as well. It panics unless the chip drives `net`
/// push-pull.
pub fn contender(mut sim: Sim, bench: ComponentId, net: NetId) -> &'static str {
    assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
    let same = match sim.nets().level_at(net, SETTLE) {
        Level::Low => Drive::Low,
        Level::High => Drive::High,
        Level::Unknown => Drive::Unknown,
        level => panic!("the chip drives the output {level:?}"),
    };
    let other = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(other, same);
    match sim.run_until(SETTLE * 2) {
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::Contention, time, by, .. },
            ..
        }) if time == SETTLE => by,
        result => panic!("no contention on the output: {result:?}"),
    }
}

/// What contentions on each Y of a chip's four gates name.
pub fn two_input_contenders(add: impl Fn(&mut Builder, [TwoInputs; 4])) -> [&'static str; 4] {
    std::array::from_fn(|gate| {
        let (mut sim, chip, bench) = board();
        let gates = four_gates(&mut sim);
        add(&mut sim.build(chip), gates);
        contender(sim, bench, gates[gate].y)
    })
}

/// What contentions on each Y of a chip's six inverters name.
pub fn inverter_contenders(add: impl Fn(&mut Builder, [OneInput; 6])) -> [&'static str; 6] {
    std::array::from_fn(|inverter| {
        let (mut sim, chip, bench) = board();
        let inverters = six_inverters(&mut sim);
        add(&mut sim.build(chip), inverters);
        contender(sim, bench, inverters[inverter].y)
    })
}

/// What each of a chip's four gates drives on Y once settled, with A and B
/// at L L, L H, H L and H H, in that order.
pub fn two_input_table(add: impl Fn(&mut Builder, [TwoInputs; 4])) -> [[Level; 4]; 4] {
    std::array::from_fn(|gate| {
        std::array::from_fn(|row| {
            let (mut sim, chip, bench) = board();
            let gates = four_gates(&mut sim);
            add(&mut sim.build(chip), gates);
            let mut bench = sim.build(bench);
            for (other, pins) in gates.iter().enumerate() {
                let (a, b) =
                    if other == gate { (row & 2 != 0, row & 1 != 0) } else { (false, false) };
                drive(&mut bench, pins.a, a);
                drive(&mut bench, pins.b, b);
            }
            assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
            sim.nets().level_at(gates[gate].y, SETTLE)
        })
    })
}

/// What each of a chip's six inverters drives on Y once settled, with A at
/// L and then H.
pub fn inverter_table(add: impl Fn(&mut Builder, [OneInput; 6])) -> [[Level; 2]; 6] {
    std::array::from_fn(|inverter| {
        std::array::from_fn(|row| {
            let (mut sim, chip, bench) = board();
            let inverters = six_inverters(&mut sim);
            add(&mut sim.build(chip), inverters);
            let mut bench = sim.build(bench);
            for (other, pins) in inverters.iter().enumerate() {
                drive(&mut bench, pins.a, other == inverter && row == 1);
            }
            assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
            sim.nets().level_at(inverters[inverter].y, SETTLE)
        })
    })
}

/// How long after A of a chip's first gate rises Y changes, with B held at
/// `b`.
pub fn two_input_delay(add: impl Fn(&mut Builder, [TwoInputs; 4]), b: bool) -> Time {
    two_input_delay_after(add, b, true)
}

/// How long after A of a chip's first gate rises, or falls if not
/// `rises`, Y changes, with B held at `b`.
pub fn two_input_delay_after(
    add: impl Fn(&mut Builder, [TwoInputs; 4]),
    b: bool,
    rises: bool,
) -> Time {
    let (mut sim, chip, bench) = board();
    let gates = four_gates(&mut sim);
    add(&mut sim.build(chip), gates);
    let mut bench = sim.build(bench);
    let a = bench.driver_add(gates[0].a, Electrical::PLACEHOLDER);
    bench.drive(a, if rises { Drive::Low } else { Drive::High });
    drive(&mut bench, gates[0].b, b);
    for pins in &gates[1..] {
        drive(&mut bench, pins.a, false);
        drive(&mut bench, pins.b, false);
    }
    bench.spawn(move |cx| async move {
        cx.delay(SETTLE).await;
        cx.drive(a, if rises { Drive::High } else { Drive::Low });
    });
    assert_eq!(sim.run_until(SETTLE * 2), Ok(Stop::Deadline));
    let (changed, _) = *sim.nets().history(gates[0].y).last().expect("Y changed");
    changed - SETTLE
}

/// How long after A of a chip's first inverter rises Y falls.
pub fn inverter_delay(add: impl Fn(&mut Builder, [OneInput; 6])) -> Time {
    inverter_delay_after(add, true)
}

/// How long after A of a chip's first inverter rises, or falls if not
/// `rises`, Y changes the other way.
pub fn inverter_delay_after(add: impl Fn(&mut Builder, [OneInput; 6]), rises: bool) -> Time {
    let (mut sim, chip, bench) = board();
    let inverters = six_inverters(&mut sim);
    add(&mut sim.build(chip), inverters);
    let mut bench = sim.build(bench);
    let a = bench.driver_add(inverters[0].a, Electrical::PLACEHOLDER);
    bench.drive(a, if rises { Drive::Low } else { Drive::High });
    for pins in &inverters[1..] {
        drive(&mut bench, pins.a, false);
    }
    bench.spawn(move |cx| async move {
        cx.delay(SETTLE).await;
        cx.drive(a, if rises { Drive::High } else { Drive::Low });
    });
    assert_eq!(sim.run_until(SETTLE * 2), Ok(Stop::Deadline));
    let (changed, level) = *sim.nets().history(inverters[0].y).last().expect("Y changed");
    assert_eq!(level, if rises { Level::Low } else { Level::High });
    changed - SETTLE
}

/// A chip on the board, its inputs and outputs on the nets given, in the
/// order a test chooses.
pub trait Chip<const I: usize, const O: usize>: Fn(&mut Builder, [NetId; I], [NetId; O]) {}

impl<const I: usize, const O: usize, F: Fn(&mut Builder, [NetId; I], [NetId; O])> Chip<I, O> for F {}

/// Nets for a chip's inputs and outputs.
fn nets<const I: usize, const O: usize>(sim: &mut Sim) -> ([NetId; I], [NetId; O]) {
    let inputs = std::array::from_fn(|index| sim.net_add(format!("I{index}")));
    let outputs = std::array::from_fn(|index| sim.net_add(format!("O{index}")));
    (inputs, outputs)
}

/// What a chip's outputs show once settled, with its inputs driven to
/// `drives`.
pub fn settled<const I: usize, const O: usize>(
    add: impl Chip<I, O>,
    drives: [Drive; I],
) -> [Level; O] {
    let (mut sim, chip, bench) = board();
    let (inputs, outputs) = nets(&mut sim);
    add(&mut sim.build(chip), inputs, outputs);
    let mut bench = sim.build(bench);
    for (net, drive) in inputs.into_iter().zip(drives) {
        let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
        bench.drive(driver, drive);
    }
    assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
    outputs.map(|net| sim.nets().level_at(net, SETTLE))
}

/// The rows of a function table, as a datasheet writes them.
///
/// Each row has the inputs, each H, L or X, then the outputs, each H, L or
/// Z, all apart by spaces. Each X stands for both levels, and the rows give
/// back every combination.
pub fn function_table<const I: usize, const O: usize>(
    rows: &[&str],
) -> Vec<([bool; I], [Level; O])> {
    let mut table = Vec::new();
    for row in rows {
        let words: Vec<&str> = row.split_whitespace().collect();
        assert_eq!(words.len(), I + O, "{row}");
        let outputs = std::array::from_fn(|index| match words[I + index] {
            "H" => Level::High,
            "L" => Level::Low,
            "Z" => Level::Floating,
            word => panic!("{word} is no output level"),
        });
        let mut inputs = vec![[false; I]];
        for (index, word) in words[..I].iter().enumerate() {
            let levels: &[bool] = match *word {
                "H" => &[true],
                "L" => &[false],
                "X" => &[false, true],
                word => panic!("{word} is no input level"),
            };
            inputs = inputs
                .into_iter()
                .flat_map(|row| {
                    levels.iter().map(move |&level| {
                        let mut row = row;
                        row[index] = level;
                        row
                    })
                })
                .collect();
        }
        table.extend(inputs.into_iter().map(|inputs| (inputs, outputs)));
    }
    table
}

/// Check that a chip's outputs settle as `rows` of its function table say,
/// for each combination of inputs, and that the rows give every one.
pub fn function_table_check<const I: usize, const O: usize>(add: impl Chip<I, O>, rows: &[&str]) {
    let table = function_table::<I, O>(rows);
    let mut seen = std::collections::BTreeSet::new();
    for (inputs, outputs) in table {
        seen.insert(inputs);
        let drives = inputs.map(|high| if high { Drive::High } else { Drive::Low });
        assert_eq!(settled(&add, drives), outputs, "inputs {inputs:?}");
    }
    assert_eq!(seen.len(), 1 << I, "the table gives every combination of inputs");
}

/// How long after a chip's inputs change, all at once, from `from` to `to`,
/// output `output` changes.
pub fn output_delay<const I: usize, const O: usize>(
    add: impl Chip<I, O>,
    from: [bool; I],
    to: [bool; I],
    output: usize,
) -> Time {
    let (mut sim, chip, bench) = board();
    let (inputs, outputs) = nets(&mut sim);
    add(&mut sim.build(chip), inputs, outputs);
    let mut bench = sim.build(bench);
    let level = |high| if high { Drive::High } else { Drive::Low };
    let drivers = inputs.map(|net| bench.driver_add(net, Electrical::PLACEHOLDER));
    for (driver, high) in drivers.into_iter().zip(from) {
        bench.drive(driver, level(high));
    }
    bench.spawn(move |cx| async move {
        cx.delay(SETTLE).await;
        for (driver, high) in drivers.into_iter().zip(to) {
            cx.drive(driver, level(high));
        }
    });
    assert_eq!(sim.run_until(SETTLE * 2), Ok(Stop::Deadline));
    let (changed, _) = *sim.nets().history(outputs[output]).last().expect("output changed");
    changed - SETTLE
}

/// What contentions on each of a chip's outputs name, with its inputs
/// driven to `drives`.
pub fn contenders<const I: usize, const O: usize>(
    add: impl Chip<I, O>,
    drives: [Drive; I],
) -> [&'static str; O] {
    std::array::from_fn(|output| {
        let (mut sim, chip, bench) = board();
        let (inputs, outputs) = nets(&mut sim);
        add(&mut sim.build(chip), inputs, outputs);
        let mut b = sim.build(bench);
        for (net, drive) in inputs.into_iter().zip(drives) {
            let driver = b.driver_add(net, Electrical::PLACEHOLDER);
            b.drive(driver, drive);
        }
        contender(sim, bench, outputs[output])
    })
}

/// The net on each pin of the part that `description` describes, for tests of
/// a pinout: [`pin_number`] gives back the pin a net is on.
pub fn package_nets(description: &Description) -> impl Fn(u8) -> NetId + use<> {
    let mut sim = Sim::new();
    let pins = description.pins.len();
    let nets: Vec<NetId> = (1..=pins).map(|pin| sim.net_add(format!("pin {pin}"))).collect();
    move |pin| match usize::from(pin).checked_sub(1).and_then(|index| nets.get(index)) {
        Some(&net) => net,
        None => panic!("a package of {pins} pins has no pin {pin}"),
    }
}

/// The pin a net from [`package_nets`] is on.
pub fn pin_number(net: NetId) -> u8 {
    u8::try_from(net.index() + 1).expect("a package has at most 255 pins")
}

/// The VCC pins and the GND pins of the part that `description` describes. A
/// part without a supply has none.
pub fn supply_pins(description: &Description) -> [Vec<u8>; 2] {
    let Some(Supply { vcc, gnd, .. }) = description.supply else { return Default::default() };
    [vcc, gnd].map(|name| description.numbers(name).collect())
}

/// Check that a pinout puts `nets`, from [`package_nets`], on every pin of
/// the part but its VCC and GND pins, each on one.
pub fn pinout_check(description: &Description, nets: impl IntoIterator<Item = NetId>) {
    let mut used: Vec<u8> = nets.into_iter().map(pin_number).collect();
    used.extend(supply_pins(description).concat());
    used.sort_unstable();
    let all: Vec<u8> = (1..).zip(description.pins).map(|(number, _)| number).collect();
    assert_eq!(used, all, "the pinout and supply should use each pin once");
}
