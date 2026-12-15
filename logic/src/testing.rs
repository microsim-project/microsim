//! Benches shared by the tests of the logic chips.

use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};

use crate::{OneInput, TwoInputs};

/// How long a bench waits for outputs to settle: longer than any delay.
const SETTLE: Time = Time::from_us(1);

/// Drive `net` from a new driver of its own.
fn drive(sim: &mut Sim, net: NetId, high: bool) {
    let driver = sim.add_driver(net);
    sim.drive(driver, if high { Drive::High } else { Drive::Low });
}

/// The four gates of a chip, each on nets of its own.
fn four_gates(sim: &mut Sim) -> [TwoInputs; 4] {
    std::array::from_fn(|gate| TwoInputs {
        a: sim.add_net(format!("{}A", gate + 1)),
        b: sim.add_net(format!("{}B", gate + 1)),
        y: sim.add_net(format!("{}Y", gate + 1)),
    })
}

/// What each of a chip's four gates drives on Y once settled, with A and B
/// at L L, L H, H L and H H, in that order.
pub(crate) fn two_input_table(add: impl Fn(&mut Sim, [TwoInputs; 4])) -> [[Level; 4]; 4] {
    std::array::from_fn(|gate| {
        std::array::from_fn(|row| {
            let mut sim = Sim::new();
            let gates = four_gates(&mut sim);
            add(&mut sim, gates);
            for (other, pins) in gates.iter().enumerate() {
                let (a, b) =
                    if other == gate { (row & 2 != 0, row & 1 != 0) } else { (false, false) };
                drive(&mut sim, pins.a, a);
                drive(&mut sim, pins.b, b);
            }
            assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
            sim.nets().level_at(gates[gate].y, SETTLE)
        })
    })
}

/// What each of a chip's six inverters drives on Y once settled, with A at
/// L and then H.
pub(crate) fn inverter_table(add: impl Fn(&mut Sim, [OneInput; 6])) -> [[Level; 2]; 6] {
    std::array::from_fn(|inverter| {
        std::array::from_fn(|row| {
            let mut sim = Sim::new();
            let inverters: [OneInput; 6] = std::array::from_fn(|index| OneInput {
                a: sim.add_net(format!("{}A", index + 1)),
                y: sim.add_net(format!("{}Y", index + 1)),
            });
            add(&mut sim, inverters);
            for (other, pins) in inverters.iter().enumerate() {
                drive(&mut sim, pins.a, other == inverter && row == 1);
            }
            assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
            sim.nets().level_at(inverters[inverter].y, SETTLE)
        })
    })
}

/// How long after A of a chip's first gate rises Y changes, with B held at
/// `b`.
pub(crate) fn two_input_delay(add: impl Fn(&mut Sim, [TwoInputs; 4]), b: bool) -> Time {
    let mut sim = Sim::new();
    let gates = four_gates(&mut sim);
    add(&mut sim, gates);
    let a = sim.add_driver(gates[0].a);
    sim.drive(a, Drive::Low);
    drive(&mut sim, gates[0].b, b);
    for pins in &gates[1..] {
        drive(&mut sim, pins.a, false);
        drive(&mut sim, pins.b, false);
    }
    sim.spawn(move |cx| async move {
        cx.delay(SETTLE).await;
        cx.drive(a, Drive::High);
    });
    assert_eq!(sim.run_until(SETTLE * 2), Ok(Stop::Deadline));
    let (changed, _) = *sim.nets().history(gates[0].y).last().expect("Y changed");
    changed - SETTLE
}

/// How long after A of a chip's first inverter rises Y falls.
pub(crate) fn inverter_delay(add: impl Fn(&mut Sim, [OneInput; 6])) -> Time {
    let mut sim = Sim::new();
    let inverters: [OneInput; 6] = std::array::from_fn(|index| OneInput {
        a: sim.add_net(format!("{}A", index + 1)),
        y: sim.add_net(format!("{}Y", index + 1)),
    });
    add(&mut sim, inverters);
    let a = sim.add_driver(inverters[0].a);
    sim.drive(a, Drive::Low);
    for pins in &inverters[1..] {
        drive(&mut sim, pins.a, false);
    }
    sim.spawn(move |cx| async move {
        cx.delay(SETTLE).await;
        cx.drive(a, Drive::High);
    });
    assert_eq!(sim.run_until(SETTLE * 2), Ok(Stop::Deadline));
    let (changed, level) = *sim.nets().history(inverters[0].y).last().expect("Y changed");
    assert_eq!(level, Level::Low);
    changed - SETTLE
}
