//! The target on the bus of the I2C tests, which the chips share.

use microsim_core::sim::Sim;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Nets, Rails};
use microsim_parts::io::pcf8574::{self, Pins, Timing, Variant};

/// Add a PCF8574 at address 0x20 on `scl` and `sda`, with their pull-ups, and
/// return P0 to P7.
pub(super) fn expander(sim: &mut Sim, rails: Rails, scl: NetId, sda: NetId) -> [NetId; 8] {
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut driven = |net: NetId, drive: Drive| {
        let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
    };
    driven(scl, Drive::PullUp);
    driven(sda, Drive::PullUp);
    let mut net = |name: String| sim.net_add(name);
    let pins = Pins {
        a0: net("A0".into()),
        a1: net("A1".into()),
        a2: net("A2".into()),
        scl,
        sda,
        int: net("INT".into()),
        p: std::array::from_fn(|bit| net(format!("P{bit}"))),
    };
    for address in [pins.a0, pins.a1, pins.a2] {
        let driver = sim.build(bench).driver_add(address, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::Low);
    }
    let int = sim.build(bench).driver_add(pins.int, Electrical::PLACEHOLDER);
    sim.drive(int, Drive::PullUp);
    let u2 = sim.component_add("U2", Some("PCF8574"));
    sim.rails_set(u2, rails);
    pcf8574::add(&mut sim.build(u2), Variant::Pcf8574, pins, Timing::MAX);
    pins.p
}

/// What P7 to P0 show, as a byte.
pub(super) fn port(nets: &Nets, p: &[NetId; 8]) -> u8 {
    p.iter().enumerate().fold(0, |byte, (bit, &net)| match nets.level(net) {
        Level::High => byte | 1 << bit,
        Level::Low => byte,
        level => panic!("P{bit} is {level:?}"),
    })
}
