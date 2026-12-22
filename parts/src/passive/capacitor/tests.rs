//! What a run does with a capacitor, whose effect is not modelled.

use microsim_core::pin::In;
use microsim_core::sim::net::{Drive, Electrical, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Capacitance;
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::add;

/// A simulation with rails 5 V apart and a net that U1 drives high, with a
/// capacitor C1 between `ends` of the rails and the net.
fn bench(ends: impl FnOnce(Rails, NetId) -> [NetId; 2]) -> (Sim, NetId) {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let net = sim.add_net("NET");
    let mut u1 = sim.build_component("U1", None).on(rails);
    let driver = u1.add_driver(net, Electrical::PLACEHOLDER);
    u1.drive(driver, Drive::High);
    let mut c1 = sim.build_component("C1", Some("100nF")).on(rails);
    add(&mut c1, ends(rails, net), Capacitance::from_nf(100));
    (sim, net)
}

/// Have U2 read `net` after 1 µs.
fn read_later(sim: &mut Sim, net: NetId) {
    let mut u2 = sim.build_component("U2", None);
    let input = In::new(&u2, net);
    u2.spawn(move |cx| async move {
        cx.delay(Time::from_us(1)).await;
        input.sample();
    });
}

#[test]
fn a_capacitor_across_the_supply_disturbs_nothing() {
    let (mut sim, net) = bench(|rails, _| [rails.vcc, rails.gnd]);
    read_later(&mut sim, net);
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
}

#[test]
fn a_capacitor_on_a_net_that_nobody_reads_does_not_stop_the_run() {
    let (mut sim, _) = bench(|rails, net| [net, rails.gnd]);
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
}

/// Allowing unknown inputs does not let it pass: that is for what a board
/// leaves unknown, not for what the simulation cannot work out.
#[test]
fn reading_a_net_with_a_capacitor_stops_the_run_and_names_the_capacitor() {
    for allow in [false, true] {
        let (mut sim, net) = bench(|rails, net| [net, rails.gnd]);
        if allow {
            sim.allow(FindingKind::UnknownInput);
        }
        read_later(&mut sim, net);
        let Err(fault) = sim.run_until(Time::from_us(2)) else { panic!("the run goes on") };
        assert!(
            fault.to_string().ends_with(
                "read NET at 1 µs, whose voltage depends on C1 (100nF): that is not modelled yet"
            ),
            "{fault}"
        );
        let Fault::Component { component, fault: ComponentFault::Unsolved { .. } } = fault else {
            panic!("{fault}");
        };
        assert_eq!(component.reference, "U2");
    }
}
