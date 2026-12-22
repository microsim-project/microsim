//! What a run does with a crystal that no oscillator runs from.

use microsim_core::pin::In;
use microsim_core::sim::net::{Crystal, Level};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault};

use super::add;

/// A crystal by itself does not oscillate, and nobody can say what its nets
/// read as.
#[test]
fn a_crystal_drives_nothing_and_reading_its_net_names_it() {
    let mut sim = Sim::new();
    let ends = ["XIN", "XOUT"].map(|name| sim.add_net(name));
    let mut y1 = sim.build_component("Y1", Some("16MHz"));
    add(&mut y1, ends, Crystal::new(Frequency::from_mhz(16)));
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    for net in ends {
        assert_eq!((sim.nets().driver_count(net), sim.nets().level(net)), (0, Level::Unknown));
    }

    let mut u1 = sim.build_component("U1", None);
    let input = In::new(&u1, ends[0]);
    u1.spawn(move |_| async move {
        input.sample();
    });
    let fault = sim.run_until(Time::from_us(2)).expect_err("the run goes on");
    let Fault::Component { fault: ComponentFault::Unsolved { net, parts, .. }, .. } = &fault else {
        panic!("{fault}");
    };
    assert_eq!((&net[..], &parts[0].reference[..], parts.len()), ("XIN", "Y1", 1));
}

#[test]
#[should_panic(expected = "a crystal of 0 Hz")]
fn a_crystal_without_a_frequency_is_refused() {
    let mut sim = Sim::new();
    let ends = ["XIN", "XOUT"].map(|name| sim.add_net(name));
    add(&mut sim.build_component("Y1", None), ends, Crystal::new(Frequency::from_hz(0)));
}
