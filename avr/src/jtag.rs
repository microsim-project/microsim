//! The JTAG interface's TAP controller, held in Test-Logic-Reset.
//!
//! The interface is enabled while the JTAGEN fuse is programmed and JTD in
//! MCUCR is clear (Atmel-7766J section 26.5.1). It then has the pins TCK,
//! TMS, TDI and TDO, which the port gives up (`gpio.rs`). The system model
//! drives a net of the chip's own, high while the interface is enabled,
//! which the port and this model follow.
//!
//! Section 25.3: "The initial state after a Power-on Reset is
//! Test-Logic-Reset", and the state changes with "the signal present on
//! TMS (shown adjacent to each state transition) at the time of the rising
//! edge at TCK". Figure 25-2 has TMS high keep the controller in
//! Test-Logic-Reset. Every other state is not modelled: a rising edge on
//! TCK with TMS low, which would leave it, is a fault. So TDO stays
//! tri-stated, as section 10.3.5 has it "unless TAP states that shift out
//! data are entered".
//!
//! The controller works from TCK, not the chip's clock (section 26.2), so
//! the model looks at every edge in TCK's history, also those between two
//! of its polls.

use std::ops::Bound;

use microsim_core::Finding;
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Change, Level, NetId, Nets};

/// What reports TCK and TMS at an unclear level.
const BY_TAP: &str = "the JTAG TAP controller";

/// The nets the TAP controller follows.
#[derive(Clone, Copy, Debug)]
pub struct Tap {
    /// High while the interface is enabled.
    enabled: NetId,
    tck: NetId,
    tms: NetId,
}

pub type Controller = Async<Tap>;

/// The TAP controller of an interface that is enabled while `enabled` is
/// high, on the pins `tck` and `tms`.
pub fn controller(enabled: NetId, tck: NetId, tms: NetId) -> Controller {
    Async::new(Tap { enabled, tck, tms }, behaviour)
}

impl MemoryMapped for Tap {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the TAP controller has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the TAP controller has no registers")
    }
}

/// The TAP controller has no registers, so the chip never maps an address
/// to it.
impl Registers for Tap {}

/// Look at each change of TCK as it comes.
async fn behaviour(cx: Cx<Tap>) {
    let tap = cx.regs(|tap| *tap);
    let now = cx.now();
    let mut since = cx.nets(|_, clock| clock.time_of_edge(now));
    loop {
        let cycle = cx.now();
        let (result, findings) =
            cx.nets(|nets, clock| tap.edges(nets, since, clock.time_of_edge(cycle)));
        for finding in findings {
            cx.report(finding);
        }
        match result {
            Ok(last) => since = last,
            Err(fault) => {
                cx.fault(fault);
                return;
            }
        }
        cx.changed(tap.tck).await;
    }
}

impl Tap {
    /// What the changes of TCK after `since` and up to `now` do: when the last
    /// of them was, or the fault of a rising edge that leaves Test-Logic-Reset.
    /// Also what to report of them: an unclear TCK, or an unclear TMS at a
    /// rising edge, after which the model takes the controller to have stayed
    /// where it was.
    fn edges(
        &self,
        nets: &Nets,
        since: Time,
        now: Time,
    ) -> (Result<Time, PeripheralFault>, Vec<Finding<()>>) {
        let mut findings = Vec::new();
        let mut last = since;
        let unseen = (Bound::Excluded(since), Bound::Included(now));
        for Change { time: at, from: before, to: level } in nets.changes_in(self.tck, unseen) {
            last = at;
            if nets.level_at(self.enabled, at) != Level::High {
                continue;
            }
            findings.extend(Finding::unclear_input(level, self.tck, at, BY_TAP));
            if (before, level) != (Level::Low, Level::High) {
                continue;
            }
            match nets.level_at(self.tms, at) {
                Level::High => {}
                Level::Low => {
                    let what = "the JTAG TAP controller leaving Test-Logic-Reset";
                    return (Err(PeripheralFault::Unmodelled { what }), findings);
                }
                level => findings.extend(Finding::unclear_input(level, self.tms, at, BY_TAP)),
            }
        }
        (Ok(last), findings)
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::Sim;
    use microsim_core::sim::net::{Drive, DriverId, Electrical};

    use super::*;

    /// The nets of an enabled interface, with a driver of the bench on TCK
    /// and on TMS, TMS high.
    fn bench() -> (Sim, Tap, DriverId, DriverId) {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, rails);
        let nets = sim.nets_mut();
        let [enabled, tck, tms] = ["JTAG_ENABLED", "PF4", "PF5"].map(|name| nets.add(name));
        let on = nets.add_driver(enabled, bench, Electrical::PLACEHOLDER);
        nets.drive(on, Drive::High, Time::ZERO);
        let (tck_driver, tms_driver) = (
            nets.add_driver(tck, bench, Electrical::PLACEHOLDER),
            nets.add_driver(tms, bench, Electrical::PLACEHOLDER),
        );
        nets.drive(tck_driver, Drive::Low, Time::ZERO);
        nets.drive(tms_driver, Drive::High, Time::ZERO);
        (sim, Tap { enabled, tck, tms }, tck_driver, tms_driver)
    }

    fn ns(ns: u64) -> Time {
        Time::from_ns(ns)
    }

    /// Atmel-7766J section 25.3 and figure 25-2: TMS high at a rising edge
    /// of TCK keeps the controller in Test-Logic-Reset. Low, it would leave.
    #[test]
    fn a_rising_tck_leaves_test_logic_reset_only_with_tms_low() {
        let (mut sim, tap, tck, tms) = bench();
        let nets = sim.nets_mut();
        nets.drive(tck, Drive::High, ns(100));
        assert_eq!(tap.edges(nets, Time::ZERO, Time::MAX), (Ok(ns(100)), vec![]));
        nets.drive(tck, Drive::Low, ns(200));
        nets.drive(tms, Drive::Low, ns(250));
        nets.drive(tck, Drive::High, ns(300));
        let what = "the JTAG TAP controller leaving Test-Logic-Reset";
        assert_eq!(
            tap.edges(nets, ns(100), Time::MAX),
            (Err(PeripheralFault::Unmodelled { what }), vec![])
        );
    }

    /// Section 25.3: the state changes at the rising edge of TCK. A falling
    /// edge with TMS low does nothing.
    #[test]
    fn a_falling_tck_does_nothing() {
        let (mut sim, tap, tck, tms) = bench();
        let nets = sim.nets_mut();
        nets.drive(tck, Drive::High, ns(100));
        nets.drive(tms, Drive::Low, ns(150));
        nets.drive(tck, Drive::Low, ns(200));
        assert_eq!(tap.edges(nets, Time::ZERO, Time::MAX), (Ok(ns(200)), vec![]));
    }

    /// Only the changes after the time given count: the model has seen
    /// those before.
    #[test]
    fn edges_already_seen_count_no_more() {
        let (mut sim, tap, tck, tms) = bench();
        let nets = sim.nets_mut();
        nets.drive(tms, Drive::Low, ns(50));
        nets.drive(tck, Drive::High, ns(100));
        nets.drive(tck, Drive::Low, ns(200));
        assert_eq!(tap.edges(nets, ns(100), Time::MAX), (Ok(ns(200)), vec![]));
    }

    /// Section 26.5.1: with the interface disabled the pins are the port's,
    /// and their edges do not reach the controller.
    #[test]
    fn edges_while_the_interface_is_disabled_do_nothing() {
        let (mut sim, tap, tck, tms) = bench();
        let nets = sim.nets_mut();
        let bench = nets.component_of(tms);
        let off = nets.add_driver(tap.enabled, bench, Electrical::PLACEHOLDER);
        nets.drive(off, Drive::Low, ns(10));
        nets.drive(tms, Drive::Low, ns(50));
        nets.drive(tck, Drive::High, ns(100));
        assert_eq!(tap.edges(nets, Time::ZERO, Time::MAX), (Ok(ns(100)), vec![]));
    }

    /// TMS at a level nobody knows at a rising edge is a finding: where the
    /// controller goes is not known.
    #[test]
    fn an_unknown_tms_at_a_rising_edge_is_a_finding() {
        let (mut sim, tap, tck, tms) = bench();
        let nets = sim.nets_mut();
        nets.drive(tms, Drive::Unknown, ns(50));
        nets.drive(tck, Drive::High, ns(100));
        let finding = Finding::unknown_input(tap.tms, ns(100), BY_TAP);
        assert_eq!(tap.edges(nets, Time::ZERO, Time::MAX), (Ok(ns(100)), vec![finding]));
    }

    /// TCK at a level nobody knows is a finding: whether it rose is not
    /// known.
    #[test]
    fn an_unknown_tck_is_a_finding() {
        let (mut sim, tap, tck, _) = bench();
        let nets = sim.nets_mut();
        nets.drive(tck, Drive::Unknown, ns(100));
        let finding = Finding::unknown_input(tap.tck, ns(100), BY_TAP);
        assert_eq!(tap.edges(nets, Time::ZERO, Time::MAX), (Ok(ns(100)), vec![finding]));
    }
}
