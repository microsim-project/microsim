//! Components that lose their power, and start again when it returns.

use std::future::{Future, pending};
use std::pin::pin;
use std::task::Poll;

use super::net::{Drive, NetId};
use super::{Builder, TaskCx, first};

impl Builder<'_> {
    /// Have the component run only while `vcc` is above `gnd`.
    ///
    /// While it is not, the component drives nothing: what its drivers drove
    /// is released, and what [`Builder::spawn_powered`] started has ended.
    /// It starts again when the power returns. While nobody knows the voltage,
    /// the component runs.
    ///
    /// Call it before the component's model is built. Everything the model
    /// does has to be spawned that way, or it goes on without power.
    pub fn power_from(&mut self, vcc: NetId, gnd: NetId) {
        self.power_from_any(&[vcc], gnd);
    }

    /// Have the component run only while one of `supplies` is above `gnd`, such
    /// as one with a battery next to its supply. See [`Builder::power_from`].
    pub fn power_from_any(&mut self, supplies: &[NetId], gnd: NetId) {
        let (component, now) = (self.component(), self.now());
        self.nets_mut().power_from(component, supplies, gnd, now);
        self.spawn(|cx| async move {
            loop {
                cx.power_lost().await;
                let drives: Vec<_> = cx.nets(|nets| nets.drives_of(cx.component).collect());
                for (driver, _) in drives {
                    cx.drive(driver, Drive::HighZ);
                }
                cx.power_on().await;
            }
        });
    }

    /// Start a task that `start` makes, whenever the component gets power,
    /// and end it when the power is lost.
    ///
    /// `start` is called at each start, so what the task keeps begins anew,
    /// as it was when the component was built. A component that
    /// [`Builder::power_from`] was not called for has power throughout.
    pub fn spawn_powered<F>(&mut self, start: impl Fn(TaskCx) -> F + Send + 'static)
    where
        F: Future<Output = ()> + Send + 'static,
    {
        self.spawn(move |cx| async move {
            loop {
                cx.power_on().await;
                if cx.while_powered(start(cx)).await.is_some() {
                    cx.power_lost().await;
                }
            }
        });
    }
}

impl TaskCx {
    fn is_powered(&self) -> bool {
        self.nets(|nets| nets.is_powered(self.component))
    }

    /// The nets that the component has its power from, if anything checks it.
    fn power_nets(&self) -> Vec<NetId> {
        self.nets(|nets| nets.power_nets(self.component).collect())
    }

    /// Wait until the task's component has power, or has not.
    async fn power_is(&self, on: bool) {
        while self.is_powered() != on {
            match self.power_nets() {
                nets if nets.is_empty() => pending().await,
                nets => _ = first(nets.into_iter().map(|net| self.changed(net))).await,
            }
        }
    }

    /// Wait until the task's component has power, which it may have already.
    pub async fn power_on(&self) {
        self.power_is(true).await;
    }

    async fn power_lost(&self) {
        self.power_is(false).await;
    }

    /// Run `future`, but drop it when the task's component loses its power.
    /// Returns `None` if that came first. See [`Builder::power_from`].
    pub async fn while_powered<F: Future>(&self, future: F) -> Option<F::Output> {
        if self.power_nets().is_empty() {
            return Some(future.await);
        }
        let mut lost = pin!(self.power_lost());
        let mut future = pin!(future);
        // The power first: a component without it does nothing at that
        // instant any more.
        std::future::poll_fn(|context| match lost.as_mut().poll(context) {
            Poll::Ready(()) => Poll::Ready(None),
            Poll::Pending => future.as_mut().poll(context).map(Some),
        })
        .await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::net::{Electrical, Level, Rails, SourceId};
    use crate::sim::{Sim, Time};

    const NS: fn(u64) -> Time = Time::from_ns;

    /// A component that toggles the net it is given every 10 ns, starting
    /// high, on a supply of `volts`.
    fn blinker(volts: f64) -> (Sim, NetId, SourceId) {
        let mut sim = Sim::new();
        let Rails { vcc, gnd } = sim.add_rails("VCC", "GND");
        let source = sim.add_source(vcc, gnd, volts);
        let out = blink(&mut sim, Rails { vcc, gnd });
        (sim, out, source)
    }

    fn blink(sim: &mut Sim, rails: Rails) -> NetId {
        let out = sim.add_net("OUT");
        let mut u1 = sim.build_component("U1", None).on(rails);
        u1.power_from(rails.vcc, rails.gnd);
        let driver = u1.add_driver(out, Electrical::PLACEHOLDER);
        u1.spawn_powered(move |cx| async move {
            loop {
                for drive in [Drive::High, Drive::Low] {
                    cx.drive(driver, drive);
                    cx.delay(NS(10)).await;
                }
            }
        });
        out
    }

    fn history(sim: &Sim, net: NetId) -> Vec<(u64, Level)> {
        sim.nets().history(net).iter().map(|&(at, level)| (at.as_ps() / 1000, level)).collect()
    }

    #[test]
    fn a_component_that_loses_its_power_releases_its_outputs_and_stops() {
        let (mut sim, out, source) = blinker(5.0);
        sim.run_until(NS(25)).unwrap();
        sim.set_source(source, 0.0);
        sim.run_until(NS(100)).unwrap();
        let expected = [(0, Level::High), (10, Level::Low), (20, Level::High)];
        assert_eq!(history(&sim, out)[..3], expected);
        assert_eq!(history(&sim, out)[3..], [(25, Level::Floating)]);
    }

    #[test]
    fn a_component_starts_from_the_beginning_when_its_power_returns() {
        let (mut sim, out, source) = blinker(5.0);
        sim.run_until(NS(15)).unwrap();
        sim.set_source(source, 0.0);
        sim.run_until(NS(33)).unwrap();
        sim.set_source(source, 5.0);
        sim.run_until(NS(50)).unwrap();
        assert_eq!(
            history(&sim, out)[2..],
            [(15, Level::Floating), (33, Level::High), (43, Level::Low)]
        );
    }

    #[test]
    fn a_component_that_begins_without_power_does_nothing_until_it_has_some() {
        let (mut sim, out, source) = blinker(0.0);
        sim.run_until(NS(40)).unwrap();
        assert_eq!(history(&sim, out), [(0, Level::Floating)]);
        sim.set_source(source, 5.0);
        sim.run_until(NS(45)).unwrap();
        assert_eq!(history(&sim, out), [(0, Level::Floating), (40, Level::High)]);
    }

    #[test]
    fn a_component_with_two_supplies_runs_while_either_is_on() {
        let mut sim = Sim::new();
        let Rails { vcc, gnd } = sim.add_rails("VCC", "GND");
        let battery = sim.add_net("BAT");
        let [main, backup] = [vcc, battery].map(|supply| sim.add_source(supply, gnd, 5.0));
        let mut u1 = sim.build_component("U1", None).on(Rails { vcc, gnd });
        u1.power_from_any(&[vcc, battery], gnd);
        let runs = u1.state(false);
        let (on, mut off) = (runs.clone(), runs.clone());
        u1.spawn_powered(move |_| {
            on.clone().with(|runs| *runs = true);
            pending()
        });
        u1.spawn(move |cx| async move {
            loop {
                cx.power_lost().await;
                off.with(|runs| *runs = false);
                cx.power_on().await;
            }
        });
        let mut volts = |of_main, of_backup| {
            sim.set_source(main, of_main);
            sim.set_source(backup, of_backup);
            sim.run_until(sim.now() + NS(10)).unwrap();
            sim.with_state(&runs, |runs| *runs)
        };
        let ran = [(5.0, 0.0), (0.0, 5.0), (0.0, 0.0), (0.0, 5.0), (5.0, 5.0)]
            .map(|(main, backup)| volts(main, backup));
        assert_eq!(ran, [true, true, false, true, true]);
    }

    /// One without a supply has power throughout: a task that ends is not
    /// started again.
    #[test]
    fn a_task_of_a_component_without_a_supply_runs_once() {
        let mut sim = Sim::new();
        let mut u1 = sim.build_component("U1", None);
        let starts = u1.state(0);
        let counted = starts.clone();
        u1.spawn_powered(move |_| {
            counted.clone().with(|starts| *starts += 1);
            std::future::ready(())
        });
        sim.run_until(NS(100)).unwrap();
        assert_eq!(sim.with_state(&starts, |starts| *starts), 1);
    }

    #[test]
    fn a_component_whose_supply_nobody_knows_runs() {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let out = blink(&mut sim, rails);
        sim.run_until(NS(15)).unwrap();
        assert_eq!(history(&sim, out), [(0, Level::High), (10, Level::Low)]);
    }
}
