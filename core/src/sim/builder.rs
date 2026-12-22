//! Building a component's model in a simulation.

use std::future::Future;
use std::ops::{Deref, DerefMut};

use super::net::{DriverId, Electricals, Element, ElementId, NetId, Rails};
use super::{ComponentId, Cpu, Device, DeviceId, Held, Id, Sim, Task, TaskCx};
use crate::param::{Limits, Parameters, Params, Quantity};

/// Builds the model of one component in a [`Sim`]: its devices, tasks and
/// outputs.
///
/// Everything it makes belongs to the component, and the findings of
/// everything it makes name it. Made with [`Sim::build`]. What does not
/// build, such as adding a net or reading the time, goes through to the
/// [`Sim`].
pub struct Builder<'a> {
    pub(super) sim: &'a mut Sim,
    pub(super) component: ComponentId,
    /// What was chosen for its parameters.
    pub(super) chosen: Params,
}

impl Builder<'_> {
    /// The component it builds.
    pub fn component(&self) -> ComponentId {
        self.component
    }

    /// Add a device. It is polled for the first time at the current
    /// instant, the next time the simulation runs.
    pub fn add<T: Device>(&mut self, device: T) -> Id<T> {
        self.add_with(|_, _| device)
    }

    /// Add a device that needs the builder, or its own id, to be built.
    pub fn add_with<T: Device>(
        &mut self,
        build: impl FnOnce(&mut Builder, DeviceId) -> T,
    ) -> Id<T> {
        let (component, chosen) = (self.component, self.chosen.clone());
        let build = |sim: &mut Sim, id| build(&mut Builder { sim, component, chosen }, id);
        self.sim.add_device(component, build, |device| Held::Passive(Box::new(device)))
    }

    /// Add a CPU: a device that runs on a timeline of its own. It is polled
    /// as any device is, and runs when the simulation does.
    pub fn add_cpu<T: Cpu>(&mut self, cpu: T) -> Id<T> {
        self.sim.add_device(self.component, |_, _| cpu, |cpu| Held::Cpu(Box::new(cpu)))
    }

    /// Put the component on `rails`, as [`Sim::set_rails`] does, before
    /// its model is built.
    #[must_use]
    pub fn on(self, rails: Rails) -> Self {
        self.sim.set_rails(self.component, rails);
        self
    }

    /// Build the component with what was chosen for `parameters`, for
    /// [`Builder::param`].
    #[must_use]
    pub fn choosing(mut self, parameters: &Parameters) -> Self {
        self.chosen = parameters.chosen.clone();
        self
    }

    /// The component's value of the parameter `symbol`, whose datasheet gives
    /// `limits`: as [`Builder::choosing`] says, or else as the simulation
    /// chooses. See [`Params::value`].
    ///
    /// # Panics
    ///
    /// If the limits have no value, or not the one that was chosen.
    pub fn param<T: Quantity>(&self, symbol: &str, limits: &Limits<T>) -> T {
        let value = self.chosen.value(symbol, limits, self, self.component);
        value.unwrap_or_else(|error| panic!("parameter {symbol}: {error}"))
    }

    /// Add a driver of `net`, on the component's rails if it has any,
    /// with `electricals`. See [`Sim::set_rails`] and
    /// [`Nets::add_driver`](super::net::Nets::add_driver).
    pub fn add_driver(&mut self, net: NetId, electricals: impl Into<Electricals>) -> DriverId {
        self.sim.nets.add_driver(net, self.component, electricals)
    }

    /// Add an analog element, which is the component or a part of it. A model
    /// that reads a net whose voltage depends on one that is not solved stops
    /// the run with [`ComponentFault::Unsolved`](crate::ComponentFault::Unsolved).
    /// See [`Nets::add_element`](super::net::Nets::add_element).
    pub fn add_element(&mut self, element: Element) -> ElementId {
        let now = self.sim.now();
        self.sim.nets.add_element(self.component, element, now)
    }

    /// Mark a driver as a push-pull output, named `by`: while it drives its
    /// net, another driver that drives the net too is a
    /// [`Contention`](crate::FindingKind::Contention) finding. See
    /// [`Nets::push_pull`](super::net::Nets::push_pull).
    pub fn push_pull(&mut self, driver: DriverId, by: &'static str) {
        self.sim.nets.push_pull(driver, by);
    }

    /// Start a task. It first runs at the current instant, the next time
    /// the simulation runs.
    pub fn spawn<T, F>(&mut self, task: impl FnOnce(TaskCx) -> F) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        self.sim.spawn_in(self.component, task)
    }

    /// A handle to the simulation for code that runs inside tasks. Its
    /// findings and faults name the component.
    pub fn cx(&self) -> TaskCx {
        TaskCx { sim: self.sim.scope.sim, component: self.component }
    }
}

impl Deref for Builder<'_> {
    type Target = Sim;

    fn deref(&self) -> &Sim {
        self.sim
    }
}

impl DerefMut for Builder<'_> {
    fn deref_mut(&mut self) -> &mut Sim {
        self.sim
    }
}
