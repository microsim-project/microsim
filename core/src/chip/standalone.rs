//! A chip in a simulation of its own, for tests.

use std::ops::{Deref, DerefMut};

use super::power::nominal;
use super::{BuildError, Core, IoAccess, Machine, MachineBuilder, Memory};
use crate::fault::Fault;
use crate::peripheral::{Reset, Rights, Size};
use crate::sim::net::{Drive, DriverId, Nets, Rails};
use crate::sim::{Cpu, Id, Sim, Stop, Time};
use crate::units::Voltage;

/// A simulation with a single chip in it and nothing connected to its pins
/// except what a test attaches. For anything more, build a [`Sim`].
///
/// The chip's fields and methods are available on this directly.
pub struct Standalone<C: Core> {
    pub sim: Sim,
    pub id: Id<Machine<C>>,
    /// The nets that power the chip, called VCC and GND.
    pub rails: Rails,
}

impl<C: Core> Standalone<C> {
    /// Put a chip built from `config` into a simulation of its own, as the
    /// component U1.
    ///
    /// It is on the typical voltage that its description gives a supply, or
    /// else on the highest that suits them all. Where the description gives
    /// none, no source holds a voltage between the rails. See
    /// [`Standalone::volts_set`].
    pub fn new(config: impl Into<C::Config>) -> Result<Self, BuildError> {
        Standalone::wired(config, |_, _, chip| chip)
    }

    /// Put a chip built from `config` into a simulation of its own, as
    /// [`Standalone::new`] does, with its pins connected as `wire` says
    /// first: for a pin that the chip needs on a level, as a reset pin
    /// without a pull-up of its own. `wire` has the simulation and the
    /// rails.
    pub fn wired(
        config: impl Into<C::Config>,
        wire: impl FnOnce(&mut Sim, Rails, MachineBuilder<C>) -> MachineBuilder<C>,
    ) -> Result<Self, BuildError> {
        Standalone::within(Sim::new(), config, wire)
    }

    /// Put a chip built from `config` into `sim`, which has nothing else in it,
    /// as [`Standalone::wired`] does: for a config that needs the simulation,
    /// as one with a [`Quantity`](crate::sim::Quantity) does.
    pub fn within(
        mut sim: Sim,
        config: impl Into<C::Config>,
        wire: impl FnOnce(&mut Sim, Rails, MachineBuilder<C>) -> MachineBuilder<C>,
    ) -> Result<Self, BuildError> {
        let config = config.into();
        let rails = match nominal(&C::supplies(&config)) {
            Some(volts) => sim.supply_add("VCC", "GND", volts),
            None => sim.rails_add("VCC", "GND"),
        };
        let chip = wire(&mut sim, rails, Machine::builder("U1", config).rails(rails));
        let id = chip.build(&mut sim)?;
        Ok(Standalone { sim, id, rails })
    }

    /// Put the chip on a supply of `volts`, from now on.
    pub fn volts_set(&mut self, volts: impl Into<Voltage>) {
        let Rails { vcc, gnd } = self.rails;
        match self.sim.nets().source_between(vcc, gnd) {
            Some(source) => self.sim.source_set(source, volts),
            None => _ = self.sim.source_add(vcc, gnd, volts),
        }
    }

    pub fn nets(&self) -> &Nets {
        self.sim.nets()
    }

    pub fn nets_mut(&mut self) -> &mut Nets {
        self.sim.nets_mut()
    }

    /// The time the core has reached.
    pub fn now(&self) -> Time {
        self.local_time()
    }

    /// The time at which the given core cycle starts. For a cycle in the
    /// future this assumes that the clock frequency stays as it is.
    ///
    /// # Panics
    ///
    /// If the chip has not started, and finds its clock on the board. See
    /// [`Standalone::start`].
    #[track_caller]
    pub fn time_of_cycle(&self, cycle: u64) -> Time {
        self.chip.clock().time_of_edge(cycle)
    }

    /// Change a driver now.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.sim.drive(driver, drive);
    }

    /// Change a driver at a future time. This is how a test puts a waveform
    /// on a net with exact timing.
    pub fn driver_schedule(&mut self, driver: DriverId, drive: Drive, time: Time) {
        self.sim.driver_schedule(driver, drive, time);
    }

    /// Reset the chip after `cause`: see [`Machine::reset_in`].
    pub fn reset(&mut self, cause: Reset) -> Result<(), Fault> {
        Machine::reset_in(&mut self.sim, self.id, cause)
    }

    /// Do the next thing: take an interrupt, or execute one instruction. A
    /// core with nothing to do skips to the next event, if there is one.
    /// So does an instruction that waits for a peripheral to answer its
    /// access: it is left where it waits, and a later step carries on
    /// with it.
    pub fn step(&mut self) -> Result<(), Fault> {
        self.sim.step(self.id.device())
    }

    /// Start the chip, unless it has: it finds its clock on the board, and its
    /// peripherals see their pins, at the time the simulation has reached.
    /// The core does not run yet.
    ///
    /// Running the chip starts it too. Only a chip whose clock comes from the
    /// board has to be started first, to ask for its clock before it runs. It
    /// faults if the board has no clock for it yet, also if the chip waits for
    /// one: [`Standalone::run_until`] and [`Standalone::advance_to`] let it
    /// wait.
    pub fn start(&mut self) -> Result<(), Fault> {
        let time = self.local_time();
        self.sim.settle(time)?;
        self.chip.check_started().map_err(|fault| self.sim.of_device(self.id.device(), fault))
    }

    /// Run until nothing more can happen or `max_cycles` more cycles have
    /// passed. The last instruction may run a few cycles past the limit.
    pub fn run(&mut self, max_cycles: u64) -> Result<Stop, Fault> {
        if !self.chip.started() {
            self.start()?;
        }
        self.run_until(self.time_of_cycle(self.cycles().saturating_add(max_cycles)))
    }

    /// Run until nothing more can happen or the given time is reached.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        self.sim.run_until(deadline)
    }

    /// Run until the given time, even if the chip has nothing to do on the
    /// way: then it sleeps until that time.
    pub fn advance_to(&mut self, deadline: Time) -> Result<Stop, Fault> {
        self.sim.advance_to(deadline)
    }

    /// Read from the bus at the core's current cycle, as a debugger's
    /// access port does while the core runs.
    pub fn read(&mut self, addr: u32, size: Size) -> Result<u32, Fault> {
        self.debug_access(IoAccess::Read(addr, size))
    }

    /// Write to the bus at the core's current cycle, as a debugger's access
    /// port does while the core runs. A peripheral sees the write at that
    /// cycle's edge.
    pub fn write(&mut self, addr: u32, size: Size, value: u32) -> Result<(), Fault> {
        self.debug_access(IoAccess::Write(addr, size, value)).map(|_| ())
    }

    fn debug_access(&mut self, access: IoAccess) -> Result<u32, Fault> {
        let machine = self.sim.get_mut(self.id);
        match access {
            IoAccess::Read(addr, size) => {
                if let Some(value) = machine.mem.debug_read(addr, size) {
                    return Ok(value);
                }
            }
            IoAccess::Write(addr, size, value) => {
                if let Some(result) = machine.mem.debug_write(addr, size, value) {
                    let id = self.id.device();
                    return result.map(|()| 0).map_err(|fault| self.sim.of_device(id, fault));
                }
            }
            IoAccess::WriteBit(..) => {}
        }
        let (cycle, time) = (machine.cycles(), machine.local_time());
        self.sim.settle(time)?;
        let value = self.sim.round_of(self.id, time, |machine, cx| {
            machine.chip.check_started()?;
            // The core may have something to do now: polling it lets it
            // look.
            cx.wake_at(time);
            // Only the core can wait for an answer.
            (machine.chip.outside, machine.chip.core) = (true, 0);
            let value = machine.access(cx, cycle, access, Rights::ALL);
            machine.chip.outside = false;
            value
        });
        let value = value.map_err(|fault| self.sim.of_device(self.id.device(), fault))?;
        // A pin the chip just changed may be one a peripheral watches.
        self.sim.settle(time)?;
        Ok(value)
    }
}

impl<C: Core> Deref for Standalone<C> {
    type Target = Machine<C>;

    fn deref(&self) -> &Machine<C> {
        self.sim.get(self.id)
    }
}

impl<C: Core> DerefMut for Standalone<C> {
    fn deref_mut(&mut self) -> &mut Machine<C> {
        self.sim.get_mut(self.id)
    }
}
