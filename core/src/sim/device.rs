//! Devices: what acts on its own in a simulation, polled or, as a CPU,
//! running on a timeline of its own.

use std::any::Any;
use std::fmt;
use std::marker::PhantomData;
use std::sync::Arc;
use std::task::{Wake, Waker};

use super::air::AirChange;
use super::net::{Drive, DriverId, InputId, NetId, Nets};
use super::{ComponentFault, ComponentId, EventId, Finding, States, Time, WaitId, Woken};
use crate::peripheral::PeripheralId;
use crate::units::Voltage;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DeviceId(pub(super) u32);

/// A typed reference to a device in the simulation.
///
/// The type may be a trait object: an `Id<dyn Cpu>` refers to a CPU of any
/// type. [`Sim::cpu`](super::Sim::cpu) hands one back.
pub struct Id<T: ?Sized> {
    pub(super) device: DeviceId,
    pub(super) marker: PhantomData<fn() -> T>,
}

impl<T: ?Sized> Clone for Id<T> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T: ?Sized> Copy for Id<T> {}

impl<T: ?Sized> fmt::Debug for Id<T> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.debug_tuple("Id").field(&self.device).finish()
    }
}

impl<T: ?Sized> PartialEq for Id<T> {
    fn eq(&self, other: &Self) -> bool {
        self.device == other.device
    }
}
impl<T: ?Sized> Eq for Id<T> {}

impl<T: ?Sized> Id<T> {
    pub fn device(self) -> DeviceId {
        self.device
    }
}

impl<T: Cpu> From<Id<T>> for Id<dyn Cpu> {
    fn from(id: Id<T>) -> Self {
        Id { device: id.device, marker: PhantomData }
    }
}

/// A change to shared state that a task or device asks the simulation to make.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Effect {
    Drive {
        driver: DriverId,
        drive: Drive,
        time: Time,
    },
    /// Have a comparator that [`Nets::crossing_add_movable`] registered read
    /// against another voltage from `time` on.
    MoveCrossing {
        crossing: InputId,
        volts: Voltage,
        time: Time,
    },
    /// Have a comparator that [`Nets::crossing_add_movable`] registered read
    /// `net` against `volts` above `against` from `time` on.
    AimCrossing {
        crossing: InputId,
        net: NetId,
        against: NetId,
        volts: Voltage,
        time: Time,
    },
    /// Have an input that [`Nets::input_add_gated`] registered be enabled or
    /// disabled from `time` on.
    EnableInput {
        input: InputId,
        enabled: bool,
        time: Time,
    },
    /// Have an input that [`Nets::input_add_switched`] registered read by the
    /// set of thresholds at `position` of its sets from `time` on.
    SwitchInput {
        input: InputId,
        position: usize,
        time: Time,
    },
    /// Have what the radio of the component `from` sends change at `time`.
    Air {
        from: ComponentId,
        change: AirChange,
        time: Time,
    },
    /// Something probably wrong was noticed. See [`crate::finding`]. The
    /// simulation names the component of whoever asked.
    Finding(Finding<()>),
}

/// What a device may look at when it is polled, and where it puts what it
/// wants.
pub struct DeviceCx<'a> {
    /// The instant being processed.
    pub time: Time,
    pub nets: &'a Nets,
    pub effects: &'a mut Vec<Effect>,
    pub(super) wake: Option<Time>,
    pub(crate) watch: &'a mut Vec<WatchRequest>,
    pub(super) waker: &'a Waker,
    /// For a chip, whose peripherals read a [`Quantity`](super::Quantity) and
    /// the air.
    pub(crate) states: States<'a>,
    /// The component the device was built in.
    pub(crate) component: ComponentId,
}

impl DeviceCx<'_> {
    /// The device's waker: waking it has the simulation poll the device at
    /// the instant it is processing, the next time it looks for work. For a
    /// device that runs futures of its own, as a chip does for its
    /// peripherals. It may be kept, and used from anywhere.
    pub fn waker(&self) -> &Waker {
        self.waker
    }

    /// Change a driver at this instant.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.effects.push(Effect::Drive { driver, drive, time: self.time });
    }

    /// Have a comparator that [`Nets::crossing_add_movable`] registered read
    /// against `volts` from this instant on. As with a driver, it reads so
    /// once the round is over.
    pub fn crossing_move(&mut self, crossing: InputId, volts: impl Into<Voltage>) {
        let volts = volts.into();
        self.effects.push(Effect::MoveCrossing { crossing, volts, time: self.time });
    }

    /// Report something probably wrong. The simulation names the
    /// component the device was built in.
    pub fn report(&mut self, finding: Finding<()>) {
        self.effects.push(Effect::Finding(finding));
    }

    /// Ask to be polled again at `time`. Each poll starts afresh: without
    /// this, the device is next polled when a net it watches changes.
    pub fn wake_at(&mut self, time: Time) {
        self.wake = Some(self.wake.map_or(time, |earlier| earlier.min(time)));
    }

    /// Ask to be polled whenever `net` changes, from now on.
    pub fn watch(&mut self, net: NetId) {
        self.watch.push(WatchRequest::Start(Watch::Changes(net)));
    }

    /// Take back [`DeviceCx::watch`], so that the edges of a clock on `net` no
    /// longer have the device polled. A watch that [`Sim::watch`] set up stays.
    ///
    /// [`Sim::watch`]: super::Sim::watch
    pub fn unwatch(&mut self, net: NetId) {
        self.watch.push(WatchRequest::Stop(net));
    }

    /// Ask to be polled whenever what `net` carries changes, from now on: as
    /// [`DeviceCx::watch`], but a clock changes only when it starts, stops or
    /// becomes another.
    pub fn wave_watch(&mut self, net: NetId) {
        self.watch.push(WatchRequest::Start(Watch::Wave(net)));
    }
}

/// What a device asks to be polled for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Watch {
    /// Each change of a net: see [`DeviceCx::watch`].
    Changes(NetId),
    /// Each change of what a net carries: see [`DeviceCx::wave_watch`].
    Wave(NetId),
}

/// What a device asks about the nets that it is to hear of.
pub(crate) enum WatchRequest {
    /// Poll the device each time from now on.
    Start(Watch),
    /// See [`DeviceCx::unwatch`].
    Stop(NetId),
    /// Wake the waker the next time: a wait of one of a chip's peripherals. The
    /// number tells the waits of one peripheral apart.
    Wait(PeripheralId, u64, Watch, Waker),
    /// The wait is gone before what it was for came. Harmless if it came.
    Cancel(PeripheralId, u64, Watch),
    /// Every wait of the peripheral is gone, or without one, of the chip.
    CancelAll(Option<PeripheralId>),
}

/// Whose wait for a net it is.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Waiter {
    Task(WaitId),
    /// One of the waits of a chip's peripheral.
    Peripheral(DeviceId, PeripheralId, u64),
}

impl Waiter {
    /// Whether it is a wait of `peripheral` of `chip`, or without one, of any.
    pub(super) fn is_of(self, chip: DeviceId, peripheral: Option<PeripheralId>) -> bool {
        matches!(self, Waiter::Peripheral(device, its, _)
            if device == chip && peripheral.is_none_or(|peripheral| peripheral == its))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Activity {
    Running,
    /// Nothing to execute until an event arrives: asleep, in a loop that
    /// jumps to itself, or in an instruction that waits for a peripheral
    /// to answer. Poll the device at `wake`, if it is given, or when a net
    /// it watches changes.
    Blocked {
        wake: Option<Time>,
    },
    /// The instruction being executed waits for an access to a peripheral,
    /// due at this time. Once everything up to then has happened,
    /// [`Cpu::resume`] performs it and carries on.
    Waiting(Time),
}

/// Something in the simulation that acts on its own: a chip, or a model of
/// something on the board.
///
/// A device is `Send`, so that a chip, and the state it was in, can move
/// to another thread: to run simulations side by side, or to start many
/// from one snapshot.
pub trait Device: Any + Send {
    /// Something the device waits for may have happened: the time it asked
    /// for has come, or a net it watches has changed. Being polled without
    /// either is harmless.
    fn poll(&mut self, cx: &mut DeviceCx);
}

/// An active device, such as a CPU: it runs on a timeline of its own,
/// which the simulation keeps in step with everything else. Added with
/// [`Builder::cpu_add`](super::Builder::cpu_add).
pub trait Cpu: Device {
    /// Where it is on the timeline.
    fn local_time(&self) -> Time;

    /// The cycles of its clock since power-on.
    fn cycles(&self) -> u64;

    /// Execute one step: an instruction or an interrupt entry. Nothing outside
    /// it happens before `limit`.
    fn step(&mut self, limit: Time) -> Result<Activity, ComponentFault>;

    /// Execute until `limit`, or until blocked, or until it waits for
    /// something outside it.
    fn execute(&mut self, limit: Time) -> Result<Activity, ComponentFault>;

    /// Perform the access it waits for, at `cx.time`, and carry on with the
    /// instruction that waits for it. Like a poll, it puts what it changes
    /// into `cx`. Called only after it reported [`Activity::Waiting`].
    fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, ComponentFault>;

    /// Let time pass while blocked, to at least `until`. Called before it
    /// executes again after it reported being blocked.
    fn idle_until(&mut self, until: Time);
}

/// A device as the simulation holds it, which says whether it is a CPU.
pub(super) enum Held {
    Passive(Box<dyn Device>),
    Cpu(Box<dyn Cpu>),
}

impl Held {
    pub(super) fn device(&self) -> &dyn Device {
        match self {
            Held::Passive(device) => &**device,
            Held::Cpu(cpu) => &**cpu,
        }
    }

    pub(super) fn device_mut(&mut self) -> &mut dyn Device {
        match self {
            Held::Passive(device) => &mut **device,
            Held::Cpu(cpu) => &mut **cpu,
        }
    }

    pub(super) fn cpu(&self) -> Option<&dyn Cpu> {
        match self {
            Held::Passive(_) => None,
            Held::Cpu(cpu) => Some(&**cpu),
        }
    }

    pub(super) fn cpu_mut(&mut self) -> Option<&mut dyn Cpu> {
        match self {
            Held::Passive(_) => None,
            Held::Cpu(cpu) => Some(&mut **cpu),
        }
    }
}

/// What the simulation keeps of one device.
pub(super) struct DeviceSlot {
    /// `None` while the device is being built.
    pub(super) device: Option<Held>,
    /// The time it asked to be polled at and the event that will do it.
    pub(super) wake: Option<(Time, EventId)>,
    /// What it is polled with.
    pub(super) waker: Waker,
    /// The component it was built in, which its findings name.
    pub(super) component: ComponentId,
    /// Whether it is a CPU that reported being blocked during the current
    /// run. It stays blocked until it is polled: only then can it have
    /// something new to do.
    pub(super) blocked: bool,
    /// Whether it is a CPU whose instruction waits for an access. A run
    /// does not end while one does.
    pub(super) waiting: bool,
}

/// A device's waker. See [`DeviceCx::waker`].
pub(super) struct DeviceWaker {
    pub(super) device: DeviceId,
    pub(super) woken: Arc<Woken<DeviceId>>,
}

impl Wake for DeviceWaker {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        self.woken.add(self.device);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(device: u32) -> Id<dyn Cpu> {
        Id { device: DeviceId(device), marker: PhantomData }
    }

    #[test]
    fn ids_are_equal_when_they_refer_to_the_same_device() {
        assert_eq!(id(3), id(3));
        assert_ne!(id(3), id(4));
    }

    #[test]
    fn an_id_shows_its_device() {
        assert_eq!(format!("{:?}", id(3)), "Id(DeviceId(3))");
    }
}
