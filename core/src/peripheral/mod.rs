//! What a chip is made of besides its CPU core: peripherals with registers
//! on the bus, counting the cycles of the chip's clock.
//!
//! A peripheral is written in one of two ways. Most are a set of registers
//! plus an `async` function for what happens over time: see [`task`]. One
//! whose behaviour is simple arithmetic on the cycle count, such as a
//! counter, implements [`Peripheral`] directly.
//!
//! Nothing here knows about any particular chip.

use std::any::Any;
use std::collections::HashMap;
use std::task::Waker;

use crate::fault::Fault;
use crate::finding::Finding;
use crate::sim::net::{Drive, DriverId, NetId, Nets};
use crate::sim::{Clock, Effect, Time};

pub mod task;

/// What a peripheral gets to work with, on a register access or when it is
/// polled: a read-only view of the world, and a place for what it wants.
pub struct BusCx<'a> {
    /// The cycle of the chip's clock being processed.
    pub cycle: u64,
    pub nets: &'a Nets,
    pub clock: &'a Clock,
    pub effects: &'a mut Vec<Effect>,
    /// What the chip's peripherals share. See [`BusCx::shared`].
    shared: Option<&'a mut (dyn Any + Send)>,
    /// A register access borrowed what is shared to change it.
    shared_changed: bool,
    wake: Option<u64>,
    watch: Vec<NetId>,
    /// See [`BusCx::woken`].
    woken: Option<bool>,
    waits: Vec<WaitRequest>,
    frequency: Option<(u64, u64)>,
    halt: u64,
}

/// What a wait of an async peripheral asks its chip to arrange. The number
/// tells the waits of one peripheral apart.
pub enum WaitRequest {
    /// Wake the waker at a cycle.
    Until(u64, u64, Waker),
    /// Wake the waker at the next change of a net.
    Changed(u64, NetId, Waker),
    /// The wait for a cycle is gone before the cycle came.
    CancelUntil(u64, u64),
    /// The wait for a net is gone before the net changed.
    CancelChanged(u64, NetId),
}

impl<'a> BusCx<'a> {
    pub fn new(cycle: u64, nets: &'a Nets, clock: &'a Clock, effects: &'a mut Vec<Effect>) -> Self {
        BusCx {
            cycle,
            nets,
            clock,
            effects,
            shared: None,
            shared_changed: false,
            wake: None,
            watch: Vec::new(),
            woken: None,
            waits: Vec::new(),
            frequency: None,
            halt: 0,
        }
    }

    /// Lend the peripherals what they share.
    pub fn with_shared(mut self, shared: &'a mut (dyn Any + Send)) -> Self {
        self.shared = Some(shared);
        self
    }

    /// What the chip's peripherals share, such as a clock tree that one
    /// sets and others run on. The chip owns it, so that nothing is shared
    /// behind its back.
    ///
    /// Panics if the chip shares nothing of type `T`.
    pub fn shared<T: Any>(&self) -> &T {
        self.shared
            .as_deref()
            .and_then(|shared| shared.downcast_ref())
            .expect("the chip shares state of this type with its peripherals")
    }

    /// What the chip's peripherals share, to change it. Only a register
    /// access may: the chip then polls every peripheral, because any of
    /// them may depend on it.
    ///
    /// Panics if the chip shares nothing of type `T`.
    pub fn shared_mut<T: Any>(&mut self) -> &mut T {
        self.shared_changed = true;
        self.shared
            .as_deref_mut()
            .and_then(|shared| shared.downcast_mut())
            .expect("the chip shares state of this type with its peripherals")
    }

    /// Whether what the peripherals share was borrowed to change it.
    pub fn take_shared_changed(&mut self) -> bool {
        std::mem::take(&mut self.shared_changed)
    }

    /// Change the frequency of the chip's clock, as a clock controller does
    /// when a register write switches it: edge `from_edge` keeps its time,
    /// and the cycles after it are at `hz`. Only a register write may ask
    /// for this; the last request wins.
    pub fn set_frequency(&mut self, from_edge: u64, hz: u64) {
        self.frequency = Some((from_edge, hz));
    }

    /// The edge from which, and the frequency to which, a register write
    /// asked the chip's clock to change.
    pub fn take_frequency(&mut self) -> Option<(u64, u64)> {
        self.frequency.take()
    }

    /// Halt the core for `cycles` after the instruction that made this
    /// access, as an AVR does after it reads its EEPROM. Only a register
    /// access may ask for this.
    pub fn halt_core(&mut self, cycles: u64) {
        self.halt += cycles;
    }

    /// The cycles for which a register access asked to halt the core.
    pub fn take_halt(&mut self) -> u64 {
        std::mem::take(&mut self.halt)
    }

    /// The time of the cycle being processed.
    pub fn time(&self) -> Time {
        self.clock.time_of_edge(self.cycle)
    }

    /// Report something probably wrong. See [`crate::finding`].
    pub fn report(&mut self, finding: Finding) {
        self.effects.push(Effect::Finding(finding));
    }

    /// Change a driver at the cycle being processed.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.effects.push(Effect::Drive {
            driver,
            drive,
            time: self.clock.time_of_edge(self.cycle),
        });
    }

    /// Ask to be polled at `cycle`. Each poll of a peripheral starts
    /// afresh: what it asked for before no longer counts.
    pub fn wake_at(&mut self, cycle: u64) {
        self.wake = Some(self.wake.map_or(cycle, |earlier| earlier.min(cycle)));
    }

    /// Ask to be polled whenever `net` changes, from now on. Asking again
    /// is harmless.
    pub fn watch(&mut self, net: NetId) {
        self.watch.push(net);
    }

    /// What the peripheral that was just polled asked for.
    pub fn take_requests(&mut self) -> (Option<u64>, Vec<NetId>) {
        (self.wake.take(), std::mem::take(&mut self.watch))
    }

    /// Whether the peripheral being polled is polled because its waker was
    /// woken. `None` when no chip keeps track: a peripheral polled by
    /// hand, as in a test of it alone.
    pub fn woken(&self) -> Option<bool> {
        self.woken
    }

    /// For the chip: say whether the peripheral it polls next was woken.
    pub fn set_woken(&mut self, woken: bool) {
        self.woken = Some(woken);
    }

    /// Ask the chip to arrange something for a wait. Only where a chip
    /// keeps track: see [`BusCx::woken`].
    pub fn wait(&mut self, request: WaitRequest) {
        self.waits.push(request);
    }

    /// What the waits of the peripheral that was just polled asked for.
    pub fn take_waits(&mut self) -> Vec<WaitRequest> {
        std::mem::take(&mut self.waits)
    }
}

/// The size of a bus access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    Byte,
    Half,
    Word,
}

impl Size {
    pub fn bytes(self) -> u32 {
        match self {
            Size::Byte => 1,
            Size::Half => 2,
            Size::Word => 4,
        }
    }
}

/// Registers on the bus.
///
/// Accesses are aligned to their size. A chip whose bus only makes byte
/// accesses, such as an AVR, only ever passes [`Size::Byte`].
pub trait MemoryMapped {
    /// Read a register during `cx.cycle`. The value is zero-extended.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault>;

    /// Write the low `size` bytes of `value` to a register. The new value
    /// takes effect at the clock edge `cx.cycle`.
    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault>;

    /// Change a single bit of a byte, for chips that have instructions
    /// which do that. Registers with bits that react to being written need
    /// their own version of this.
    fn write_bit(&mut self, addr: u32, bit: u8, value: bool, cx: &mut BusCx) -> Result<(), Fault> {
        let old = self.read(addr, Size::Byte, cx)?;
        self.write(addr, Size::Byte, if value { old | 1 << bit } else { old & !(1 << bit) }, cx)
    }
}

pub trait Peripheral: MemoryMapped + Any + Send {
    /// Do whatever is due at `cx.cycle`, and say through `cx` what to be
    /// polled for next.
    ///
    /// The chip polls a peripheral when the cycle it asked for has come,
    /// when a net it watches has changed, and after an access to its own
    /// registers. It polls every peripheral once at the start, after an
    /// access that changed the chip's clock or what the peripherals share
    /// ([`BusCx::shared_mut`]), and when the core enters an interrupt
    /// handler. Being polled for no reason must be harmless.
    ///
    /// A peripheral is not polled because another one was accessed. What
    /// it has to hear of from another reaches it through a net or through
    /// what they share.
    fn poll(&mut self, cx: &mut BusCx);

    /// The interrupts requested at the clock edge `cycle`, one bit per
    /// vector number.
    ///
    /// The chip asks after it has polled the peripheral, for the cycle of
    /// the poll and the one after, and takes the second answer to hold
    /// until it polls the peripheral again. So the answer may depend on
    /// the peripheral's state, and on `cycle` only to tell the cycle of
    /// the poll from the next: a flag raised at one edge requests its
    /// interrupt from the next. A request that changes later needs a poll
    /// at that cycle, asked for with [`BusCx::wake_at`].
    fn interrupts(&self, _cycle: u64) -> u32 {
        0
    }

    /// The CPU has entered the handler for `vector`, at `cx.cycle`. A
    /// peripheral that clears a flag then catches up first, so that a flag
    /// raised while the CPU was on its way is cleared too.
    fn acknowledge(&mut self, _vector: u32, _cx: &mut BusCx) {}

    /// The chip hands over the peripheral's waker, once, before it first
    /// polls it. Waking it has the chip poll the peripheral. A peripheral
    /// that runs a future polls it with this.
    fn set_waker(&mut self, _waker: Waker) {}
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PeripheralId(usize);

impl PeripheralId {
    pub fn index(self) -> usize {
        self.0
    }

    /// The id of the peripheral at `index`, as [`Peripherals::ids`] gives
    /// them.
    pub fn from_index(index: usize) -> PeripheralId {
        PeripheralId(index)
    }
}

/// The peripherals of a chip.
#[derive(Default)]
pub struct Peripherals {
    items: Vec<Box<dyn Peripheral>>,
    by_name: HashMap<String, PeripheralId>,
}

impl Peripherals {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, name: impl Into<String>, peripheral: impl Peripheral) -> PeripheralId {
        let id = PeripheralId(self.items.len());
        let previous = self.by_name.insert(name.into(), id);
        assert!(previous.is_none(), "two peripherals with the same name");
        self.items.push(Box::new(peripheral));
        id
    }

    pub fn len(&self) -> usize {
        self.items.len()
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    pub fn ids(&self) -> impl Iterator<Item = PeripheralId> + use<> {
        (0..self.items.len()).map(PeripheralId)
    }

    pub fn find(&self, name: &str) -> Option<PeripheralId> {
        self.by_name.get(name).copied()
    }

    pub fn get(&self, id: PeripheralId) -> &dyn Peripheral {
        &*self.items[id.0]
    }

    pub fn get_mut(&mut self, id: PeripheralId) -> &mut dyn Peripheral {
        &mut *self.items[id.0]
    }

    /// A peripheral as the type it was added as. Panics if it is another.
    pub fn typed<T: Peripheral>(&self, id: PeripheralId) -> &T {
        let peripheral: &dyn Any = self.get(id);
        peripheral.downcast_ref().expect("the peripheral has the type asked for")
    }

    pub fn typed_mut<T: Peripheral>(&mut self, id: PeripheralId) -> &mut T {
        let peripheral: &mut dyn Any = self.get_mut(id);
        peripheral.downcast_mut().expect("the peripheral has the type asked for")
    }
}

/// Which peripheral owns which addresses.
#[derive(Default)]
pub struct AddressMap {
    /// Sorted, not overlapping: first address, last address, owner.
    ranges: Vec<(u32, u32, PeripheralId)>,
}

impl AddressMap {
    pub fn new() -> Self {
        Self::default()
    }

    /// Give the addresses `first..=last` to a peripheral. Panics if any of
    /// them is taken.
    pub fn claim(&mut self, first: u32, last: u32, owner: PeripheralId) {
        assert!(first <= last);
        let at = self.ranges.partition_point(|&(start, _, _)| start < first);
        let clear_before = at == 0 || self.ranges[at - 1].1 < first;
        let clear_after = at == self.ranges.len() || last < self.ranges[at].0;
        assert!(clear_before && clear_after, "addresses {first:#x}..={last:#x} are already taken");
        self.ranges.insert(at, (first, last, owner));
    }

    pub fn find(&self, addr: u32) -> Option<PeripheralId> {
        let after = self.ranges.partition_point(|&(start, _, _)| start <= addr);
        let &(_, last, owner) = self.ranges[..after].last()?;
        (addr <= last).then_some(owner)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_address_belongs_to_whoever_claimed_its_range() {
        let mut map = AddressMap::new();
        let (a, b, c) = (PeripheralId(0), PeripheralId(1), PeripheralId(2));
        map.claim(0x44, 0x48, a);
        map.claim(0x23, 0x25, b);
        map.claim(0x6E, 0x6E, a);
        map.claim(0x26, 0x28, c);
        for (addr, owner) in [
            (0x22, None),
            (0x23, Some(b)),
            (0x25, Some(b)),
            (0x26, Some(c)),
            (0x28, Some(c)),
            (0x29, None),
            (0x43, None),
            (0x44, Some(a)),
            (0x48, Some(a)),
            (0x49, None),
            (0x6E, Some(a)),
            (0x6F, None),
            (0xFFFF_FFFF, None),
        ] {
            assert_eq!(map.find(addr), owner, "{addr:#x}");
        }
    }

    #[test]
    #[should_panic(expected = "already taken")]
    fn overlapping_claims_are_refused() {
        let mut map = AddressMap::new();
        map.claim(0x10, 0x1F, PeripheralId(0));
        map.claim(0x1F, 0x20, PeripheralId(1));
    }
}
