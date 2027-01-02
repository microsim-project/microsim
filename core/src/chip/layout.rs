//! What a chip with a 32-bit address space has around its core, whichever core
//! that is.
//!
//! A chip crate describes its chip with a [`Builder`]: the config of its core,
//! and a [`Layout`] of memory regions and aliases, peripherals at address
//! ranges, and the pins they drive. The crate of the core makes the core from
//! its config, and [`Layout::machine`] puts the chip together around it.
//!
//! The core reaches its memories through [`Memory`], and leaves an access that
//! finds none there to the peripherals.

use std::any::Any;
use std::collections::{BTreeMap, BTreeSet};
use std::ops::{Deref, DerefMut, RangeInclusive};

use microsim_loader::{LoadError, Segment};

use super::crossbar::{Crossbar, Ports};
use super::wait_states::WaitStates;
use super::{CORES, Chip, Core, Io, IoAccess, Machine, SecondCore, SharedState};
use crate::fault::ComponentFault;
use crate::peripheral::{
    AddressMap, Allowed, Area, Block, Guard, MemoryRequest, Partition, Peripheral, PeripheralId,
    Peripherals, Rights, Size,
};
use crate::sim::Rate;
use crate::sim::net::NetId;

/// A block of memory: flash, RAM, or anything else that is plain bytes.
struct Region {
    name: &'static str,
    base: u32,
    data: Vec<u8>,
    writes: Writes,
    /// The banks that a peripheral which programs the region keeps the core
    /// from reading, a bit for each.
    closed: u32,
    /// The size of a bank, or more if the region has none.
    bank: usize,
    /// Bus masters reach the region, and not only the core.
    masters: bool,
    /// What a writable region is filled with at power-on.
    fill: u8,
    /// The size of its pages and which of them are blank, for a region that
    /// keeps count of them: see [`Layout::pages`].
    page: usize,
    blank: Vec<bool>,
    /// The pages that are only hidden, which `blank` has as blank too.
    hidden: BTreeSet<usize>,
    /// Whether a read has to look at `closed` and `blank`, so that the others
    /// check one flag.
    hides: bool,
}

impl Region {
    fn new(name: &'static str, base: u32, data: Vec<u8>, writes: Writes, fill: u8) -> Region {
        Region {
            name,
            base,
            data,
            writes,
            closed: 0,
            bank: usize::MAX,
            masters: true,
            fill,
            page: 0,
            blank: Vec::new(),
            hidden: BTreeSet::new(),
            hides: false,
        }
    }

    /// Whether an access of `size` at `offset` reaches a bank that is closed.
    fn is_closed(&self, offset: usize, size: Size) -> bool {
        let last = offset + size.bytes() as usize - 1;
        [offset, last].iter().any(|offset| self.closed & 1 << (offset / self.bank) != 0)
    }

    /// Whether an access of `size` at `offset` reaches a page that is blank.
    fn is_blank(&self, offset: usize, size: Size) -> bool {
        let last = offset + size.bytes() as usize - 1;
        !self.blank.is_empty() && (self.blank[offset / self.page] || self.blank[last / self.page])
    }

    /// The `len` bytes at `offset`, to change them. Their pages are `blank`
    /// after that, or not. `None` if the region does not have them.
    fn change(&mut self, offset: usize, len: usize, blank: bool) -> Option<&mut [u8]> {
        let bytes = self.data.get_mut(offset..offset + len)?;
        if !self.blank.is_empty() && len > 0 {
            let pages = offset / self.page..=(offset + len - 1) / self.page;
            self.hidden.retain(|page| !pages.contains(page));
            self.blank[pages].fill(blank);
        }
        Some(bytes)
    }

    /// Hide the pages with the `len` bytes at `offset`, or show them. `None` if
    /// the region does not have them, or keeps no count of its blank pages.
    fn hide(&mut self, offset: usize, len: usize, hidden: bool) -> Option<()> {
        if self.blank.is_empty() || len == 0 || offset + len > self.data.len() {
            return None;
        }
        for page in offset / self.page..=(offset + len - 1) / self.page {
            match hidden {
                true if !self.blank[page] => _ = self.hidden.insert(page),
                false if self.hidden.remove(&page) => {}
                _ => continue,
            }
            self.blank[page] = hidden;
        }
        Some(())
    }

    /// Do what the peripheral that programs the region asks for, at `offset`.
    fn request(&mut self, request: MemoryRequest, offset: usize) -> Result<(), ComponentFault> {
        let addr = request.address();
        let missing = || ComponentFault::BadDataAddress { addr };
        match request {
            MemoryRequest::Close(_) => {
                self.closed |= 1 << (offset / self.bank);
                self.hides = true;
            }
            MemoryRequest::Open(_) => {
                self.closed &= !(1 << (offset / self.bank));
                self.hides = self.closed != 0 || !self.blank.is_empty();
            }
            MemoryRequest::Program { data, .. } => {
                self.change(offset, data.len(), false).ok_or_else(missing)?.copy_from_slice(&data);
            }
            // Flash erases to all ones.
            MemoryRequest::Erase { len, .. } => {
                self.change(offset, len as usize, true).ok_or_else(missing)?.fill(0xFF);
            }
            MemoryRequest::Hide { len, hidden, .. } => {
                self.hide(offset, len as usize, hidden).ok_or_else(missing)?;
            }
            MemoryRequest::PowerOff(_)
            | MemoryRequest::PowerOffPart { .. }
            | MemoryRequest::Show { .. }
            | MemoryRequest::Guard { .. }
            | MemoryRequest::Partition { .. }
            | MemoryRequest::ForbidCode { .. }
            | MemoryRequest::WaitStates { .. }
            | MemoryRequest::Restrict { .. } => {
                unreachable!("they are served above")
            }
        }
        Ok(())
    }

    /// The little-endian value at `offset`.
    fn value(&self, offset: usize, size: Size) -> u32 {
        let bytes = &self.data[offset..offset + size.bytes() as usize];
        bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte))
    }
}

/// What a write by the core does to a region.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Writes {
    /// RAM.
    Stored,
    /// A ROM that takes writes without effect.
    Ignored,
    /// Flash, which is written by loading firmware. Programming it is not
    /// modelled.
    Unmodelled,
    /// Flash that a peripheral programs, which gets the write.
    Programmed,
}

/// An address range that shows a region.
#[derive(Clone, Copy)]
struct Place {
    base: u32,
    len: u32,
    region: u32,
    /// The offset in the region that the range starts with.
    from: u32,
}

impl Place {
    /// Show `region`, whose number is `index`, from its offset `from` on.
    fn show(&mut self, index: usize, region: &Region, from: usize) {
        self.len = (region.data.len() - from) as u32;
        (self.region, self.from) = (index as u32, from as u32);
    }
}

/// The places that reach into each 16 MB of the address space, in their order.
///
/// Every access of the core looks for its memory, also one that turns out to be
/// of a peripheral, and some chips have dozens of places. Looking only at those
/// near the address spares the LPC55S69 a tenth of its time.
struct Near {
    /// Those of each 16 MB, one after the other. One that reaches into several
    /// is there for each.
    places: Vec<Place>,
    /// Where in `places` those of each 16 MB start, and the last ones end.
    starts: [u32; 257],
}

impl Near {
    fn new(places: &[Place]) -> Near {
        let mut near = Near::default();
        for top in 0..256 {
            let reaches = |place: &&Place| {
                let last = place.base + place.len.saturating_sub(1);
                place.len > 0 && (place.base >> 24..=last >> 24).contains(&top)
            };
            near.places.extend(places.iter().filter(reaches));
            near.starts[top as usize + 1] = near.places.len() as u32;
        }
        near
    }

    /// Those of the 16 MB with `addr`.
    fn at(&self, addr: u32) -> &[Place] {
        let top = (addr >> 24) as usize;
        &self.places[self.starts[top] as usize..self.starts[top + 1] as usize]
    }
}

impl Default for Near {
    fn default() -> Near {
        Near { places: Vec::new(), starts: [0; 257] }
    }
}

/// The chip's memories.
#[derive(Default)]
pub struct Memory {
    regions: Vec<Region>,
    /// Where the regions are: each at its base, in their order, and then the
    /// aliases. An address belongs to the first that has it.
    places: Vec<Place>,
    near: Near,
    /// Whether an alias has come to show another region.
    remapped: bool,
    /// The guards of the regions that have one, by the region.
    guards: Vec<(usize, Guard)>,
    /// The rules of the regions in blocks, by the region.
    partitions: Vec<(usize, Partition)>,
    /// The regions that must not run code, and what a fetch faults with.
    codeless: Vec<(usize, &'static str)>,
    /// What the core may do at some addresses, by the region that they were
    /// asked for with.
    areas: Vec<(usize, Area)>,
    /// Where the core last fetched an instruction from. No chip with two cores
    /// has a [`Guard`], which this is for.
    code: u32,
    /// What each core has reserved with an exclusive load, in the chip's global
    /// exclusive monitor, and whether any has.
    reservations: [Option<(u32, u32)>; CORES],
    is_reserved: bool,
    /// The regions with wait states, if any has them, and when they answer.
    waits: Option<(Vec<usize>, Box<dyn WaitStates>)>,
    /// The regions of which a load waits after a store: see
    /// [`Layout::store_delays`].
    store_delays: Vec<usize>,
    /// The cores that have lost theirs to a bus master since the chip last
    /// asked.
    reservations_lost: [bool; CORES],
}

impl Memory {
    /// Whether the guard of the memory at `addr` lets an access through that
    /// code at `code` makes, or a bus master, which runs none. It `writes`, or
    /// reads.
    fn check(
        &self,
        addr: u32,
        size: Size,
        code: Option<u32>,
        writes: bool,
    ) -> Result<(), ComponentFault> {
        if self.guards.is_empty() {
            return Ok(());
        }
        let Some((region, offset)) = self.locate(addr, size) else { return Ok(()) };
        let Some((_, guard)) = self.guards.iter().find(|&&(guarded, _)| guarded == region) else {
            return Ok(());
        };
        let code = code.and_then(|code| self.locate(code, Size::Half));
        let code = code.filter(|&(running, _)| running == region).map(|(_, offset)| offset);
        let base = self.regions[region].base;
        let private = guard.private.is_some_and(|(first, last)| {
            let area = (first - base) as usize..=(last - base) as usize;
            let reaches = offset <= *area.end() && offset + size.bytes() as usize > *area.start();
            reaches && !code.is_some_and(|code| area.contains(&code))
        });
        let read_only = writes
            && guard.read_only.iter().any(|&(first, last)| {
                offset <= (last - base) as usize
                    && offset + size.bytes() as usize > (first - base) as usize
            });
        if private || guard.own_code && code.is_none() || read_only {
            return Err(ComponentFault::Unmodelled { what: guard.what });
        }
        Ok(())
    }

    /// Have the core fetch an instruction from `addr`, which decides what a
    /// guarded memory lets its next accesses do. A fault if the memory there
    /// must not run code.
    #[inline]
    pub fn code_enter(&mut self, addr: u32) -> Result<(), ComponentFault> {
        self.check_code(addr)?;
        self.check_areas(addr, Size::Half, |area| area.execute)?;
        self.code = addr;
        Ok(())
    }

    /// Whether the guard of the memory at `addr` lets the code that runs make
    /// an access, which `writes` or reads. A fault if not.
    #[inline]
    pub fn access_check(&self, addr: u32, size: Size, writes: bool) -> Result<(), ComponentFault> {
        self.check_areas(addr, size, |area| if writes { area.write } else { area.read })?;
        self.check(addr, size, Some(self.code), writes)
    }

    /// Whether the areas that an access of the core's touches allow it, by what
    /// `allows` picks of one. A fault if not.
    #[inline]
    fn check_areas(
        &self,
        addr: u32,
        size: Size,
        allows: impl Fn(&Area) -> bool,
    ) -> Result<(), ComponentFault> {
        let last = addr.saturating_add(size.bytes() - 1);
        for (_, area) in &self.areas {
            if addr <= area.last && last >= area.first && !allows(area) {
                return Err(ComponentFault::Unmodelled { what: area.what });
            }
        }
        Ok(())
    }

    /// Whether the memory at `addr` refuses a read or a write of data with
    /// `rights`, which then goes to the peripherals: see
    /// [`MemoryRequest::Partition`].
    #[inline]
    pub fn refuses(&self, addr: u32, size: Size, rights: impl FnOnce() -> Rights) -> bool {
        !self.partitions.is_empty() && !self.takes(addr, size, rights(), |block| block.data)
    }

    /// Whether the memory at `addr` lets the core fetch from it with `rights`.
    /// A fault if not.
    #[inline]
    pub fn fetch_check(
        &self,
        addr: u32,
        size: Size,
        rights: impl FnOnce() -> Rights,
    ) -> Result<(), ComponentFault> {
        if self.partitions.is_empty() || self.takes(addr, size, rights(), |block| block.code) {
            return Ok(());
        }
        let what = "a fetch from memory that refuses code of its state or privilege";
        Err(ComponentFault::Unmodelled { what })
    }

    /// Whether the memory at `addr` takes an access with `rights`, if there is
    /// any, by the rule of its blocks that `rule` picks.
    #[cold]
    fn takes(
        &self,
        addr: u32,
        size: Size,
        rights: Rights,
        rule: impl Fn(&Block) -> Allowed,
    ) -> bool {
        let Some((region, offset)) = self.locate(addr, size) else { return true };
        let found = self.partitions.iter().find(|&&(of, _)| of == region);
        found.is_none_or(|(_, partition)| partition.takes(offset, size.bytes(), rights, rule))
    }

    /// The region at `addr`, for a peripheral that sets a rule for it.
    fn region_at(&self, addr: u32) -> Result<usize, ComponentFault> {
        let found = self.locate(addr, Size::Byte);
        found.map(|(region, _)| region).ok_or(ComponentFault::BadDataAddress { addr })
    }

    /// Whether the memory at `addr` runs code, if there is any.
    fn check_code(&self, addr: u32) -> Result<(), ComponentFault> {
        if self.codeless.is_empty() {
            return Ok(());
        }
        let region = self.locate(addr, Size::Half).map(|(region, _)| region);
        match self.codeless.iter().find(|&&(codeless, _)| Some(codeless) == region) {
            Some(&(_, what)) => Err(ComponentFault::Undefined { what }),
            None => Ok(()),
        }
    }

    /// Whether an access of a bus master at `addr` reaches memory, if there is
    /// any.
    fn masters_reach(&self, addr: u32, size: Size) -> bool {
        self.locate(addr, size).is_none_or(|(region, _)| self.regions[region].masters)
    }

    /// The region and offset an access of `size` at `addr` lands in.
    fn locate(&self, addr: u32, size: Size) -> Option<(usize, usize)> {
        for place in self.near.at(addr) {
            let offset = addr.wrapping_sub(place.base);
            if offset < place.len && place.len - offset >= size.bytes() {
                return Some((place.region as usize, (offset + place.from) as usize));
            }
        }
        None
    }

    /// Work out [`Self::near`], after a change of the places.
    fn near_update(&mut self) {
        self.near = Near::new(&self.places);
    }

    /// Add `region`, with its place before those of the aliases.
    fn region_add(&mut self, region: Region) {
        let index = self.regions.len();
        let mut place = Place { base: region.base, len: 0, region: 0, from: 0 };
        place.show(index, &region, 0);
        self.places.insert(index, place);
        self.regions.push(region);
        self.near_update();
    }

    /// Read without side effects, for tests and debuggers.
    pub fn peek(&self, addr: u32, size: Size) -> Option<u32> {
        let (region, offset) = self.locate(addr, size)?;
        Some(self.regions[region].value(offset, size))
    }

    /// Read by the core or a bus master. `None` if no memory is there, or if
    /// it is closed or blank: then the peripheral that programs it gets the
    /// access.
    #[inline]
    pub fn fetch(&self, addr: u32, size: Size) -> Option<u32> {
        let (region, offset) = self.locate(addr, size)?;
        let region = &self.regions[region];
        if region.hides && (region.is_closed(offset, size) || region.is_blank(offset, size)) {
            return None;
        }
        Some(region.value(offset, size))
    }

    /// Whether an access at `addr` reaches a memory that a peripheral has
    /// closed with [`MemoryRequest::Close`].
    pub fn is_closed(&self, addr: u32, size: Size) -> bool {
        self.locate(addr, size).is_some_and(|(index, offset)| {
            let region = &self.regions[index];
            region.closed != 0 && region.is_closed(offset, size)
        })
    }

    /// Write by the core. `None` if no memory is there, or if a peripheral
    /// programs it.
    #[inline]
    pub fn store(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        let (region, offset) = self.locate(addr, size)?;
        let region = &mut self.regions[region];
        match region.writes {
            Writes::Stored => {}
            Writes::Ignored => return Some(Ok(())),
            Writes::Programmed => return None,
            Writes::Unmodelled => {
                return Some(Err(ComponentFault::Unmodelled { what: "writing to flash" }));
            }
        }
        for (i, byte) in region.data[offset..offset + size.bytes() as usize].iter_mut().enumerate()
        {
            *byte = (value >> (8 * i)) as u8;
        }
        Some(Ok(()))
    }

    /// Have the chip's global exclusive monitor reserve the addresses `range`
    /// for the core numbered `core`, in place of what it had, or nothing.
    ///
    /// The core's crate says when, as that and what else an exclusive store
    /// needs are the chip's.
    pub fn reservation_set(&mut self, core: usize, range: Option<RangeInclusive<u32>>) {
        self.reservations[core] = range.map(RangeInclusive::into_inner);
        self.is_reserved = self.reservations.iter().any(Option::is_some);
    }

    /// Whether the core numbered `core` still has what it reserved with
    /// [`Memory::reservation_set`]: no other has written there.
    pub fn has_reservation(&self, core: usize) -> bool {
        self.reservations[core].is_some()
    }

    /// The core numbered `core`, or with `None` another bus master, has written
    /// at `addr`, which ends the reservations of the others there. Whether
    /// there was one.
    #[inline]
    pub fn reservations_end(&mut self, core: Option<usize>, addr: u32, size: Size) -> bool {
        self.is_reserved && self.reservations_lose(core, addr, size)
    }

    #[cold]
    fn reservations_lose(&mut self, by: Option<usize>, addr: u32, size: Size) -> bool {
        let last = addr + (size.bytes() - 1);
        let mut ended = false;
        for (core, reservation) in self.reservations.iter_mut().enumerate() {
            let written = |&mut (first, end): &mut (u32, u32)| addr <= end && first <= last;
            if Some(core) != by {
                ended |= reservation.take_if(written).is_some();
            }
        }
        self.is_reserved = self.reservations.iter().any(Option::is_some);
        ended
    }

    /// Put firmware into memory, flash included, at the addresses of a region
    /// or of an alias. Of a segment that does not fit, the start may be there.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            let (mut addr, mut data) = (segment.addr, &segment.data[..]);
            // A segment may go on from one region into the next.
            while !data.is_empty() {
                let Some((region, offset)) = self.locate(addr, Size::Byte) else {
                    let len = segment.data.len();
                    return Err(LoadError::OutOfRange { addr: segment.addr, len });
                };
                let region = &mut self.regions[region];
                let (here, rest) = data.split_at(data.len().min(region.data.len() - offset));
                let target = region.change(offset, here.len(), false);
                target.expect("they are in the region").copy_from_slice(here);
                (addr, data) = (addr.wrapping_add(here.len() as u32), rest);
            }
        }
        Ok(())
    }

    /// The model of the regions with wait states, if any has them: see
    /// [`Layout::wait_states`].
    pub fn wait_states(&mut self) -> Option<&mut dyn WaitStates> {
        match &mut self.waits {
            Some((_, waits)) => Some(&mut **waits),
            None => None,
        }
    }

    /// Whether `addr` is in one of those regions.
    pub fn has_wait_states(&self, addr: u32) -> bool {
        self.waits.as_ref().is_some_and(|(waiting, _)| {
            self.locate(addr, Size::Byte).is_some_and(|(region, _)| waiting.contains(&region))
        })
    }

    /// Whether a load from `load` waits a cycle right after a store to `store`:
    /// see [`Layout::store_delays`].
    pub fn store_delays_load(&self, store: u32, load: u32) -> bool {
        !self.store_delays.is_empty()
            && [store, load].iter().all(|&addr| {
                self.locate(addr, Size::Byte)
                    .is_some_and(|(region, _)| self.store_delays.contains(&region))
            })
    }

    /// The contents of a region, by name.
    pub fn region(&self, name: &str) -> Option<&[u8]> {
        self.regions.iter().find(|region| region.name == name).map(|region| &region.data[..])
    }
}

/// Have `rules`, which are by the region, give `region` the rule `rule` alone,
/// or none.
fn rule_set<T>(rules: &mut Vec<(usize, T)>, region: usize, rule: Option<T>) {
    rules.retain(|&(of, _)| of != region);
    rules.extend(rule.map(|rule| (region, rule)));
}

impl super::Memory for Memory {
    fn load(&mut self, segments: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        Memory::load(self, segments)
    }

    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        let (region, offset) = self.locate(addr, size)?;
        let region = &self.regions[region];
        (!region.is_blank(offset, size)).then(|| region.value(offset, size))
    }

    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.reservations_end(None, addr, size);
        self.store(addr, size, value)
    }

    /// Memory that the core writes as it likes is RAM, and loses what it holds.
    fn power_off(&mut self) {
        let ram = self.regions.iter_mut().filter(|region| region.writes == Writes::Stored);
        ram.for_each(|region| region.data.fill(region.fill));
    }

    fn is_blank(&self, addr: u32) -> bool {
        let found = self.locate(addr, Size::Byte);
        found.is_some_and(|(region, offset)| self.regions[region].is_blank(offset, Size::Byte))
    }

    /// A bus master reads as the core does, but finds nothing in a region
    /// that only the core reaches.
    fn master_read(&mut self, addr: u32, size: Size) -> Option<Result<u32, ComponentFault>> {
        if !self.masters_reach(addr, size) {
            return None;
        }
        if let Err(fault) = self.check(addr, size, None, false) {
            return Some(Err(fault));
        }
        self.fetch(addr, size).map(Ok)
    }

    /// A bus master writes as the core does, but finds nothing in a region
    /// that only the core reaches.
    fn master_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        if !self.masters_reach(addr, size) {
            return None;
        }
        if let Err(fault) = self.check(addr, size, None, true) {
            return Some(Err(fault));
        }
        if self.is_reserved {
            let had = self.reservations;
            self.reservations_end(None, addr, size);
            for (core, lost) in self.reservations_lost.iter_mut().enumerate() {
                *lost |= had[core].is_some() && self.reservations[core].is_none();
            }
        }
        self.store(addr, size, value)
    }

    fn reservations_lost_take(&mut self) -> [bool; CORES] {
        std::mem::take(&mut self.reservations_lost)
    }

    fn master_refused(&self, access: IoAccess, rights: Rights) -> bool {
        let (IoAccess::Read(addr, size) | IoAccess::Write(addr, size, _)) = access else {
            return false;
        };
        self.masters_reach(addr, size) && self.refuses(addr, size, || rights)
    }

    fn remapped_take(&mut self) -> bool {
        std::mem::take(&mut self.remapped)
    }

    /// Only a region that [`Layout::programs`] gave a peripheral takes
    /// requests, but that a writable one can lose its supply, any can have a
    /// guard, be in blocks or be forbidden to run code, any can be shown where
    /// [`Layout::alias`] shows one, and the one with wait states has them set.
    fn request(&mut self, request: MemoryRequest) -> Result<(), ComponentFault> {
        let request = match request {
            MemoryRequest::Guard { addr, guard } => {
                let region = self.region_at(addr)?;
                rule_set(&mut self.guards, region, guard);
                return Ok(());
            }
            MemoryRequest::Partition { addr, partition } => {
                let region = self.region_at(addr)?;
                rule_set(&mut self.partitions, region, partition);
                return Ok(());
            }
            MemoryRequest::ForbidCode { addr, what } => {
                let region = self.region_at(addr)?;
                rule_set(&mut self.codeless, region, what);
                return Ok(());
            }
            MemoryRequest::WaitStates { addr, control } => {
                let region = self.region_at(addr)?;
                let waits = self.waits.as_mut().filter(|(waiting, _)| waiting.contains(&region));
                let (_, waits) = waits.ok_or(ComponentFault::BadDataAddress { addr })?;
                waits.control(control);
                return Ok(());
            }
            MemoryRequest::Restrict { addr, areas } => {
                let region = self.region_at(addr)?;
                self.areas.retain(|&(of, _)| of != region);
                self.areas.extend(areas.into_iter().map(|area| (region, area)));
                return Ok(());
            }
            MemoryRequest::PowerOff(addr) => {
                let stored = |region: &Region| region.writes == Writes::Stored;
                let found =
                    self.locate(addr, Size::Byte).map(|(region, _)| &mut self.regions[region]);
                let region = found.filter(|region| stored(region));
                let region = region.ok_or(ComponentFault::BadDataAddress { addr })?;
                region.data.fill(region.fill);
                return Ok(());
            }
            MemoryRequest::PowerOffPart { addr, len } => {
                let found = self.locate(addr, Size::Byte);
                let found = found.map(|(region, offset)| (&mut self.regions[region], offset));
                let found = found.filter(|(region, _)| region.writes == Writes::Stored);
                let (region, offset) = found.ok_or(ComponentFault::BadDataAddress { addr })?;
                let part = region.data.get_mut(offset..offset + len as usize);
                part.ok_or(ComponentFault::BadDataAddress { addr })?.fill(region.fill);
                return Ok(());
            }
            MemoryRequest::Show { at, addr } => {
                let found = self.locate(addr, Size::Byte);
                let to = found.ok_or(ComponentFault::BadDataAddress { addr })?;
                let mut aliases = self.places[self.regions.len()..].iter_mut();
                let alias = aliases.find(|alias| alias.base == at);
                let alias = alias.ok_or(ComponentFault::BadDataAddress { addr: at })?;
                self.remapped |= (alias.region as usize, alias.from as usize) != to;
                alias.show(to.0, &self.regions[to.0], to.1);
                self.near_update();
                return Ok(());
            }
            other => other,
        };
        let addr = request.address();
        let missing = || ComponentFault::BadDataAddress { addr };
        let (index, offset) = self
            .locate(addr, Size::Byte)
            .filter(|&(region, _)| self.regions[region].writes == Writes::Programmed)
            .ok_or_else(missing)?;
        self.regions[index].request(request, offset)
    }
}

/// What a chip has around its core, whichever core that is: its memories,
/// its peripherals and its pins. A vendor's peripheral models add
/// themselves to it.
pub struct Layout {
    name: String,
    rate: Rate,
    mem: Memory,
    peripherals: Peripherals,
    map: AddressMap,
    pins: BTreeMap<String, NetId>,
    shared: Box<dyn FnOnce(&mut Chip) -> SharedState + Send>,
    /// The core starts from reset as the chip is built.
    starts: bool,
    /// The second core, if the chip has one.
    second: Option<SecondCore>,
    /// The peripheral that hears the core's outputs.
    hearer: Option<PeripheralId>,
    /// See [`Layout::crossbar`].
    crossbar: Option<Ports>,
}

impl Layout {
    /// Have the peripherals share `state`, which a reset puts back as it is
    /// now. See [`BusCx::shared`].
    ///
    /// [`BusCx::shared`]: crate::peripheral::BusCx::shared
    pub fn shared(&mut self, state: impl Any + Send + Clone) -> &mut Self {
        self.shared_with(|_| state)
    }

    /// Have the peripherals share what `state` returns, as with
    /// [`Layout::shared`]: for a state that names the clock domains that it
    /// adds to the chip.
    pub fn shared_with<T: Any + Send + Clone>(
        &mut self,
        state: impl FnOnce(&mut Chip) -> T + Send + 'static,
    ) -> &mut Self {
        self.shared = Box::new(|chip| SharedState::new(state(chip)));
        self
    }

    /// The rate of the chip's clock after reset.
    pub fn rate(&self) -> Rate {
        self.rate
    }

    /// Add a memory region of `size` bytes, filled with `fill`. Only
    /// writable regions can be written by the core.
    pub fn memory(
        &mut self,
        name: &'static str,
        base: u32,
        size: u32,
        writable: bool,
        fill: u8,
    ) -> &mut Self {
        let writes = if writable { Writes::Stored } else { Writes::Unmodelled };
        let data = vec![fill; size as usize];
        let region = Region::new(name, base, data, writes, fill);
        self.mem.region_add(region);
        self
    }

    /// Add RAM of `size` bytes that only the core reaches, filled with `fill`,
    /// such as the CCM SRAM of an STM32F3. A bus master finds nothing there.
    pub fn core_ram(&mut self, name: &'static str, base: u32, size: u32, fill: u8) -> &mut Self {
        let data = vec![fill; size as usize];
        let writes = Writes::Stored;
        let region = Region { masters: false, ..Region::new(name, base, data, writes, fill) };
        self.mem.region_add(region);
        self
    }

    /// Add a read-only memory that holds `contents`. A write by the core
    /// has no effect and is no fault.
    pub fn rom(&mut self, name: &'static str, base: u32, contents: Vec<u8>) -> &mut Self {
        let writes = Writes::Ignored;
        self.mem.region_add(Region::new(name, base, contents, writes, 0));
        self
    }

    /// Show the region called `name` at `base` too, such as flash at
    /// address 0 for the vector table.
    pub fn alias(&mut self, base: u32, name: &str) -> &mut Self {
        let region = self.region(name);
        let mut place = Place { base, len: 0, region: 0, from: 0 };
        place.show(region, &self.mem.regions[region], 0);
        self.mem.places.push(place);
        self.mem.near_update();
        self
    }

    /// Add a peripheral with the addresses `first..=last`.
    pub fn peripheral(
        &mut self,
        name: &str,
        first: u32,
        last: u32,
        peripheral: impl Peripheral,
    ) -> PeripheralId {
        let id = self.peripherals.push(name, peripheral);
        self.map.claim(first, last, id);
        id
    }

    /// Have `peripheral` program the region called `name`, as a flash
    /// controller does, with [`BusCx::memory`].
    ///
    /// The peripheral gets the writes to the region's addresses, and to those
    /// of its aliases, and while it has the region closed the reads too. It
    /// can answer the core later, with [`BusCx::defer`]. An alias that is
    /// added after this is not covered.
    ///
    /// [`BusCx::memory`]: crate::peripheral::BusCx::memory
    /// [`BusCx::defer`]: crate::peripheral::BusCx::defer
    pub fn programs(&mut self, peripheral: PeripheralId, name: &str) -> &mut Self {
        self.programs_in_banks(peripheral, name, 1)
    }

    /// Have `peripheral` program the region called `name`, as with
    /// [`Self::programs`], where the region has `banks` banks of the same size.
    ///
    /// [`MemoryRequest::Close`] and [`MemoryRequest::Open`] close and open the
    /// bank at their address, and the others read on.
    pub fn programs_in_banks(
        &mut self,
        peripheral: PeripheralId,
        name: &str,
        banks: usize,
    ) -> &mut Self {
        let index = self.region(name);
        let region = &mut self.mem.regions[index];
        assert!((1..=32).contains(&banks) && region.data.len().is_multiple_of(banks));
        region.writes = Writes::Programmed;
        region.bank = region.data.len() / banks;
        let size = region.data.len() as u32;
        for place in self.mem.places.iter().filter(|place| place.region as usize == index) {
            self.map.claim(place.base, place.base + (size - 1), peripheral);
        }
        self
    }

    /// Have the region called `name`, which a peripheral programs, keep count
    /// of which of its pages of `page` bytes are blank. They all are until
    /// firmware is loaded or programmed into one, and again after its erase.
    ///
    /// A blank page has nothing to read. The peripheral gets the reads, as
    /// while the region is closed, and those of a test too. Its own reads of
    /// one are a [`BusError`](crate::peripheral::BusError).
    pub fn pages(&mut self, name: &str, page: usize) -> &mut Self {
        let index = self.region(name);
        let region = &mut self.mem.regions[index];
        assert!(region.writes == Writes::Programmed && region.data.len().is_multiple_of(page));
        (region.page, region.blank) = (page, vec![true; region.data.len() / page]);
        region.hides = true;
        self
    }

    /// Have the memory at `base` hold `data` from the start, as what the
    /// factory programs. It must be in one region.
    pub fn contents(&mut self, base: u32, data: Vec<u8>) -> &mut Self {
        let loaded = self.mem.load(&[Segment { addr: base, data }]);
        loaded.expect("the region has room for its contents");
        self
    }

    /// Have the regions called `names` answer the core as `waits` says, and not
    /// in the cycle after it asks. [`MemoryRequest::WaitStates`] sets how many
    /// wait states they have. Only an ARMv7-M core waits for them, and no bus
    /// master does. A later call replaces an earlier one.
    pub fn wait_states(&mut self, names: &[&str], waits: impl WaitStates + 'static) -> &mut Self {
        let regions = names.iter().map(|name| self.region(name)).collect();
        self.mem.waits = Some((regions, Box::new(waits)));
        self
    }

    /// Have a load from the regions called `names` wait a cycle if the
    /// instruction before it stored to one of them in a single cycle. Only an
    /// ARMv7-M core does. A later call replaces an earlier one.
    pub fn store_delays(&mut self, names: &[&str]) -> &mut Self {
        self.mem.store_delays = names.iter().map(|name| self.region(name)).collect();
        self
    }

    /// Have the bus masters wait for each other at these ports. See
    /// [`crossbar`](super::crossbar). Only an ARMv6-M core does, in a chip with
    /// two.
    pub fn crossbar(&mut self, ports: Ports) -> &mut Self {
        self.crossbar = Some(ports);
        self
    }

    /// The index of the region called `name`.
    fn region(&self, name: &str) -> usize {
        let found = self.mem.regions.iter().position(|region| region.name == name);
        found.expect("the region exists")
    }

    /// Add a peripheral with no addresses, such as the chip's reset logic,
    /// which the core never reaches.
    pub fn unmapped(&mut self, name: &str, peripheral: impl Peripheral) -> PeripheralId {
        self.peripherals.push(name, peripheral)
    }

    /// Have the lines of `peripheral` start at the chip's line `first`: see
    /// [`Peripherals::lines_place`].
    pub fn lines_place(&mut self, peripheral: PeripheralId, first: u32) -> &mut Self {
        self.peripherals.lines_place(peripheral, first);
        self
    }

    /// Have the sources of `peripheral` that request interrupt `line` start at
    /// bit `bit` of the line's: see [`Peripherals::sources_place`].
    pub fn sources_place(&mut self, peripheral: PeripheralId, line: u32, bit: u32) -> &mut Self {
        self.peripherals.sources_place(peripheral, line, bit);
        self
    }

    /// Give a peripheral the addresses `first..=last` too.
    pub fn claim(&mut self, peripheral: PeripheralId, first: u32, last: u32) -> &mut Self {
        self.map.claim(first, last, peripheral);
        self
    }

    /// Give a peripheral the addresses `first..=last` too, as a part of it that
    /// is called `name`: one of several alike that it models together. A fault
    /// of an access there has that name.
    pub fn claim_part(
        &mut self,
        peripheral: PeripheralId,
        name: impl Into<String>,
        first: u32,
        last: u32,
    ) -> &mut Self {
        self.map.claim_part(name, first, last, peripheral);
        self
    }

    /// Put what `wrap` makes of a peripheral in its place, such as one that
    /// refuses some of its accesses.
    pub fn wrap<P: Peripheral>(
        &mut self,
        peripheral: PeripheralId,
        wrap: impl FnOnce(Box<dyn Peripheral>) -> P,
    ) -> &mut Self {
        self.peripherals.wrap(peripheral, wrap);
        self
    }

    /// The peripheral called `name`, if it was added.
    pub fn find(&self, name: &str) -> Option<PeripheralId> {
        self.peripherals.find(name)
    }

    /// Have the core start from reset as the chip is built, for a chip
    /// whose memory holds its first code from the start, such as a boot
    /// ROM. Another chip starts once firmware is loaded with
    /// [`Machine::load`].
    pub fn starts_as_built(&mut self) -> &mut Self {
        self.starts = true;
        self
    }

    /// Give the chip a second core, as `second` has it, which reaches the same
    /// memory and peripherals. It is like the first, unless
    /// [`Builder::second_config`] says otherwise. The chip does not build if
    /// its core is not modelled as one of two.
    pub fn second_core(&mut self, second: SecondCore) -> &mut Self {
        self.second = Some(second);
        self
    }

    /// Have `peripheral` hear what the core outputs to the chip, as the crate
    /// of the core says, such as the flags of an Arm core's FPU. The chip does
    /// not build if its core has no such outputs.
    pub fn hears_core(&mut self, peripheral: PeripheralId) -> &mut Self {
        self.hearer = Some(peripheral);
        self
    }

    /// Name the pad that a net is on, such as `"PA5"`.
    pub fn pad(&mut self, name: impl Into<String>, net: NetId) -> &mut Self {
        self.pins.insert(name.into(), net);
        self
    }

    /// The chip's name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The memories added so far.
    pub fn memories(&self) -> &Memory {
        &self.mem
    }

    /// Whether the chip has a second core: see [`Layout::second_core`].
    pub fn has_second_core(&self) -> bool {
        self.second.is_some()
    }

    /// The peripheral that hears the core's outputs, if one does: see
    /// [`Layout::hears_core`].
    pub fn core_hearer(&self) -> Option<PeripheralId> {
        self.hearer
    }

    /// Put the chip together around `core`, for the crate of the core.
    ///
    /// `second` is the second core. Panics unless there is one just when
    /// [`Layout::has_second_core`] says so.
    pub fn machine<C: Core<Memory = Memory>>(self, core: C, second: Option<C>) -> Machine<C> {
        assert_eq!(self.second.is_some(), second.is_some(), "the cores are those of the layout");
        let mut chip = Chip::new(Io::new(self.peripherals, self.map), self.rate);
        let shared = (self.shared)(&mut chip);
        let mut chip = chip.with_shared(shared);
        chip.crossbar = self.crossbar.map(|ports| Box::new(Crossbar::new(ports)));
        let mut machine = Machine::new(self.name, core, self.mem, chip, self.pins);
        if let Some((core, second)) = second.zip(self.second) {
            machine = machine.with_second_core(core, second);
        }
        if self.starts {
            machine.core_reset();
        }
        machine
    }
}

/// Describes a chip, to add it to a simulation: its [`Layout`], and the
/// config of its core, `K`.
///
/// It dereferences to its layout, so that what adds memories and
/// peripherals does not depend on the core.
pub struct Builder<K> {
    config: K,
    /// That of the second core, if it is not as the first.
    second: Option<K>,
    layout: Layout,
}

impl<K> Builder<K> {
    /// A chip called `name`, such as `"STM32C031C6T"`, with a core
    /// configured as `config`, clocked at `rate`.
    pub fn new(name: impl Into<String>, config: K, rate: impl Into<Rate>) -> Self {
        let layout = Layout {
            name: name.into(),
            rate: rate.into(),
            mem: Memory::default(),
            peripherals: Peripherals::new(),
            map: AddressMap::new(),
            pins: BTreeMap::new(),
            shared: Box::new(|_| SharedState::default()),
            starts: false,
            second: None,
            hearer: None,
            crossbar: None,
        };
        Builder { config, second: None, layout }
    }

    /// Have the second core be configured as `config`, for a chip whose cores
    /// are not alike. See [`Layout::second_core`].
    pub fn second_config(&mut self, config: K) -> &mut Self {
        self.second = Some(config);
        self
    }

    /// The config of the second core, if it has one of its own, for the crate
    /// of the core.
    pub fn second_config_take(&mut self) -> Option<K> {
        self.second.take()
    }

    /// The config of the core, and the layout around it.
    pub fn into_parts(self) -> (K, Layout) {
        (self.config, self.layout)
    }
}

impl<K> Deref for Builder<K> {
    type Target = Layout;

    fn deref(&self) -> &Layout {
        &self.layout
    }
}

impl<K> DerefMut for Builder<K> {
    fn deref_mut(&mut self) -> &mut Layout {
        &mut self.layout
    }
}

#[cfg(test)]
mod tests;
