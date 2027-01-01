//! The accesses of the FSMC to a memory, as its pins have them: figures 121 to
//! 135 of RM0456 rev 7.

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId};

use super::{BY, Drivers, FIFO, Phases, Regs, Waiting};
use crate::Shared;

/// How data is read: table 128 of DS13086 rev 10 has 15 ns for tsu(Data_NOE),
/// and 0 for th(Data_NOE).
const SETUP: Time = Time::from_ns(15);

/// The FSMC ends an access that long after NWAIT, or looks at it that long
/// before the end.
const WAIT: u64 = 4;

/// The modes of section 27.6.4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Mode {
    One,
    Two,
    A,
    B,
    C,
    D,
    Multiplexed,
}

impl Mode {
    /// Whether NL, which is NADV, is low in the address setup phase.
    fn has_valid(self) -> bool {
        !matches!(self, Mode::One | Mode::A)
    }

    /// Whether NOE falls with NE.
    fn reads_at_once(self) -> bool {
        matches!(self, Mode::One | Mode::Two | Mode::B)
    }
}

/// An access of the bus.
#[derive(Clone, Debug)]
pub(super) struct Access {
    pub addr: u32,
    pub bytes: usize,
    /// What it writes, if it is a write.
    pub value: Option<u32>,
    pub by_core: bool,
    /// The bank, from 0.
    pub bank: usize,
    /// The bytes that the memory has at an address.
    pub width: usize,
    pub mode: Mode,
    pub phases: Phases,
    /// The memory takes NBL.
    pub has_lanes: bool,
    /// The level of NWAIT that has the FSMC wait, if it looks at it.
    pub wait: Option<bool>,
}

impl Access {
    /// The part of the access at `address`: the bytes of it on D0 to D7 and on
    /// D8 to D15, as indices of its own.
    fn lanes(&self, address: u32) -> [Option<usize>; 2] {
        std::array::from_fn(|lane| {
            let index = (address as usize + lane).checked_sub(self.addr as usize)?;
            (lane < self.width && index < self.bytes).then_some(index)
        })
    }
}

/// Make the accesses, one after the other.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    let mut bus = Bus::new(&cx);
    loop {
        let Some(access) = cx.regs(|regs| regs.next()) else {
            cx.written().await;
            continue;
        };
        cx.regs(|regs| regs.is_busy = true);
        bus.make(&access).await;
        cx.regs(|regs| regs.is_busy = false);
        if access.value.is_some() {
            written(&cx).await;
        }
        cx.access(Regs::note);
    }
}

/// The first write of the FIFO is through: answer the one that waited for it.
async fn written(cx: &Cx<Regs>) {
    let answers = cx.regs(|regs| {
        regs.fifo.pop_front();
        let answers = match regs.waiting.take() {
            Some(Waiting::Write(access)) => {
                regs.fifo.push_back(access);
                true
            }
            Some(Waiting::Written) if regs.fifo.is_empty() => true,
            other => {
                regs.waiting = other;
                false
            }
        };
        debug_assert!(regs.fifo.len() <= FIFO);
        answers
    });
    if answers {
        let access = cx.deferred().await;
        cx.answer(access, Ok(0));
    }
}

fn level(is_high: bool) -> Drive {
    if is_high { Drive::High } else { Drive::Low }
}

/// The pins.
struct Bus<'a> {
    cx: &'a Cx<Regs>,
    drivers: Drivers,
    /// The bank of the last access, when its NE rose, and how long it has to
    /// stay high.
    last: Option<(usize, u64, u64)>,
}

impl<'a> Bus<'a> {
    /// The pins as they are between accesses.
    fn new(cx: &'a Cx<Regs>) -> Self {
        let drivers = cx.regs(|regs| regs.drivers);
        let bus = Bus { cx, drivers, last: None };
        let Drivers { address, data, ne, nbl, noe, nwe, nl } = drivers;
        address.iter().for_each(|&driver| cx.drive(driver, Drive::Low));
        data.iter().for_each(|&driver| cx.drive(driver, Drive::HighZ));
        ne.into_iter().chain(nbl).chain([noe, nwe, nl]).for_each(|driver| bus.set(driver, true));
        bus
    }

    fn set(&self, driver: DriverId, is_high: bool) {
        self.cx.drive(driver, level(is_high));
    }

    async fn pass(&self, cycles: u64) {
        if cycles > 0 {
            self.cx.until(self.cx.now() + cycles).await;
        }
    }

    /// Make `access`, in as many parts as the width of the memory asks for.
    async fn make(&mut self, access: &Access) {
        let start = access.addr & !(access.width as u32 - 1);
        let end = access.addr + access.bytes as u32;
        let (mut read, mut is_selected) = (0, false);
        for address in (start..end).step_by(access.width) {
            if !is_selected {
                self.turn(access).await;
            }
            read |= self.part(access, address, is_selected).await;
            let is_last = address + access.width as u32 >= end;
            if is_last && access.value.is_none() {
                self.answer(access, read).await;
            }
            self.pass(access.phases.data_hold).await;
            self.data_release();
            is_selected = !is_last && !access.phases.splits;
            if !is_selected {
                self.set(self.drivers.ne[access.bank], true);
                self.drivers.nbl.iter().for_each(|&driver| self.set(driver, true));
                self.last = Some((access.bank, self.cx.now(), access.phases.turn));
            }
        }
    }

    /// Wait until NE of `access` may fall, but for NBLSET.
    async fn turn(&self, access: &Access) {
        let free = match self.last {
            Some((bank, at, turn)) if bank == access.bank => at + turn,
            Some((_, at, _)) => at + 1,
            None => 0,
        };
        // The access came at some point of this cycle.
        self.cx.until(free.max(self.cx.now() + 1)).await;
    }

    /// Make the part of `access` at `address` until NOE or NWE rises, and
    /// return the bytes that it read. NE is low already if `is_selected`.
    async fn part(&self, access: &Access, address: u32, is_selected: bool) -> u32 {
        let (phases, pins) = (access.phases, &self.drivers);
        let lanes = access.lanes(address);
        let is_write = access.value.is_some();
        let is_multiplexed = access.mode == Mode::Multiplexed;
        // Table 214: a memory of 16 bits gets HADDR[25:1].
        let place = (address & (super::BANK_SIZE - 1)) / access.width as u32;
        self.address_set(place, is_multiplexed);
        if access.has_lanes {
            for (lane, &driver) in pins.nbl.iter().enumerate() {
                // "All memory bytes are read (NBL[1:0] are driven low during
                // read transaction)".
                let is_used = if is_write { lanes[lane].is_some() } else { lane < access.width };
                self.set(driver, !is_used);
            }
        }
        if !is_selected {
            self.pass(phases.lanes).await;
            self.set(pins.ne[access.bank], false);
        }
        if is_multiplexed {
            for (bit, &driver) in pins.data.iter().enumerate() {
                self.set(driver, place >> bit & 1 != 0);
            }
        }
        if is_write && access.mode == Mode::B {
            self.set(pins.nwe, false);
        }
        if !is_write && access.mode.reads_at_once() {
            self.set(pins.noe, false);
        }
        if phases.address > 0 {
            self.set(pins.nl, !access.mode.has_valid());
            self.pass(phases.address).await;
            self.set(pins.nl, true);
        }
        if is_write && is_multiplexed {
            self.set(pins.nwe, false);
        }
        self.pass(phases.address_hold).await;
        if let Some(value) = access.value {
            self.set(pins.nwe, false);
            self.data_drive(value, lanes, access.width);
        } else {
            self.data_release();
            self.set(pins.noe, false);
        }
        self.data_pass(access).await;
        if is_write {
            self.set(pins.nwe, true);
            return 0;
        }
        let value = self.data_read(lanes);
        self.set(pins.noe, true);
        value
    }

    /// Drive A0 to A25 with `place`, the address in the memory.
    fn address_set(&self, place: u32, is_multiplexed: bool) {
        for (bit, &driver) in self.drivers.address.iter().enumerate() {
            let drive = if is_multiplexed && bit < 16 {
                Drive::Unknown
            } else {
                level(place >> bit & 1 != 0)
            };
            self.cx.drive(driver, drive);
        }
    }

    fn data_release(&self) {
        self.drivers.data.iter().for_each(|&driver| self.cx.drive(driver, Drive::HighZ));
    }

    /// Drive the bytes `lanes` of `value`. The width leaves D8 to D15 alone, or
    /// does not.
    fn data_drive(&self, value: u32, lanes: [Option<usize>; 2], width: usize) {
        for (bit, &driver) in self.drivers.data.iter().enumerate().take(8 * width) {
            let drive = lanes[bit / 8]
                .map_or(Drive::Unknown, |index| level(value >> (8 * index + bit % 8) & 1 != 0));
            self.cx.drive(driver, drive);
        }
    }

    /// Pass the data phase, which NWAIT may extend: "WAIT can be detected 4
    /// HCLK cycles before the end of the memory transaction", and that ends 4
    /// cycles after it, of which the last are the data hold phase (figure 135).
    async fn data_pass(&self, access: &Access) {
        let Phases { data, data_hold, .. } = access.phases;
        let Some(active) = access.wait else { return self.pass(data).await };
        self.pass(data + data_hold - WAIT).await;
        let nwait = self.cx.regs(|regs| regs.nwait);
        loop {
            let changed = self.cx.changed(nwait);
            let level = self.cx.level(nwait);
            let time = self.cx.access(|_, bus| bus.moment());
            if let Some(finding) = Finding::unclear_input(level, nwait, time, "FMC_NWAIT") {
                self.cx.report(finding);
            }
            if level.bit() != Some(active) {
                break;
            }
            changed.await;
            // It is looked at with the next edge.
            self.cx.edge().await;
        }
        self.pass(WAIT - data_hold).await;
    }

    /// Read the bytes `lanes`, each at its place in the access.
    fn data_read(&self, lanes: [Option<usize>; 2]) -> u32 {
        let inputs = self.cx.regs(|regs| regs.data_in);
        let now = self.cx.access(|_, bus| bus.moment());
        let mut value = 0;
        for (bit, net) in inputs.into_iter().enumerate() {
            let Some(index) = lanes[bit / 8] else { continue };
            let level = self.cx.level(net);
            let finding = self.cx.nets(|nets, _| {
                let change = nets.changes_in(net, ..=now).next_back();
                let is_late = change.is_some_and(|change| change.time + SETUP > now);
                Finding::unclear_input(level, net, now, BY)
                    .or_else(|| is_late.then(|| Finding::setup_time(net, now, BY)))
            });
            if let Some(finding) = finding {
                self.cx.report(finding);
            }
            value |= u32::from(level.bit() == Some(true)) << (8 * index + bit % 8);
        }
        value
    }

    /// Give the bus what `access` has read. DCACHE1 has what the core reads.
    async fn answer(&self, access: &Access, value: u32) {
        let answer = self.cx.access(|regs, bus| {
            regs.waiting = None;
            if access.by_core {
                let dcache = &mut bus.shared_mut::<Shared>().u5.dcache;
                dcache.read(access.addr, access.bytes, value)?;
            }
            Ok(value)
        });
        let deferred = self.cx.deferred().await;
        self.cx.answer(deferred, answer);
    }
}
