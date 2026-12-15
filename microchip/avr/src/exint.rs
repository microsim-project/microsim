//! The ATmega328P's external interrupts: INT0 and INT1, and the pin change
//! interrupts PCINT0 to PCINT23 (DS40002061B section 13).
//!
//! Each pin is read through the same synchroniser as PINx: what a PINx read
//! in cycle k sees, the interrupt logic sees at edge k. From there:
//! - A change on a pin enabled in PCMSKx raises PCIFx two edges later, as in
//!   Figure 13-1 of section 13.1. PCICR does not matter for the flag, only
//!   for the interrupt.
//! - INT0 and INT1 in low-level mode request their interrupt for as long as
//!   the synchronised level is low. INTFn reads as 0 then (section 13.2.3).
//!   Like a flag, the request follows the level from the edge after the
//!   synchroniser's, when it starts and when it ends.
//!
//! The logic clocked at an edge sees the registers as they were before it,
//! so a write takes effect for the edge after the one it is made at.
//!
//! The datasheet describes INTFn as a flag that an edge of the selected kind
//! sets. Microchip's simulator core for the ATmega168P behaves the same as
//! long as the sense mode stays put, but it keeps two records instead: that
//! the pin rose, and that it fell. Every edge sets its record one edge after
//! the synchroniser, whatever the mode, and INTFn shows the record the mode
//! selects: both for any change, none for low level. Clearing INTFn, by
//! writing 1 to it or by entering its handler, clears both. So after a
//! change of mode INTFn can show an edge from before it: with the pin
//! risen since INTFn was last cleared, switching to rising sets it, and so
//! does switching back to rising from falling. The model follows the core,
//! with the timing measured on it:
//! - a read sees a new mode from the second edge after the write
//! - the low-level request sees it from the edge after the write
//! - entering a handler clears what was raised before that edge, but not
//!   what is raised at it, while a write of 1 clears both
//!
//! Only idle sleep is modelled, so the pins waking the chip from the deeper
//! sleep modes, which they can because they are detected asynchronously,
//! is not.
// TODO: confirm the timing and the records on hardware.

use std::iter;

use super::Fault;
use crate::gpio::sample_time;
use crate::layout::{Layout, ModelledRegister};
use microsim_core::Finding;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Level, NetId};

// Data-space addresses on the ATmega328P.
pub const PCIFR: u16 = 0x3B;
pub const EIFR: u16 = 0x3C;
pub const EIMSK: u16 = 0x3D;
pub const PCICR: u16 = 0x68;
pub const EICRA: u16 = 0x69;
pub const PCMSK0: u16 = 0x6B;
pub const PCMSK1: u16 = 0x6C;
pub const PCMSK2: u16 = 0x6D;

/// The registers the model implements.
pub const REGISTERS: [ModelledRegister; 8] = [
    ModelledRegister { name: "EICRA", bytes: &[EICRA], reset: Some(0) },
    ModelledRegister { name: "EIMSK", bytes: &[EIMSK], reset: Some(0) },
    ModelledRegister { name: "EIFR", bytes: &[EIFR], reset: Some(0) },
    ModelledRegister { name: "PCICR", bytes: &[PCICR], reset: Some(0) },
    ModelledRegister { name: "PCIFR", bytes: &[PCIFR], reset: Some(0) },
    ModelledRegister { name: "PCMSK0", bytes: &[PCMSK0], reset: Some(0) },
    ModelledRegister { name: "PCMSK1", bytes: &[PCMSK1], reset: Some(0) },
    ModelledRegister { name: "PCMSK2", bytes: &[PCMSK2], reset: Some(0) },
];

/// INT0 and INT1.
const INTS: usize = 2;
/// The groups of pin change interrupts, eight pins each.
const GROUPS: usize = 3;

/// The interrupt vector numbers on a device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub int: [u32; INTS],
    pub pcint: [u32; GROUPS],
}

impl Vectors {
    /// The vectors by their names in the description's exint kind: INT0,
    /// INT1, then PCINT0 to PCINT2.
    pub const NAMES: [&str; INTS + GROUPS] = ["INT0", "INT1", "PCINT0", "PCINT1", "PCINT2"];
}

impl Default for Vectors {
    /// The vectors on the ATmega328P.
    fn default() -> Self {
        Vectors { int: [1, 2], pcint: [3, 4, 5] }
    }
}

/// The nets of the pins.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub int: [NetId; INTS],
    /// PCINT0 to PCINT23 by group and bit, where the device has them.
    pub pcint: [[Option<NetId>; 8]; GROUPS],
}

/// The records of INTn: the pin rose, the pin fell.
const ROSE: u8 = 1 << 0;
const FELL: u8 = 1 << 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Flag {
    /// A record of INTn: [`ROSE`] or [`FELL`].
    Int(usize, u8),
    Pcint(usize),
}

/// When a flag or record that is set was raised.
#[derive(Clone, Copy, Debug, Default)]
struct Raised {
    /// The edge that set it, from which it requests its interrupt.
    first: u64,
    /// The last edge that raised it again, while it was set.
    last: u64,
}

#[derive(Clone)]
pub struct Exint {
    pins: Pins,
    /// The nets of the pins, each once: INT0 and INT1 are also PCINT18
    /// and PCINT19.
    nets: Vec<NetId>,
    /// Kept between uses to avoid allocating.
    edges: Vec<u64>,
    eicra: u8,
    /// EICRA before its last write, and the edge of that write.
    eicra_before: u8,
    eicra_from: u64,
    eimsk: u8,
    /// The records of INT0 and INT1, which INTFn shows as the mode selects.
    records: [u8; INTS],
    pcicr: u8,
    pcifr: u8,
    pcmsk: [u8; GROUPS],
    /// When each record and flag was raised, while it is set.
    record_raised: [[Raised; 2]; INTS],
    pcint_raised: [Raised; GROUPS],
    /// Flags on their way, with the edge at which they are raised.
    pending: Vec<(u64, Flag)>,
    /// The synchronised level of each pin, as of the edge `done`.
    int_level: [bool; INTS],
    pcint_level: [u8; GROUPS],
    /// The edge at which each INTn pin's synchronised level last changed.
    int_changed_at: [u64; INTS],
    /// The last edge the logic has run for.
    done: u64,
    layout: Layout,
    vectors: Vectors,
}

/// The records a sense mode selects: none for low level (0), both for any
/// change (1), [`FELL`] for falling (2) and [`ROSE`] for rising (3).
fn selected(mode: u8) -> u8 {
    match mode {
        1 => ROSE | FELL,
        2 => FELL,
        3 => ROSE,
        _ => 0,
    }
}

impl Exint {
    /// The external interrupts as on the ATmega328P, on the given pins.
    pub fn new(pins: Pins) -> Self {
        Exint::placed(pins, Layout::as_on_the_atmega328p(), Vectors::default())
    }

    /// The external interrupts with their registers and vectors where a
    /// device has them.
    pub fn placed(pins: Pins, layout: Layout, vectors: Vectors) -> Self {
        let Pins { int, pcint } = pins;
        let mut nets: Vec<NetId> =
            int.into_iter().chain(pcint.into_iter().flatten().flatten()).collect();
        nets.sort_unstable();
        nets.dedup();
        Exint {
            pins,
            nets,
            edges: Vec::new(),
            eicra: 0,
            eicra_before: 0,
            eicra_from: 0,
            eimsk: 0,
            records: [0; INTS],
            pcicr: 0,
            pcifr: 0,
            pcmsk: [0; GROUPS],
            record_raised: [[Raised::default(); 2]; INTS],
            pcint_raised: [Raised::default(); GROUPS],
            pending: Vec::new(),
            int_level: [false; INTS],
            pcint_level: [0; GROUPS],
            int_changed_at: [0; INTS],
            done: 0,
            layout,
            vectors,
        }
    }

    /// The sense control of INTn as a part of the logic sees it in `cycle`,
    /// which sees a write `delay` edges late: 0 for low level, 1 to 3 for
    /// an edge.
    fn mode(&self, int: usize, cycle: u64, delay: u64) -> u8 {
        let eicra = if cycle >= self.eicra_from + delay { self.eicra } else { self.eicra_before };
        eicra >> (2 * int) & 3
    }

    /// INTFn as a read in `cycle` sees it, from the records raised by then.
    fn intf(&self, int: usize, cycle: u64) -> bool {
        let raised = |record: usize| self.record_raised[int][record].first <= cycle;
        let records = (0..2)
            .filter(|&record| self.records[int] & 1 << record != 0 && raised(record))
            .fold(0, |records, record| records | 1 << record);
        records & selected(self.mode(int, cycle, 2)) != 0
    }

    fn eifr(&self, cycle: u64) -> u8 {
        (0..INTS).filter(|&int| self.intf(int, cycle)).fold(0, |eifr, int| eifr | 1 << int)
    }

    /// The first edge at which the synchroniser has the level a net took at
    /// `time`.
    fn edge_seeing(cx: &BusCx, time: microsim_core::sim::Time) -> u64 {
        let edge = cx.clock.edge_at_or_after(time);
        if time <= sample_time(cx.clock, edge) { edge } else { edge + 1 }
    }

    /// Run the logic for every edge up to `to`, and raise the flags due by
    /// then.
    fn catch_up(&mut self, to: u64, cx: &mut BusCx) {
        if to > self.done {
            // Only the edge after the last one run, which sees any register
            // written then, and the edges at which a pin's synchronised
            // level changes can do anything.
            let since = sample_time(cx.clock, self.done);
            let mut edges = std::mem::take(&mut self.edges);
            edges.push(self.done + 1);
            for &net in &self.nets {
                let changes =
                    cx.nets.history(net).iter().rev().take_while(|&&(time, _)| time > since);
                edges.extend(changes.map(|&(time, _)| Self::edge_seeing(cx, time)));
            }
            edges.sort_unstable();
            edges.dedup();
            let done = self.done;
            for &edge in edges.iter().filter(|&&edge| edge > done && edge <= to) {
                self.run(edge, cx);
            }
            edges.clear();
            self.edges = edges;
            self.done = to;
        }
        self.raise(to);
    }

    /// The logic at one edge.
    fn run(&mut self, edge: u64, cx: &mut BusCx) {
        let time = sample_time(cx.clock, edge);
        let mut high = |net: NetId, matters: bool| match cx.nets.level_at(net, time) {
            Level::High => true,
            Level::Floating if matters && cx.nets.driver_count(net) > 1 => {
                cx.report(Finding::floating_input(net, time, "an external interrupt"));
                false
            }
            Level::Unknown | Level::Conflict if matters => {
                cx.report(Finding::unknown_input(net, time, "an external interrupt"));
                false
            }
            _ => false,
        };

        for int in 0..INTS {
            let level = high(self.pins.int[int], self.eimsk & 1 << int != 0);
            if level != self.int_level[int] {
                self.int_level[int] = level;
                self.int_changed_at[int] = edge;
                self.pending.push((edge + 1, Flag::Int(int, if level { ROSE } else { FELL })));
            }
        }

        for group in 0..GROUPS {
            let mut level = 0;
            for (bit, net) in self.pins.pcint[group].into_iter().enumerate() {
                let Some(net) = net else { continue };
                let matters = self.pcicr & 1 << group != 0 && self.pcmsk[group] & 1 << bit != 0;
                if high(net, matters) {
                    level |= 1 << bit;
                }
            }
            if (level ^ self.pcint_level[group]) & self.pcmsk[group] != 0 {
                self.pending.push((edge + 2, Flag::Pcint(group)));
            }
            self.pcint_level[group] = level;
        }
    }

    /// Raise the flags due at or before `edge`.
    fn raise(&mut self, edge: u64) {
        let mut pending = std::mem::take(&mut self.pending);
        pending.sort_by_key(|&(at, _)| at);
        pending.retain(|&(at, flag)| {
            if at > edge {
                return true;
            }
            let (flags, bit, raised) = match flag {
                Flag::Int(int, record) => {
                    let index = record.trailing_zeros() as usize;
                    (&mut self.records[int], index, &mut self.record_raised[int][index])
                }
                Flag::Pcint(group) => (&mut self.pcifr, group, &mut self.pcint_raised[group]),
            };
            if *flags & 1 << bit == 0 {
                *flags |= 1 << bit;
                raised.first = at;
            }
            raised.last = at;
            false
        });
        self.pending = pending;
    }

    /// Read the register at `addr` during `cx.cycle`.
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> u8 {
        self.catch_up(cx.cycle, cx);
        match self.layout.model(addr) {
            EICRA => self.eicra,
            EIMSK => self.eimsk,
            EIFR => self.eifr(cx.cycle),
            PCICR => self.pcicr,
            PCIFR => self.pcifr,
            PCMSK0 => self.pcmsk[0],
            PCMSK1 => self.pcmsk[1],
            PCMSK2 => self.pcmsk[2],
            _ => unreachable!("not an external interrupt register: {addr:#x}"),
        }
    }

    /// Write a register. The logic sees the new value from the edge after
    /// `cx.cycle`. Reserved bits are read-only zeros.
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) {
        self.catch_up(cx.cycle, cx);
        match self.layout.model(addr) {
            EICRA => {
                self.eicra_before = self.eicra;
                self.eicra = value & 0x0F;
                self.eicra_from = cx.cycle;
            }
            EIMSK => self.eimsk = value & 0x03,
            // Flags are cleared by writing 1 to them, and with INTFn its
            // records, whether it shows them or not.
            EIFR => {
                for int in (0..INTS).filter(|&int| value & 1 << int != 0) {
                    self.records[int] = 0;
                }
            }
            PCICR => self.pcicr = value & 0x07,
            PCIFR => self.pcifr &= !value,
            PCMSK0 => self.pcmsk[0] = value,
            PCMSK1 => self.pcmsk[1] = value & 0x7F,
            PCMSK2 => self.pcmsk[2] = value,
            _ => unreachable!("not an external interrupt register: {addr:#x}"),
        }
    }

    /// SBI or CBI on a register. On EIFR and PCIFR only setting a bit does
    /// anything: it clears that flag alone.
    pub fn write_bit(&mut self, addr: u16, bit: u8, value: bool, cx: &mut BusCx) {
        match self.layout.model(addr) {
            EIFR | PCIFR => self.write(addr, if value { 1 << bit } else { 0 }, cx),
            _ => {
                let old = self.read(addr, cx);
                self.write(addr, if value { old | 1 << bit } else { old & !(1 << bit) }, cx);
            }
        }
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, as a bit mask of vector numbers. As for Timer0, a flag
    /// raised at one clock edge requests its interrupt from the next edge
    /// on, and so does a low level.
    pub fn interrupts(&self, cycle: u64) -> u32 {
        let mut vectors = 0;
        for int in (0..INTS).filter(|&int| self.eimsk & 1 << int != 0) {
            let requested = if self.mode(int, cycle, 1) == 0 {
                // The level at the edge before `cycle`.
                let changed = self.int_changed_at[int] < cycle;
                let high = if changed { self.int_level[int] } else { !self.int_level[int] };
                !high
            } else {
                cycle > 0 && self.intf(int, cycle - 1)
            };
            if requested {
                vectors |= 1 << self.vectors.int[int];
            }
        }
        for group in 0..GROUPS {
            let set = self.pcicr & self.pcifr & 1 << group != 0;
            if set && self.pcint_raised[group].first < cycle {
                vectors |= 1 << self.vectors.pcint[group];
            }
        }
        vectors
    }

    /// The CPU has started the handler for `vector`, at `cx.cycle`, which
    /// clears its flag. As in Microchip's core, that includes raises while
    /// the CPU was on its way to the handler, but not one at the same edge:
    /// the flag stays set for that.
    pub fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) {
        let cycle = cx.cycle.max(self.done);
        self.catch_up(cycle, cx);
        let clear = |flags: &mut u8, bit: usize, raised: &mut Raised| {
            if raised.last < cycle {
                *flags &= !(1 << bit);
            } else {
                raised.first = raised.last;
            }
        };
        for int in (0..INTS).filter(|&int| self.vectors.int[int] == vector) {
            for record in 0..2 {
                clear(&mut self.records[int], record, &mut self.record_raised[int][record]);
            }
        }
        for group in (0..GROUPS).filter(|&group| self.vectors.pcint[group] == vector) {
            clear(&mut self.pcifr, group, &mut self.pcint_raised[group]);
        }
    }

    /// The pins that can change an interrupt request as the registers are:
    /// INTn while EIMSK enables it, and a pin of a group that PCICR enables
    /// while its bit in PCMSKx is set.
    fn enabled(&self) -> impl Iterator<Item = NetId> {
        let ints =
            (0..INTS).filter(|&int| self.eimsk & 1 << int != 0).map(|int| self.pins.int[int]);
        let pcints =
            (0..GROUPS).filter(|&group| self.pcicr & 1 << group != 0).flat_map(move |group| {
                let pins = self.pins.pcint[group].into_iter().enumerate();
                pins.filter_map(move |(bit, net)| net.filter(|_| self.pcmsk[group] & 1 << bit != 0))
            });
        ints.chain(pcints)
    }

    /// The next edge after `cycle` at which the logic has something to do.
    /// The logic must have run up to `cycle`.
    fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        let raise = self.pending.iter().map(|&(at, _)| at).min();
        // INTFn shows a new mode two edges after the write.
        let shown = Some(self.eicra_from + 2).filter(|&edge| edge > cycle);
        // A pin that changed after the synchroniser sampled it for this
        // edge needs a later edge, even when the change is one that leaves
        // the level low, such as a pin left floating.
        let sampled = sample_time(cx.clock, cycle);
        let behind = self
            .nets
            .iter()
            .any(|&net| cx.nets.history(net).last().is_some_and(|&(time, _)| time > sampled));
        let next = behind.then_some(cycle + 1);
        [raise, shown, next].into_iter().flatten().min()
    }
}

/// The external interrupts with their registers and vectors where a device
/// has them.
pub fn placed(pins: Pins, layout: Layout, vectors: Vectors) -> Async<Exint> {
    Async::new(Exint::placed(pins, layout, vectors), behaviour)
}

/// Catch up, and again whenever an interrupt request can change: when a
/// flag on its way is raised, when the synchroniser has a change still to
/// take in, after a write, and when a pin whose interrupt is enabled
/// changes.
///
/// The logic itself is in [`Exint::catch_up`], which the registers also run
/// before each access, as an access comes before this runs. So the other
/// pins need no wait: they set flags too, but those only show when a
/// register is read. Waiting for every pin was 11% of the Game of Life
/// benchmark's instructions.
async fn behaviour(cx: Cx<Exint>) {
    loop {
        // The pins that matter change only with a write, and a pin change
        // is followed by the edges that raise its flags. So the waits stay
        // in place until a write, and only one that is over is replaced,
        // which saves 3% of the Game of Life benchmark's instructions
        // over waiting for everything anew each time.
        let enabled = cx.regs(|exint| exint.enabled().collect::<Vec<_>>());
        let mut written = cx.written();
        let mut pins: Vec<_> = enabled.iter().map(|&net| cx.changed(net)).collect();
        loop {
            let wake = cx.access(|exint, bus| {
                let cycle = bus.cycle.max(exint.done);
                exint.catch_up(cycle, bus);
                exint.next_wake(cycle, bus)
            });
            let mut edge = wake.map(|cycle| cx.until(cycle));
            let waits = iter::once(&mut written).chain(&mut pins).chain(&mut edge);
            match first(waits).await.0 {
                0 => break,
                pin if pin <= enabled.len() => pins[pin - 1] = cx.changed(enabled[pin - 1]),
                _ => {}
            }
        }
    }
}

impl Registers for Exint {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(Exint::read(self, addr as u16, cx)))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Exint::write(self, addr as u16, value as u8, cx);
        Ok(())
    }

    fn write_bit(&mut self, addr: u32, bit: u8, value: bool, cx: &mut BusCx) -> Result<(), Fault> {
        Exint::write_bit(self, addr as u16, bit, value, cx);
        Ok(())
    }

    fn interrupts(&self, cycle: u64) -> u32 {
        Exint::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        let before = (self.records, self.pcifr);
        Exint::acknowledge(self, vector, cx);
        (self.records, self.pcifr) != before
    }
}

#[cfg(test)]
mod tests;
