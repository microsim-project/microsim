//! The universal serial interface, USI, of the ATtiny chips.
//!
//! DS40002269A chapter 14 gives it for the ATtiny24A, 44A and 84A, whose
//! sections are cited.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`]. USIDR shifts left, with DI or SDA going in at bit 0, and a
//! 4-bit counter counts the clocks. As the counter goes from 15 to 0 it sets
//! USIOIF, and USIBR takes USIDR. Table 14-2 has what clocks both:
//! - A write of 1 to USICLK, or a compare match A of Timer/Counter0, clocks
//!   both at once.
//! - An edge of USCK, or SCL, shifts if it is the one that USICS0 selects, and
//!   either edge counts. With USICLK set, writes of 1 to USITC count instead.
//!
//! USITC toggles the PORT bit of USCK, whatever DDRx says (section 14.5.1).
//!
//! The ATtiny261A, 461A and 861A have a second set of pins, which USIPOS of
//! USIPP selects (doc8197C section 13.5.5). The first set is the port's then,
//! and a USCK of another level is an edge of it. The ATtiny1634's is the
//! ATtiny24A's on other pins, which it shares with USART1 and the TWI (doc8303H
//! chapter 15), and so is the ATtiny43U's, which has OC1A and OC1B on the pins
//! of DI and DO (doc8048C chapter 14).
//!
//! The pins (tables 10-4 and 10-5, see [`crate::gpio`]):
//! - In three-wire mode DO drives the port value of its pin, over the compare
//!   output of a timer. DDRx decides whether the pin is an output. DI and USCK
//!   are the port's.
//! - In the two-wire modes SDA and SCL only pull low, where DDRx makes them
//!   outputs and their PORT bit or the USI is low. Section 14.5.1 has their
//!   pull-ups disabled in those modes, while tables 10-4 and 10-5 have nothing
//!   override them. The model follows the text.
//!
//! What goes out is bit 7 of USIDR, through a latch that is open before the
//! edge of USCK that samples DI, and always open with the other clocks (section
//! 14.5.3).
//!
//! In the two-wire modes the start detector sets USISIF as SDA falls with SCL
//! high, and SCL is held low from its next falling edge until the program
//! clears USISIF (figure 14-6). SDA rising with SCL high sets USIPF. With
//! USIWM0 set, USIOIF holds SCL low too. In the other modes any edge of USCK
//! sets USISIF (section 14.5.2).
//!
//! # Timing
//!
//! The datasheet does not say how long after an edge of a pin the USI follows.
//! In Microchip's simulator core for the ATtiny84A the pins go through the
//! synchroniser of PINx: a change that an IN reads in cycle n has shifted,
//! counted and set its flags for a read in cycle n too. DI is what the
//! synchroniser had with USCK. The latch, the holds of SCL and the collision
//! flag USIDC follow the pins at once. The model does as the core.
//!
//! The model differs from the core in these, and follows the datasheet where it
//! says anything:
//! - In the core USICLK reads as 1 once set with USICS1. Section 14.5.1: "The
//!   bit will be read as zero."
//! - In the core the clock that the counter has sets USISIF outside the
//!   two-wire modes, and not an edge of USCK as such.
//! - In the core selecting USCK as the clock while it is high counts once.
//! - In the core a read of USIBR clears USIOIF. Section 14.5.2: "The flag will
//!   only be cleared if a one is written to the USIOIF bit."
//! - In the core a clock in the cycle of a write of USICR goes by the bits
//!   written, and in the model by those before. The datasheet does not say.
//! - In the core an SBI or CBI on USISR loses a clock that comes while it runs.
//!   Note 3 of chapter 22: they "will only operation the specified bit".
// TODO: measure these on hardware.
//!
//! The detector delays SDA by 40 to 100 ns (section 14.3.5), so that what SCL
//! does just after an edge of SDA decides whether it is a start or a stop
//! condition. The model takes SCL as it is at the edge of SDA.
//!
//! # In the sleep modes other than idle
//!
//! clkI/O is stopped (section 7.1), and so are the shift register and the
//! counter. Once it runs again, USCK at another level than before is one edge,
//! and edges that came and went are lost, which is a finding if USCK is the
//! clock. It is none for a two-wire slave that waits for a start condition,
//! with USISIE set and USIOIE clear, as those clocks are of transfers between
//! others and it begins to count after the start. The start detector works
//! without a clock, and its interrupt wakes the chip (section 14.3.5). USISIE
//! keeps the digital inputs of SDA and SCL on (tables 10-4 and 10-5), which are
//! clamped to ground without it in the modes that stop the main clock.
//!
//! # Not modelled
//!
//! These fault: an edge of USCK outside the two-wire modes with USISIE set in
//! those sleep modes, as the datasheet has the interrupt wake the chip from all
//! modes, but the detector enabled only in the two-wire modes, and stopping the
//! clock (PRUSI) of a USI that is in a two-wire mode or has a clock selected
//! that is not the software's.
//!
//! So does a change of USIPOS in a two-wire mode, with USISIE set, or with USCK
//! as the clock. The datasheet does not say what the USI makes of the levels it
//! finds on the other pins.
//!
//! So does a read of USIBR where USITC has counted the last clock at once,
//! while the shift was still on its way through the pin. "The content of the
//! USI Data Register is loaded to the USI Buffer Register when the transfer has
//! been completed" (section 14.5.4) does not say which of the two completes it.
//! Microchip's core has USIBR take what one more shift would make of USIDR,
//! also where none follows.

use std::iter;
use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Change, Drive, DriverId, InputId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::device::Pin;
use crate::gpio::{self, sample_time};
use crate::layout::{Layout, ModelledRegister};
use crate::sleep::Mode;
use crate::timer::{changed_since, edge_seeing, edges_seen};
use crate::{didr, power, sleep};

#[cfg(test)]
mod tests;

// Data-space addresses, as on the ATtiny84A (section 14.5).
pub const USICR: u16 = 0x2D;
pub const USISR: u16 = 0x2E;
pub const USIDR: u16 = 0x2F;
pub const USIBR: u16 = 0x30;

/// Where doc8197C chapter 21 has it.
pub const USIPP: u16 = 0x31;

/// The register that selects the pins, where a device has two sets of them.
pub const USIPP_REGISTER: ModelledRegister =
    ModelledRegister { name: "USIPP", bytes: &[USIPP], reset: Some(0) };

/// The registers the model implements for every device.
pub const REGISTERS: [ModelledRegister; 4] = [
    ModelledRegister { name: "USICR", bytes: &[USICR], reset: Some(0) },
    ModelledRegister { name: "USISR", bytes: &[USISR], reset: Some(0) },
    ModelledRegister { name: "USIDR", bytes: &[USIDR], reset: Some(0) },
    ModelledRegister { name: "USIBR", bytes: &[USIBR], reset: Some(0) },
];

// USICR's bits, section 14.5.1.
pub const USISIE: u8 = 1 << 7;
pub const USIOIE: u8 = 1 << 6;
pub const USIWM1: u8 = 1 << 5;
pub const USIWM0: u8 = 1 << 4;
pub const USICS1: u8 = 1 << 3;
pub const USICS0: u8 = 1 << 2;
pub const USICLK: u8 = 1 << 1;
pub const USITC: u8 = 1;

// USISR's bits, section 14.5.2.
pub const USISIF: u8 = 1 << 7;
pub const USIOIF: u8 = 1 << 6;
pub const USIPF: u8 = 1 << 5;
pub const USIDC: u8 = 1 << 4;
const USICNT: u8 = 0b1111;

/// USIPP's bit, doc8197C section 13.5.5.
const USIPOS: u8 = 1;

/// What the USI reports itself as, in findings.
const BY: &str = "the USI";

/// From the edge whose synchroniser sample has a change of a pin to the edge
/// at which it shifts, counts and sets its flags.
const FOLLOWS_AFTER: u64 = 1;

/// From the write of USITC that toggles USCK to the edge at which that shifts.
const STROBE_FOLLOWS_AFTER: u64 = 2;

/// The vectors of the start condition and of the counter's overflow.
#[derive(Clone, Copy, Debug)]
pub struct Vectors {
    pub start: u32,
    pub overflow: u32,
}

/// The pins of a set, as the device has them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pins {
    /// DI, or SDA.
    pub data_in: Pin,
    pub data_out: Pin,
    /// USCK, or SCL.
    pub usck: Pin,
}

/// The USI's drivers on the nets that its pins follow, and the inputs that
/// read the pins.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// The port value of DO.
    pub data_out: DriverId,
    /// High in the two-wire modes.
    pub two_wire: DriverId,
    /// Low while the USI pulls SDA and SCL low.
    pub sda: DriverId,
    pub scl: DriverId,
    /// DI, or SDA.
    pub data_in: InputId,
    /// USCK, or SCL.
    pub usck: InputId,
    /// The net that changes at each compare match A of Timer/Counter0 while
    /// `counts_matches` is high.
    pub matches: NetId,
    pub counts_matches: DriverId,
    /// The address of PINx of USCK's port, and USCK's bit in it.
    pub port: u16,
    pub bit: u8,
}

/// A change of USCK on its way from the synchroniser.
#[derive(Clone, Copy, Debug)]
struct Edge {
    /// The edge of the chip's clock at which it comes.
    at: u64,
    rises: bool,
    /// DI as the synchroniser had it with USCK, and when.
    data: Level,
    sampled: Time,
}

/// The USI's registers and state.
#[derive(Clone, Debug)]
pub struct Regs {
    /// The pins that USIPOS selects.
    wires: Wires,
    /// The others, where there are two sets.
    others: Option<Wires>,
    usipos: bool,
    layout: Layout,
    vectors: Vectors,
    /// The level of the net of Timer/Counter0's matches as last seen.
    matched: Level,
    /// USICR, with USICLK only as it selects the counter's clock.
    usicr: u8,
    usidr: u8,
    /// USIBR, unless a shift came too late for anyone to know it.
    usibr: Option<u8>,
    /// The edge up to which a shift comes too late for USIBR.
    late_until: u64,
    count: u8,
    /// USISIF, USIOIF and USIPF as a read finds them.
    flags: u8,
    /// When USISIF and USIOIF rose.
    raised_at: [u64; 2],
    /// The first flip-flop of figure 14-6, which USISIF follows.
    started: bool,
    /// The second, which holds SCL low.
    held: bool,
    /// The flags on their way from the detector, each with its edge.
    pending: Vec<(u64, u8)>,
    /// What the output latch has.
    out: bool,
    /// The level of USCK that the synchroniser last had, once it had one.
    usck: Option<bool>,
    edges: Vec<Edge>,
    /// The edge up to which the logic on clkI/O has run.
    done: u64,
    /// The time up to which the detector has seen its pins.
    seen: Time,
    /// USCK and DI as it last saw them.
    levels: [Level; 2],
    /// The time of the last change of USCK while it is the clock.
    last_change: Option<Time>,
    /// The time at which clkI/O stopped, in a sleep mode that stops it.
    slept: Option<Time>,
    /// The sleep mode clamps the pins to ground.
    clamping: bool,
    /// PRUSI has stopped the USI's clock.
    stopped: bool,
    /// What the drivers of DO, the two-wire modes, SDA and SCL, and the one
    /// that selects Timer/Counter0's matches were last asked to do.
    driven: [Drive; 5],
}

pub type Usi = Async<Regs>;

/// The USI with its registers where `layout` has them, on `wires`, or with
/// USIPOS set on `others`.
pub fn placed(wires: Wires, others: Option<Wires>, layout: Layout, vectors: Vectors) -> Usi {
    let regs = Regs {
        wires,
        others,
        usipos: false,
        layout,
        vectors,
        matched: Level::Floating,
        usicr: 0,
        usidr: 0,
        usibr: Some(0),
        late_until: 0,
        count: 0,
        flags: 0,
        raised_at: [0; 2],
        started: false,
        held: false,
        pending: Vec::new(),
        out: false,
        usck: None,
        edges: Vec::new(),
        done: 0,
        seen: Time::ZERO,
        levels: [Level::Floating; 2],
        last_change: None,
        slept: None,
        clamping: false,
        stopped: false,
        driven: [Drive::HighZ; 5],
    };
    Async::new(regs, behaviour)
}

/// Catch up, and again whenever a register, a pin or an interrupt request can
/// change.
///
/// USCK is watched only while it is the clock, can request an interrupt or is
/// SCL. Otherwise it only sets USISIF, which [`Regs::catch_up`] sees to before
/// each access.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (wake, watched) = cx.access(|regs, bus| {
            let cycle = bus.cycle.max(regs.done);
            if let Err(fault) = regs.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            let wires = regs.wires;
            let [usck, data_in] =
                [wires.usck, wires.data_in].map(|input| bus.nets.input_net(input));
            let watched: [Option<NetId>; 3] = [
                regs.follows_usck().then_some(usck),
                regs.two_wire().then_some(data_in),
                regs.counts_matches().then_some(wires.matches),
            ];
            (regs.next_wake(cycle, bus), watched)
        });
        let waits = iter::once(cx.written())
            .chain(wake.map(|cycle| cx.until(cycle)))
            .chain(watched.into_iter().flatten().map(|net| cx.changed(net)));
        first(waits).await;
    }
}

impl Regs {
    fn two_wire(&self) -> bool {
        self.usicr & USIWM1 != 0
    }

    /// Whether USCK clocks the shift register.
    fn external(&self) -> bool {
        self.usicr & USICS1 != 0
    }

    /// Whether Timer/Counter0's compare match clocks the USI.
    fn counts_matches(&self) -> bool {
        self.usicr & (USICS1 | USICS0) == USICS0
    }

    /// Whether a change of USCK matters as it comes.
    fn follows_usck(&self) -> bool {
        self.external() || self.two_wire() || self.usicr & USISIE != 0
    }

    /// Whether the USI is a two-wire slave that waits for a start condition, to
    /// which SCL means nothing before.
    fn awaits_start(&self) -> bool {
        self.two_wire() && self.usicr & (USISIE | USIOIE) == USISIE
    }

    // ---- the shift register and the counter ----

    /// Shift USIDR, with DI at `level` as sampled at `time`. A floating DI or
    /// one at a level nobody knows goes in as 0, and is a finding.
    fn shift(&mut self, level: Level, time: Time, cx: &mut BusCx) {
        self.unclear_report(self.wires.data_in, level, time, cx);
        self.usidr = self.usidr << 1 | u8::from(level == Level::High);
    }

    /// Count a clock at `cycle`. Section 14.5.4: USIBR takes USIDR "when the
    /// transfer has been completed".
    fn count(&mut self, cycle: u64) {
        self.count = (self.count + 1) & USICNT;
        if self.count == 0 {
            self.usibr = Some(self.usidr);
            self.raise(USIOIF, cycle);
        }
    }

    /// Clock both at `cycle`, with DI as the synchroniser had it in the cycle
    /// before (section 14.5.1).
    fn clock(&mut self, cycle: u64, cx: &mut BusCx) {
        let time = sample_time(cx.clock, cycle.saturating_sub(1));
        self.shift(cx.nets.reading_at(self.wires.data_in, time), time, cx);
        self.count(cycle);
    }

    fn raise(&mut self, flag: u8, cycle: u64) {
        let index = match flag {
            USISIF => 0,
            USIOIF => 1,
            _ => {
                self.flags |= flag;
                return;
            }
        };
        if self.flags & flag == 0 {
            self.raised_at[index] = cycle;
        }
        self.flags |= flag;
    }

    /// Report `input` at `level` as a finding, if nobody knows it. As for PINx,
    /// a floating pin that nothing on the board is connected to is none.
    fn unclear_report(&self, input: InputId, level: Level, time: Time, cx: &mut BusCx) {
        let net = cx.nets.input_net(input);
        if level == Level::Floating && !cx.nets.is_shared(net) {
            return;
        }
        if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
            cx.report(finding);
        }
    }

    // ---- time ----

    /// Run everything up to the edge `to`, and the detector up to now, and
    /// drive the pins.
    fn catch_up(&mut self, to: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.stopped {
            return Ok(());
        }
        if self.slept.is_none() {
            self.usck_follow(to, cx);
            self.edges_take(to, cx);
        }
        if self.counts_matches() {
            let level = cx.nets.level(self.wires.matches);
            if std::mem::replace(&mut self.matched, level) != level
                && matches!(level, Level::High | Level::Low)
                && self.slept.is_none()
            {
                self.clock(to, cx);
            }
        }
        self.done = self.done.max(to);
        self.detect(cx)?;
        let mut pending = std::mem::take(&mut self.pending);
        pending.retain(|&(at, flag)| {
            if at <= to {
                self.raise(flag, at);
            }
            at > to
        });
        self.pending = pending;
        self.drive(cx);
        Ok(())
    }

    /// Take the changes of USCK that the synchroniser has up to the edge `to`.
    fn usck_follow(&mut self, to: u64, cx: &mut BusCx) {
        let input = self.wires.usck;
        let since = if self.usck.is_none() { to } else { self.done };
        let first = self.usck.is_none().then_some(to);
        for edge in first.into_iter().chain(edges_seen(cx, input, since, to)) {
            let time = sample_time(cx.clock, edge);
            let level = cx.nets.reading_at(input, time);
            if self.external() {
                self.unclear_report(input, level, time, cx);
            }
            let high = level == Level::High;
            if self.usck.replace(high).is_some_and(|before| before != high) {
                let data = cx.nets.reading_at(self.wires.data_in, time);
                let at = edge + FOLLOWS_AFTER;
                self.edges.push(Edge { at, rises: high, data, sampled: time });
            }
        }
    }

    /// Do what the changes of USCK do that are due by the edge `to`.
    fn edges_take(&mut self, to: u64, cx: &mut BusCx) {
        let mut edges = std::mem::take(&mut self.edges);
        edges.retain(|&Edge { at, rises, data, sampled }| {
            if at > to {
                return true;
            }
            if self.external() {
                if rises == (self.usicr & USICS0 == 0) {
                    self.shift(data, sampled, cx);
                    if at <= self.late_until {
                        self.usibr = None;
                    }
                }
                if self.usicr & USICLK == 0 {
                    self.count(at);
                }
            }
            if !self.two_wire() {
                self.started = true;
                self.raise(USISIF, at);
            }
            false
        });
        self.edges = edges;
    }

    /// Let the detector see what SDA and SCL have done up to now. It has no
    /// clock. Its flags show as the synchroniser would have the change.
    fn detect(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let since = std::mem::replace(&mut self.seen, now);
        let Wires { usck, data_in, .. } = self.wires;
        if !self.follows_usck() || self.clamping && self.usicr & USISIE == 0 {
            self.levels = [usck, data_in].map(|input| cx.nets.reading_at(input, now));
            return Ok(());
        }
        // A pin can change at the time that the detector last looked at.
        let window = (Bound::Included(since), Bound::Included(now));
        let mut changes = Vec::new();
        for (input, seen) in [usck, data_in].into_iter().zip(&mut self.levels) {
            for Change { time, to, .. } in cx.nets.reading_changes_in(input, window) {
                let from = std::mem::replace(seen, to);
                if from != to {
                    changes.push((time, input, from, to));
                }
            }
        }
        changes.sort_by_key(|&(time, ..)| time);
        for (time, input, from, to) in changes {
            if input == usck {
                self.usck_changed(time, cx)?;
            }
            if !self.two_wire() {
                continue;
            }
            let shows = edge_seeing(cx.clock, time) + FOLLOWS_AFTER;
            let scl = cx.nets.reading_at(usck, time);
            match (from, to) {
                (_, Level::Low) if input == usck => self.held |= self.started,
                (Level::High, Level::Low) if input == data_in && scl == Level::High => {
                    self.started = true;
                    self.pending.push((shows, USISIF));
                }
                (Level::Low, Level::High) if input == data_in && scl == Level::High => {
                    self.pending.push((shows, USIPF));
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// USCK has changed at `time`, which a clock that is too fast and a sleep
    /// mode make more of than the synchroniser can.
    fn usck_changed(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.slept.is_some() {
            if !self.two_wire() && self.usicr & USISIE != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "an edge of USCK outside the two-wire modes with USISIE set, in a sleep \
                           mode that stops clkI/O",
                });
            }
        } else if self.external() {
            let cycle = cx.clock.time_of_edge(cx.cycle + 1) - cx.clock.time_of_edge(cx.cycle);
            let last = self.last_change.replace(time);
            // Section 14.3.6: "Maximum frequency for SCL and SCK is fCK / 2".
            if last.is_some_and(|last| time - last < cycle) {
                let net = cx.nets.input_net(self.wires.usck);
                cx.report(Finding::clock_frequency(net, time, BY));
            }
        }
        Ok(())
    }

    /// The next edge after `cycle` at which the logic has something to do. It
    /// must have run up to `cycle`.
    fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        if self.stopped {
            return None;
        }
        let runs = self.slept.is_none();
        let edges = self.edges.iter().filter(|_| runs).map(|edge| edge.at);
        let flags = self.pending.iter().map(|&(at, _)| at);
        let behind = runs && self.follows_usck() && changed_since(cx, self.wires.usck, cycle);
        let due = edges.chain(flags).chain(behind.then_some(cycle + 1));
        due.min()
    }

    // ---- pins ----

    /// Drive the pins as the registers have them, and tell Timer/Counter0
    /// whether its matches are wanted.
    ///
    /// Section 14.5.3: the latch "is open (transparent) during the first half
    /// of a serial clock cycle when an external clock source is selected
    /// (USICS1 =
    /// 1) and constantly open when an internal clock source is used".
    fn drive(&mut self, cx: &mut BusCx) {
        let usck = cx.nets.reading_at(self.wires.usck, cx.time()) == Level::High;
        if !self.external() || usck == (self.usicr & USICS0 != 0) {
            self.out = self.usidr & 1 << 7 != 0;
        }
        let level = |high: bool| if high { Drive::High } else { Drive::Low };
        let three_wire = self.usicr & (USIWM1 | USIWM0) == USIWM0;
        let overflowed = self.usicr & USIWM0 != 0 && self.flags & USIOIF != 0;
        let drives = [
            (self.wires.data_out, if three_wire { level(self.out) } else { Drive::HighZ }),
            (self.wires.two_wire, level(self.two_wire())),
            (self.wires.sda, level(self.out)),
            (self.wires.scl, level(!(self.held || overflowed))),
            (self.wires.counts_matches, level(self.counts_matches())),
        ];
        for ((driver, drive), driven) in drives.into_iter().zip(&mut self.driven) {
            if *driven != drive {
                *driven = drive;
                cx.drive(driver, drive);
            }
        }
    }

    // ---- registers ----

    /// Section 14.5.1. A strobe finds the bits as written with it.
    fn usicr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let before = self.usicr;
        self.usicr = value & !(USICLK | USITC);
        if self.external() {
            self.usicr |= value & USICLK;
        }
        if self.counts_matches() && before & (USICS1 | USICS0) != USICS0 {
            self.matched = cx.nets.level(self.wires.matches);
        }
        if self.external() && before & USICS1 == 0 {
            self.last_change = None;
            let level = cx.nets.reading_at(self.wires.usck, cx.time());
            self.unclear_report(self.wires.usck, level, cx.time(), cx);
        }
        let strobes = value & USICLK != 0;
        if self.external() && strobes && value & USITC != 0 {
            self.count(cx.cycle);
            if self.count == 0 {
                self.late_until = cx.cycle + STROBE_FOLLOWS_AFTER;
            }
        } else if self.usicr & (USICS1 | USICS0) == 0 && strobes {
            self.clock(cx.cycle, cx);
        }
        if value & USITC != 0 {
            cx.peripheral_signal(self.wires.port.into(), gpio::toggle(1 << self.wires.bit));
        }
        let kept = if value & USISIE != 0 {
            vec![self.wires.usck, self.wires.data_in]
        } else {
            Vec::new()
        };
        didr::usi_enabled(kept, cx)
    }

    /// Select the pins, doc8197C section 13.5.5.
    fn usipp_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let usipos = value & USIPOS != 0;
        let Some(others) = self.others.filter(|_| usipos != self.usipos) else { return Ok(()) };
        if self.follows_usck() {
            return Err(PeripheralFault::Undefined {
                what: "a change of USIPOS (USIPP) in a two-wire mode, with USISIE set or with \
                       USCK as the clock",
            });
        }
        cx.drive(self.wires.data_out, Drive::HighZ);
        cx.drive(self.wires.two_wire, Drive::Low);
        self.driven = [Drive::HighZ; 5];
        self.others = Some(std::mem::replace(&mut self.wires, others));
        self.usipos = usipos;
        // The synchroniser finds the new USCK at the next edge.
        let edge = cx.cycle + 1;
        let time = sample_time(cx.clock, edge);
        let high = cx.nets.reading_at(self.wires.usck, time) == Level::High;
        if self.usck.replace(high).is_some_and(|before| before != high) {
            let data = cx.nets.reading_at(self.wires.data_in, time);
            self.edges.push(Edge { at: edge + FOLLOWS_AFTER, rises: high, data, sampled: time });
        }
        Ok(())
    }

    /// Clear the flags whose bits `value` has set. Section 14.5.2: clearing
    /// USISIF releases SCL.
    fn flags_clear(&mut self, value: u8) {
        self.flags &= !(value & (USISIF | USIOIF | USIPF));
        self.pending.retain(|&(_, flag)| value & flag == 0);
        if value & USISIF != 0 {
            self.started = false;
            self.held = false;
        }
    }

    /// USIBR. See the module's "Not modelled".
    fn usibr_read(&self, cx: &BusCx) -> Result<u8, PeripheralFault> {
        let late = cx.cycle <= self.late_until
            && (!self.edges.is_empty() || changed_since(cx, self.wires.usck, self.done));
        self.usibr.filter(|_| !late).ok_or(PeripheralFault::Undefined {
            what: "reading USIBR after USITC counted the last clock before its edge of USCK had \
                   shifted USIDR (USICR USICLK)",
        })
    }

    /// USISR. USIDC "is only valid when two-wire mode is used" (section
    /// 14.5.2).
    fn usisr(&self, cx: &BusCx) -> u8 {
        let pin = cx.nets.reading_at(self.wires.data_in, cx.time()) == Level::High;
        let collides = self.two_wire() && pin != (self.usidr & 1 << 7 != 0);
        self.flags | if collides { USIDC } else { 0 } | self.count
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.catch_up(cx.cycle.max(self.done), cx)?;
        let value = match self.layout.model(addr as u16) {
            USICR => self.usicr & !USICLK,
            USISR => self.usisr(cx),
            USIDR => self.usidr,
            USIBR => self.usibr_read(cx)?,
            USIPP => u8::from(self.usipos),
            _ => unreachable!("not a USI register: {addr:#x}"),
        };
        Ok(u32::from(value))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.catch_up(cx.cycle.max(self.done), cx)?;
        let value = value as u8;
        match self.layout.model(addr as u16) {
            USICR => self.usicr_write(value, cx)?,
            USISR => {
                self.flags_clear(value);
                self.count = value & USICNT;
            }
            // Section 14.5.3: "If a serial clock occurs at the same cycle the
            // register is written, the register will contain the value written
            // and no shift is performed."
            USIDR => self.usidr = value,
            USIBR => {}
            USIPP => self.usipp_write(value, cx)?,
            _ => unreachable!("not a USI register: {addr:#x}"),
        }
        self.drive(cx);
        Ok(())
    }

    /// SBI or CBI, which "will only operation the specified bit" (note 3 of
    /// chapter 22).
    fn bit_write(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle.max(self.done), cx)?;
        let mask = 1 << bit;
        let with = |old: u8| if value { old | mask } else { old & !mask };
        match self.layout.model(addr as u16) {
            USICR => self.usicr_write(with(self.usicr), cx)?,
            USISR if mask & USICNT != 0 => self.count = with(self.count),
            USISR if value => self.flags_clear(mask),
            USIDR => self.usidr = with(self.usidr),
            USIPP => self.usipp_write(with(u8::from(self.usipos)), cx)?,
            _ => {}
        }
        self.drive(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// Section 14.5.2: only writing 1 to them clears the flags, not entering
    /// their handlers.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = [
            (USISIE, USISIF, self.raised_at[0], self.vectors.start),
            (USIOIE, USIOIF, self.raised_at[1], self.vectors.overflow),
        ];
        requests
            .into_iter()
            .filter(|&(enable, flag, raised_at, _)| {
                self.usicr & enable != 0 && self.flags & flag != 0 && raised_at < cycle
            })
            .fold(0, |lines, (.., vector)| lines | 1 << vector)
    }

    /// See the module's "In the sleep modes other than idle".
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let cycle = cx.cycle.max(self.done);
        self.catch_up(cycle, cx)?;
        if let Some(slept) = self.slept.take() {
            let window = (Bound::Excluded(slept), Bound::Included(cx.time()));
            let lost = cx.nets.reading_changes_in(self.wires.usck, window).nth(1);
            let counted = self.external() && !self.awaits_start();
            if let Some(lost) = lost.map(|change| change.time).filter(|_| counted) {
                cx.report(Finding::clock_stopped(lost, "the USI, which USCK clocks"));
            }
            let time = sample_time(cx.clock, cycle);
            let high = cx.nets.reading_at(self.wires.usck, time) == Level::High;
            if self.usck.replace(high).is_some_and(|before| before != high) {
                let data = cx.nets.reading_at(self.wires.data_in, time);
                let at = cycle + FOLLOWS_AFTER;
                self.edges.push(Edge { at, rises: high, data, sampled: time });
            }
        }
        if sleep::stops_io(mode) {
            self.slept = Some(cx.time());
        }
        self.clamping = mode.and_then(Mode::of).is_some_and(Mode::stops_main_clock);
        Ok(true)
    }

    /// PRUSI stops the USI's clock and starts it again. See `power.rs`.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == power::STOP {
            self.catch_up(cx.cycle.max(self.done), cx)?;
            if self.two_wire() || self.external() || self.counts_matches() {
                return Err(PeripheralFault::Unmodelled {
                    what: "stopping the clock of a USI in a two-wire mode or with a clock selected \
                           that is not the software's (PRR PRUSI, USICR USIWM1, USICS1:0)",
                });
            }
            self.stopped = true;
        } else {
            // What USCK did meanwhile is not an edge.
            self.stopped = false;
            self.usck = None;
            self.edges.clear();
            self.done = cx.cycle.max(self.done);
            self.seen = cx.time();
        }
        Ok(())
    }
}
