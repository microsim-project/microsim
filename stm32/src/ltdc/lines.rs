//! What the LTDC drives, and when it reaches the ports.
//!
//! The lines change with an edge of LCD_CLK, and are valid a while later. In
//! between they are at a level nobody knows, so that a panel that samples there
//! finds that out. There may be tens of millions of pixels in a second, so one
//! task has all the lines: the LTDC leaves their levels in [`Shared`] and
//! changes one net inside the chip, which wakes the task.

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{TaskCx, Time, first};

use super::Regs;
use crate::{Context, Direction};

const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The data lines, in the order of the bits of an RGB888 pixel, and the others.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("B0", Direction::Out),
    ("B1", Direction::Out),
    ("B2", Direction::Out),
    ("B3", Direction::Out),
    ("B4", Direction::Out),
    ("B5", Direction::Out),
    ("B6", Direction::Out),
    ("B7", Direction::Out),
    ("G0", Direction::Out),
    ("G1", Direction::Out),
    ("G2", Direction::Out),
    ("G3", Direction::Out),
    ("G4", Direction::Out),
    ("G5", Direction::Out),
    ("G6", Direction::Out),
    ("G7", Direction::Out),
    ("R0", Direction::Out),
    ("R1", Direction::Out),
    ("R2", Direction::Out),
    ("R3", Direction::Out),
    ("R4", Direction::Out),
    ("R5", Direction::Out),
    ("R6", Direction::Out),
    ("R7", Direction::Out),
    ("HSYNC", Direction::Out),
    ("VSYNC", Direction::Out),
    ("DE", Direction::Out),
    ("CLK", Direction::Out),
];
const DATA: u32 = 0x00FF_FFFF;
const HSYNC: u32 = 1 << 24;
const VSYNC: u32 = 1 << 25;
const DE: u32 = 1 << 26;
const SYNC: u32 = HSYNC | VSYNC | DE;
const COUNT: usize = 27;

/// The levels of all lines but LCD_CLK: a bit for each that is high, and one
/// for each whose level is known.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Levels {
    high: u32,
    known: u32,
}

impl Levels {
    /// The levels of the synchronisation, and those of the data if they are
    /// known.
    pub fn new([hsync, vsync, de]: [bool; 3], colour: Option<u32>) -> Levels {
        let sync = [(hsync, HSYNC), (vsync, VSYNC), (de, DE)];
        let sync = sync.into_iter().filter(|line| line.0).fold(0, |bits, line| bits | line.1);
        Levels {
            high: sync | colour.unwrap_or(0) & DATA,
            known: SYNC | if colour.is_some() { DATA } else { 0 },
        }
    }

    /// The lines on which `self` and `other` differ.
    fn changes(self, other: Levels) -> u32 {
        (self.high ^ other.high) | (self.known ^ other.known)
    }

    fn drive(self, line: usize) -> Drive {
        match (self.known >> line & 1 != 0, self.high >> line & 1 != 0) {
            (false, _) => Drive::Unknown,
            (true, false) => Drive::Low,
            (true, true) => Drive::High,
        }
    }
}

/// What the LTDC tells the task: the levels, and how long the data take to be
/// valid, in picoseconds.
#[derive(Clone, Debug, Default)]
struct Shared(Arc<[AtomicU64; 2]>);

impl Shared {
    fn levels_set(&self, Levels { high, known }: Levels) {
        self.0[0].store(u64::from(known) << 32 | u64::from(high), Ordering::Relaxed);
    }

    fn levels(&self) -> Levels {
        let both = self.0[0].load(Ordering::Relaxed);
        Levels { high: both as u32, known: (both >> 32) as u32 }
    }
}

/// The lines, for the LTDC.
#[derive(Clone, Debug)]
pub(super) struct Lines {
    pub clock: DriverId,
    pub clock_net: NetId,
    strobe: DriverId,
    shared: Shared,
}

impl Lines {
    pub fn add(name: &str, cx: &mut Context) -> Lines {
        let nets = SIGNALS.iter().map(|(line, _)| cx.signal(&format!("{name}_{line}")));
        let nets: Vec<NetId> = nets.collect();
        let clock_net = nets[COUNT];
        let drivers: Vec<_> = nets.iter().map(|&net| cx.sim.driver_add(net, INTERNAL)).collect();
        let strobe_net = cx.sim.net_add(format!("{name} changes its lines"));
        let strobe = cx.sim.driver_add(strobe_net, INTERNAL);
        let now = cx.sim.now();
        cx.sim.nets_mut().drive(strobe, Drive::Low, now);
        let shared = Shared::default();
        let clock = drivers[COUNT];
        let task_shared = shared.clone();
        cx.sim.spawn(move |cx| pass_on(cx, strobe_net, drivers, task_shared));
        Lines { clock, clock_net, strobe, shared }
    }

    /// Set how long the data take to be valid from now on.
    pub fn delay_set(&self, valid: Time) {
        self.shared.0[1].store(valid.as_ps(), Ordering::Relaxed);
    }
}

/// The lines as they were driven last.
pub(super) struct Driven {
    lines: Lines,
    levels: Option<Levels>,
    strobe: bool,
}

impl Driven {
    /// After a reset, which puts the strobe back.
    pub fn new(lines: Lines) -> Driven {
        Driven { lines, levels: None, strobe: false }
    }

    /// Have the lines at `levels` from this edge on.
    pub fn set(&mut self, levels: Levels, cx: &Cx<Regs>) {
        if self.levels.replace(levels) == Some(levels) {
            return;
        }
        self.lines.shared.levels_set(levels);
        self.strobe = !self.strobe;
        cx.drive(self.lines.strobe, if self.strobe { Drive::High } else { Drive::Low });
    }
}

/// DS13543 rev 3 and DS13633 rev 3, table 117: th(DATA), th(HSYNC) and
/// tv(HSYNC), which VSYNC and DE have too.
const DATA_HOLD: Time = Time::from_ps(500);
const SYNC_HOLD: Time = Time::from_ps(1_500);
const SYNC_VALID: Time = Time::from_ps(3_000);

/// Drive the lines as the LTDC has changed them.
async fn pass_on(cx: TaskCx, strobe: NetId, drivers: Vec<DriverId>, shared: Shared) {
    let mut last = Levels { high: 0, known: 0 };
    // What comes when, and what the lines are at from then on, or `None` for a
    // level nobody knows.
    let mut events: Vec<(Time, u32, Option<Levels>)> = Vec::new();
    let mut changed = cx.changed(strobe);
    loop {
        match events.iter().map(|event| event.0).min() {
            Some(time) => {
                first([&mut changed, &mut cx.until(time)]).await;
            }
            None => (&mut changed).await,
        }
        changed = cx.changed(strobe);
        let now = cx.now();
        let levels = shared.levels();
        let changes = levels.changes(last);
        if changes != 0 {
            last = levels;
            let data_valid = Time::from_ps(shared.0[1].load(Ordering::Relaxed));
            for (lines, hold, valid) in
                [(DATA, DATA_HOLD, data_valid), (SYNC, SYNC_HOLD, SYNC_VALID)]
            {
                let lines = lines & changes;
                if lines != 0 {
                    events.push((now + hold, lines, None));
                    events.push((now + valid, lines, Some(levels)));
                }
            }
        }
        events.retain(|&(time, lines, levels)| {
            if time > now {
                return true;
            }
            let mut left = lines;
            while left != 0 {
                let line = left.trailing_zeros() as usize;
                left &= left - 1;
                let drive = levels.map_or(Drive::Unknown, |levels| levels.drive(line));
                cx.drive(drivers[line], drive);
            }
            false
        });
    }
}
