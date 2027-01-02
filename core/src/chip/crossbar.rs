//! A crossbar between the bus masters of a chip and the ports that its
//! memories and peripherals are on, and how long the masters wait for each
//! other there.
//!
//! Each port serves one access at a time, and each bus master has one under way
//! at a time. An access is in two phases, as on an AHB-Lite bus: its address in
//! one cycle, and its data in the next, or later with wait states. The address
//! of the next access goes with the last cycle of the data of the one before.
//! So a master that does not wait makes an access a cycle.
//!
//! Masters that ask for the same port get it in turns: see [`Crossbar`]. What a
//! chip has of its own is in a [`Ports`].
//!
//! This is about time only. What an access reads and writes is the chip's part,
//! and that of its cores and peripherals.
//!
//! # The cores
//!
//! A core executes an instruction at a time. It notes what the instruction
//! accesses and how long it takes with nobody in its way, with
//! [`Crossbar::note_start`] and what follows, and the crossbar says when the
//! next one can start. It makes the core's fetches by itself, as a Cortex-M0+
//! does on an RP2040 B1: a word as soon as no more than one halfword is left
//! that no instruction has started with, once the core's own bus is free,
//! unless that halfword is a B, BX, BLX or POP into PC, or the instruction a BL
//! or such a POP. The fetch at a branch's target starts two cycles before the
//! instruction there.
//!
//! A core that waits for long, such as for a flash chip, is not on the crossbar
//! until it carries on.
//!
//! Following every cycle takes time, so the crossbar does only while it
//! matters: when two masters are at work, or something counts accesses.

use std::cell::Cell;

/// The bus masters: two cores, and the read and the write port of a DMA
/// controller, which make their accesses independently.
pub const MASTERS: usize = 4;
/// The master that is a DMA controller's read port. The cores are those before.
pub const DMA_READ: usize = 2;
/// The master that is a DMA controller's write port.
pub const DMA_WRITE: usize = 3;
/// The order in which the masters get their turns at a port.
const TURNS: [usize; MASTERS] = [DMA_WRITE, DMA_READ, 0, 1];
/// The most ports that a crossbar has.
pub const PORTS: usize = 16;

const CORES: usize = super::CORES;

/// What a chip's crossbar leads to.
#[derive(Clone, Copy, Debug)]
pub struct Ports {
    /// The port that an address is on, below [`PORTS`]: none if no other master
    /// can be in the way there.
    pub of: fn(addr: u32) -> Option<usize>,
    /// The wait states of an access to an address, and whether it is a write.
    pub waits: fn(addr: u32, write: bool) -> u32,
    /// The wait states more of a read that goes out with the data of a write on
    /// the same port, as of a memory that cannot do both at a time.
    pub read_after_write: fn(port: usize) -> u32,
}

/// Accesses to words that follow each other.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Run {
    pub addr: u32,
    pub count: u32,
    pub write: bool,
}

/// An instruction, as the core that executes it sees it.
#[derive(Clone, Copy, Debug, Default)]
struct Note {
    /// The cycle it started in.
    start: u64,
    /// Its address.
    at: u32,
    /// Its accesses, one after the other from its first cycle.
    runs: [Option<Run>; 2],
    /// Once it is over: the cycles it took without waiting for other masters.
    cycles: Option<u32>,
    /// It branched to this address.
    target: Option<u32>,
    /// The halfwords it has: one, unless it is over and had two.
    halves: u8,
    /// The core has fetched the next one with it, and that is a B.
    before_branch: bool,
    /// What of this the crossbar has yet to take.
    news: News,
}

/// What a core has noted since the crossbar last took it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
enum News {
    #[default]
    Nothing,
    /// More about its instruction.
    More,
    /// An instruction that has started.
    Started,
}

/// An access that waits for its port.
#[derive(Clone, Copy, Debug)]
struct Asked {
    port: usize,
    at: u64,
    waits: u32,
    write: bool,
}

/// The side of one bus master.
#[derive(Clone, Copy, Debug, Default)]
struct Upstream {
    asked: Option<Asked>,
    /// The last cycle of the data of its latest access that got its port.
    done: u64,
}

impl Upstream {
    /// Whether the address of an access can go out in `cycle`.
    fn is_free(&self, cycle: u64) -> bool {
        self.asked.is_none() && self.done <= cycle
    }
}

/// The side of one port.
#[derive(Clone, Copy, Debug, Default)]
struct Port {
    /// The masters that ask for it, a bit for each.
    asking: u8,
    /// The master it served last.
    last: usize,
    /// The last cycle of the data of its latest access, and whether that was a
    /// write.
    busy: u64,
    wrote: bool,
    /// The master that is next, chosen while the port is busy.
    next: Option<usize>,
    accesses: u64,
    contested: u64,
}

/// A fetch under way.
#[derive(Clone, Copy, Debug)]
struct Fetch {
    halves: u8,
}

/// What a core does on its bus.
#[derive(Clone, Copy, Debug, Default)]
struct Pipeline {
    /// The core executes: it has made a note since it last was silent.
    live: bool,
    /// The halfwords that it has fetched and no instruction has started with.
    have: u8,
    fetch: Option<Fetch>,
    /// The address of the next word to fetch.
    word: u32,
    /// The instruction in progress, or the last.
    note: Note,
    begun: bool,
    /// How many accesses of each run have gone out.
    out: [u32; 2],
    /// The latest two data accesses that got their port: the address, and the
    /// last cycle of the data.
    data: [(u32, u64); 2],
    /// The address of the data access that waits for its port.
    data_asked: Option<u32>,
    /// The fetch at the target of the branch has gone out.
    refilled: bool,
}

/// When something happens on a core's bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum When {
    At(u64),
    /// It is not known yet, as the core waits.
    NotBefore(u64),
}

impl When {
    pub(super) fn cycle(self) -> u64 {
        let (When::At(cycle) | When::NotBefore(cycle)) = self;
        cycle
    }
}

/// The crossbar of a chip. See the [module](self).
///
/// A port that several masters ask for goes to one of high priority first. Of
/// those alike, it goes to the next after the one it served last, in the order
/// DMA write, DMA read, core 0, core 1. A port with wait states chooses as soon
/// as somebody asks while it is busy, and keeps to that, as AHB-Lite has an
/// address stay until the access before it is over.
///
/// That is how an RP2040 B1 does it.
#[derive(Debug)]
pub struct Crossbar {
    ports: Ports,
    port: [Port; PORTS],
    master: [Upstream; MASTERS],
    core: [Pipeline; CORES],
    high: [bool; MASTERS],
    /// What the cores noted last.
    notes: [Cell<Note>; CORES],
    /// Every cycle before this one is worked out, while `follows`.
    time: u64,
    /// It works out every cycle.
    follows: bool,
    /// Somebody counts accesses.
    counting: bool,
    /// The DMA controller has transfers on their way.
    dma: bool,
}

impl Crossbar {
    pub fn new(ports: Ports) -> Crossbar {
        Crossbar {
            ports,
            port: Default::default(),
            master: Default::default(),
            core: Default::default(),
            high: [false; MASTERS],
            notes: Default::default(),
            time: 0,
            follows: false,
            counting: false,
            dma: false,
        }
    }

    /// Nobody asks for anything, and no master has high priority.
    pub(super) fn reset(&mut self) {
        *self = Crossbar::new(self.ports);
    }

    /// Give each master high priority or not.
    pub fn priorities_set(&mut self, high: [bool; MASTERS]) {
        self.high = high;
    }

    /// Count the accesses to every port from now on, or no longer.
    pub fn counting_set(&mut self, counting: bool) {
        self.counting = counting;
        self.follow();
    }

    /// The accesses that `port` has served while they were counted, and how
    /// many of those had to wait for another master.
    pub fn counted(&self, port: usize) -> (u64, u64) {
        (self.port[port].accesses, self.port[port].contested)
    }

    /// Say that the DMA controller has transfers on their way, or none.
    /// What it still asked for is forgotten.
    pub fn dma_busy_set(&mut self, busy: bool) {
        if std::mem::replace(&mut self.dma, busy) == busy {
            return;
        }
        for master in [DMA_READ, DMA_WRITE] {
            self.forget(master);
        }
        self.follow();
    }

    /// Whether the time at which any core fetches matters, so that not even a
    /// loop which changes nothing may be skipped: the DMA is on the bus, or
    /// something counts.
    pub(super) fn concerns(&self) -> bool {
        self.dma || self.counting
    }

    /// Whether `core` is on the bus.
    pub(super) fn is_live(&self, core: usize) -> bool {
        self.core[core].live
    }

    /// Have the master `master`, one of the DMA controller's, ask in the cycle
    /// `at` for the port of `addr`, or in the last cycle of its access before.
    /// If that still waits for its port, it is dropped.
    pub fn ask(&mut self, master: usize, addr: u32, write: bool, at: u64) {
        debug_assert!(self.dma && master >= CORES, "a DMA controller that is at work asks");
        self.forget(master);
        let at = at.max(self.master[master].done);
        let asks = self.master.iter().any(|master| master.asked.is_some());
        if !asks && !self.core.iter().any(|core| core.live) {
            // Nothing happened before.
            self.time = self.time.max(at);
        }
        self.ask_for(master, addr, write, at.max(self.time));
    }

    /// The last cycle of the data of the latest access of `master`, unless that
    /// waits for its port. What happened before `cycle` is taken into account.
    pub fn done(&mut self, master: usize, cycle: u64) -> Option<u64> {
        self.advance(cycle);
        let upstream = &self.master[master];
        upstream.asked.is_none().then_some(upstream.done)
    }

    fn ask_for(&mut self, master: usize, addr: u32, write: bool, at: u64) {
        let waits = (self.ports.waits)(addr, write);
        match (self.ports.of)(addr) {
            Some(port) => {
                self.master[master].asked = Some(Asked { port, at, waits, write });
                self.port[port].asking |= 1 << master;
            }
            None => self.master[master].done = at + 1 + u64::from(waits),
        }
    }

    /// `core` starts with an instruction at `at` in the cycle `start`, or takes
    /// an exception before it.
    pub fn note_start(&self, core: usize, start: u64, at: u32) {
        self.notes[core].set(Note { start, at, halves: 1, news: News::Started, ..Note::default() });
    }

    /// The instruction that `core` has started makes these accesses, after
    /// those it has noted.
    pub fn note_run(&self, core: usize, run: Run) {
        let mut note = self.notes[core].get();
        if let Some(free) = note.runs.iter_mut().find(|noted| noted.is_none()) {
            *free = Some(run);
        }
        note.news = note.news.max(News::More);
        self.notes[core].set(note);
    }

    /// The instruction that `core` has started is over. It took `cycles` but
    /// for what it waited, has `halves` halfwords, and branched to `target`, if
    /// it did.
    pub fn note_end(&self, core: usize, cycles: u32, halves: u8, target: Option<u32>) {
        let note = self.notes[core].get();
        let news = note.news.max(News::More);
        let cycles = Some(cycles);
        self.notes[core].set(Note { cycles, halves, target, news, ..note });
    }

    /// The instruction after the one that `core` notes is a B, BX, BLX or POP
    /// into PC in the same word, which the core has fetched already. It fetches
    /// nothing after it then.
    pub fn note_branch_next(&self, core: usize) {
        let note = self.notes[core].get();
        self.notes[core].set(Note { before_branch: true, ..note });
    }

    /// The core did nothing after all: it sleeps.
    pub fn note_drop(&self, core: usize) {
        self.notes[core].set(Note::default());
    }

    /// Take what `core` has noted of its instruction.
    pub(super) fn notes_take(&mut self, core: usize) {
        let note = self.notes[core].get();
        if note.news == News::Nothing {
            return;
        }
        let new = note.news == News::Started;
        self.notes[core].set(Note { news: News::Nothing, ..note });
        if !new && !self.core[core].live {
            // It has waited for long, and is back with the next instruction.
            // What this one did went unseen.
            let runs = note.runs.into_iter().zip(self.core[core].out);
            for (run, out) in runs.filter_map(|(run, out)| Some((run?, out))) {
                if let Some(port) = (self.ports.of)(run.addr).filter(|_| self.counting) {
                    self.port[port].accesses += u64::from(run.count.saturating_sub(out));
                }
            }
            return;
        }
        if !self.follows {
            let was = std::mem::replace(&mut self.core[core].live, true);
            // Who was last on a port matters to who is next.
            for run in note.runs.into_iter().flatten() {
                if let Some(port) = (self.ports.of)(run.addr) {
                    self.port[port].last = core;
                }
            }
            if !was {
                self.follow();
            }
            return;
        }
        if new {
            if !self.core[core].live {
                self.start(core, note.start, note.at);
            }
            let pipeline = &mut self.core[core];
            (pipeline.begun, pipeline.out, pipeline.refilled) = (false, [0; 2], false);
            (pipeline.data, pipeline.data_asked) = ([(0, 0); 2], None);
        }
        self.core[core].note = note;
    }

    /// `core` sleeps, is held in reset, or waits for long.
    pub(super) fn silence(&mut self, core: usize) {
        if !std::mem::take(&mut self.core[core].live) {
            return;
        }
        self.forget(core);
        self.follow();
    }

    /// `master` no longer asks for a port.
    fn forget(&mut self, master: usize) {
        if let Some(asked) = self.master[master].asked.take() {
            let port = &mut self.port[asked.port];
            port.asking &= !(1 << master);
            port.next = port.next.filter(|&next| next != master);
        }
    }

    /// Start or stop to work out every cycle, as needed.
    fn follow(&mut self) {
        let live = self.core.iter().filter(|core| core.live).count();
        let follows = self.counting || self.dma || live > 1;
        if !std::mem::replace(&mut self.follows, follows) && follows {
            self.time = 0;
            // The instructions that are in progress, from their start.
            let notes: [Note; CORES] = std::array::from_fn(|core| self.notes[core].get());
            let started = (0..CORES).filter(|&core| self.core[core].live);
            self.time = started.map(|core| notes[core].start).min().unwrap_or(0);
            for (core, note) in notes.into_iter().enumerate() {
                if self.core[core].live {
                    self.start(core, note.start, note.at);
                    self.core[core].note = note;
                }
            }
        }
    }

    /// `core` starts with the instruction at `addr` in the cycle `start`, and
    /// nobody was in its way before: what it has fetched then.
    fn start(&mut self, core: usize, start: u64, addr: u32) {
        let odd = addr & 2 != 0;
        // The word after went out with the cycle before, once the other half of
        // this one had started.
        let fetch = odd.then_some(Fetch { halves: 2 });
        self.core[core] = Pipeline {
            live: true,
            have: if odd { 1 } else { 2 },
            fetch,
            word: (addr & !3).wrapping_add(if odd { 8 } else { 4 }),
            ..Pipeline::default()
        };
        self.master[core] = Upstream { asked: None, done: if odd { start } else { 0 } };
    }

    /// Work out every cycle before `to`.
    pub(super) fn advance(&mut self, to: u64) {
        if !self.follows {
            return;
        }
        while self.time < to {
            let asks = self.master.iter().any(|master| master.asked.is_some());
            if !asks && !self.core.iter().any(|core| core.live) {
                self.time = to;
                return;
            }
            self.cycle(self.time);
            self.time += 1;
        }
    }

    fn cycle(&mut self, now: u64) {
        for core in 0..CORES {
            if self.core[core].live {
                self.core_cycle(core, now);
            }
        }
        // Each port that somebody asks for, once.
        let asked = self.master.map(|master| master.asked.map(|asked| asked.port));
        for (index, port) in asked.into_iter().enumerate() {
            if let Some(port) = port
                && !asked[..index].contains(&Some(port))
            {
                self.port_cycle(port, now);
            }
        }
    }

    /// Have a port choose who is next, and serve it if it is free.
    fn port_cycle(&mut self, number: usize, now: u64) {
        let port = self.port[number];
        let chosen = port.next.or_else(|| {
            let asks = |&master: &usize| {
                port.asking & 1 << master != 0
                    && self.master[master].asked.is_some_and(|asked| asked.at <= now)
            };
            let last = TURNS.iter().position(|&master| master == port.last).unwrap_or(0);
            let order = (1..=MASTERS).map(|step| TURNS[(last + step) % MASTERS]);
            let mut asking = order.filter(asks);
            let first = asking.next()?;
            let high = |master: &usize| self.high[*master];
            Some(if high(&first) { first } else { asking.find(high).unwrap_or(first) })
        });
        let port = &mut self.port[number];
        if port.busy > now {
            port.next = chosen;
            return;
        }
        let Some(master) = chosen else { return };
        let asked = self.master[master].asked.take().expect("the master asks for the port");
        let follows_write =
            !asked.write && self.port[number].wrote && self.port[number].busy == now;
        let more = if follows_write { (self.ports.read_after_write)(number) } else { 0 };
        let done = now + 1 + u64::from(asked.waits + more);
        self.master[master].done = done;
        let port = &mut self.port[number];
        port.asking &= !(1 << master);
        (port.last, port.busy, port.wrote, port.next) = (master, done, asked.write, None);
        port.accesses += 1;
        port.contested += u64::from(asked.at < now);
        if let Some(core) = self.core.get_mut(master)
            && let Some(addr) = core.data_asked.take()
        {
            core.data = [core.data[1], (addr, done)];
        }
    }

    /// Have the address of a core's next access go out, if it can.
    fn core_cycle(&mut self, core: usize, now: u64) {
        let bus = self.master[core];
        let ends = self.ends(core);
        let pipeline = &mut self.core[core];
        let note = pipeline.note;
        let started = now >= note.start;
        if started && !pipeline.begun {
            pipeline.begun = true;
            pipeline.have = pipeline.have.saturating_sub(note.halves);
        }
        if !bus.is_free(now) {
            return;
        }
        // What was fetched is there for the next cycle at the latest.
        pipeline.have += pipeline.fetch.take().map_or(0, |fetch| fetch.halves);
        if started && let Some((number, run)) = pipeline.run() {
            let addr = run.addr.wrapping_add(4 * pipeline.out[number]);
            pipeline.out[number] += 1;
            pipeline.data_asked = Some(addr);
            self.ask_for(core, addr, run.write, now);
            if self.master[core].asked.is_none() {
                let pipeline = &mut self.core[core];
                pipeline.data_asked = None;
                pipeline.data = [pipeline.data[1], (addr, self.master[core].done)];
            }
            return;
        }
        if let Some(target) = note.target.filter(|_| !pipeline.refilled)
            && ends.is_some_and(|ends| now + 2 >= ends)
        {
            pipeline.refilled = true;
            pipeline.have = 0;
            pipeline.fetch = Some(Fetch { halves: if target & 2 != 0 { 1 } else { 2 } });
            pipeline.word = (target & !3).wrapping_add(4);
            self.ask_for(core, target & !3, false, now);
            return;
        }
        // Nor does a BL that is in one word, in the first of its three cycles,
        // or a POP, which has read what it branches to.
        let calls = note.halves == 2 && note.at & 2 == 0;
        let pops = note.runs[0].is_some_and(|run| !run.write);
        let leaves = note.target.is_some() && (calls || pops);
        if pipeline.have <= 1 && !(started && (note.before_branch || leaves)) {
            pipeline.fetch = Some(Fetch { halves: 2 });
            let word = pipeline.word;
            pipeline.word = word.wrapping_add(4);
            self.ask_for(core, word, false, now);
        }
    }

    /// The cycle after the last of the instruction that `core` noted, if that
    /// is over and its accesses have got their ports.
    fn ends(&self, core: usize) -> Option<u64> {
        let pipeline = &self.core[core];
        let note = &pipeline.note;
        let cycles = u64::from(note.cycles?);
        if pipeline.run().is_some() || pipeline.data_asked.is_some() {
            return None;
        }
        if note.runs[0].is_none() {
            return Some(note.start + cycles);
        }
        Some(pipeline.data[1].1 + 1 + self.rest(note))
    }

    /// The cycles that an instruction takes after its last access.
    fn rest(&self, note: &Note) -> u64 {
        let runs = note.runs.into_iter().flatten();
        let accesses = runs.map(|run| run.count * (1 + (self.ports.waits)(run.addr, run.write)));
        u64::from(note.cycles.unwrap_or(0)).saturating_sub(1 + u64::from(accesses.sum::<u32>()))
    }

    /// The cycle that the next instruction of `core` starts in, if the core
    /// has anybody to wait for.
    pub(super) fn next_start(&self, core: usize) -> Option<When> {
        let pipeline = &self.core[core];
        if !self.follows || !pipeline.live {
            return None;
        }
        let bus = &self.master[core];
        let waits_for_port = bus.asked.is_some();
        let ends = self
            .ends(core)
            .map_or_else(|| When::NotBefore(self.time + 2 + self.rest(&pipeline.note)), When::At);
        let branches = pipeline.note.target.is_some() && !pipeline.refilled;
        let has = match pipeline.fetch {
            // Not even the instruction that it noted has started.
            _ if !pipeline.begun => return Some(When::NotBefore(ends.cycle())),
            _ if branches => When::NotBefore(self.time + 2),
            _ if pipeline.have > 0 => When::At(0),
            Some(_) if !waits_for_port => When::At(bus.done + 1),
            _ => When::NotBefore(self.time + 2),
        };
        let cycle = ends.cycle().max(has.cycle());
        Some(match (ends, has) {
            (When::At(_), When::At(_)) => When::At(cycle),
            _ => When::NotBefore(cycle),
        })
    }

    /// The last cycle of the data of the access of `core` to `addr` in the
    /// instruction it executes, if it has noted that and has anybody to wait
    /// for.
    pub(super) fn data_done(&self, core: usize, addr: u32) -> Option<When> {
        let pipeline = &self.core[core];
        if !self.follows || !pipeline.live {
            return None;
        }
        if let Some(&(_, done)) =
            pipeline.data.iter().rev().find(|&&(to, done)| to == addr && done > 0)
        {
            return Some(When::At(done));
        }
        let noted = |run: Run| (addr.wrapping_sub(run.addr) / 4) < run.count;
        pipeline
            .note
            .runs
            .into_iter()
            .flatten()
            .any(noted)
            .then_some(When::NotBefore(self.time + 1))
    }

    /// Whether the crossbar works out every cycle.
    pub fn follows(&self) -> bool {
        self.follows
    }
}

impl Pipeline {
    /// The run of accesses that is next, and its number.
    fn run(&self) -> Option<(usize, Run)> {
        let runs = self.note.runs.into_iter().enumerate();
        runs.filter_map(|(number, run)| Some((number, run?)))
            .find(|&(number, run)| self.out[number] < run.count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A port for each 64 kB, the second of which has two wait states.
    const PORTS: Ports = Ports {
        of: |addr| (addr < 0xF_0000).then_some((addr >> 16) as usize),
        waits: |addr, _| if addr >> 16 == 1 { 2 } else { 0 },
        read_after_write: |port| u32::from(port == 3),
    };
    const SLOW: u32 = 0x1_0000;
    const DATA: u32 = 0x2_0000;

    /// The last cycles of the data of `count` accesses to `addr` by each of the
    /// DMA's ports, which ask again as soon as they can.
    fn both_ports(crossbar: &mut Crossbar, addr: u32, count: usize) -> [Vec<u64>; 2] {
        let mut ends = [Vec::new(), Vec::new()];
        let mut asks = [false; 2];
        crossbar.dma_busy_set(true);
        for cycle in 0..100 {
            for (port, master) in [DMA_READ, DMA_WRITE].into_iter().enumerate() {
                let done = crossbar.done(master, cycle);
                if asks[port] && done.is_some() {
                    ends[port].extend(done);
                    asks[port] = false;
                }
                if !asks[port] && ends[port].len() < count && done.is_some_and(|done| done <= cycle)
                {
                    crossbar.ask(master, addr, false, cycle);
                    asks[port] = true;
                }
            }
        }
        ends
    }

    /// Have core 0 execute instructions without accesses from address 0, each
    /// of a halfword and a cycle, and give when each of them starts.
    fn nops(crossbar: &mut Crossbar, count: u32) -> Vec<u64> {
        let (mut start, mut starts) = (0, Vec::new());
        for number in 0..count {
            crossbar.note_start(0, start, 2 * number);
            crossbar.note_end(0, 1, 1, None);
            crossbar.notes_take(0);
            starts.push(start);
            start += 1;
            while let Some(When::NotBefore(_)) = crossbar.next_start(0) {
                crossbar.advance(crossbar.time + 1);
            }
            start = start.max(crossbar.next_start(0).map_or(0, When::cycle));
        }
        starts
    }

    /// Two masters that ask for a port at once get it in turns, and each access
    /// is over the cycle after its address.
    #[test]
    fn masters_of_one_port_take_turns() {
        let mut crossbar = Crossbar::new(PORTS);
        let [read, write] = both_ports(&mut crossbar, DATA, 3);
        assert_eq!((read, write), (vec![2, 4, 6], vec![1, 3, 5]));
        // Each waited for a cycle but the first.
        assert_eq!(crossbar.counted(2), (6, 5));
    }

    /// All four masters that ask at once get their turns in the order DMA
    /// write, DMA read, core 0, core 1.
    ///
    /// As on an RP2040 B1, where all of them wrote to or read from a PIO.
    #[test]
    fn the_masters_have_their_order() {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.dma_busy_set(true);
        // Core 1 was served last.
        crossbar.ask_for(1, DATA, false, 0);
        crossbar.advance(1);
        for master in 0..MASTERS {
            crossbar.ask_for(master, DATA, false, 1);
        }
        let served = (1..5).map(|cycle| {
            crossbar.advance(cycle + 1);
            crossbar.port[2].last
        });
        assert_eq!(served.collect::<Vec<_>>(), [DMA_WRITE, DMA_READ, 0, 1]);
    }

    /// A read right after a write takes as long as the port has it, whoever
    /// makes them, and nothing else does.
    #[test]
    fn a_read_after_a_write_can_have_wait_states() {
        for (addr, reads_at) in [(DATA, 3), (0x3_0000, 4)] {
            let mut crossbar = Crossbar::new(PORTS);
            crossbar.dma_busy_set(true);
            // DMA write, DMA read, core 0 and core 1, in turns.
            crossbar.ask_for(DMA_READ, addr, true, 0);
            crossbar.ask_for(0, addr, false, 0);
            crossbar.ask_for(1, addr, true, 0);
            crossbar.port[(addr >> 16) as usize].last = DMA_WRITE;
            crossbar.advance(20);
            let done = [DMA_READ, 0, 1].map(|master| crossbar.master[master].done);
            assert_eq!(done, [1, reads_at - 1, reads_at], "{addr:#x}");
            // Not with a cycle between them.
            crossbar.ask_for(0, addr, false, 20);
            crossbar.advance(30);
            assert_eq!(crossbar.master[0].done, 21);
        }
    }

    /// A master of high priority goes before others, for as long as it asks.
    #[test]
    fn a_master_of_high_priority_goes_first() {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.priorities_set([false, false, true, false]);
        let [read, write] = both_ports(&mut crossbar, DATA, 3);
        assert_eq!((read, write), (vec![1, 2, 3], vec![4, 5, 6]));
    }

    /// A port with wait states chooses while it is busy, so that a high
    /// priority does not keep another from its turn.
    #[test]
    fn a_busy_port_keeps_to_its_choice() {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.priorities_set([false, false, true, false]);
        let [read, write] = both_ports(&mut crossbar, SLOW, 2);
        assert_eq!((read, write), (vec![3, 9], vec![6, 12]));
    }

    /// Masters at different ports, or at an address on none, do not wait.
    #[test]
    fn masters_of_different_ports_do_not_wait() {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.dma_busy_set(true);
        crossbar.ask(DMA_READ, DATA, false, 5);
        crossbar.ask(DMA_WRITE, 0xF_0000, true, 5);
        assert_eq!([DMA_READ, DMA_WRITE].map(|master| crossbar.done(master, 6)), [Some(6); 2]);
        assert_eq!(crossbar.counted(2), (1, 0));
    }

    /// A DMA controller that stops no longer asks for what it waited for.
    #[test]
    fn a_dma_that_stops_asks_for_nothing() {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.dma_busy_set(true);
        crossbar.ask(DMA_READ, DATA, false, 0);
        crossbar.ask(DMA_WRITE, DATA, false, 0);
        assert_eq!([DMA_READ, DMA_WRITE].map(|master| crossbar.done(master, 1)), [None, Some(1)]);
        crossbar.dma_busy_set(false);
        crossbar.dma_busy_set(true);
        assert_eq!(crossbar.done(DMA_READ, 10), Some(0));
        assert_eq!(crossbar.counted(2), (1, 0));
    }

    /// A master that asks again, as its DMA channel was aborted, no longer
    /// waits for what it asked for before.
    #[test]
    fn a_new_access_replaces_one_that_waits() {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.dma_busy_set(true);
        crossbar.ask(DMA_WRITE, SLOW, false, 0);
        crossbar.ask(DMA_READ, SLOW, false, 0);
        assert_eq!(crossbar.done(DMA_READ, 2), None);
        crossbar.ask(DMA_READ, DATA, false, 2);
        assert_eq!(crossbar.done(DMA_READ, 10), Some(3));
        assert_eq!((crossbar.counted(1), crossbar.counted(2)), ((1, 0), (1, 0)));
    }

    /// The crossbar does not work out the cycles before the first access,
    /// however many there were.
    #[test]
    fn cycles_without_a_master_cost_nothing() {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.dma_busy_set(true);
        crossbar.ask(DMA_READ, DATA, false, u64::MAX / 2);
        assert_eq!(crossbar.done(DMA_READ, u64::MAX / 2 + 1), Some(u64::MAX / 2 + 1));
    }

    /// A lone core is not put off, and nothing is worked out for it unless
    /// something counts.
    #[test]
    fn a_lone_core_is_not_followed() {
        let mut crossbar = Crossbar::new(PORTS);
        assert_eq!(nops(&mut crossbar, 6), [0, 1, 2, 3, 4, 5]);
        assert!(!crossbar.follows());
        assert_eq!(crossbar.counted(0), (0, 0));
    }

    /// A core fetches a word for every two instructions of a halfword, ahead of
    /// them, and is not slower while its accesses are counted.
    #[test]
    fn a_core_fetches_a_word_for_two_halfwords() {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.counting_set(true);
        assert_eq!(nops(&mut crossbar, 8), [0, 1, 2, 3, 4, 5, 6, 7]);
        crossbar.advance(8);
        assert_eq!(crossbar.counted(0), (4, 0));
    }

    /// The words that a core has fetched once an instruction at `at` is over,
    /// which takes `cycles`, has `halves` halfwords and branches to 0x100, and
    /// which the core may have known to be next as the one before it ended.
    fn fetched_with_a_branch(at: u32, cycles: u32, halves: u8, known: bool) -> u64 {
        let mut crossbar = Crossbar::new(PORTS);
        crossbar.counting_set(true);
        // An instruction of a halfword and a cycle before it.
        crossbar.note_start(0, 0, at - 2);
        crossbar.note_end(0, 1, 1, None);
        if known {
            crossbar.note_branch_next(0);
        }
        crossbar.notes_take(0);
        crossbar.advance(1);
        crossbar.note_start(0, 1, at);
        crossbar.note_end(0, cycles, halves, Some(0x100));
        crossbar.notes_take(0);
        crossbar.advance(u64::from(cycles));
        crossbar.counted(0).0
    }

    /// A core that has a B or a BX in the word it executes from does not fetch
    /// the next one.
    ///
    /// On an RP2040 B1 loops of a B counted no such fetch, and neither did the
    /// BX LR at their end.
    #[test]
    fn nothing_is_fetched_past_a_branch_in_the_same_word() {
        // The word of the target alone, or the next one too.
        assert_eq!(fetched_with_a_branch(0x42, 2, 1, true), 1);
        assert_eq!(fetched_with_a_branch(0x42, 2, 1, false), 2);
    }

    /// Nor does one that executes a BL in one word. Of a BL in two words it
    /// fetches the second.
    ///
    /// On an RP2040 B1 a DMA that read the bank of the word after such a BL was
    /// not held up as the core executed that.
    #[test]
    fn nothing_is_fetched_past_a_bl_in_one_word() {
        // The word of the target is one of them.
        assert_eq!(fetched_with_a_branch(0x44, 3, 2, false), 1);
        assert_eq!(fetched_with_a_branch(0x42, 3, 2, false), 2);
    }
}
