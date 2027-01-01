//! What the chip does as its inputs change.

use std::collections::VecDeque;

use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electricals, Level};
use microsim_core::sim::task::Wait;
use microsim_core::sim::{Builder, State, TaskCx, Time, first};
use microsim_core::{ComponentFault, Finding, param};

use super::registers::{Bus, IDENTIFICATION, Refreshing, Register};
use super::{DATA, Memory, Pins, Refresh, Timing, WORDS};
use crate::bits::drive;

/// The words of a row.
const ROW: usize = 128;
/// The address inputs that select a word within a page.
const COLUMNS: usize = 4;

/// CE# high for longer than this lets the chip refresh, without a clock (note 2
/// on page 39).
const OPPORTUNITY: Time = Time::from_ns(15);
/// tCEW at least, from CE# low to WAIT driven.
const WAIT_LOW_Z: Time = Time::from_ns(1);

const NO_REFRESH: &str = "a PSRAM without an opportunity to refresh for longer than tCEM";

#[derive(Clone, Copy)]
pub struct Inputs {
    pub address: [In; 22],
    pub data: [In; 16],
    pub bytes: [In; 2],
    pub clk: In,
    pub adv: In,
    pub cre: In,
    pub ce: In,
    pub oe: In,
    pub we: In,
}

impl Inputs {
    fn all(&self) -> impl Iterator<Item = In> + use<> {
        let controls = [self.ce, self.clk, self.adv, self.we, self.oe, self.cre];
        controls.into_iter().chain(self.bytes).chain(self.address).chain(self.data)
    }

    fn levels(&self) -> Levels {
        Levels {
            address: self.address.map(In::level),
            data: self.data.map(In::level),
            bytes: self.bytes.map(In::level),
            clk: self.clk.level(),
            adv: self.adv.level(),
            cre: self.cre.level(),
            ce: self.ce.level(),
            oe: self.oe.level(),
            we: self.we.level(),
        }
    }

    /// DQ0 to DQ7 or DQ8 to DQ15.
    fn lane(&self, lane: usize) -> [In; 8] {
        std::array::from_fn(|bit| self.data[8 * lane + bit])
    }
}

/// The levels of the inputs at one instant.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Levels {
    address: [Level; 22],
    data: [Level; 16],
    bytes: [Level; 2],
    clk: Level,
    adv: Level,
    cre: Level,
    ce: Level,
    oe: Level,
    we: Level,
}

/// Whether an input fell, rose or changed otherwise to something but high.
fn is_fall(was: Level, is: Level) -> bool {
    was != is && is == Level::Low
}

fn is_rise(was: Level, is: Level) -> bool {
    was != is && is == Level::High
}

/// What eight data outputs do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Plan {
    Off,
    On(Shown),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Shown {
    /// When they may drive.
    low_z: Time,
    /// Until when they hold what they showed before.
    hold: Time,
    /// When they show the byte.
    valid: Time,
    byte: Option<u8>,
}

/// Eight data outputs, and what they will drive, in order.
#[derive(Clone)]
struct Lane {
    outputs: Vec<Out>,
    schedule: VecDeque<(Time, Drive, Option<u8>)>,
    plan: Plan,
}

impl Lane {
    /// Drive the outputs to `drive`, or if there is a byte, to that.
    fn drive(&mut self, all: Drive, byte: Option<u8>) {
        for (bit, output) in self.outputs.iter_mut().enumerate() {
            let level = byte.map_or(all, |byte| drive(Some(byte >> bit & 1 != 0)));
            output.drive_after(level, Time::ZERO);
        }
    }

    fn turn_on(&mut self, now: Time, shown: Shown) {
        if self.plan == Plan::On(shown) {
            return;
        }
        let starts = shown.low_z.max(shown.hold).max(now);
        self.schedule.clear();
        if starts < shown.valid {
            self.schedule.push_back((starts, Drive::Unknown, None));
        }
        self.schedule.push_back((shown.valid.max(starts), Drive::Unknown, shown.byte));
        self.plan = Plan::On(shown);
    }

    /// Stop driving at `floats` at the latest.
    fn turn_off(&mut self, floats: Time) {
        if self.plan != Plan::Off {
            self.schedule.clear();
            self.drive(Drive::Unknown, None);
            self.schedule.push_back((floats, Drive::HighZ, None));
            self.plan = Plan::Off;
        }
    }

    fn due(&mut self, now: Time) {
        while let Some(&(_, all, byte)) = self.schedule.front().filter(|&&(due, ..)| due <= now) {
            self.drive(all, byte);
            self.schedule.pop_front();
        }
    }
}

/// The chip's outputs.
#[derive(Clone)]
pub struct Outputs {
    lanes: [Lane; 2],
    wait: Out,
    /// Whether WAIT is asserted, or is to be.
    is_waiting: bool,
    /// What WAIT will drive, in order.
    wait_schedule: VecDeque<(Time, Drive)>,
}

impl Outputs {
    pub fn new(sim: &mut Builder, pins: &Pins, through: &Electricals) -> Outputs {
        let lanes = [0, 1].map(|lane| Lane {
            outputs: (8 * lane..8 * lane + 8)
                .map(|bit| {
                    Out::delayed(sim, pins.data[bit], Time::ZERO, through).push_pull(sim, DATA[bit])
                })
                .collect(),
            schedule: VecDeque::new(),
            plan: Plan::Off,
        });
        let wait = Out::delayed(sim, pins.wait, Time::ZERO, through);
        Outputs { lanes, wait, is_waiting: false, wait_schedule: VecDeque::new() }
    }

    fn wait_set(&mut self, changes: impl IntoIterator<Item = (Time, Drive)>) {
        self.wait_schedule.clear();
        self.wait_schedule.extend(changes);
    }

    /// Make the changes that are due.
    fn due(&mut self, now: Time) {
        for lane in &mut self.lanes {
            lane.due(now);
        }
        while let Some(&(_, drive)) = self.wait_schedule.front().filter(|&&(due, _)| due <= now) {
            self.wait.drive_after(drive, Time::ZERO);
            self.wait_schedule.pop_front();
        }
    }

    /// When the next change is due.
    fn next(&self) -> Option<Time> {
        let lanes = self.lanes.iter().filter_map(|lane| lane.schedule.front().map(|next| next.0));
        lanes.chain(self.wait_schedule.front().map(|next| next.0)).min()
    }
}

/// CRE and the address inputs, as ADV# let them through.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Latched {
    cre: Option<bool>,
    address: [Option<bool>; 22],
}

impl Latched {
    fn bits(&self, bits: std::ops::Range<usize>) -> Option<u32> {
        bits.rev().try_fold(0, |value, bit| Some(value << 1 | u32::from(self.address[bit]?)))
    }

    /// What it says to access.
    fn target(&self) -> Option<Target> {
        Some(if self.cre? {
            Target::Register(self.bits(18..20)?, self.bits(0..22))
        } else {
            Target::Word(self.bits(0..22)? as usize)
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Target {
    Word(usize),
    /// A register by A\[19:18\], and the value to write, if every bit is known.
    Register(u32, Option<u32>),
}

/// An asynchronous write of one byte, or of a register.
#[derive(Clone, Copy, Debug)]
struct Write {
    /// When WE#, CE# and LB# or UB# fell.
    we: Time,
    ce: Time,
    byte: Time,
}

/// What the software sequence has come to (page 23).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sequence {
    /// That many reads of the last word.
    Reads(u32),
    /// The third access named a register.
    Named(Register),
}

/// What happened since CE# fell.
#[derive(Clone, Copy, Debug)]
struct Access {
    since: Time,
    /// The chip ignores it, as it is in deep power-down.
    is_ignored: bool,
    /// The only word that was read without a clock.
    read: Option<usize>,
    /// There was more than one access, or one that is none of the sequence.
    is_other: bool,
    has_written: bool,
    /// The time without a refresh was reported.
    is_reported: bool,
}

/// A burst.
#[derive(Clone, Copy, Debug)]
struct Burst {
    is_write: bool,
    /// None if nobody knows it.
    target: Option<Target>,
    /// The BCR as it began.
    bus: Bus,
    /// The rising edges of CLK after the one that took the address, and the one
    /// that the first word of a read follows.
    edges: u32,
    first: u32,
    edge_at: Time,
    /// When the first data of a read are valid, however fast CLK is.
    reached_at: Time,
    /// The data that a read shows.
    bytes: [Option<u8>; 2],
    valid: Time,
}

impl Burst {
    fn start(&self) -> Option<usize> {
        match self.target? {
            Target::Word(word) => Some(word),
            Target::Register(..) => None,
        }
    }

    /// The address of its word `n`, if it has that many.
    fn address(&self, n: usize) -> Option<usize> {
        let start = self.start()?;
        match self.bus.group() {
            Some(group) => (n < group).then(|| start & !(group - 1) | (start + n) & (group - 1)),
            None => (start % ROW + n < ROW).then(|| start + n),
        }
    }

    /// The edge that WAIT, with BCR\[8\] clear, follows as it is asserted for
    /// the end of the row: figures 38 and 45.
    fn end(&self) -> Option<u32> {
        if self.bus.group().is_some() {
            return None;
        }
        let words = (ROW - self.start()? % ROW) as u32;
        Some(self.first + words + u32::from(self.is_write))
    }

    /// Whether WAIT is asserted after the latest edge.
    fn is_waiting(&self) -> bool {
        let edge = self.edges + self.bus.wait_lead();
        edge < self.first || self.end().is_some_and(|end| edge >= end)
    }
}

/// The inputs that the latest edge of CLK took, for tHD.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Taken {
    Nothing,
    Address,
    Data,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Power {
    On,
    /// Deep power-down since a time.
    Asleep(Time),
}

/// The chip while it has power.
pub struct Chip {
    cx: TaskCx,
    inputs: Inputs,
    outputs: Outputs,
    timing: Timing,
    /// What the refreshes that come in the way follow from, and how many burst
    /// reads there were.
    seed: u64,
    reads: u64,
    memory: State<Memory>,
    bus: Bus,
    refreshing: Refreshing,
    power: Power,
    powered_at: Time,
    /// When it takes accesses.
    ready_at: Time,
    before: Levels,
    /// What ADV# let through last in this access.
    latched: Option<Latched>,
    /// When the address last changed, as far as the chip saw: that of the page,
    /// and that within it.
    page_since: Time,
    column_since: Time,
    /// When ADV# last fell and rose.
    adv_low_at: Time,
    adv_high_at: Time,
    access: Option<Access>,
    /// The bytes that are being written without a clock.
    writes: [Option<Write>; 2],
    sequence: Sequence,
    burst: Option<Burst>,
    /// The latest rising edge of CLK that the chip took something with.
    taken: (Time, Taken),
    clk_high_at: Option<Time>,
    /// When CE# last rose.
    ce_high_at: Option<Time>,
    /// CLK rose since CE# did.
    is_clocked: bool,
    /// The last opportunity to refresh.
    refreshed_at: Time,
}

impl Chip {
    pub fn new(
        cx: TaskCx,
        inputs: Inputs,
        outputs: Outputs,
        timing: Timing,
        seed: u64,
        memory: State<Memory>,
    ) -> Chip {
        let now = cx.now();
        Chip {
            cx,
            inputs,
            outputs,
            timing,
            seed,
            reads: 0,
            memory,
            bus: Bus::RESET,
            refreshing: Refreshing::RESET,
            power: Power::On,
            powered_at: now,
            ready_at: now + timing.requirements.power_up,
            before: inputs.levels(),
            latched: None,
            page_since: now,
            column_since: now,
            adv_low_at: now,
            adv_high_at: now,
            access: None,
            writes: [None; 2],
            sequence: Sequence::Reads(0),
            burst: None,
            taken: (now, Taken::Nothing),
            clk_high_at: None,
            ce_high_at: None,
            is_clocked: false,
            refreshed_at: now,
        }
    }

    pub async fn run(mut self) {
        self.memory.with(|memory| *memory = Memory::new(None));
        if self.before.ce != Level::High {
            self.ce_changed(self.before.ce);
        }
        loop {
            first(self.waits()).await;
            self.step();
        }
    }

    fn waits(&self) -> Vec<Wait> {
        let mut waits: Vec<Wait> = if self.access.is_some() {
            self.inputs.all().map(In::changed).collect()
        } else if self.bus.is_burst() {
            vec![self.inputs.ce.changed(), self.inputs.clk.changed()]
        } else {
            vec![self.inputs.ce.changed()]
        };
        waits.extend(self.outputs.next().map(|due| self.cx.until(due)));
        waits.extend(self.deadline().map(|due| self.cx.until(due)));
        waits
    }

    fn undefined(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Undefined { what });
    }

    fn unmodelled(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Unmodelled { what });
    }

    /// Since when an input has its level, or the power is on.
    fn since(&self, input: In) -> Time {
        input.changed_at().max(self.powered_at)
    }

    /// Report an address that changes too soon after ADV# latched it.
    fn address_hold_check(&self, was: &Levels, is: &Levels) {
        let now = self.cx.now();
        let is_latched = self.access.is_some_and(|access| self.adv_high_at >= access.since);
        if !is_latched
            || was.adv == Level::Low
            || now - self.adv_high_at >= self.timing.requirements.address_after_adv
        {
            return;
        }
        let inputs = self.inputs.address.into_iter().chain([self.inputs.cre]);
        let was = was.address.into_iter().chain([was.cre]);
        let is = is.address.into_iter().chain([is.cre]);
        for (input, _) in inputs.zip(was.zip(is)).filter(|(_, (was, is))| was != is) {
            let by = "the address after ADV# rises (tAVH)";
            self.cx.report(Finding::hold_time(input.net(), now, by));
        }
    }

    /// Act on the inputs' changes at this instant, and on what is due.
    fn step(&mut self) {
        let now = self.cx.now();
        self.outputs.due(now);
        if self.deadline().is_some_and(|due| due <= now) {
            self.deadline_reached();
        }
        let is = self.inputs.levels();
        let was = std::mem::replace(&mut self.before, is);
        if was == is {
            return;
        }
        if is_rise(was.clk, is.clk) && self.access.is_none() {
            self.is_clocked = true;
        }
        if was.ce != is.ce {
            self.ce_changed(is.ce);
            // Too soon after CE# (tCSP), which is a finding.
            if is_rise(was.clk, is.clk) && self.access.is_some_and(|access| !access.is_ignored) {
                self.clk_changed(was.clk, is.clk);
            }
        } else if self.access.is_some_and(|access| !access.is_ignored) {
            self.hold_check(&was, &is);
            if was.clk != is.clk {
                self.clk_changed(was.clk, is.clk);
            }
            self.adv_changed(was.adv, is.adv);
            if self.burst.is_none() {
                self.address_hold_check(&was, &is);
                self.writes_update(&was, &is);
            } else if is_rise(was.we, is.we) {
                self.burst_write_check();
            }
        }
        self.data_drive();
        self.outputs.due(now);
    }

    // ---- refresh and power ----

    /// When the chip wakes up, or has gone without a refresh for too long.
    fn deadline(&self) -> Option<Time> {
        let access = self.access?;
        let required = self.timing.requirements;
        if let Power::Asleep(_) = self.power {
            return Some(access.since + required.wake);
        }
        if access.is_reported || access.is_ignored {
            return None;
        }
        let limit = required.select + Time::from_ps(1);
        if self.bus.is_burst() || self.refreshing.has_pages() {
            return Some(self.refreshed_at + limit);
        }
        (self.before.we == Level::Low).then(|| self.since(self.inputs.we).max(access.since) + limit)
    }

    fn deadline_reached(&mut self) {
        let now = self.cx.now();
        if let Power::Asleep(since) = self.power {
            // Page 32: "Taking CE# LOW for at least 10 µs disables DPD and sets
            // RCR[4] = 1".
            let access = self.access.expect("CE# is low");
            if access.since - since < self.timing.requirements.sleep {
                let by = "deep power-down (tDPD)";
                self.cx.report(Finding::pulse_duration(self.inputs.ce.net(), now, by));
            }
            self.power = Power::On;
            self.refreshing = self.refreshing.awake();
            self.ready_at = now + self.timing.requirements.power_up;
        } else if let Some(access) = &mut self.access {
            access.is_reported = true;
            self.cx.report(Finding::protocol(self.inputs.ce.net(), now, NO_REFRESH));
        }
    }

    // ---- CE# ----

    fn ce_changed(&mut self, is: Level) {
        if self.access.is_some() {
            self.deselect();
            if is == Level::High {
                return;
            }
        }
        match is {
            Level::Low => self.select(),
            Level::High => {
                self.outputs.wait_set([(self.cx.now() + self.timing.disable, Drive::HighZ)]);
            }
            _ => {
                self.outputs.wait_set([(self.cx.now(), Drive::Unknown)]);
                // That is a finding once another input starts an access.
                let inputs = [self.inputs.adv, self.inputs.oe, self.inputs.we];
                if inputs.iter().any(|input| input.level() == Level::Low) {
                    self.inputs.ce.sample();
                }
            }
        }
    }

    fn select(&mut self) {
        let now = self.cx.now();
        let required = self.timing.requirements;
        let is_ignored = self.power != Power::On;
        self.access = Some(Access {
            since: now,
            is_ignored,
            read: None,
            is_other: false,
            has_written: false,
            is_reported: false,
        });
        self.latched = None;
        if is_ignored {
            return;
        }
        let ce = self.inputs.ce.net();
        if now < self.ready_at {
            self.cx.report(Finding::setup_time(ce, now, "an access after power-up (tPU)"));
        }
        let high = self.ce_high_at.map(|at| now - at);
        if high.is_some_and(|high| high < required.deselect) {
            let by = "CE# high between accesses (tCPH, tCBPH)";
            self.cx.report(Finding::pulse_duration(ce, now, by));
        }
        let needs_refresh = self.bus.is_burst() || self.refreshing.has_pages();
        if !needs_refresh || self.is_clocked || high.is_none_or(|high| high > OPPORTUNITY) {
            self.refreshed_at = now;
        }
        let asserted = drive(Some(self.bus.wait_level()));
        self.outputs.is_waiting = true;
        self.outputs.wait_set([
            (now + WAIT_LOW_Z, Drive::Unknown),
            (now + self.timing.ce_to_wait, asserted),
        ]);
        // CLK "must be static LOW during asynchronous access" (page 7). It can
        // be high before a burst.
        if self.inputs.clk.sample() == Some(true) && !self.bus.is_burst() {
            self.clock_report();
        }
        self.inputs.we.sample();
        if self.inputs.adv.sample() == Some(false) {
            self.adv_low_at = self.since(self.inputs.adv);
            self.latch();
        }
        let is = self.before;
        self.writes_start(&is, true);
    }

    fn deselect(&mut self) {
        let now = self.cx.now();
        self.ce_high_at = Some(now);
        self.is_clocked = false;
        let access = self.access.take().expect("CE# was low");
        if access.is_ignored {
            if let Power::Asleep(_) = self.power {
                let by = "CE# low to end deep power-down (tDPDX)";
                self.cx.report(Finding::pulse_duration(self.inputs.ce.net(), now, by));
            }
            return;
        }
        for lane in 0..2 {
            self.write_end(lane);
        }
        let floats = match self.burst {
            Some(burst) => {
                self.burst_end_check(&burst);
                self.timing.burst_disable
            }
            None => self.timing.disable,
        };
        for lane in &mut self.outputs.lanes {
            lane.turn_off(now + floats);
        }
        self.outputs.wait_set([(now, Drive::Unknown), (now + floats, Drive::HighZ)]);
        self.burst = None;
        self.sequence = match (access.read, self.sequence) {
            (Some(word), Sequence::Reads(n)) if word == WORDS - 1 && !access.is_other => {
                Sequence::Reads((n + 1).min(2))
            }
            (Some(word), sequence) => {
                if matches!(sequence, Sequence::Named(_)) && word != WORDS - 1 {
                    self.sequence_broken();
                }
                Sequence::Reads(0)
            }
            (None, sequence) => sequence,
        };
        if self.refreshing.is_sleepy() {
            self.power = Power::Asleep(now);
            self.memory.with(|memory| *memory = Memory::new(None));
        }
    }

    // ---- the address ----

    fn adv_changed(&mut self, was: Level, is: Level) {
        let now = self.cx.now();
        let required = self.timing.requirements;
        let adv = self.inputs.adv;
        if is_fall(was, is) {
            self.adv_low_at = now;
        }
        if is == Level::Low {
            if self.burst.is_none() {
                self.latch();
            }
            return;
        }
        if was == is {
            return;
        }
        adv.sample();
        if was != Level::Low {
            return;
        }
        if self.burst.is_some() {
            if self.clk_high_at.is_none_or(|at| at < self.adv_low_at) {
                self.unmodelled("an asynchronous access of a PSRAM after a burst, with CE# low");
            }
            return;
        }
        self.adv_high_at = now;
        if now - self.adv_low_at < required.adv_pulse {
            self.cx.report(Finding::pulse_duration(adv.net(), now, "ADV# low (tVP)"));
        }
        if now - self.since(self.inputs.ce) < required.ce_before_adv {
            let by = "CE# before ADV# rises (tCVS)";
            self.cx.report(Finding::setup_time(self.inputs.ce.net(), now, by));
        }
        for input in self.inputs.address.into_iter().chain([self.inputs.cre]) {
            if now - input.changed_at() < required.address_before_adv {
                let by = "the address before ADV# rises (tAVS)";
                self.cx.report(Finding::setup_time(input.net(), now, by));
            }
        }
    }

    /// Let CRE and the address through, as ADV# is low.
    fn latch(&mut self) {
        let latched =
            Latched { cre: self.inputs.cre.bit(), address: self.inputs.address.map(In::bit) };
        let latest = |inputs: &[In]| inputs.iter().map(|&input| self.since(input)).max();
        let (column, page) = self.inputs.address.split_at(COLUMNS);
        let [column, page] = [column, page].map(latest);
        self.column_since = column.expect("it has address inputs");
        self.page_since = page.expect("it has address inputs").max(self.since(self.inputs.cre));
        if self.latched.is_some_and(|before| before != latched) {
            if self.writes.iter().any(Option::is_some) {
                let net = self.inputs.address.iter().max_by_key(|input| input.changed_at());
                let net = net.expect("it has address inputs").net();
                let by = "the address during a write";
                self.cx.report(Finding::hold_time(net, self.cx.now(), by));
            }
            if let Some(access) = &mut self.access {
                access.is_other |= access.read.is_some() || access.has_written;
            }
        }
        self.latched = Some(latched);
    }

    // ---- writes without a clock ----

    fn writes_update(&mut self, was: &Levels, is: &Levels) {
        if was.we != is.we {
            self.inputs.we.sample();
        }
        for lane in 0..2 {
            if is.we != Level::Low || (is.bytes[lane] != Level::Low && !self.is_register()) {
                self.write_end(lane);
            }
        }
        self.writes_start(is, was.we != is.we);
    }

    /// CRE is high, so LB# and UB# are "Don't Care".
    fn is_register(&self) -> bool {
        self.latched.is_some_and(|latched| latched.cre == Some(true))
    }

    /// Start the writes of the bytes that are enabled now. `is_new` if WE# or
    /// CE# has just fallen.
    fn writes_start(&mut self, is: &Levels, is_new: bool) {
        let now = self.cx.now();
        if is.we != Level::Low {
            return;
        }
        let Some(access) = self.access else { return };
        for lane in 0..2 {
            let byte = self.inputs.bytes[lane];
            if self.writes[lane].is_some() || (!self.is_register() && byte.sample() != Some(false))
            {
                continue;
            }
            self.writes[lane] = Some(Write {
                we: self.since(self.inputs.we),
                ce: access.since,
                byte: self.since(byte),
            });
        }
        let gap = self.timing.requirements.write_gap;
        let we = self.inputs.we;
        let is_short = |(began, level)| level == Level::High && now - began < gap;
        if is_new && we.changed_at() == now && we.previous().is_some_and(is_short) {
            self.cx.report(Finding::pulse_duration(we.net(), now, "WE# high (tWPH)"));
        }
    }

    /// End the write of a byte, if there is one.
    fn write_end(&mut self, lane: usize) {
        let Some(write) = self.writes[lane].take() else { return };
        let now = self.cx.now();
        let required = self.timing.requirements;
        let is_register = self.is_register();
        // A register is written once, with the first byte.
        if is_register && lane == 1 {
            return;
        }
        if now - write.we < required.write_pulse {
            let by = "WE# low (tWP)";
            self.cx.report(Finding::pulse_duration(self.inputs.we.net(), now, by));
        }
        let byte = self.inputs.bytes[lane];
        let lows = [
            (self.inputs.ce, write.ce, "CE# low before the end of a write (tCW)"),
            (byte, write.byte, "LB# or UB# low before the end of a write (tBW)"),
            (self.inputs.adv, self.adv_low_at, "ADV# low before the end of a write (tVS)"),
        ];
        for (input, since, by) in lows {
            let is_checked = input.net() != byte.net() || !is_register;
            if is_checked && now - since < required.select_before_end {
                self.cx.report(Finding::pulse_duration(input.net(), now, by));
            }
        }
        if now - self.page_since.max(self.column_since) < required.select_before_end {
            let latest = self.inputs.address.iter().max_by_key(|input| input.changed_at());
            let net = latest.expect("it has address inputs").net();
            let by = "the address before the end of a write (tAW)";
            self.cx.report(Finding::setup_time(net, now, by));
        }
        if let Some(access) = &mut self.access {
            access.has_written = true;
            access.read = None;
        }
        let Some(latched) = self.latched else {
            self.undefined("a write to a PSRAM before ADV# was low");
            return;
        };
        if latched.target().is_none() {
            // Nobody knows what it writes.
            self.inputs.cre.sample();
            self.address_sample();
            return;
        }
        match latched.target() {
            Some(Target::Register(select, value)) => self.register_select(select, value),
            Some(Target::Word(word)) => self.word_write(lane, word),
            None => {}
        }
    }

    /// Report the address inputs that are not at a plain 0 or 1.
    fn address_sample(&self) {
        for input in self.inputs.address {
            input.sample();
        }
    }

    /// Write one byte of a word, or take it as part of the software sequence.
    fn word_write(&mut self, lane: usize, word: usize) {
        let now = self.cx.now();
        let inputs = self.inputs.lane(lane);
        for input in inputs {
            if now - input.changed_at() < self.timing.requirements.data_before_end {
                let by = "the data before the end of a write (tDW)";
                self.cx.report(Finding::setup_time(input.net(), now, by));
            }
        }
        let is_last = word == WORDS - 1;
        match self.sequence {
            Sequence::Named(_) | Sequence::Reads(2) if is_last => {
                // Both bytes end at once, or it is not of the sequence. The
                // second one has nothing left to do.
                if self.writes[1 - lane].take().is_some() {
                    self.sequence_write();
                } else {
                    self.undefined("a write of a byte in the software sequence of a PSRAM");
                }
            }
            Sequence::Named(_) => self.sequence_broken(),
            Sequence::Reads(_) => {
                let byte = byte(inputs.map(In::sample));
                self.byte_store(word, lane, byte);
                self.sequence = Sequence::Reads(0);
            }
        }
    }

    fn byte_store(&mut self, word: usize, lane: usize, byte: Option<u8>) {
        let byte = byte.filter(|_| self.refreshing.section().contains(&word));
        self.memory.with(|memory| memory.set(2 * word + lane, byte));
    }

    // ---- registers ----

    /// The third or the fourth access of the software sequence, a write.
    fn sequence_write(&mut self) {
        let data = self.inputs.data.map(In::sample);
        let Some(data) = word(data) else { return };
        if let Sequence::Named(register) = self.sequence {
            self.sequence = Sequence::Reads(0);
            self.register_write(register, u32::from(data));
        } else if let Some(register) = Register::named(data) {
            self.sequence = Sequence::Named(register);
        } else {
            self.undefined(
                "a third access of the software sequence of a PSRAM, which two reads and a write of \
                 its last word are, that names no register",
            );
        }
    }

    fn sequence_broken(&self) {
        self.undefined("the fourth access of the software sequence of a PSRAM elsewhere");
    }

    fn register_select(&mut self, select: u32, value: Option<u32>) {
        match (Register::of(select), value) {
            (Some(register), Some(value)) => self.register_write(register, value),
            (None, _) => self.undefined("a register that a PSRAM does not have"),
            (_, None) => self.address_sample(),
        }
    }

    fn register_write(&mut self, register: Register, value: u32) {
        match register {
            Register::Bus => match Bus::new(value) {
                Some(bus) => {
                    self.bus = bus;
                    self.refreshed_at =
                        self.access.map_or(self.refreshed_at, |access| access.since);
                }
                None => self.undefined("a reserved value of the BCR of a PSRAM"),
            },
            Register::Refresh => match Refreshing::new(value) {
                Some(refreshing) => {
                    self.refreshing = refreshing;
                    let kept = refreshing.section();
                    self.memory.with(|memory| {
                        memory.clear(0..2 * kept.start);
                        memory.clear(2 * kept.end..2 * WORDS);
                    });
                }
                None => self.undefined("a reserved value of the RCR of a PSRAM"),
            },
            Register::Identification => self.undefined("a write to the DIDR of a PSRAM"),
        }
    }

    fn register_read(&self, register: Register) -> u16 {
        match register {
            Register::Bus => self.bus.0,
            Register::Refresh => self.refreshing.0,
            Register::Identification => IDENTIFICATION,
        }
    }

    /// What a read of `target` shows.
    fn read(&self, target: Target) -> [Option<u8>; 2] {
        let register = match (target, self.sequence) {
            (Target::Word(word), Sequence::Named(register)) if word == WORDS - 1 => register,
            (Target::Word(word), _) => {
                return [0, 1].map(|lane| self.memory.get(|memory| memory.get(2 * word + lane)));
            }
            (Target::Register(select, _), _) => match Register::of(select) {
                Some(register) => register,
                None => {
                    self.undefined("a register that a PSRAM does not have");
                    return [None; 2];
                }
            },
        };
        self.register_read(register).to_le_bytes().map(Some)
    }

    // ---- bursts ----

    fn clock_report(&self) {
        let by = "CLK not low in an asynchronous access of a PSRAM";
        self.cx.report(Finding::protocol(self.inputs.clk.net(), self.cx.now(), by));
    }

    fn clk_changed(&mut self, was: Level, is: Level) {
        let now = self.cx.now();
        let clk = self.inputs.clk;
        if clk.sample().is_none() {
            return;
        }
        if !self.bus.is_burst() && self.burst.is_none() {
            if is == Level::High {
                self.clock_report();
            }
            return;
        }
        let pulse = self.timing.requirements.clock_pulse;
        let is_short = clk.previous().is_some_and(|(began, _)| now - began < pulse);
        if is_short && self.burst.is_some() {
            self.cx.report(Finding::pulse_duration(clk.net(), now, "CLK high or low (tKP)"));
        }
        if !is_rise(was, is) {
            return;
        }
        if self.inputs.adv.sample() == Some(false) {
            self.burst_start();
        } else if let Some(mut burst) = self.burst.take() {
            self.burst_edge(&mut burst);
            self.burst = Some(burst);
            self.wait_update();
        } else {
            self.clock_report();
        }
        self.clk_high_at = Some(now);
    }

    /// Report an input that changed too shortly before CLK rises.
    fn setup_check(&self, input: In, least: Time, by: &'static str) {
        if self.cx.now() - input.changed_at() < least {
            self.cx.report(Finding::setup_time(input.net(), self.cx.now(), by));
        }
    }

    /// Report the inputs that changed too soon after the edge of CLK that took
    /// them.
    fn hold_check(&self, was: &Levels, is: &Levels) {
        let (at, taken) = self.taken;
        let now = self.cx.now();
        if taken == Taken::Nothing || now - at >= self.timing.requirements.after_clk {
            return;
        }
        let report = |input: In| {
            self.cx.report(Finding::hold_time(input.net(), now, "an input after CLK rises (tHD)"));
        };
        let changed = |inputs: &[In], was: &[Level], is: &[Level]| {
            for (input, _) in
                inputs.iter().zip(was.iter().zip(is)).filter(|(_, (was, is))| was != is)
            {
                report(*input);
            }
        };
        if taken == Taken::Address {
            changed(&self.inputs.address, &was.address, &is.address);
            let inputs = [self.inputs.adv, self.inputs.we, self.inputs.cre];
            changed(&inputs, &[was.adv, was.we, was.cre], &[is.adv, is.we, is.cre]);
        } else {
            changed(&self.inputs.bytes, &was.bytes, &is.bytes);
            for lane in (0..2).filter(|&lane| was.bytes[lane] == Level::Low) {
                let range = 8 * lane..8 * lane + 8;
                changed(&self.inputs.lane(lane), &was.data[range.clone()], &is.data[range]);
            }
        }
    }

    /// CLK rises with ADV# low (page 13).
    fn burst_start(&mut self) {
        let now = self.cx.now();
        let required = self.timing.requirements;
        let inputs = self.inputs;
        if let Some(burst) = self.burst {
            self.period_check(&burst);
            // Note 2 of figures 47 to 49: "such as after the first data".
            if burst.edges < burst.first + 1 {
                let by = "a burst of a PSRAM interrupted before its first data";
                self.cx.report(Finding::protocol(inputs.adv.net(), now, by));
            }
        }
        if self.access.is_some_and(|access| access.has_written) && !self.bus.is_fixed() {
            // Note 2 of figure 50.
            let by = "a burst of a PSRAM at the variable latency with CE# low since a write";
            self.cx.report(Finding::protocol(inputs.ce.net(), now, by));
        }
        self.setup_check(inputs.ce, required.ce_before_clk, "CE# before CLK rises (tCSP)");
        let is_register = inputs.cre.sample() == Some(true);
        let by = "an input before CLK rises (tSP)";
        for input in [inputs.adv, inputs.we, inputs.cre].into_iter().chain(inputs.address) {
            self.setup_check(input, required.before_clk, by);
        }
        let is_write = inputs.we.sample() == Some(false);
        let address: [Option<bool>; 22] = std::array::from_fn(|bit| {
            let input = inputs.address[bit];
            let is_used = !is_register || is_write || (18..20).contains(&bit);
            if is_used { input.sample() } else { input.bit() }
        });
        let target = Latched { cre: inputs.cre.bit(), address }.target();
        if is_write && inputs.oe.sample() != Some(true) {
            self.undefined("a burst write to a PSRAM with OE# low");
        }
        if !is_write && inputs.bytes.iter().any(|byte| byte.sample() != Some(false)) {
            self.undefined("a burst read of a PSRAM with LB# or UB# high");
        }
        self.writes = [None; 2];
        if let Sequence::Named(_) = self.sequence {
            self.sequence_broken();
        }
        self.sequence = Sequence::Reads(0);
        if let Some(access) = &mut self.access {
            access.is_other = true;
        }
        // A write of the BCR changes only what follows.
        let bus = self.bus;
        let mut first = bus.latency();
        let reached_at = if bus.is_fixed() {
            let address = inputs.address.iter().map(|&input| self.since(input)).max();
            (address.expect("it has address inputs") + self.timing.address_to_output)
                .max(self.adv_low_at + self.timing.adv_to_output)
                .max(self.since(inputs.ce) + self.timing.ce_to_output)
        } else {
            if !is_write {
                first += self.collision(first);
            }
            now + self.timing.burst_to_output
        };
        if let (true, Some(Target::Register(select, value))) = (is_write, target) {
            self.register_select(select, value);
        }
        self.burst = Some(Burst {
            is_write,
            target,
            bus,
            edges: 0,
            first,
            edge_at: now,
            reached_at,
            bytes: [None; 2],
            valid: Time::MAX,
        });
        self.taken = (now, Taken::Address);
        self.wait_update();
    }

    /// For how many clocks more a read waits for a refresh: up to the latency
    /// again (table 6).
    fn collision(&mut self, latency: u32) -> u32 {
        self.reads += 1;
        match self.timing.refresh {
            Refresh::Never => 0,
            Refresh::Always => latency,
            Refresh::Random => {
                let drawn = param::draw(self.seed, "", &self.reads.to_string());
                (drawn % u64::from(latency + 1)) as u32
            }
        }
    }

    fn period_check(&self, burst: &Burst) {
        let now = self.cx.now();
        if now - burst.edge_at < burst.bus.period(&self.timing.requirements) {
            let by = "CLK for the latency (tCLK)";
            self.cx.report(Finding::clock_frequency(self.inputs.clk.net(), now, by));
        }
    }

    /// CLK rises within a burst.
    fn burst_edge(&mut self, burst: &mut Burst) {
        let now = self.cx.now();
        self.period_check(burst);
        burst.edges += 1;
        burst.edge_at = now;
        self.taken = (now, Taken::Nothing);
        if burst.is_write {
            if let Some(n) = burst.edges.checked_sub(burst.first + 1) {
                self.burst_take(burst, n as usize);
            }
        } else if let Some(n) = burst.edges.checked_sub(burst.first) {
            if n > 0 && self.inputs.bytes.iter().any(|byte| byte.sample() != Some(false)) {
                self.undefined("a burst read of a PSRAM with LB# or UB# high");
            }
            burst.bytes = match burst.target {
                Some(Target::Word(_)) => burst
                    .address(n as usize)
                    .map_or([None; 2], |word| self.read(Target::Word(word))),
                Some(register) if n == 0 => self.read(register),
                _ => [None; 2],
            };
            burst.valid = now + self.clock_to_output(burst.bus);
            if n == 0 {
                burst.valid = burst.valid.max(burst.reached_at);
            }
        }
        if burst.end().is_some_and(|end| burst.edges == end + 3) {
            // Note 2 of figures 38 and 45.
            let by = "a burst of a PSRAM three clocks after the end of its row";
            self.cx.report(Finding::protocol(self.inputs.ce.net(), now, by));
        }
    }

    fn clock_to_output(&self, bus: Bus) -> Time {
        if bus.is_longest() {
            self.timing.clock_to_output_longest
        } else {
            self.timing.clock_to_output
        }
    }

    /// Take word `n` of a burst write.
    fn burst_take(&mut self, burst: &Burst, n: usize) {
        if let Some(Target::Register(..)) | None = burst.target {
            return;
        }
        let Some(word) = burst.address(n) else {
            if burst.bus.group().is_some() {
                self.undefined("a burst write to a PSRAM that goes on after it has wrapped");
            }
            return;
        };
        self.taken = (self.cx.now(), Taken::Data);
        let setup = self.timing.requirements.before_clk;
        let by = "the data before CLK rises (tSP)";
        for lane in 0..2 {
            let enable = self.inputs.bytes[lane];
            self.setup_check(enable, setup, by);
            if enable.sample() != Some(false) {
                continue;
            }
            let inputs = self.inputs.lane(lane);
            for input in inputs {
                self.setup_check(input, setup, by);
            }
            self.byte_store(word, lane, byte(inputs.map(In::sample)));
        }
    }

    /// Have WAIT follow the burst after an edge of CLK.
    fn wait_update(&mut self) {
        let Some(burst) = self.burst else { return };
        let is_waiting = burst.is_waiting();
        if is_waiting == self.outputs.is_waiting {
            return;
        }
        self.outputs.is_waiting = is_waiting;
        let now = self.cx.now();
        let level = drive(Some(is_waiting == burst.bus.wait_level()));
        self.outputs.wait_set([
            (now + self.timing.clock_hold, Drive::Unknown),
            (now + self.clock_to_output(burst.bus), level),
        ]);
    }

    /// WE# rises within a burst: the end of a write without a clock, if CLK did
    /// not rise since ADV# fell.
    fn burst_write_check(&self) {
        if self.before.adv == Level::Low && self.clk_high_at.is_none_or(|at| at < self.adv_low_at) {
            self.unmodelled("an asynchronous access of a PSRAM after a burst, with CE# low");
        }
    }

    /// CE# rises: a burst has to have had its first data (page 16), and CE# its
    /// hold time.
    fn burst_end_check(&self, burst: &Burst) {
        let now = self.cx.now();
        let ce = self.inputs.ce.net();
        if now - burst.edge_at < self.timing.requirements.after_clk {
            self.cx.report(Finding::hold_time(ce, now, "CE# after CLK rises (tHD)"));
        }
        if burst.edges < burst.first + 1 {
            let by = "CE# of a PSRAM high before the first data of a burst";
            self.cx.report(Finding::protocol(ce, now, by));
        }
    }

    // ---- the data outputs ----

    /// Drive the data outputs as the inputs and the burst say.
    fn data_drive(&mut self) {
        let now = self.cx.now();
        let Some(access) = self.access.filter(|access| !access.is_ignored) else { return };
        let (timing, inputs, is) = (self.timing, self.inputs, self.before);
        let [oe, we] = [inputs.oe, inputs.we].map(|input| self.since(input));
        if let Some(burst) = self.burst {
            let is_on = !burst.is_write && is.oe != Level::High;
            for lane in 0..2 {
                if !is_on {
                    self.outputs.lanes[lane].turn_off(now + timing.burst_disable);
                    continue;
                }
                self.outputs.lanes[lane].turn_on(
                    now,
                    Shown {
                        low_z: oe + timing.oe_to_low_z,
                        hold: burst.edge_at + timing.clock_hold,
                        valid: if burst.valid == Time::MAX {
                            oe + timing.oe_to_low_z
                        } else {
                            burst.valid.max(oe + timing.burst_oe_to_output)
                        },
                        byte: burst.bytes[lane].filter(|_| is.oe == Level::Low),
                    },
                );
            }
            return;
        }
        let target = self.latched.and_then(|latched| latched.target());
        let is_reading = is.oe == Level::Low && is.we == Level::High;
        if let (true, Some(target)) = (is_reading, target) {
            self.read_note(target);
        }
        let adv_low = self.adv_low_at.max(self.powered_at);
        let page = if self.refreshing.has_pages() {
            timing.page_to_output
        } else {
            timing.address_to_output
        };
        let address = (self.page_since + timing.address_to_output).max(self.column_since + page);
        let changed = self.page_since.max(self.column_since);
        let bytes = match target {
            Some(target) if is_reading => self.read(target),
            _ => [None; 2],
        };
        for lane in 0..2 {
            let enable = self.since(inputs.bytes[lane]);
            let is_off =
                is.oe == Level::High || is.we == Level::Low || is.bytes[lane] == Level::High;
            if is_off {
                self.outputs.lanes[lane].turn_off(now + timing.disable);
                continue;
            }
            self.outputs.lanes[lane].turn_on(
                now,
                Shown {
                    low_z: (access.since + timing.ce_to_low_z)
                        .max(oe + timing.oe_to_low_z)
                        .max(enable + timing.byte_to_low_z)
                        .max(we + timing.we_to_low_z),
                    hold: changed + timing.output_hold,
                    valid: address
                        .max(adv_low + timing.adv_to_output)
                        .max(access.since + timing.ce_to_output)
                        .max(oe + timing.oe_to_output)
                        .max(enable + timing.byte_to_output),
                    byte: bytes[lane].filter(|_| is.bytes[lane] == Level::Low),
                },
            );
        }
    }

    /// Keep what was read without a clock, for the software sequence.
    fn read_note(&mut self, target: Target) {
        let word = match target {
            Target::Word(word) => Some(word),
            Target::Register(..) => None,
        };
        if let Some(access) = &mut self.access {
            // After a write, the access is that.
            if !access.has_written {
                access.is_other |= word.is_none();
                access.read = word;
            }
        }
    }
}

/// The byte of eight bits, if all are known.
fn byte(bits: [Option<bool>; 8]) -> Option<u8> {
    bits.iter().rev().try_fold(0, |byte, bit| Some(byte << 1 | u8::from((*bit)?)))
}

/// The same of a word.
fn word(bits: [Option<bool>; 16]) -> Option<u16> {
    bits.iter().rev().try_fold(0, |word, bit| Some(word << 1 | u16::from((*bit)?)))
}
