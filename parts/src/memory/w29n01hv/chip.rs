//! What the chip does as its inputs change.

use std::collections::VecDeque;

use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::task::Wait;
use microsim_core::sim::{State, TaskCx, Time, first};
use microsim_core::{ComponentFault, Finding};

use super::store::{Change, Store};
use super::{PAGE, PAGES, Timing};
use crate::bits::drive;

// Table 8.1.
const READ: u8 = 0x00;
const READ_START: u8 = 0x30;
const COPY_START: u8 = 0x35;
const READ_ID: u8 = 0x90;
const READ_STATUS: u8 = 0x70;
const RESET: u8 = 0xFF;
const PROGRAM: u8 = 0x80;
const PROGRAM_START: u8 = 0x10;
/// Random Data Input, and Program for Copy Back.
const INPUT: u8 = 0x85;
const ERASE: u8 = 0x60;
const ERASE_START: u8 = 0xD0;
const OUTPUT: u8 = 0x05;
const OUTPUT_START: u8 = 0xE0;
const READ_PARAMETERS: u8 = 0xEC;

/// Table 9.1.
const ID: &[u8] = &[0xEF, 0xF1, 0x00, 0x95, 0x00];
/// Table 9.2.
const ONFI: &[u8] = b"ONFI";

/// A page is programmed that often at most before it is erased: table 10.7.
const PROGRAMS: u32 = 4;

/// Table 9.3 up to the CRC.
fn parameters() -> [u8; 256] {
    let mut page = [0; 256];
    let fields: &[(usize, &[u8])] = &[
        (0, ONFI),
        (4, &[0x02, 0x00, 0x10, 0x00, 0x10, 0x00]),
        (32, b"WINBOND     "),
        (44, b"W29N01HV            "),
        (64, &[0xEF]),
        (80, &[0x00, 0x08, 0x00, 0x00, 0x40, 0x00]),
        (86, &[0x00, 0x02, 0x00, 0x00, 0x10, 0x00]),
        (92, &[0x40, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x01, 0x22, 0x01]),
        (103, &[0x14, 0x00, 0x01, 0x05, 0x01, 0x00, 0x00, 0x04, 0x00, 0x01]),
        (128, &[0x0A, 0x1F, 0x00, 0x00, 0x00, 0xBC, 0x02, 0x10, 0x27, 0x19, 0x00, 0x3C, 0x00]),
        (164, &[0x01, 0x00]),
    ];
    for &(at, bytes) in fields {
        page[at..at + bytes.len()].copy_from_slice(bytes);
    }
    let crc = crc(&page[..254]);
    page[254..].copy_from_slice(&crc.to_le_bytes());
    page
}

/// The CRC of the ONFI specification.
fn crc(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0x4F4E, |crc, &byte| {
        (0..8).fold(crc ^ u16::from(byte) << 8, |crc, _| {
            crc << 1 ^ if crc & 0x8000 != 0 { 0x8005 } else { 0 }
        })
    })
}

#[derive(Clone, Copy)]
pub struct Inputs {
    pub io: [In; 8],
    pub cle: In,
    pub ale: In,
    pub ce: In,
    pub we: In,
    pub re: In,
    pub wp: In,
}

/// The levels of the inputs at one instant.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Levels {
    io: [Level; 8],
    cle: Level,
    ale: Level,
    ce: Level,
    we: Level,
    re: Level,
    wp: Level,
}

impl Inputs {
    fn levels(&self) -> Levels {
        Levels {
            io: self.io.map(In::level),
            cle: self.cle.level(),
            ale: self.ale.level(),
            ce: self.ce.level(),
            we: self.we.level(),
            re: self.re.level(),
            wp: self.wp.level(),
        }
    }
}

/// What the eight outputs do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Shown {
    Off,
    Unknown,
    Byte(u8),
}

impl From<Option<u8>> for Shown {
    fn from(byte: Option<u8>) -> Shown {
        byte.map_or(Shown::Unknown, Shown::Byte)
    }
}

/// The chip's outputs, and what I/O0 to I/O7 will show, in order.
#[derive(Clone)]
pub struct Outputs {
    io: Vec<Out>,
    ready: Out,
    shown: Shown,
    schedule: VecDeque<(Time, Shown)>,
}

impl Outputs {
    pub fn new(io: Vec<Out>, ready: Out) -> Outputs {
        Outputs { io, ready, shown: Shown::Off, schedule: VecDeque::new() }
    }

    fn show(&mut self, shown: Shown) {
        self.shown = shown;
        for (bit, output) in self.io.iter_mut().enumerate() {
            let level = match shown {
                Shown::Off => Drive::HighZ,
                Shown::Unknown => Drive::Unknown,
                Shown::Byte(byte) => drive(Some(byte >> bit & 1 != 0)),
            };
            output.drive_after(level, Time::ZERO);
        }
    }

    fn schedule_set(&mut self, changes: impl IntoIterator<Item = (Time, Shown)>) {
        self.schedule.clear();
        self.schedule.extend(changes);
    }

    /// Make the changes that are due.
    fn due(&mut self, now: Time) {
        while let Some(&(_, shown)) = self.schedule.front().filter(|&&(due, _)| due <= now) {
            self.show(shown);
            self.schedule.pop_front();
        }
    }

    fn ready_set(&mut self, drive: Drive) {
        self.ready.drive_after(drive, Time::ZERO);
    }
}

/// What a read shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reading {
    Nothing,
    Status,
    /// The ID, from a byte on.
    Id(&'static [u8], usize),
    /// The data register, from the column on.
    Data,
}

/// The command that a sequence began with, which the addresses are for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sequence {
    None,
    Read,
    Output,
    Id,
    Parameters,
    Program,
    Input,
    Erase,
}

impl Sequence {
    /// How many address cycles it takes: figures 9-1 to 9-10.
    fn cycles(self) -> usize {
        match self {
            Sequence::None => 0,
            Sequence::Id | Sequence::Parameters => 1,
            Sequence::Output | Sequence::Input | Sequence::Erase => 2,
            Sequence::Read | Sequence::Program => 4,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Operation {
    PowerUp,
    /// A read of a page to the data register.
    Load(usize),
    Parameters,
    Program,
    Erase,
    Reset,
}

/// What the chip is busy with.
#[derive(Clone, Copy, Debug)]
struct Running {
    operation: Operation,
    /// When RY/#BY falls, and whether it has.
    starts: Time,
    is_shown: bool,
    ends: Time,
}

/// The chip while it has power.
pub struct Chip {
    cx: TaskCx,
    inputs: Inputs,
    outputs: Outputs,
    timing: Timing,
    store: State<Store>,
    powered_at: Time,
    before: Levels,
    /// Since when #CE and #WE, and #CE and #RE, are low.
    writes: Option<Time>,
    reads: Option<Time>,
    /// When the last write ended, and when one and a read began and ended.
    written_at: Option<Time>,
    write_began: Option<Time>,
    read_began: Option<Time>,
    read_ended: Option<Time>,
    /// When the last address came.
    addressed_at: Option<Time>,
    reading: Reading,
    sequence: Sequence,
    address: Vec<u8>,
    /// The page that is loaded with data to program.
    target: Option<usize>,
    /// #WP was low as the sequence of a program or an erase began, if one has.
    is_protected: Option<bool>,
    /// The data register, and where its next byte goes to or comes from.
    register: Vec<Option<u8>>,
    column: usize,
    /// The column that the last read began with.
    first: usize,
    /// The data register has a page from Read for Copy Back.
    has_copy: bool,
    has_failed: bool,
    running: Option<Running>,
    ready_at: Time,
}

impl Chip {
    pub fn new(
        cx: TaskCx,
        inputs: Inputs,
        outputs: Outputs,
        timing: Timing,
        store: State<Store>,
    ) -> Chip {
        let now = cx.now();
        let ends = now + timing.cycles.power_up;
        let starts = now + timing.requirements.power_up;
        Chip {
            cx,
            inputs,
            outputs,
            timing,
            store,
            powered_at: now,
            before: inputs.levels(),
            writes: None,
            reads: None,
            written_at: None,
            write_began: None,
            read_began: None,
            read_ended: None,
            addressed_at: None,
            reading: Reading::Nothing,
            // "When the device powers on, 00h command is latched".
            sequence: Sequence::Read,
            address: Vec::new(),
            target: None,
            is_protected: None,
            register: vec![None; PAGE],
            column: 0,
            first: 0,
            has_copy: false,
            has_failed: false,
            running: Some(Running { operation: Operation::PowerUp, starts, is_shown: false, ends }),
            ready_at: ends,
        }
    }

    pub async fn run(mut self) {
        // What a loss of power cut short.
        self.store.with(|store| store.finish(true));
        self.outputs.show(Shown::Off);
        self.outputs.ready_set(Drive::Unknown);
        self.pulses_update();
        loop {
            first(self.waits()).await;
            self.step();
        }
    }

    /// Until when a change of CLE, ALE, #CE and I/O is too soon after #WE rose.
    fn held_until(&self) -> Time {
        self.written_at.map_or(Time::ZERO, |at| at + self.timing.requirements.after_end)
    }

    fn waits(&self) -> Vec<Wait> {
        let Inputs { io, cle, ale, ce, we, re, wp } = self.inputs;
        let mut waits = vec![ce.changed(), wp.changed()];
        if self.before.ce != Level::High {
            waits.extend([we.changed(), re.changed()]);
        }
        if self.cx.now() < self.held_until() {
            waits.extend(io.into_iter().chain([cle, ale]).map(In::changed));
        }
        let running = self
            .running
            .map(|running| if running.is_shown { running.ends } else { running.starts });
        let due = self.outputs.schedule.front().map(|next| next.0);
        waits.extend(running.into_iter().chain(due).min().map(|due| self.cx.until(due)));
        waits
    }

    fn undefined(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Undefined { what });
    }

    fn protocol(&self, by: &'static str) {
        self.cx.report(Finding::protocol(self.inputs.we.net(), self.cx.now(), by));
    }

    /// Report a time since `at` that is shorter than `required`.
    fn setup_check(&self, net: NetId, at: Option<Time>, required: Time, by: &'static str) {
        let now = self.cx.now();
        if at.is_some_and(|at| now - at < required) {
            self.cx.report(Finding::setup_time(net, now, by));
        }
    }

    fn pulse_check(&self, input: In, at: Option<Time>, required: Time, by: &'static str) {
        let now = self.cx.now();
        if at.is_some_and(|at| now - at < required) {
            self.cx.report(Finding::pulse_duration(input.net(), now, by));
        }
    }

    /// Since when an input has its level, or the power is on.
    fn since(&self, input: In) -> Option<Time> {
        Some(input.changed_at().max(self.powered_at))
    }

    /// Act on the inputs' changes at this instant, and on what is due.
    fn step(&mut self) {
        let now = self.cx.now();
        self.running_update();
        let is = self.inputs.levels();
        let was = std::mem::replace(&mut self.before, is);
        if was != is {
            self.hold_check(&was, &is);
            if was.wp != is.wp && self.is_protected.is_some() {
                self.undefined("a change of #WP during a program or an erase of a W29N01HV");
            }
            self.pulses_update();
        }
        self.outputs.due(now);
    }

    /// Report the inputs that changed too soon after #WE rose.
    fn hold_check(&self, was: &Levels, is: &Levels) {
        let now = self.cx.now();
        if now >= self.held_until() || self.written_at == Some(now) {
            return;
        }
        let Inputs { io, cle, ale, ce, .. } = self.inputs;
        let controls = [
            (cle, was.cle != is.cle, "CLE after #WE rises (tCLH)"),
            (ale, was.ale != is.ale, "ALE after #WE rises (tALH)"),
            (ce, was.ce != is.ce, "#CE after #WE rises (tCH)"),
        ];
        let data = (0..8)
            .map(|bit| (io[bit], was.io[bit] != is.io[bit], "the data after #WE rises (tDH)"));
        for (input, _, by) in controls.into_iter().chain(data).filter(|&(_, changed, _)| changed) {
            self.cx.report(Finding::hold_time(input.net(), now, by));
        }
    }

    // ---- the cycles on the bus ----

    /// Begin and end the cycles of #WE and #RE.
    fn pulses_update(&mut self) {
        let now = self.cx.now();
        let Levels { ce, we, re, .. } = self.before;
        let (writes, reads) = (we == Level::Low, re == Level::Low);
        // A level of #CE that nobody knows is a finding with the first cycle.
        let is_selected = match ce {
            Level::High => false,
            Level::Low => true,
            _ => (writes || reads) && self.inputs.ce.is_high(),
        };
        match (self.writes, is_selected && writes) {
            (None, true) => self.write_begin(),
            (Some(began), false) => {
                self.writes = None;
                if we == Level::Low {
                    let by = "#CE after #WE rises (tCH)";
                    self.cx.report(Finding::hold_time(self.inputs.ce.net(), now, by));
                } else if self.inputs.we.sample().is_some() {
                    self.written_at = Some(now);
                    self.latch(began);
                }
            }
            _ => {}
        }
        match (self.reads, is_selected && reads) {
            (None, true) => self.read_begin(),
            (Some(began), false) => self.read_end(began, ce == Level::High),
            _ if ce == Level::High && !self.outputs.schedule.is_empty() => self.float_sooner(),
            _ => {}
        }
        if self.writes.is_some() && self.reads.is_some() {
            self.undefined("#WE and #RE of a W29N01HV low together");
        }
    }

    fn write_begin(&mut self) {
        let required = self.timing.requirements;
        let we = self.inputs.we;
        self.pulse_check(we, self.write_began, required.cycle, "a write cycle (tWC)");
        self.pulse_check(we, self.written_at, required.gap, "#WE high (tWH)");
        let by = "#RE high before #WE falls (tRHW)";
        self.setup_check(we.net(), self.read_ended, required.read_to_write, by);
        self.writes = Some(self.cx.now());
        self.write_began = self.writes;
    }

    /// Take what is on the bus as #WE rises: table 7.1.
    fn latch(&mut self, began: Time) {
        let required = self.timing.requirements;
        let Inputs { io, cle, ale, ce, we, .. } = self.inputs;
        self.pulse_check(we, Some(began), required.pulse, "#WE low (tWP)");
        if ce.level() == Level::Low {
            let by = "#CE before #WE rises (tCS)";
            self.setup_check(ce.net(), self.since(ce), required.ce_before_end, by);
        }
        for (input, by) in
            [(cle, "CLE before #WE rises (tCLS)"), (ale, "ALE before #WE rises (tALS)")]
        {
            self.setup_check(input.net(), self.since(input), required.latch_before_end, by);
        }
        for input in io {
            let by = "the data before #WE rises (tDS)";
            self.setup_check(input.net(), self.since(input), required.data_before_end, by);
        }
        let bits = io.map(In::sample);
        let byte = bits.iter().rev().try_fold(0, |byte, &bit| Some(byte << 1 | u8::from(bit?)));
        match (cle.sample(), ale.sample(), byte) {
            (Some(true), Some(true), _) => {
                self.undefined("CLE and ALE of a W29N01HV high together");
            }
            (Some(true), Some(false), Some(command)) => self.command(command),
            (Some(false), Some(true), Some(address)) => self.address(address),
            (Some(false), Some(false), byte) => self.data(byte),
            // A finding already.
            _ => {}
        }
    }

    fn read_begin(&mut self) {
        let now = self.cx.now();
        let required = self.timing.requirements;
        let Inputs { cle, ale, re, .. } = self.inputs;
        self.pulse_check(re, self.read_began, required.cycle, "a read cycle (tRC)");
        self.pulse_check(re, self.read_ended, required.gap, "#RE high (tREH)");
        let by = "#WE high before #RE falls (tWHR)";
        self.setup_check(re.net(), self.written_at, required.write_to_read, by);
        for (input, by) in
            [(cle, "CLE low before #RE falls (tCLR)"), (ale, "ALE low before #RE falls (tAR)")]
        {
            if input.is_high() {
                self.undefined("a read of a W29N01HV with CLE or ALE high");
            }
            self.setup_check(re.net(), self.since(input), required.latch_to_read, by);
        }
        if self.reading == Reading::Data && self.running.is_none() {
            let by = "RY/#BY high before #RE falls (tRR)";
            self.setup_check(re.net(), Some(self.ready_at), required.ready_to_read, by);
        }
        self.reads = Some(now);
        self.read_began = self.reads;
        let ce_since = self.since(self.inputs.ce).unwrap_or(now);
        let valid = (now + self.timing.re_to_output).max(ce_since + self.timing.ce_to_output);
        // What the cycle before showed holds for tRLOH.
        self.outputs.due(now);
        let is_held = matches!(self.outputs.shown, Shown::Byte(_));
        let holds = if is_held { now + self.timing.output_hold_low } else { now };
        let byte = self.byte_next();
        self.outputs.schedule_set([(holds, Shown::Unknown), (valid, byte.into())]);
    }

    fn read_end(&mut self, began: Time, is_deselected: bool) {
        let now = self.cx.now();
        let required = self.timing.requirements;
        self.reads = None;
        self.read_ended = Some(now);
        self.pulse_check(self.inputs.re, Some(began), required.pulse, "#RE low (tRP)");
        self.outputs.due(now);
        let is_held = matches!(self.outputs.shown, Shown::Byte(_));
        let holds = if is_held { now + self.timing.output_hold } else { now };
        let floats = if is_deselected { self.timing.ce_disable } else { self.timing.re_disable };
        self.outputs.schedule_set([(holds, Shown::Unknown), (now + floats, Shown::Off)]);
    }

    /// #CE rose after #RE, and the outputs float tCHZ later, if not before.
    fn float_sooner(&mut self) {
        let floats = self.cx.now() + self.timing.ce_disable;
        for (due, _) in &mut self.outputs.schedule {
            *due = (*due).min(floats);
        }
    }

    /// The byte that a cycle of #RE shows, if anybody knows it.
    fn byte_next(&mut self) -> Option<u8> {
        match self.reading {
            Reading::Nothing => None,
            Reading::Status => Some(self.status()),
            Reading::Id(bytes, next) => {
                self.reading = Reading::Id(bytes, next + 1);
                bytes.get(next).copied()
            }
            Reading::Data if self.running.is_some() => None,
            Reading::Data => {
                let byte = self.register.get(self.column).copied().flatten();
                self.column += 1;
                byte
            }
        }
    }

    /// Table 9.4.
    fn status(&self) -> u8 {
        let is_ready = self.running.is_none_or(|running| {
            running.operation != Operation::PowerUp && self.cx.now() < running.starts
        });
        let is_writable = self.inputs.wp.is_high();
        let ready = if is_ready { 0x60 } else { 0 };
        u8::from(is_writable) << 7 | ready | u8::from(self.has_failed)
    }

    // ---- what the chip is busy with ----

    /// Begin or end what the chip is busy with, if that is due.
    fn running_update(&mut self) {
        let now = self.cx.now();
        let Some(running) = &mut self.running else { return };
        if !running.is_shown && now >= running.starts {
            running.is_shown = true;
            self.outputs.ready_set(Drive::Low);
        } else if now >= running.ends {
            let operation = running.operation;
            self.running = None;
            self.finish(operation);
            self.ready_at = now;
            self.outputs.ready_set(Drive::HighZ);
        } else {
            return;
        }
        // "#RE does not need to be toggled for Status Register read."
        if self.reads.is_some() && self.reading == Reading::Status {
            let status = Shown::Byte(self.status());
            match self.outputs.schedule.back_mut() {
                Some((_, shown)) => *shown = status,
                None => self.outputs.show(status),
            }
        }
    }

    fn finish(&mut self, operation: Operation) {
        match operation {
            Operation::Load(page) => self.register = self.store.get(|store| store.page(page)),
            Operation::Parameters => {
                let copies = parameters().into_iter().cycle().map(Some).take(2048);
                self.register = copies.chain([None; PAGE - 2048]).collect();
            }
            Operation::Program | Operation::Erase => {
                self.has_failed = self.store.with(|store| store.finish(false));
                self.is_protected = None;
            }
            Operation::PowerUp | Operation::Reset => {}
        }
    }

    fn start(&mut self, operation: Operation, lasts: Time) {
        let starts = self.cx.now() + self.timing.write_to_busy;
        self.running = Some(Running { operation, starts, is_shown: false, ends: starts + lasts });
        self.sequence = Sequence::None;
        self.has_failed = false;
    }

    /// Whether the chip is too busy for `command`, or for an address or data,
    /// which is a finding.
    fn refuses(&self, command: Option<u8>) -> bool {
        let now = self.cx.now();
        let Some(running) = self.running else { return false };
        let by = match running.operation {
            Operation::PowerUp if now < running.starts => {
                "a W29N01HV less than 1 ms after power-up (section 10.3)"
            }
            _ if now < running.starts => "a W29N01HV that is about to be busy (tWB)",
            _ if matches!(command, Some(READ_STATUS | RESET)) => return false,
            _ => "a W29N01HV that is busy",
        };
        self.cx.report(Finding::busy(now, by));
        true
    }

    // ---- commands ----

    /// Whether the command before was `sequence`, with all of its addresses.
    fn is_after(&self, sequence: Sequence) -> bool {
        self.sequence == sequence && self.address.len() == sequence.cycles()
    }

    fn sequence_begin(&mut self, sequence: Sequence) {
        self.sequence = sequence;
        self.address.clear();
    }

    fn command(&mut self, command: u8) {
        if self.refuses(Some(command)) {
            return;
        }
        if !matches!(command, INPUT | PROGRAM_START | ERASE_START | READ_STATUS) {
            // It gives up a program or an erase that has not started.
            self.target = None;
            if self.running.is_none() {
                self.is_protected = None;
            }
        }
        let cycles = self.timing.cycles;
        match command {
            READ => {
                self.sequence_begin(Sequence::Read);
                self.reading = Reading::Data;
                self.column = self.first;
            }
            READ_START | COPY_START if self.is_after(Sequence::Read) => {
                let (column, page) = (self.column_taken(), self.page_taken(2));
                (self.column, self.first) = (column, column);
                self.reading = Reading::Data;
                self.has_copy = command == COPY_START;
                self.start(Operation::Load(page), cycles.read);
            }
            OUTPUT => self.sequence_begin(Sequence::Output),
            OUTPUT_START if self.is_after(Sequence::Output) => {
                self.column = self.column_taken();
                self.reading = Reading::Data;
                self.sequence = Sequence::None;
            }
            READ_ID => self.sequence_begin(Sequence::Id),
            READ_PARAMETERS => self.sequence_begin(Sequence::Parameters),
            READ_STATUS => self.reading = Reading::Status,
            RESET => self.reset(),
            PROGRAM => {
                self.sequence_begin(Sequence::Program);
                self.protection_take();
                self.register = vec![Some(0xFF); PAGE];
                self.has_copy = false;
            }
            INPUT if self.target.is_some() => self.sequence_begin(Sequence::Input),
            INPUT if self.has_copy => {
                self.sequence_begin(Sequence::Program);
                self.protection_take();
            }
            PROGRAM_START if self.is_after(Sequence::Program) || self.is_after(Sequence::Input) => {
                self.program();
            }
            ERASE => {
                self.sequence_begin(Sequence::Erase);
                self.protection_take();
            }
            ERASE_START if self.is_after(Sequence::Erase) => {
                let block = self.page_taken(0) / PAGES;
                self.change(Operation::Erase, Change::Erase(block), cycles.erase);
            }
            READ_START | COPY_START | OUTPUT_START | INPUT | PROGRAM_START | ERASE_START => {
                self.undefined("a command of a W29N01HV out of its sequence");
            }
            // "considered as undefined and are prohibited as inputs"
            _ => self.undefined("a command that the W29N01HV does not have"),
        }
    }

    /// Note whether #WP protects the memory from the program or the erase that
    /// begins: section 9.6.
    fn protection_take(&mut self) {
        let wp = self.inputs.wp;
        let by = "#WP before #WE rises (tWW)";
        let required = self.timing.requirements.protect_before_end;
        self.setup_check(wp.net(), self.since(wp), required, by);
        self.is_protected = Some(!wp.is_high());
    }

    /// The column of the first two address cycles: table 6.1.
    fn column_taken(&self) -> usize {
        let column = usize::from(self.address[0]) | usize::from(self.address[1]) << 8;
        if column >= PAGE {
            self.undefined("a column that the W29N01HV does not have");
        }
        column % PAGE
    }

    /// The page of the two address cycles from `at` on.
    fn page_taken(&self, at: usize) -> usize {
        usize::from(self.address[at]) | usize::from(self.address[at + 1]) << 8
    }

    fn address(&mut self, address: u8) {
        if self.refuses(None) {
            return;
        }
        if self.sequence == Sequence::None {
            self.undefined("an address of a W29N01HV without a command that takes one");
            return;
        }
        // "The device ignores any additional address inputs".
        if self.address.len() == self.sequence.cycles() {
            return;
        }
        self.address.push(address);
        self.addressed_at = Some(self.cx.now());
        if !self.is_after(self.sequence) {
            return;
        }
        match self.sequence {
            Sequence::Program => {
                self.column = self.column_taken();
                self.target = Some(self.page_taken(2));
            }
            Sequence::Input => self.column = self.column_taken(),
            Sequence::Id => {
                self.reading = match address {
                    0x00 => Reading::Id(ID, 0),
                    0x20 => Reading::Id(ONFI, 0),
                    _ => return self.undefined("Read ID of a W29N01HV from another address"),
                };
            }
            Sequence::Parameters => {
                if address != 0 {
                    self.undefined("Read Parameter Page of a W29N01HV from another address");
                }
                (self.column, self.first) = (0, 0);
                self.reading = Reading::Data;
                self.has_copy = false;
                self.start(Operation::Parameters, self.timing.cycles.read);
            }
            Sequence::None | Sequence::Read | Sequence::Output | Sequence::Erase => {}
        }
    }

    /// Take a byte of data, of which the finding is made if nobody knows it.
    fn data(&mut self, byte: Option<u8>) {
        if self.refuses(None) {
            return;
        }
        if !self.is_after(Sequence::Program) && !self.is_after(Sequence::Input) {
            self.undefined("data for a W29N01HV without a program");
            return;
        }
        let by = "the last address before the first data (tADL)";
        let required = self.timing.requirements.address_to_data;
        let addressed_at = self.addressed_at.take();
        self.setup_check(self.inputs.we.net(), addressed_at, required, by);
        match self.register.get_mut(self.column) {
            Some(place) => *place = byte,
            None => self.undefined("more data for a W29N01HV than a page takes"),
        }
        self.column += 1;
    }

    fn program(&mut self) {
        let page = self.target.take().expect("the sequence had a page");
        let data = self.register.clone();
        if self.is_protected == Some(false) {
            let held = self.store.get(|store| store.page(page));
            // A bit that is 0 in both.
            let is_twice = held.iter().zip(&data).any(|(&held, &data)| {
                held.zip(data).is_some_and(|(held, data)| held | data != 0xFF)
            });
            if self.store.get(|store| store.programs(page)) >= PROGRAMS {
                self.protocol("more than 4 programs of a page without an erase (NoP)");
            }
            if is_twice {
                self.protocol("a program of bits that are programmed already (section 9.2.1)");
            }
            if self.store.get(|store| store.is_out_of_order(page)) {
                self.protocol("a program of a page before one that is programmed (section 12.4)");
            }
        }
        self.has_copy = false;
        self.change(Operation::Program, Change::Program(page, data), self.timing.cycles.program);
    }

    /// Start a program or an erase, unless #WP keeps it from happening: RY/#BY
    /// stays high in figures 9-13, 9-15 and 9-17.
    fn change(&mut self, operation: Operation, change: Change, lasts: Time) {
        self.reading = Reading::Nothing;
        if self.is_protected == Some(true) {
            (self.sequence, self.has_failed, self.is_protected) = (Sequence::None, false, None);
            return;
        }
        self.store.with(|store| store.change = Some(change));
        self.start(operation, lasts);
    }

    /// Section 9.5.1, and table 10.6 for how long it takes.
    fn reset(&mut self) {
        let now = self.cx.now();
        let [idle, program, erase] = self.timing.cycles.reset;
        let (lasts, ends) = match self.running {
            Some(Running { operation: Operation::Program, .. }) => (program, now),
            Some(Running { operation: Operation::Erase, .. }) => (erase, now),
            // The power-up is not over sooner.
            Some(Running { operation: Operation::PowerUp | Operation::Reset, ends, .. }) => {
                (idle, ends)
            }
            _ => (idle, now),
        };
        let is_low = self.running.is_some();
        self.store.with(|store| store.finish(true));
        self.start(Operation::Reset, lasts);
        let running = self.running.as_mut().expect("the reset goes on");
        running.ends = running.ends.max(ends);
        if is_low {
            running.starts = now;
            running.is_shown = true;
        }
        self.register = vec![None; PAGE];
        (self.reading, self.is_protected, self.has_copy) = (Reading::Nothing, None, false);
    }
}
