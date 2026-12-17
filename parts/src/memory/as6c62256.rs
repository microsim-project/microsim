//! The AS6C62256: a 32K × 8 static RAM.
//!
//! Written from Alliance Memory's AS6C62256 datasheet, revision 1.2, March
//! 2016, by page. Other makers' 62256 behave much the same, with their own
//! timing.
//!
//! The datasheet does not say what the RAM holds at power-up, so every bit
//! is at a level nobody knows until it is written. [`Ram::memory`] shows
//! what it holds.
//!
//! # Reads
//!
//! While CE# and OE# are low and WE# is high, the outputs show the byte at
//! A0 to A14. While CE# or OE# is high, or WE# is low, they are at high
//! impedance (the truth table on page 2, and note 5 on page 6). The
//! datasheet gives only the longest times of a read and the shortest times
//! for the outputs to start driving (page 4), so the model is as slow as it
//! allows, and shows what it does not know as levels nobody knows:
//!
//! - When the address changes while the outputs show a byte, they hold it for
//!   tOH and are then at levels nobody knows. They show the new byte once tAA
//!   has passed since the address last changed, tACE since CE# fell and tOE
//!   since OE# fell.
//! - When the outputs are turned on, they stay at high impedance until tCLZ has
//!   passed since CE# fell, tOLZ since OE# fell and tOW since WE# rose, and are
//!   then at levels nobody knows until the byte is valid.
//! - When CE# or OE# rises, or WE# falls, the outputs are at once at levels
//!   nobody knows, and float once tCHZ, tOHZ or tWHZ has passed, for the first
//!   of them that turned the outputs off. On hardware they float somewhere in
//!   that time.
//! - While CE#, OE# or WE# floats or is at a level nobody knows, and none of
//!   the others turns the outputs off, they are driven to levels nobody knows.
//!   While an address input floats or is at a level nobody knows, or the byte
//!   has bits that were never written, so are those bits.
//!
//! A read cycle shorter than tRC is no finding: the outputs then never show
//! a valid byte.
//!
//! # Writes
//!
//! A write takes place while CE# and WE# are both low, whatever OE# is
//! (note 2 on page 6). It starts when the second of them falls and ends
//! when the first rises, and stores the data at its end at the address at
//! its start. What a write asks of its inputs (page 4) is checked, and what
//! misses it is reported as a
//! [`SetupTime`](microsim_core::FindingKind::SetupTime),
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) or
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) finding:
//!
//! - tWP, WE# low, and tCW, CE# low, before the write ends.
//! - tAW, the address steady before the write ends, and tDW, the data.
//! - tAS, the address steady before the write starts, tWR after it ends, and
//!   tDH, the data after it ends. All three are 0, so on this chip they cannot
//!   be missed.
//! - tWC, the shortest time the address stays the same around a write.
//! - Note 1 on page 6: "WE#, CE# must be high during all address transitions".
//!   Read with note 2, the model takes this to forbid an address change while a
//!   write takes place, and reports it as a hold time missed.
//!
//! An address or data input that floats or is at a level nobody knows when
//! a write takes it is a finding, as is a CE# or WE# that floats or is at a
//! level nobody knows while the other is low.
//!
//! Note 3 on page 6 asks a write with OE# low to give the outputs tWHZ to
//! turn off before the data is driven. The model drives levels nobody knows
//! until then, so data driven sooner is a contention.

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::task::Wait;
use microsim_core::sim::{Sim, State, TaskCx, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

/// How many bytes the chip holds.
pub const BYTES: usize = 1 << 15;

/// The nets the chip's pins are on, by the names of the pin description on
/// page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A14, A0 the least significant.
    pub address: [NetId; 15],
    /// DQ0 to DQ7, DQ0 the least significant.
    pub data: [NetId; 8],
    /// CE#, chip enable, active low.
    pub ce: NetId,
    /// OE#, output enable, active low.
    pub oe: NetId,
    /// WE#, write enable, active low.
    pub we: NetId,
}

/// The times of reads and writes, from the AC characteristics on page 4,
/// and what a write asks of the inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tAA, address access time, at most.
    pub address_to_output: Time,
    /// tACE, chip enable access time, at most.
    pub ce_to_output: Time,
    /// tOE, output enable access time, at most.
    pub oe_to_output: Time,
    /// tCLZ, chip enable to output in low-Z, at least.
    pub ce_to_low_z: Time,
    /// tOLZ, output enable to output in low-Z, at least.
    pub oe_to_low_z: Time,
    /// tOW, output active from end of write, at least.
    pub we_to_low_z: Time,
    /// tCHZ, chip disable to output in high-Z, at most.
    pub ce_to_high_z: Time,
    /// tOHZ, output disable to output in high-Z, at most.
    pub oe_to_high_z: Time,
    /// tWHZ, write to output in high-Z, at most.
    pub we_to_high_z: Time,
    /// tOH, output hold from address change, at least.
    pub output_hold: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// What a write asks of the inputs, from the write cycle on page 4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tWC, write cycle time.
    pub write_cycle: Time,
    /// tAW, address valid to end of write.
    pub address_before_end: Time,
    /// tCW, chip enable to end of write.
    pub ce_before_end: Time,
    /// tAS, address set-up time.
    pub address_before_write: Time,
    /// tWP, write pulse width.
    pub write_pulse: Time,
    /// tWR, write recovery time.
    pub address_after_end: Time,
    /// tDW, data to write time overlap.
    pub data_before_end: Time,
    /// tDH, data hold from end of write time.
    pub data_after_end: Time,
}

impl Requirements {
    /// The AS6C62256-55's.
    pub const AS6C62256_55: Requirements = Requirements {
        write_cycle: Time::from_ns(55),
        address_before_end: Time::from_ns(50),
        ce_before_end: Time::from_ns(50),
        address_before_write: Time::ZERO,
        write_pulse: Time::from_ns(45),
        address_after_end: Time::ZERO,
        data_before_end: Time::from_ns(25),
        data_after_end: Time::ZERO,
    };
}

impl Timing {
    /// The AS6C62256-55.
    pub const AS6C62256_55: Timing = Timing {
        address_to_output: Time::from_ns(55),
        ce_to_output: Time::from_ns(55),
        oe_to_output: Time::from_ns(30),
        ce_to_low_z: Time::from_ns(10),
        oe_to_low_z: Time::from_ns(5),
        we_to_low_z: Time::from_ns(5),
        ce_to_high_z: Time::from_ns(20),
        oe_to_high_z: Time::from_ns(20),
        we_to_high_z: Time::from_ns(20),
        output_hold: Time::from_ns(10),
        requirements: Requirements::AS6C62256_55,
    };
}

/// What findings name the address inputs by.
const ADDRESS: [&str; 15] = [
    "AS6C62256 A0",
    "AS6C62256 A1",
    "AS6C62256 A2",
    "AS6C62256 A3",
    "AS6C62256 A4",
    "AS6C62256 A5",
    "AS6C62256 A6",
    "AS6C62256 A7",
    "AS6C62256 A8",
    "AS6C62256 A9",
    "AS6C62256 A10",
    "AS6C62256 A11",
    "AS6C62256 A12",
    "AS6C62256 A13",
    "AS6C62256 A14",
];

/// What findings name the data inputs and outputs by.
const DATA: [&str; 8] = [
    "AS6C62256 DQ0",
    "AS6C62256 DQ1",
    "AS6C62256 DQ2",
    "AS6C62256 DQ3",
    "AS6C62256 DQ4",
    "AS6C62256 DQ5",
    "AS6C62256 DQ6",
    "AS6C62256 DQ7",
];

/// A byte as the RAM holds it: each bit, if it was ever written.
type Byte = [Option<bool>; 8];

/// An AS6C62256 on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Ram {
    memory: State<Vec<Byte>>,
}

impl Ram {
    /// What the memory holds: each byte, if every one of its bits was
    /// written with a plain 0 or 1.
    pub fn memory(&self, sim: &mut Sim) -> Vec<Option<u8>> {
        sim.with_state(&self.memory, |memory| {
            memory
                .iter()
                .map(|bits| {
                    bits.iter()
                        .enumerate()
                        .try_fold(0, |byte, (bit, value)| Some(byte | u8::from((*value)?) << bit))
                })
                .collect()
        })
    }
}

/// What the outputs do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Outputs {
    /// CE# or OE# is high, or WE# is low.
    Off,
    /// CE# and OE# are low, and WE# is high.
    On,
    /// One of CE#, OE# and WE# is not a plain 0 or 1, and none of the
    /// others turns the outputs off.
    Unclear,
}

fn showing(ce: In, oe: In, we: In) -> Outputs {
    match (ce.bit(), oe.bit(), we.bit()) {
        (Some(true), _, _) | (_, Some(true), _) | (_, _, Some(false)) => Outputs::Off,
        (Some(false), Some(false), Some(true)) => Outputs::On,
        _ => Outputs::Unclear,
    }
}

/// A write taking place.
#[derive(Clone, Copy, Debug)]
struct Write {
    /// The address it writes to, unless an address input was unclear.
    address: Option<usize>,
    /// When CE# and WE# fell.
    ce_low_since: Time,
    we_low_since: Time,
}

/// Put an AS6C62256 on the board, holding nothing written yet.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) -> Ram {
    let memory = sim.state(vec![[None; 8]; BYTES]);
    let mut chip = As6c62256 {
        address: std::array::from_fn(|bit| In::new(sim, pins.address[bit]).named(ADDRESS[bit])),
        data: std::array::from_fn(|bit| In::new(sim, pins.data[bit]).named(DATA[bit])),
        outputs: (0..8)
            .map(|bit| Out::delayed(sim, pins.data[bit], Time::ZERO).push_pull(sim, DATA[bit]))
            .collect(),
        ce: In::new(sim, pins.ce).named("AS6C62256 CE#"),
        oe: In::new(sim, pins.oe).named("AS6C62256 OE#"),
        we: In::new(sim, pins.we).named("AS6C62256 WE#"),
        timing,
        stored: memory.clone(),
        schedule: VecDeque::new(),
        shown: Outputs::Off,
        write: None,
        ended_at: None,
        address_since: Time::ZERO,
        wrote: false,
        before: Levels {
            address: [Level::Unknown; 15],
            data: [Level::Unknown; 8],
            controls: [Level::Unknown; 3],
        },
    };
    sim.spawn(move |cx| async move {
        chip.power_up(cx);
        loop {
            first(chip.waits(cx)).await;
            chip.step(cx, false);
        }
    });
    Ram { memory }
}

/// The levels of the AS6C62256's inputs at one instant.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Levels {
    address: [Level; 15],
    data: [Level; 8],
    /// CE#, OE# and WE#.
    controls: [Level; 3],
}

/// The inputs of `inputs` whose levels differ between `was` and `is`.
fn changed(inputs: &[In], was: &[Level], is: &[Level]) -> Vec<In> {
    inputs
        .iter()
        .zip(was.iter().zip(is))
        .filter(|(_, (was, is))| was != is)
        .map(|(input, _)| *input)
        .collect()
}

/// An AS6C62256 on the board: its pins, its memory and what its task has
/// seen of its inputs.
struct As6c62256 {
    address: [In; 15],
    data: [In; 8],
    outputs: Vec<Out>,
    ce: In,
    oe: In,
    we: In,
    timing: Timing,
    stored: State<Vec<Byte>>,
    /// What the outputs are to drive next, and when, in order.
    schedule: VecDeque<(Time, [Drive; 8])>,
    /// What the outputs were last set to do.
    shown: Outputs,
    write: Option<Write>,
    /// When the last write ended.
    ended_at: Option<Time>,
    /// When the address last changed.
    address_since: Time,
    /// Whether a write ended since the address last changed.
    wrote: bool,
    /// The levels of the inputs before this instant's changes.
    before: Levels,
}

impl As6c62256 {
    /// CE#, OE# and WE#.
    fn controls(&self) -> [In; 3] {
        [self.ce, self.oe, self.we]
    }

    fn levels(&self) -> Levels {
        Levels {
            address: self.address.map(In::level),
            data: self.data.map(In::level),
            controls: self.controls().map(In::level),
        }
    }

    /// What the task waits for: a change of any input, or the next change
    /// of the outputs.
    fn waits(&self, cx: TaskCx) -> Vec<Wait> {
        let inputs = self.address.into_iter().chain(self.data).chain(self.controls());
        let mut waits: Vec<Wait> = inputs.map(In::changed).collect();
        if let Some(&(due, _)) = self.schedule.front() {
            waits.push(cx.until(due));
        }
        waits
    }

    /// Take the inputs as they are from power-up, and drive the outputs.
    fn power_up(&mut self, cx: TaskCx) {
        self.before = self.levels();
        self.step(cx, true);
    }

    /// Act on the inputs' changes at this instant, and on the outputs'
    /// changes that are due. `refresh` drives the outputs even if nothing
    /// changed them.
    fn step(&mut self, cx: TaskCx, refresh: bool) {
        let at = cx.now();
        while let Some(&(_, drives)) = self.schedule.front().filter(|&&(due, _)| due <= at) {
            for (output, drive) in self.outputs.iter_mut().zip(drives) {
                output.drive_after(drive, Time::ZERO);
            }
            self.schedule.pop_front();
        }
        let now = self.levels();
        if !refresh && now == self.before {
            return;
        }
        let before = std::mem::replace(&mut self.before, now);
        // The write: CE# and WE# low.
        let writing = write_pulse(self.ce, self.we);
        if before.address != now.address {
            self.address_changed(cx, before, now, writing);
        }
        self.check_data_hold(cx, before, now);
        match (self.write, writing) {
            (None, true) => self.start_write(cx),
            (Some(write), false) => self.end_write(cx, write),
            _ => {}
        }
        if refresh || before.address != now.address || before.controls != now.controls {
            self.drive_outputs(cx);
        }
    }

    /// Check an address that changed against a write it may be part of, and
    /// start timing the next cycle from it.
    fn address_changed(&mut self, cx: TaskCx, before: Levels, now: Levels, writing: bool) {
        let required = self.timing.requirements;
        let at = cx.now();
        let soon_after = self.ended_at.is_some_and(|edge| at - edge < required.address_after_end);
        for input in changed(&self.address, &before.address, &now.address) {
            if self.write.is_some() && writing {
                let by = "AS6C62256 address while CE# and WE# are low";
                cx.report(Finding::hold_time(input.net(), at, by));
            }
            if soon_after {
                let by = "AS6C62256 tWR, address after the end of write";
                cx.report(Finding::hold_time(input.net(), at, by));
            }
            if self.wrote && at - self.address_since < required.write_cycle {
                let by = "AS6C62256 tWC, write cycle";
                cx.report(Finding::pulse_duration(input.net(), at, by));
            }
        }
        self.address_since = at;
        self.wrote = false;
    }

    /// Report data that changed too soon after the end of a write.
    fn check_data_hold(&self, cx: TaskCx, before: Levels, now: Levels) {
        let at = cx.now();
        let limit = self.timing.requirements.data_after_end;
        if before.data == now.data || !self.ended_at.is_some_and(|edge| at - edge < limit) {
            return;
        }
        for input in changed(&self.data, &before.data, &now.data) {
            let by = "AS6C62256 tDH, data after the end of write";
            cx.report(Finding::hold_time(input.net(), at, by));
        }
    }

    /// Start a write: check the address's set-up time and latch it.
    fn start_write(&mut self, cx: TaskCx) {
        let at = cx.now();
        for input in self.address {
            if at - input.changed_at() < self.timing.requirements.address_before_write {
                let by = "AS6C62256 tAS, address before the write";
                cx.report(Finding::setup_time(input.net(), at, by));
            }
        }
        let latched = self.address.iter().enumerate().try_fold(0, |latched, (bit, input)| {
            Some(latched | usize::from(input.sample()?) << bit)
        });
        self.write = Some(Write {
            address: latched,
            ce_low_since: self.ce.changed_at(),
            we_low_since: self.we.changed_at(),
        });
    }

    /// End a write: check its timing and store the data.
    fn end_write(&mut self, cx: TaskCx, write: Write) {
        let required = self.timing.requirements;
        let at = cx.now();
        if at - write.we_low_since < required.write_pulse {
            let by = "AS6C62256 tWP, write pulse";
            cx.report(Finding::pulse_duration(self.we.net(), at, by));
        }
        if at - write.ce_low_since < required.ce_before_end {
            let by = "AS6C62256 tCW, CE# low before the end of write";
            cx.report(Finding::pulse_duration(self.ce.net(), at, by));
        }
        for input in self.address {
            if at - input.changed_at() < required.address_before_end {
                let by = "AS6C62256 tAW, address before the end of write";
                cx.report(Finding::setup_time(input.net(), at, by));
            }
        }
        for input in self.data {
            if at - input.changed_at() < required.data_before_end {
                let by = "AS6C62256 tDW, data before the end of write";
                cx.report(Finding::setup_time(input.net(), at, by));
            }
        }
        let byte = self.data.map(In::sample);
        if let Some(address) = write.address {
            self.stored.with(|memory| memory[address] = byte);
        }
        self.write = None;
        self.ended_at = Some(at);
        self.wrote = true;
    }

    /// Drive the outputs now, or schedule them, if `when` is later.
    fn drive_at(&mut self, at: Time, when: Time, drives: [Drive; 8]) {
        if when <= at {
            for (output, drive) in self.outputs.iter_mut().zip(drives) {
                output.drive_after(drive, Time::ZERO);
            }
        } else {
            self.schedule.push_back((when, drives));
        }
    }

    /// Schedule the outputs anew, as CE#, OE# and WE# say.
    fn drive_outputs(&mut self, cx: TaskCx) {
        let (timing, at) = (self.timing, cx.now());
        let (ce, oe, we) = (self.ce, self.oe, self.we);
        let showing = showing(ce, oe, we);
        self.schedule.clear();
        match showing {
            Outputs::On => {
                let bits: Byte = match read_address(&self.address) {
                    Some(address) => self.stored.get(|memory| memory[address]),
                    None => [None; 8],
                };
                let valid_at = (self.address_since + timing.address_to_output)
                    .max(ce.changed_at() + timing.ce_to_output)
                    .max(oe.changed_at() + timing.oe_to_output);
                let low_z = (ce.changed_at() + timing.ce_to_low_z)
                    .max(oe.changed_at() + timing.oe_to_low_z)
                    .max(we.changed_at() + timing.we_to_low_z);
                // Outputs that drive already hold what they show for tOH.
                let starts_at = if self.shown == Outputs::On && low_z <= at {
                    at + timing.output_hold
                } else {
                    low_z
                };
                if starts_at < valid_at {
                    self.drive_at(at, starts_at, [Drive::Unknown; 8]);
                }
                self.drive_at(at, valid_at.max(starts_at), bits.map(drive));
            }
            Outputs::Off if self.shown != Outputs::Off => {
                self.drive_at(at, at, [Drive::Unknown; 8]);
                let turned_off = [
                    (ce.bit() == Some(true), ce.changed_at() + timing.ce_to_high_z),
                    (oe.bit() == Some(true), oe.changed_at() + timing.oe_to_high_z),
                    (we.bit() == Some(false), we.changed_at() + timing.we_to_high_z),
                ];
                let floats_at = turned_off
                    .iter()
                    .filter(|(off, _)| *off)
                    .map(|&(_, floats_at)| floats_at)
                    .min()
                    .expect("an input turned the outputs off");
                self.drive_at(at, floats_at.max(at), [Drive::HighZ; 8]);
            }
            Outputs::Off => {}
            Outputs::Unclear => self.drive_at(at, at, [Drive::Unknown; 8]),
        }
        self.shown = showing;
    }
}

/// Whether CE# and WE# make a write: both low. Where one of them floats or
/// is at a level nobody knows while the other is low, it is sampled, which
/// is a finding.
fn write_pulse(ce: In, we: In) -> bool {
    if ce.bit() == Some(true) || we.bit() == Some(true) {
        return false;
    }
    let ce_low = ce.sample() == Some(false);
    let we_low = we.sample() == Some(false);
    ce_low && we_low
}

/// The address A0 to A14 give, if every one is a plain 0 or 1.
fn read_address(address: &[In; 15]) -> Option<usize> {
    address
        .iter()
        .enumerate()
        .try_fold(0, |latched, (bit, input)| Some(latched | usize::from(input.bit()?) << bit))
}

/// The pins of the AS6C62256's 28-pin PDIP and SOP: VCC on 28 and VSS on
/// 14.
pub const PACKAGE: Package = Package::dip(28);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        address: [10, 9, 8, 7, 6, 5, 4, 3, 25, 24, 21, 23, 2, 26, 1].map(&pin),
        data: [11, 12, 13, 15, 16, 17, 18, 19].map(&pin),
        ce: pin(20),
        oe: pin(22),
        we: pin(27),
    }
}

#[cfg(test)]
mod tests;
