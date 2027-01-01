//! The AT28C16: a 2K × 8 parallel EEPROM, read like a static RAM.
//!
//! Written from Atmel's AT28C16 datasheet, 0540B, October 1998. Other
//! makers' 28C16 behave much the same, with their own timing.
//!
//! # Reads
//!
//! While CE and OE are low and WE is high, the outputs show the byte at
//! A0 to A10. While CE or OE is high, they are at high impedance (page 3,
//! and the operating modes on page 4). The datasheet gives only the longest
//! times of a read (page 5), so the model is as slow as it allows, and
//! shows what it does not know as levels nobody knows:
//!
//! - When the address, CE or OE changes, the outputs are at once at levels
//!   nobody knows, as tOH, how long the old data holds, is 0. They show the
//!   byte once tACC has passed since the address last changed, tCE since CE
//!   fell and tOE since OE fell.
//! - When CE or OE rises, the outputs are at levels nobody knows until tDF, 50
//!   ns, has passed, and float from then. On hardware they float somewhere in
//!   that time.
//! - When the outputs are enabled, they leave high impedance at once. tOE has a
//!   minimum of 10 ns, which says when the data may come at the earliest, not
//!   when the outputs start to drive.
//! - With CE and OE low and WE low as well, or while CE, OE or WE floats or is
//!   at a level nobody knows, the datasheet does not say what the outputs do:
//!   they are driven to levels nobody knows.
//! - While an address input floats or is at a level nobody knows, so is the
//!   byte that the outputs show.
//!
//! # Writes
//!
//! A byte write is a low pulse on WE or CE, while the other is low and OE
//! is high: the address is latched when the pulse starts and the data when
//! it ends (page 3). The chip then writes the byte by itself, which takes
//! tWC from the start of the pulse (page 6). The datasheet gives tWC as
//! typically half of its maximum, which is 1 ms for the AT28C16 and 200 µs
//! for the AT28C16E, and no minimum. While it
//! writes, a read is a DATA polling: I/O7 shows the complement of the bit
//! being written to it, and the other outputs are "indeterminate" (page
//! 3), here driven to levels nobody knows. The datasheet does not limit
//! the polling to the address being written, so the model shows it at any
//! address.
//!
//! What a write asks of its inputs (page 6) is checked, and what misses it
//! is reported as a
//! [`SetupTime`](microsim_core::FindingKind::SetupTime),
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) or
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) finding.
//! tCS and tCH, from CE to WE and back, are 0, so they cannot be missed. A
//! write started while the last is still being written is a
//! [`Busy`](microsim_core::FindingKind::Busy) finding, and is ignored, as
//! the datasheet says to wait for its end (page 3). So is a write in the
//! first 5 ms, as the chip waits for that long after power-up before it
//! allows writes: the datasheet gives 5 ms as typical and no maximum, so
//! the model takes it, from when the power comes. An address or
//! data input that floats or is at a level nobody knows when a write
//! latches it is a finding too, as is a CE, OE or WE that floats or is at a
//! level nobody knows while the others would make a write of it.
//!
//! Chip clear and the extra 32 bytes for device identification need 12 V
//! on OE or A9 (page 3). The simulation has only logic levels, so they
//! cannot happen.
//!
//! # Power
//!
//! The memory keeps what it holds without power. The datasheet does not say
//! what a write does that a loss of power cuts short, so the run stops when
//! the power returns after one.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::task::Wait;
use microsim_core::sim::{Builder, Sim, State, TaskCx, Time, first};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, Finding};

use crate::bits::drive;
use crate::description::{Column, Contents, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

/// The outputs, from "DC Characteristics". The datasheet gives no maximum
/// current.
const OUTPUT: Output =
    Output::new(&[Voltages::new(4_500, Loaded::limit(400, 2_100), Loaded::limit(2_400, 400))]);

/// How many bytes the chip holds.
pub const BYTES: usize = 2048;

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A10, A0 the least significant.
    pub address: [NetId; 11],
    /// I/O0 to I/O7, I/O0 the least significant.
    pub data: [NetId; 8],
    /// CE, chip enable, active low.
    pub ce: NetId,
    /// OE, output enable, active low.
    pub oe: NetId,
    /// WE, write enable, active low.
    pub we: NetId,
}

/// The times of reads and writes, from the datasheet's AC characteristics
/// (pages 5 and 6), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tACC, address to output delay, at most.
    pub address_to_output: Time,
    /// tCE, CE to output delay, at most.
    pub ce_to_output: Time,
    /// tOE, OE to output delay, at most.
    pub oe_to_output: Time,
    /// tDF, CE or OE high to output float, at most.
    pub output_float: Time,
    /// tWC, write cycle time, at most.
    pub write_cycle: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// What a write asks of the inputs, from the AC write characteristics
/// (page 6), and the delay before writes are allowed after power-up
/// (page 3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tAS, the address steady before the write pulse starts.
    pub address_before_write: Time,
    /// tOES, OE high before the write pulse starts.
    pub oe_before_write: Time,
    /// tAH, the address steady after the write pulse starts.
    pub address_after_write: Time,
    /// tWP, the shortest write pulse.
    pub write_pulse_min: Time,
    /// tWP, the longest write pulse.
    pub write_pulse_max: Time,
    /// tDS, the data steady before the write pulse ends.
    pub data_before_end: Time,
    /// tDH, the data steady after the write pulse ends.
    pub data_after_end: Time,
    /// tOEH, OE high after the write pulse ends.
    pub oe_after_end: Time,
    /// How long after power-up writes are inhibited, typically.
    pub power_on_delay: Time,
}

impl Requirements {
    /// The AT28C16's and the AT28C16E's.
    pub const AT28C16: Requirements = Requirements {
        address_before_write: Time::from_ns(10),
        oe_before_write: Time::from_ns(10),
        address_after_write: Time::from_ns(50),
        write_pulse_min: Time::from_ns(100),
        write_pulse_max: Time::from_ns(1000),
        data_before_end: Time::from_ns(50),
        data_after_end: Time::from_ns(10),
        oe_after_end: Time::from_ns(10),
        power_on_delay: Time::from_ms(5),
    };
}

impl Timing {
    /// The AT28C16-15.
    pub const AT28C16_15: Timing = Timing {
        address_to_output: Time::from_ns(150),
        ce_to_output: Time::from_ns(150),
        oe_to_output: Time::from_ns(70),
        output_float: Time::from_ns(50),
        write_cycle: Time::from_ms(1),
        requirements: Requirements::AT28C16,
    };

    /// The AT28C16E-15, with its faster byte write.
    pub const AT28C16E_15: Timing =
        Timing { write_cycle: Time::from_us(200), ..Timing::AT28C16_15 };

    /// The times of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    pub fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            address_to_output: time("tACC"),
            ce_to_output: time("tCE"),
            oe_to_output: time("tOE"),
            output_float: time("tDF"),
            write_cycle: time("tWC"),
            requirements: Requirements::AT28C16,
        }
    }
}

/// What the chip holds.
#[derive(Clone, Debug)]
struct Memory {
    bytes: Vec<u8>,
    /// Whether a write has started and not ended, which a loss of power cuts
    /// short.
    writing: bool,
}

/// What findings name the address inputs by.
const ADDRESS: [&str; 11] = ["A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "A9", "A10"];

/// What findings name the data inputs and outputs by.
const DATA: [&str; 8] = ["I/O0", "I/O1", "I/O2", "I/O3", "I/O4", "I/O5", "I/O6", "I/O7"];

/// An AT28C16 on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Eeprom {
    memory: State<Memory>,
}

impl Eeprom {
    /// What the memory holds. A byte still being written is not in it yet.
    pub fn memory(&self, sim: &mut Sim) -> Vec<u8> {
        sim.with_state(&self.memory, |memory| memory.bytes.clone())
    }
}

/// What the outputs do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Outputs {
    /// CE or OE is high.
    Disabled,
    /// CE and OE are low, and WE is high.
    Enabled,
    /// The datasheet does not say.
    Unclear,
}

/// A write the chip is busy with.
#[derive(Clone, Copy, Debug)]
struct Cycle {
    ends: Time,
    address: usize,
    byte: u8,
}

/// Put an AT28C16 on the board, holding `memory`.
///
/// The datasheet does not say what a new chip holds, so the test says.
///
/// # Panics
///
/// If `memory` is not [`BYTES`] long.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing, memory: Vec<u8>) -> Eeprom {
    let through = OUTPUT.of(sim);
    assert_eq!(memory.len(), BYTES, "an AT28C16 holds {BYTES} bytes");
    let memory = sim.state(Memory { bytes: memory, writing: false });
    let chip = At28c16 {
        address: std::array::from_fn(|bit| In::new(sim, pins.address[bit]).named(ADDRESS[bit])),
        data: std::array::from_fn(|bit| In::new(sim, pins.data[bit]).named(DATA[bit])),
        outputs: (0..8)
            .map(|bit| {
                Out::delayed(sim, pins.data[bit], Time::ZERO, &through).push_pull(sim, DATA[bit])
            })
            .collect(),
        ce: In::new(sim, pins.ce).named("CE"),
        oe: In::new(sim, pins.oe).named("OE"),
        we: In::new(sim, pins.we).named("WE"),
        timing,
        powered_at: sim.now(),
        stored: memory.clone(),
        shown: Outputs::Disabled,
        pulse: None,
        started_at: None,
        ended_at: None,
        cycle: None,
        before: Levels {
            address: [Level::Unknown; 11],
            data: [Level::Unknown; 8],
            controls: [Level::Unknown; 3],
        },
    };
    sim.powered_spawn(move |cx| {
        let mut chip = chip.clone();
        async move {
            chip.power_up(cx);
            loop {
                first(chip.waits(cx)).await;
                chip.step(cx, false);
            }
        }
    });
    Eeprom { memory }
}

/// The levels of the AT28C16's inputs at one instant.
#[derive(Clone, Copy)]
struct Levels {
    address: [Level; 11],
    data: [Level; 8],
    /// CE, OE and WE.
    controls: [Level; 3],
}

/// A write pulse in progress.
#[derive(Clone, Copy, Debug)]
struct Pulse {
    started: Time,
    /// The address it latched, unless the write is ignored.
    latched: Option<usize>,
}

/// An AT28C16 on the board: its pins, its memory and what its task has seen
/// of its inputs.
#[derive(Clone)]
struct At28c16 {
    address: [In; 11],
    data: [In; 8],
    outputs: Vec<Out>,
    ce: In,
    oe: In,
    we: In,
    timing: Timing,
    /// When the power came.
    powered_at: Time,
    stored: State<Memory>,
    /// What the outputs were last set to do.
    shown: Outputs,
    pulse: Option<Pulse>,
    /// When the last write pulse started, for the hold time of the address.
    started_at: Option<Time>,
    /// When the last write pulse ended, for the hold times of the data and
    /// OE.
    ended_at: Option<Time>,
    cycle: Option<Cycle>,
    /// The levels of the inputs before this instant's changes.
    before: Levels,
}

impl At28c16 {
    /// CE, OE and WE.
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

    /// What the task waits for: a change of any input, or the end of the
    /// write cycle.
    fn waits(&self, cx: TaskCx) -> Vec<Wait> {
        let inputs = self.address.into_iter().chain(self.data).chain(self.controls());
        let mut waits: Vec<Wait> = inputs.map(In::changed).collect();
        if let Some(cycle) = self.cycle {
            waits.push(cx.until(cycle.ends));
        }
        waits
    }

    /// Take the inputs as they are from power-up, and drive the outputs.
    fn power_up(&mut self, cx: TaskCx) {
        self.powered_at = cx.now();
        if self.stored.get(|memory| memory.writing) {
            cx.fault(ComponentFault::Unmodelled { what: "a write that a loss of power cut short" });
        }
        self.before = self.levels();
        self.step(cx, true);
    }

    /// Act on the inputs' changes at this instant, and on the end of a write
    /// cycle. `refresh` drives the outputs even if nothing changed them.
    fn step(&mut self, cx: TaskCx, refresh: bool) {
        let at = cx.now();
        let now = self.levels();
        let before = std::mem::replace(&mut self.before, now);
        let address_changed = before.address != now.address;
        let [ce_changed, oe_changed, we_changed] =
            std::array::from_fn(|index| before.controls[index] != now.controls[index]);
        let mut refresh = refresh || address_changed || ce_changed || oe_changed || we_changed;

        // The end of a write cycle.
        if let Some(done) = self.cycle.filter(|cycle| cycle.ends <= at) {
            self.stored.with(|memory| {
                memory.bytes[done.address] = done.byte;
                memory.writing = false;
            });
            self.cycle = None;
            refresh = true;
        }
        if address_changed {
            self.address_hold_check(cx, before, now);
        }
        // The write pulse: CE and WE low with OE high.
        match (self.pulse, write_pulse(self.ce, self.oe, self.we)) {
            (None, true) => {
                self.started_at = Some(at);
                self.pulse = Some(Pulse { started: at, latched: self.write_start(cx) });
            }
            (Some(pulse), false) => {
                let ended_by = if we_changed {
                    self.we
                } else if ce_changed {
                    self.ce
                } else {
                    self.oe
                };
                refresh |= self.write_end(cx, pulse, ended_by);
            }
            _ => {}
        }
        self.check_after_pulse(cx, before, now, oe_changed);
        if refresh {
            self.outputs_drive(cx);
        }
    }

    /// Report an address that changed too soon after a write pulse started.
    fn address_hold_check(&self, cx: TaskCx, before: Levels, now: Levels) {
        let at = cx.now();
        let limit = self.timing.requirements.address_after_write;
        if !self.started_at.is_some_and(|edge| at - edge < limit) {
            return;
        }
        for (input, (was, is)) in self.address.iter().zip(before.address.iter().zip(&now.address)) {
            if was != is {
                let by = "tAH, address after the write pulse starts";
                cx.report(Finding::hold_time(input.net(), at, by));
            }
        }
    }

    /// Start a write: check the setup times, and latch the address, unless
    /// the write is to be ignored.
    fn write_start(&mut self, cx: TaskCx) -> Option<usize> {
        let required = self.timing.requirements;
        let at = cx.now();
        for input in self.address {
            if at - input.changed_at() < required.address_before_write {
                let by = "tAS, address before the write pulse starts";
                cx.report(Finding::setup_time(input.net(), at, by));
            }
        }
        if at - self.oe.changed_at() < required.oe_before_write {
            let by = "tOES, OE high before the write pulse starts";
            cx.report(Finding::setup_time(self.oe.net(), at, by));
        }
        if self.cycle.is_some() {
            cx.report(Finding::busy(at, "write cycle"));
            return None;
        }
        if at - self.powered_at < required.power_on_delay {
            cx.report(Finding::busy(at, "power-on delay"));
            return None;
        }
        let mut latched = 0;
        for (bit, input) in self.address.iter().enumerate() {
            latched |= usize::from(input.is_high()) << bit;
        }
        self.stored.with(|memory| memory.writing = true);
        Some(latched)
    }

    /// End a write pulse, which `ended_by` ended: check its timing, and
    /// start the write cycle if the write was not ignored. Gives whether it
    /// started one.
    fn write_end(&mut self, cx: TaskCx, pulse: Pulse, ended_by: In) -> bool {
        let required = self.timing.requirements;
        let at = cx.now();
        self.pulse = None;
        self.ended_at = Some(at);
        let width = at - pulse.started;
        if width < required.write_pulse_min || width > required.write_pulse_max {
            let by = "tWP, write pulse";
            cx.report(Finding::pulse_duration(ended_by.net(), at, by));
        }
        for input in self.data {
            if at - input.changed_at() < required.data_before_end {
                let by = "tDS, data before the write pulse ends";
                cx.report(Finding::setup_time(input.net(), at, by));
            }
        }
        let byte = self
            .data
            .iter()
            .enumerate()
            .fold(0, |byte, (bit, input)| byte | u8::from(input.is_high()) << bit);
        let Some(address) = pulse.latched else { return false };
        let ends = pulse.started + self.timing.write_cycle;
        self.cycle = Some(Cycle { ends, address, byte });
        true
    }

    /// Report data or OE that changed too soon after a write pulse ended,
    /// which may have just ended.
    ///
    /// The chip drives the data pins only with OE low, which tOEH keeps from
    /// happening until tDH has passed.
    fn check_after_pulse(&self, cx: TaskCx, before: Levels, now: Levels, oe_changed: bool) {
        let required = self.timing.requirements;
        let at = cx.now();
        let soon_after = |limit: Time| self.ended_at.is_some_and(|edge| at - edge < limit);
        if before.data != now.data && soon_after(required.data_after_end) {
            for (input, (was, is)) in self.data.iter().zip(before.data.iter().zip(&now.data)) {
                if was != is {
                    let by = "tDH, data after the write pulse ends";
                    cx.report(Finding::hold_time(input.net(), at, by));
                }
            }
        }
        if oe_changed && soon_after(required.oe_after_end) {
            let by = "tOEH, OE high after the write pulse ends";
            cx.report(Finding::hold_time(self.oe.net(), at, by));
        }
    }

    /// Drive the data pins as CE, OE and WE say: the byte at the address,
    /// DATA polling during a write cycle, or nothing.
    fn outputs_drive(&mut self, cx: TaskCx) {
        let timing = self.timing;
        let at = cx.now();
        let showing = match (self.ce.bit(), self.oe.bit(), self.we.bit()) {
            (Some(true), _, _) | (_, Some(true), _) => Outputs::Disabled,
            (Some(false), Some(false), Some(true)) => Outputs::Enabled,
            _ => Outputs::Unclear,
        };
        match showing {
            Outputs::Disabled if self.shown != Outputs::Disabled => {
                for output in &mut self.outputs {
                    output.drive_after(Drive::Unknown, Time::ZERO);
                    output.drive_after(Drive::HighZ, timing.output_float);
                }
            }
            Outputs::Disabled => {}
            Outputs::Unclear => {
                for output in &mut self.outputs {
                    output.drive_after(Drive::Unknown, Time::ZERO);
                }
            }
            Outputs::Enabled => {
                let bits = self.read();
                let changed_at = |inputs: &[In]| {
                    inputs.iter().map(|input| input.changed_at()).max().expect("not empty")
                };
                // The return of the power is a change of every input.
                let since = |changed_at: Time| changed_at.max(self.powered_at);
                let valid_at = (since(changed_at(&self.address)) + timing.address_to_output)
                    .max(since(self.ce.changed_at()) + timing.ce_to_output)
                    .max(since(self.oe.changed_at()) + timing.oe_to_output);
                for (output, bit) in self.outputs.iter_mut().zip(bits) {
                    if valid_at > at {
                        output.drive_after(Drive::Unknown, Time::ZERO);
                        output.drive_after(drive(bit), valid_at - at);
                    } else {
                        output.drive_after(drive(bit), Time::ZERO);
                    }
                }
            }
        }
        self.shown = showing;
    }

    /// What a read gives: the byte at the address, or during a write cycle
    /// the complement of the byte's bit 7, for DATA polling.
    fn read(&self) -> [Option<bool>; 8] {
        if let Some(cycle) = self.cycle {
            let mut bits = [None; 8];
            bits[7] = Some(cycle.byte & 0x80 == 0);
            return bits;
        }
        match address_read(&self.address) {
            Some(address) => {
                let byte = self.stored.get(|memory| memory.bytes[address]);
                std::array::from_fn(|bit| Some(byte >> bit & 1 != 0))
            }
            None => [None; 8],
        }
    }
}

/// Whether CE, OE and WE make a write pulse: CE and WE low with OE high.
/// Where one of them floats or is at a level nobody knows while the others
/// would make a write of it, it is sampled, which is a finding.
fn write_pulse(ce: In, oe: In, we: In) -> bool {
    let active = [(ce, false), (oe, true), (we, false)];
    if active.iter().any(|&(input, level)| input.bit() == Some(!level)) {
        return false;
    }
    let mut writing = true;
    for (input, level) in active {
        writing &= input.sample() == Some(level);
    }
    writing
}

/// The address A0 to A10 give, if every one is a plain 0 or 1.
fn address_read(address: &[In; 11]) -> Option<usize> {
    address
        .iter()
        .enumerate()
        .try_fold(0, |latched, (bit, input)| Some(latched | usize::from(input.bit()?) << bit))
}

/// The pins of its DIP and SOIC packages, from the datasheet's page 1.
const PINS: &[&str] = &[
    "A7", "A6", "A5", "A4", "A3", "A2", "A1", "A0", "I/O0", "I/O1", "I/O2", "GND", "I/O3", "I/O4",
    "I/O5", "I/O6", "I/O7", "CE", "A10", "OE", "WE", "A9", "A8", "VCC",
];

/// What it holds. The datasheet does not say what a new one does.
const CONTENTS: Option<Contents> = Some(Contents { bytes: BYTES, new: None });

/// The column of [`AT28C16_15`], with its times as parameters.
const AT28C16_15_COLUMN: Column = {
    const TIMING: Timing = Timing::AT28C16_15;
    Column {
        from: Voltage::from_mv(4500),
        parameters: Table {
            rows: &[
                Row::at_most("tACC", TIMING.address_to_output),
                Row::at_most("tCE", TIMING.ce_to_output),
                Row::between("tOE", Time::from_ns(10), TIMING.oe_to_output),
                Row::between("tDF", Time::ZERO, TIMING.output_float),
                Row::delay("tWC", Time::from_us(500), TIMING.write_cycle),
            ],
        },
        add: |sim, pin, parameters, contents| {
            let eeprom = add(sim, pinout(pin), Timing::of(parameters, sim), contents.to_vec());
            Some(Handle::new(eeprom))
        },
    }
};

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "0540",
    "B",
    "AT28C16 16K (2K x 8) parallel EEPROM, datasheet",
    "https://ww1.microchip.com/downloads/en/DeviceDoc/doc0540.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tACC", "Delay from the address to the outputs valid"),
    ("tCE", "Delay from CE low to the outputs valid"),
    ("tOE", "Delay from OE low to the outputs valid"),
    ("tDF", "Delay from CE or OE high to the outputs released"),
    ("tWC", "Time of a write cycle"),
];

/// Atmel's AT28C16-15.
///
/// Its names are those of page 9 without the PLCC, its supply that of page 4.
/// It writes a byte in at most 1 ms.
pub static AT28C16_15: Description = Description {
    names: &[
        ("AT28C16-15PC", "24P6"),
        ("AT28C16-15PI", "24P6"),
        ("AT28C16-15SC", "24S"),
        ("AT28C16-15SI", "24S"),
    ],
    pins: PINS,
    supply: Some(Supply::vcc_to_gnd(4_500, 5_000, 5_500)),
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[AT28C16_15_COLUMN],
};

/// The column of [`AT28C16E_15`], with its times as parameters.
const AT28C16E_15_COLUMN: Column = {
    const TIMING: Timing = Timing::AT28C16E_15;
    Column {
        from: Voltage::from_mv(4500),
        parameters: Table {
            rows: &[
                Row::at_most("tACC", TIMING.address_to_output),
                Row::at_most("tCE", TIMING.ce_to_output),
                Row::between("tOE", Time::from_ns(10), TIMING.oe_to_output),
                Row::between("tDF", Time::ZERO, TIMING.output_float),
                Row::delay("tWC", Time::from_us(100), TIMING.write_cycle),
            ],
        },
        add: |sim, pin, parameters, contents| {
            let eeprom = add(sim, pinout(pin), Timing::of(parameters, sim), contents.to_vec());
            Some(Handle::new(eeprom))
        },
    }
};

/// Atmel's AT28C16E-15: an [`AT28C16_15`] that writes a byte in at most 200 µs.
pub static AT28C16E_15: Description = Description {
    names: &[
        ("AT28C16E-15PC", "24P6"),
        ("AT28C16E-15PI", "24P6"),
        ("AT28C16E-15SC", "24S"),
        ("AT28C16E-15SI", "24S"),
    ],
    pins: PINS,
    supply: Some(Supply::vcc_to_gnd(4_500, 5_000, 5_500)),
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[AT28C16E_15_COLUMN],
};

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        address: ADDRESS.map(pin),
        data: DATA.map(pin),
        ce: pin("CE"),
        oe: pin("OE"),
        we: pin("WE"),
    }
}

#[cfg(test)]
mod tests;
