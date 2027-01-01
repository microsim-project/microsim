//! The AT28C256: a 32K × 8 paged parallel EEPROM, read like a static RAM.
//!
//! Written from Microchip's AT28C256 datasheet, DS20006386B, 2022, by
//! section. Other makers' 28C256 behave much the same, with their own
//! timing.
//!
//! # Reads
//!
//! While CE and OE are low and WE is high, the outputs show the byte at
//! A0 to A14. While CE or OE is high, they are at high impedance (section
//! 6, table 6-1). The datasheet gives only the longest times of a read
//! (table 6-2), so the model is as slow as it allows, and shows what it
//! does not know as levels nobody knows:
//!
//! - When the address, CE or OE changes, the outputs are at once at levels
//!   nobody knows, as tOH, how long the old data holds, is 0. They show the
//!   byte once tACC has passed since the address last changed, tCE since CE
//!   fell and tOE since OE fell.
//! - When CE or OE rises, the outputs are at levels nobody knows until tDF has
//!   passed, and float from then. On hardware they float somewhere in that
//!   time.
//! - When the outputs are enabled, they leave high impedance at once.
//! - With CE and OE low and WE low as well, or while CE, OE or WE floats or is
//!   at a level nobody knows, the datasheet does not say what the outputs do:
//!   they are driven to levels nobody knows.
//! - While an address input floats or is at a level nobody knows, so is the
//!   byte that the outputs show.
//!
//! # Writes
//!
//! A byte is loaded by a low pulse on WE or CE, while the other is low and
//! OE is high: the address is latched when the pulse starts and the data
//! when it ends (section 6). Up to 64 bytes of one page, the bytes whose
//! A6 to A14 are the same, may follow, each within tBLC of the one before,
//! counted from the start of its pulse. When tBLC passes with no byte, the
//! chip stops taking bytes and writes them, which takes tWC. The datasheet
//! gives only the longest tWC, so the model takes it: 10 ms for the
//! AT28C256 and 3 ms for the AT28C256F (table 6-4).
//!
//! From the first byte loaded until the write ends, a read is a polling
//! operation (section 6):
//!
//! - DATA polling: a read of the last byte loaded shows the complement of its
//!   bit 7 on I/O7. At any other address, I/O7 is at a level nobody knows.
//! - Toggle bit: each read, started by CE or OE falling, shows I/O6 the other
//!   way from the read before. The datasheet says its first level "will vary"
//!   (section 6.17), so the model takes it to be low. A read whose OE falls
//!   less than the toggle bit's tOEH after a byte was loaded, or after OE was
//!   high for less than tOEHP (table 6-6), shows I/O6 at a level nobody knows,
//!   and so does every read after it until the write ends.
//! - I/O0 to I/O5 are at levels nobody knows. The datasheet does not say what
//!   they show.
//!
//! What a write asks of its inputs (tables 6-3 and 6-4) is checked, and
//! what misses it is reported as a
//! [`SetupTime`](microsim_core::FindingKind::SetupTime),
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) or
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) finding:
//! tAH, tWP, tWPH and tDS. tAS, tOES, tCS, tCH, tDH and tOEH are 0, so they
//! cannot be missed. A byte of a page write whose A6 to A14 differ from the
//! page's first byte is a hold time missed, as the page address must stay
//! the same "for each WE high-to-low transition" (section 6). A byte loaded
//! while the chip writes is a [`Busy`](microsim_core::FindingKind::Busy)
//! finding, and is ignored. So is a byte in the first 5 ms, as the chip
//! waits for that long after power-up before it allows writes: the
//! datasheet gives 5 ms as typical and no maximum, so the model takes it,
//! from when the power comes. An address or data input that
//! floats or is at a level nobody knows when a write latches it is a
//! finding, as is a CE, OE or WE that floats or is at a level nobody knows
//! while the others would make a write of it.
//!
//! # Software data protection
//!
//! The chip is shipped with software data protection (SDP) off, and the
//! model starts so (section 6). The bytes of one load are taken as a
//! command when they start with one of the sequences of sections 6.11 and
//! 6.12, each byte at its address:
//!
//! - AA to 5555, 55 to 2AAA, A0 to 5555 turns SDP on once the write ends.
//! - AA to 5555, 55 to 2AAA, 80 to 5555, AA to 5555, 55 to 2AAA, 20 to 5555
//!   turns SDP off once the write ends.
//!
//! The command's bytes are not written, and the bytes that follow it are,
//! whether SDP is on or not. While SDP is on, a load that is not a command
//! writes nothing, but the chip is busy for tWC as for a write. The bytes
//! of a command need not be in one page, and only the bytes after it must
//! be.
//!
//! Chip erase and the 64 bytes for device identification need 12 V on OE
//! or A9 (sections 6 and 6.10). The simulation has only logic levels, so
//! they cannot happen. Section 6 also names a 6-byte software code for
//! chip erase, but gives it only in an application note: the model does
//! not know it, and loads its bytes as any others.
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

/// The outputs, from table 4-2. The datasheet gives no maximum current.
const OUTPUT: Output =
    Output::new(&[Voltages::new(4_500, Loaded::limit(450, 2_100), Loaded::limit(2_400, 400))]);

/// How many bytes the chip holds.
pub const BYTES: usize = 1 << 15;

/// The nets the chip's pins are on, by the names of table 2-1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A14, A0 the least significant.
    pub address: [NetId; 15],
    /// I/O0 to I/O7, I/O0 the least significant.
    pub data: [NetId; 8],
    /// CE, chip enable, active low.
    pub ce: NetId,
    /// OE, output enable, active low.
    pub oe: NetId,
    /// WE, write enable, active low.
    pub we: NetId,
}

/// The times of reads and writes, from tables 6-2 and 6-4, and what the
/// chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tACC, address to output delay, at most.
    pub address_to_output: Time,
    /// tCE, CE to output delay, at most.
    pub ce_to_output: Time,
    /// tOE, OE to output delay, at most.
    pub oe_to_output: Time,
    /// tDF, CE or OE to output float, at most.
    pub output_float: Time,
    /// tWC, write cycle time, at most.
    pub write_cycle: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// What a write asks of the inputs, from tables 6-3, 6-4 and 6-6, and the
/// delay before writes are allowed after power-up (section 6).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tAH, the address steady after the write pulse starts.
    pub address_after_write: Time,
    /// tWP, the shortest write pulse.
    pub write_pulse: Time,
    /// tWPH, the shortest time between the write pulses of a page write.
    pub write_pulse_high: Time,
    /// tDS, the data steady before the write pulse ends.
    pub data_before_end: Time,
    /// tBLC, the longest time from one byte of a page write to the next.
    pub byte_load_cycle: Time,
    /// tOEH of the toggle bit: from the end of a write pulse to OE falling
    /// for a read of the toggle bit.
    pub oe_after_end_toggle: Time,
    /// tOEHP: OE high before a read of the toggle bit.
    pub oe_high_toggle: Time,
    /// How long after power-up writes are inhibited, typically.
    pub power_on_delay: Time,
}

impl Requirements {
    /// The AT28C256's and the AT28C256F's.
    pub const AT28C256: Requirements = Requirements {
        address_after_write: Time::from_ns(50),
        write_pulse: Time::from_ns(100),
        write_pulse_high: Time::from_ns(50),
        data_before_end: Time::from_ns(50),
        byte_load_cycle: Time::from_us(150),
        oe_after_end_toggle: Time::from_ns(10),
        oe_high_toggle: Time::from_ns(150),
        power_on_delay: Time::from_ms(5),
    };
}

impl Timing {
    /// The AT28C256-15.
    pub const AT28C256_15: Timing = Timing {
        address_to_output: Time::from_ns(150),
        ce_to_output: Time::from_ns(150),
        oe_to_output: Time::from_ns(70),
        output_float: Time::from_ns(50),
        write_cycle: Time::from_ms(10),
        requirements: Requirements::AT28C256,
    };

    /// The AT28C256F-15, with its faster write cycle.
    pub const AT28C256F_15: Timing =
        Timing { write_cycle: Time::from_ms(3), ..Timing::AT28C256_15 };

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
            requirements: Requirements::AT28C256,
        }
    }
}

/// What findings name the address inputs by.
const ADDRESS: [&str; 15] =
    ["A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "A9", "A10", "A11", "A12", "A13", "A14"];

/// What findings name the data inputs and outputs by.
const DATA: [&str; 8] = ["I/O0", "I/O1", "I/O2", "I/O3", "I/O4", "I/O5", "I/O6", "I/O7"];

/// The command that turns software data protection on, as bytes at their
/// addresses (section 6.11).
const SDP_ON: [(usize, u8); 3] = [(0x5555, 0xaa), (0x2aaa, 0x55), (0x5555, 0xa0)];

/// The command that turns software data protection off (section 6.12).
const SDP_OFF: [(usize, u8); 6] = [
    (0x5555, 0xaa),
    (0x2aaa, 0x55),
    (0x5555, 0x80),
    (0x5555, 0xaa),
    (0x2aaa, 0x55),
    (0x5555, 0x20),
];

/// The address bits that select a page, A6 to A14.
const PAGE: usize = !0x3f;

/// What the chip holds.
#[derive(Clone, Debug)]
struct Memory {
    bytes: Vec<u8>,
    protected: bool,
    /// Whether a write has started and not ended, which a loss of power cuts
    /// short.
    writing: bool,
}

/// An AT28C256 on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Eeprom {
    memory: State<Memory>,
}

impl Eeprom {
    /// What the memory holds. Bytes still being written are not in it yet.
    pub fn memory(&self, sim: &mut Sim) -> Vec<u8> {
        sim.with_state(&self.memory, |memory| memory.bytes.clone())
    }

    /// Whether software data protection is on.
    pub fn protected(&self, sim: &mut Sim) -> bool {
        sim.with_state(&self.memory, |memory| memory.protected)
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

/// A write the chip is busy with: from the first byte loaded until it has
/// written them.
#[derive(Clone, Debug)]
struct Cycle {
    /// The bytes loaded, in order, each at its address.
    loads: Vec<(usize, u8)>,
    /// When the pulse of the last byte loaded started.
    last_load: Time,
    /// When the chip stopped taking bytes and the write ends, once it has.
    ends: Option<Time>,
    /// What I/O6 shows to a read, if anybody knows.
    toggle: Option<bool>,
}

impl Cycle {
    /// When the chip next does something by itself: stops taking bytes, or
    /// ends the write.
    fn due(&self, timing: Timing) -> Time {
        self.ends.unwrap_or(self.last_load + timing.requirements.byte_load_cycle)
    }
}

/// What a load does once the chip stops taking bytes: the bytes it writes,
/// and whether it turns software data protection on or off.
fn command(loads: &[(usize, u8)], protected: bool) -> (&[(usize, u8)], Option<bool>) {
    if loads.starts_with(&SDP_ON) {
        (&loads[SDP_ON.len()..], Some(true))
    } else if loads.starts_with(&SDP_OFF) {
        (&loads[SDP_OFF.len()..], Some(false))
    } else if protected {
        (&[], None)
    } else {
        (loads, None)
    }
}

/// The bytes of a load that must be in one page: those after a command, or
/// none while the load may still become one.
fn page_bytes(loads: &[(usize, u8)]) -> &[(usize, u8)] {
    if SDP_ON.starts_with(loads) || SDP_OFF.starts_with(loads) {
        &[]
    } else if loads.starts_with(&SDP_ON) {
        &loads[SDP_ON.len()..]
    } else if loads.starts_with(&SDP_OFF) {
        &loads[SDP_OFF.len()..]
    } else {
        loads
    }
}

/// Put an AT28C256 on the board, holding `bytes`, with software data
/// protection off.
///
/// The datasheet does not say what a new chip holds, so the test says.
///
/// # Panics
///
/// If `bytes` is not [`BYTES`] long.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing, bytes: Vec<u8>) -> Eeprom {
    let through = OUTPUT.of(sim);
    assert_eq!(bytes.len(), BYTES, "an AT28C256 holds {BYTES} bytes");
    let memory = sim.state(Memory { bytes, protected: false, writing: false });
    let chip = At28c256 {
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
        before: Levels { address: [Level::Unknown; 15], controls: [Level::Unknown; 3] },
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

/// The levels of the AT28C256's address and control inputs at one instant.
#[derive(Clone, Copy)]
struct Levels {
    address: [Level; 15],
    /// CE, OE and WE.
    controls: [Level; 3],
}

/// A write pulse in progress.
#[derive(Clone, Copy, Debug)]
struct Pulse {
    started: Time,
    /// The address it latched, unless the byte is ignored.
    latched: Option<usize>,
}

/// An AT28C256 on the board: its pins, its memory and what its task has
/// seen of its inputs.
#[derive(Clone)]
struct At28c256 {
    address: [In; 15],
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
    /// When the last write pulse ended.
    ended_at: Option<Time>,
    cycle: Option<Cycle>,
    /// The levels of the inputs before this instant's changes.
    before: Levels,
}

impl At28c256 {
    /// CE, OE and WE.
    fn controls(&self) -> [In; 3] {
        [self.ce, self.oe, self.we]
    }

    fn levels(&self) -> Levels {
        Levels { address: self.address.map(In::level), controls: self.controls().map(In::level) }
    }

    /// What the task waits for: a change of any input, or the next thing the
    /// write cycle does by itself.
    fn waits(&self, cx: TaskCx) -> Vec<Wait> {
        let inputs = self.address.into_iter().chain(self.data).chain(self.controls());
        let mut waits: Vec<Wait> = inputs.map(In::changed).collect();
        if let Some(cycle) = &self.cycle {
            waits.push(cx.until(cycle.due(self.timing)));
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

    /// Act on the inputs' changes at this instant, and on what the write
    /// cycle does by itself. `refresh` drives the outputs even if nothing
    /// changed them.
    fn step(&mut self, cx: TaskCx, refresh: bool) {
        let now = self.levels();
        let before = std::mem::replace(&mut self.before, now);
        let address_changed = before.address != now.address;
        let [ce_changed, oe_changed, we_changed] =
            std::array::from_fn(|index| before.controls[index] != now.controls[index]);
        let mut refresh = refresh || address_changed || ce_changed || oe_changed || we_changed;
        refresh |= self.cycle_advance(cx);
        if address_changed {
            self.address_hold_check(cx, before, now);
        }
        // The write pulse: CE and WE low with OE high.
        match (self.pulse, write_pulse(self.ce, self.oe, self.we)) {
            (None, true) => self.pulse_start(cx, if we_changed { self.we } else { self.ce }),
            (Some(pulse), false) => {
                let ended_by = if we_changed {
                    self.we
                } else if ce_changed {
                    self.ce
                } else {
                    self.oe
                };
                refresh |= self.pulse_end(cx, pulse, ended_by);
            }
            _ => {}
        }
        if refresh {
            self.outputs_drive(cx);
        }
    }

    /// Stop taking bytes once tBLC has passed since the last, and end the
    /// write tWC later, storing the bytes. Gives whether the write ended.
    fn cycle_advance(&mut self, cx: TaskCx) -> bool {
        let at = cx.now();
        let timing = self.timing;
        if let Some(current) = &mut self.cycle
            && current.ends.is_none()
            && current.due(timing) <= at
        {
            current.ends = Some(at + timing.write_cycle);
        }
        let Some(done) = self.cycle.take_if(|cycle| cycle.ends.is_some_and(|ends| ends <= at))
        else {
            return false;
        };
        self.stored.with(|memory| {
            let (writes, protect) = command(&done.loads, memory.protected);
            for &(address, byte) in writes {
                memory.bytes[address] = byte;
            }
            if let Some(protect) = protect {
                memory.protected = protect;
            }
            memory.writing = false;
        });
        true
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

    /// Start a write pulse, which `started_by` started, and latch its
    /// address unless the byte is to be ignored.
    fn pulse_start(&mut self, cx: TaskCx, started_by: In) {
        let at = cx.now();
        if self.cycle.as_ref().is_some_and(|cycle| cycle.ends.is_none())
            && let Some(ended) = self.ended_at
            && at - ended < self.timing.requirements.write_pulse_high
        {
            let by = "tWPH, write pulse high";
            cx.report(Finding::pulse_duration(started_by.net(), at, by));
        }
        self.started_at = Some(at);
        let latched =
            load_start(cx, at, &self.address, self.cycle.as_ref(), self.timing, self.powered_at);
        if latched.is_some() {
            self.stored.with(|memory| memory.writing = true);
        }
        self.pulse = Some(Pulse { started: at, latched });
    }

    /// End a write pulse, which `ended_by` ended: check its timing, and load
    /// its byte unless it is ignored. Gives whether it loaded one.
    fn pulse_end(&mut self, cx: TaskCx, pulse: Pulse, ended_by: In) -> bool {
        let required = self.timing.requirements;
        let at = cx.now();
        self.pulse = None;
        self.ended_at = Some(at);
        if at - pulse.started < required.write_pulse {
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
        let Some(latched) = pulse.latched else { return false };
        let current = self.cycle.get_or_insert_with(|| Cycle {
            loads: Vec::new(),
            last_load: pulse.started,
            ends: None,
            toggle: Some(true),
        });
        current.loads.push((latched, byte));
        current.last_load = pulse.started;
        page_check(cx, at, &self.address, &current.loads);
        true
    }

    /// Drive the data pins as CE, OE and WE say: what a read gives, or
    /// nothing.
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
                let bits = self.read(cx);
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
    /// the toggle bit and DATA polling.
    fn read(&mut self, cx: TaskCx) -> [Option<bool>; 8] {
        let required = self.timing.requirements;
        let at = cx.now();
        let reading = address_read(&self.address);
        let Some(current) = &mut self.cycle else {
            return match reading {
                Some(address) => {
                    let byte = self.stored.get(|memory| memory.bytes[address]);
                    std::array::from_fn(|bit| Some(byte >> bit & 1 != 0))
                }
                None => [None; 8],
            };
        };
        if self.shown != Outputs::Enabled {
            // A new read: the toggle bit turns, if the read meets what the
            // toggle bit asks.
            let too_soon =
                self.ended_at.is_some_and(|ended| at - ended < required.oe_after_end_toggle);
            let oe_high = self.oe.previous().map(|(since, _)| at - since);
            let too_short = self.oe.changed_at() == at
                && oe_high.is_some_and(|high| high < required.oe_high_toggle);
            current.toggle =
                if too_soon || too_short { None } else { current.toggle.map(|toggle| !toggle) };
        }
        let &(last, byte) = current.loads.last().expect("a byte loaded");
        let mut bits = [None; 8];
        bits[6] = current.toggle;
        bits[7] = (reading == Some(last)).then_some(byte & 0x80 == 0);
        bits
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

/// Start loading a byte at `at`: latch the address, unless the byte is to
/// be ignored.
fn load_start(
    cx: TaskCx,
    at: Time,
    address: &[In; 15],
    cycle: Option<&Cycle>,
    timing: Timing,
    powered_at: Time,
) -> Option<usize> {
    if cycle.is_some_and(|cycle| cycle.ends.is_some()) {
        cx.report(Finding::busy(at, "write cycle"));
        return None;
    }
    if at - powered_at < timing.requirements.power_on_delay {
        cx.report(Finding::busy(at, "power-on delay"));
        return None;
    }
    let mut latched = 0;
    for (bit, input) in address.iter().enumerate() {
        latched |= usize::from(input.is_high()) << bit;
    }
    Some(latched)
}

/// Check that the last byte loaded is in the page of the bytes before it
/// that must share one.
fn page_check(cx: TaskCx, at: Time, address: &[In; 15], loads: &[(usize, u8)]) {
    let page = page_bytes(loads);
    if let (Some(&(first, _)), Some(&(last, _))) = (page.first(), page.last()) {
        let differs = (first ^ last) & PAGE;
        if differs != 0 {
            let bit = differs.trailing_zeros() as usize;
            let by = "A6 to A14, the page of a page write";
            cx.report(Finding::hold_time(address[bit].net(), at, by));
        }
    }
}

/// The address A0 to A14 give, if every one is a plain 0 or 1.
fn address_read(address: &[In; 15]) -> Option<usize> {
    address
        .iter()
        .enumerate()
        .try_fold(0, |latched, (bit, input)| Some(latched | usize::from(input.bit()?) << bit))
}

/// The pins of its DIP and SOIC packages, from table 2-1.
const PINS: &[&str] = &[
    "A14", "A12", "A7", "A6", "A5", "A4", "A3", "A2", "A1", "A0", "I/O0", "I/O1", "I/O2", "GND",
    "I/O3", "I/O4", "I/O5", "I/O6", "I/O7", "CE", "A10", "OE", "A11", "A9", "A8", "A13", "WE",
    "VCC",
];

/// What it holds. The datasheet does not say what a new one does.
const CONTENTS: Option<Contents> = Some(Contents { bytes: BYTES, new: None });

/// The column of [`AT28C256_15`], with its times as parameters.
const AT28C256_15_COLUMN: Column = {
    const TIMING: Timing = Timing::AT28C256_15;
    Column {
        from: Voltage::from_mv(4500),
        parameters: Table {
            rows: &[
                Row::at_most("tACC", TIMING.address_to_output),
                Row::at_most("tCE", TIMING.ce_to_output),
                Row::between("tOE", Time::ZERO, TIMING.oe_to_output),
                Row::between("tDF", Time::ZERO, TIMING.output_float),
                Row::at_most("tWC", TIMING.write_cycle),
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
    "DS20006386",
    "B",
    "AT28C256 Industrial Grade 256-Kbit (32,768 x 8) paged parallel EEPROM, datasheet",
    "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/AT28C256-Industrial-Grade-256-Kbit-Paged-Parallel-EEPROM-Data-Sheet-DS20006386.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tACC", "Delay from the address to the outputs valid"),
    ("tCE", "Delay from CE low to the outputs valid"),
    ("tOE", "Delay from OE low to the outputs valid"),
    ("tDF", "Delay from CE or OE high to the outputs released"),
    ("tWC", "Time of a write cycle"),
];

/// Microchip's AT28C256-15, and the AT28C256E-15, which endures more writes.
///
/// Its names are those of tables 9-1 and 9-2 without the PLCC, its supply that
/// of table 4-1. It writes a page in at most 10 ms.
pub static AT28C256_15: Description = Description {
    names: &[("AT28C256-15PU", "28P6"), ("AT28C256-15SU", "28S"), ("AT28C256E-15SU", "28S")],
    pins: PINS,
    supply: Some(Supply::vcc_to_gnd(4_500, 5_000, 5_500)),
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[AT28C256_15_COLUMN],
};

/// The column of [`AT28C256F_15`], with its times as parameters.
const AT28C256F_15_COLUMN: Column = {
    const TIMING: Timing = Timing::AT28C256F_15;
    Column {
        from: Voltage::from_mv(4500),
        parameters: Table {
            rows: &[
                Row::at_most("tACC", TIMING.address_to_output),
                Row::at_most("tCE", TIMING.ce_to_output),
                Row::between("tOE", Time::ZERO, TIMING.oe_to_output),
                Row::between("tDF", Time::ZERO, TIMING.output_float),
                Row::at_most("tWC", TIMING.write_cycle),
            ],
        },
        add: |sim, pin, parameters, contents| {
            let eeprom = add(sim, pinout(pin), Timing::of(parameters, sim), contents.to_vec());
            Some(Handle::new(eeprom))
        },
    }
};

/// Microchip's AT28C256F-15: an [`AT28C256_15`] that writes a page in at most
/// 3 ms. Its name is that of table 9-3.
pub static AT28C256F_15: Description = Description {
    names: &[("AT28C256F-15SU", "28S")],
    pins: PINS,
    supply: Some(Supply::vcc_to_gnd(4_500, 5_000, 5_500)),
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[AT28C256F_15_COLUMN],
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
