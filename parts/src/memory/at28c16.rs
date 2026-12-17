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
//! typically half of its maximum, and no minimum: the model takes the
//! maximum, 1 ms for the AT28C16 and 200 µs for the AT28C16E. While it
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
//! the model takes it, and takes power-up to be at time zero. An address or
//! data input that floats or is at a level nobody knows when a write
//! latches it is a finding too, as is a CE, OE or WE that floats or is at a
//! level nobody knows while the others would make a write of it.
//!
//! Chip clear and the extra 32 bytes for device identification need 12 V
//! on OE or A9 (page 3). The simulation has only logic levels, so they
//! cannot happen.

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, NetId};
use microsim_core::sim::task::Wait;
use microsim_core::sim::{Sim, State, TaskCx, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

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
}

/// What findings name the address inputs by.
const ADDRESS: [&str; 11] = [
    "AT28C16 A0",
    "AT28C16 A1",
    "AT28C16 A2",
    "AT28C16 A3",
    "AT28C16 A4",
    "AT28C16 A5",
    "AT28C16 A6",
    "AT28C16 A7",
    "AT28C16 A8",
    "AT28C16 A9",
    "AT28C16 A10",
];

/// What findings name the data inputs and outputs by.
const DATA: [&str; 8] = [
    "AT28C16 I/O0",
    "AT28C16 I/O1",
    "AT28C16 I/O2",
    "AT28C16 I/O3",
    "AT28C16 I/O4",
    "AT28C16 I/O5",
    "AT28C16 I/O6",
    "AT28C16 I/O7",
];

/// An AT28C16 on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Eeprom {
    memory: State<Vec<u8>>,
}

impl Eeprom {
    /// What the memory holds. A byte still being written is not in it yet.
    pub fn memory(&self, sim: &mut Sim) -> Vec<u8> {
        sim.with_state(&self.memory, |memory| memory.clone())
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
#[expect(
    clippy::too_many_lines,
    reason = "the part's behaviour is one task whose loop keeps its state in locals"
)]
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing, memory: Vec<u8>) -> Eeprom {
    assert_eq!(memory.len(), BYTES, "an AT28C16 holds {BYTES} bytes");
    let memory = sim.state(memory);
    let address = std::array::from_fn(|bit| In::new(sim, pins.address[bit]).named(ADDRESS[bit]));
    let data: [In; 8] = std::array::from_fn(|bit| In::new(sim, pins.data[bit]).named(DATA[bit]));
    let mut outputs: Vec<Out> = (0..8)
        .map(|bit| Out::delayed(sim, pins.data[bit], Time::ZERO).push_pull(sim, DATA[bit]))
        .collect();
    let ce = In::new(sim, pins.ce).named("AT28C16 CE");
    let oe = In::new(sim, pins.oe).named("AT28C16 OE");
    let we = In::new(sim, pins.we).named("AT28C16 WE");
    let required = timing.requirements;

    let mut stored = memory.clone();
    sim.spawn(move |cx| async move {
        let controls = [ce, oe, we];
        let mut shown = Outputs::Disabled;
        // The write pulse: when it started, and the address it latched, if
        // the write is not ignored.
        let mut pulse: Option<(Time, Option<usize>)> = None;
        let mut started_at: Option<Time> = None;
        let mut ended_at: Option<Time> = None;
        let mut cycle: Option<Cycle> = None;
        let mut before = (address.map(In::level), data.map(In::level), controls.map(In::level));
        let mut first_pass = true;
        loop {
            if !first_pass {
                let mut waits: Vec<Wait> = address
                    .iter()
                    .chain(&data)
                    .chain(&controls)
                    .map(|input| input.changed())
                    .collect();
                if let Some(cycle) = cycle {
                    waits.push(cx.until(cycle.ends));
                }
                first(waits).await;
            }
            let at = cx.now();
            let now = (address.map(In::level), data.map(In::level), controls.map(In::level));
            let address_changed = before.0 != now.0;
            let data_changed = before.1 != now.1;
            let [ce_changed, oe_changed, we_changed] =
                std::array::from_fn(|index| before.2[index] != now.2[index]);
            let mut refresh =
                first_pass || address_changed || ce_changed || oe_changed || we_changed;
            first_pass = false;

            // The end of a write cycle.
            if let Some(done) = cycle.filter(|cycle| cycle.ends <= at) {
                stored.with(|memory| memory[done.address] = done.byte);
                cycle = None;
                refresh = true;
            }

            // Hold times: a change soon after the edge of the pulse it
            // belongs to.
            let soon_after =
                |edge: Option<Time>, limit: Time| edge.is_some_and(|edge| at - edge < limit);
            if address_changed && soon_after(started_at, required.address_after_write) {
                for (input, (was, is)) in address.iter().zip(before.0.iter().zip(&now.0)) {
                    if was != is {
                        let by = "AT28C16 tAH, address after the write pulse starts";
                        cx.report(Finding::hold_time(input.net(), at, by));
                    }
                }
            }

            // The write pulse: CE and WE low with OE high.
            let writing = write_pulse(ce, oe, we);
            match (pulse, writing) {
                (None, true) => {
                    started_at = Some(at);
                    pulse = Some((at, start_write(cx, at, &address, oe, cycle, timing)));
                }
                (Some((started, latched)), false) => {
                    pulse = None;
                    ended_at = Some(at);
                    let width = at - started;
                    if width < required.write_pulse_min || width > required.write_pulse_max {
                        let ended_by = if we_changed {
                            we
                        } else if ce_changed {
                            ce
                        } else {
                            oe
                        };
                        let by = "AT28C16 tWP, write pulse";
                        cx.report(Finding::pulse_duration(ended_by.net(), at, by));
                    }
                    for input in data {
                        if at - input.changed_at() < required.data_before_end {
                            let by = "AT28C16 tDS, data before the write pulse ends";
                            cx.report(Finding::setup_time(input.net(), at, by));
                        }
                    }
                    let byte = data
                        .iter()
                        .enumerate()
                        .fold(0, |byte, (bit, input)| byte | u8::from(input.is_high()) << bit);
                    if let Some(address) = latched {
                        cycle = Some(Cycle { ends: started + timing.write_cycle, address, byte });
                        refresh = true;
                    }
                }
                _ => {}
            }

            // After the pulse, which may have just ended. The chip drives the
            // data pins only with OE low, which tOEH keeps from happening
            // until tDH has passed.
            if data_changed && soon_after(ended_at, required.data_after_end) {
                for (input, (was, is)) in data.iter().zip(before.1.iter().zip(&now.1)) {
                    if was != is {
                        let by = "AT28C16 tDH, data after the write pulse ends";
                        cx.report(Finding::hold_time(input.net(), at, by));
                    }
                }
            }
            if oe_changed && soon_after(ended_at, required.oe_after_end) {
                let by = "AT28C16 tOEH, OE high after the write pulse ends";
                cx.report(Finding::hold_time(oe.net(), at, by));
            }
            before = now;

            if !refresh {
                continue;
            }
            let showing = match (ce.bit(), oe.bit(), we.bit()) {
                (Some(true), _, _) | (_, Some(true), _) => Outputs::Disabled,
                (Some(false), Some(false), Some(true)) => Outputs::Enabled,
                _ => Outputs::Unclear,
            };
            match showing {
                Outputs::Disabled if shown != Outputs::Disabled => {
                    for output in &mut outputs {
                        output.drive_after(Drive::Unknown, Time::ZERO);
                        output.drive_after(Drive::HighZ, timing.output_float);
                    }
                }
                Outputs::Disabled => {}
                Outputs::Unclear => {
                    for output in &mut outputs {
                        output.drive_after(Drive::Unknown, Time::ZERO);
                    }
                }
                Outputs::Enabled => {
                    let bits = match cycle {
                        // DATA polling.
                        Some(cycle) => {
                            let mut bits = [None; 8];
                            bits[7] = Some(cycle.byte & 0x80 == 0);
                            bits
                        }
                        None => match read_address(&address) {
                            Some(address) => {
                                let byte = stored.get(|memory| memory[address]);
                                std::array::from_fn(|bit| Some(byte >> bit & 1 != 0))
                            }
                            None => [None; 8],
                        },
                    };
                    let changed_at = |inputs: &[In]| {
                        inputs.iter().map(|input| input.changed_at()).max().expect("not empty")
                    };
                    let valid_at = (changed_at(&address) + timing.address_to_output)
                        .max(ce.changed_at() + timing.ce_to_output)
                        .max(oe.changed_at() + timing.oe_to_output);
                    for (output, bit) in outputs.iter_mut().zip(bits) {
                        if valid_at > at {
                            output.drive_after(Drive::Unknown, Time::ZERO);
                            output.drive_after(drive(bit), valid_at - at);
                        } else {
                            output.drive_after(drive(bit), Time::ZERO);
                        }
                    }
                }
            }
            shown = showing;
        }
    });
    Eeprom { memory }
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

/// Start a write at `at`: check the setup times, and latch the address,
/// unless the write is to be ignored.
fn start_write(
    cx: TaskCx,
    at: Time,
    address: &[In; 11],
    oe: In,
    cycle: Option<Cycle>,
    timing: Timing,
) -> Option<usize> {
    let required = timing.requirements;
    for input in address {
        if at - input.changed_at() < required.address_before_write {
            let by = "AT28C16 tAS, address before the write pulse starts";
            cx.report(Finding::setup_time(input.net(), at, by));
        }
    }
    if at - oe.changed_at() < required.oe_before_write {
        let by = "AT28C16 tOES, OE high before the write pulse starts";
        cx.report(Finding::setup_time(oe.net(), at, by));
    }
    if cycle.is_some() {
        cx.report(Finding::busy(at, "AT28C16 write cycle"));
        return None;
    }
    if at < required.power_on_delay {
        cx.report(Finding::busy(at, "AT28C16 power-on delay"));
        return None;
    }
    let mut latched = 0;
    for (bit, input) in address.iter().enumerate() {
        latched |= usize::from(input.is_high()) << bit;
    }
    Some(latched)
}

/// The address A0 to A10 give, if every one is a plain 0 or 1.
fn read_address(address: &[In; 11]) -> Option<usize> {
    address
        .iter()
        .enumerate()
        .try_fold(0, |latched, (bit, input)| Some(latched | usize::from(input.bit()?) << bit))
}

/// The pins of the AT28C16's PDIP and SOIC packages: 24, with VCC on 24 and GND
/// on 12.
pub const PACKAGE: Package = Package::dip(24);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        address: [8, 7, 6, 5, 4, 3, 2, 1, 23, 22, 19].map(&pin),
        data: [9, 10, 11, 13, 14, 15, 16, 17].map(&pin),
        ce: pin(18),
        oe: pin(20),
        we: pin(21),
    }
}

#[cfg(test)]
mod tests;
