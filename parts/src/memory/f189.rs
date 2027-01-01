//! The 74F189: a 16 × 4 static RAM whose 3-state outputs show the
//! complement of what it stores.
//!
//! Written from Fairchild's 74F189 datasheet, DS009493, revised June 2002.
//! The 74LS189 that some designs use behaves the same, with its own timing.
//!
//! What it does is in the function table on page 2. With CS and WE low, it
//! writes D0 to D3 to the word at A0 to A3, and its outputs are at high
//! impedance. With CS low and WE high, it reads: Ō0 to Ō3 show the
//! complement of the word at A0 to A3. With CS high, it does neither, and
//! its outputs are at high impedance.
//!
//! The datasheet has no waveforms to say which edge of WE its setup and
//! hold times are measured from (page 4). The block diagram on page 2
//! gates the data buffers with WE low and CS low, so the model takes a
//! write to last while both are low and to store the data at its end. The
//! address must then be steady from tS before WE falls to tH after WE
//! rises, the data tS before WE rises and tH after, and CS low from tS
//! before WE falls to tH after WE rises. What misses them is reported as a
//! [`SetupTime`](microsim_core::FindingKind::SetupTime),
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) or
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) finding,
//! and the model still acts on such an input as if it had been met. The
//! requirements are those at 25 °C.
//!
//! The datasheet does not say what the RAM holds after power-up. The model
//! does not know either: until a word is written, its outputs show levels
//! nobody knows, and whatever samples them reports it. A data input driven
//! to a level nobody knows is written as a bit nobody knows. So, while an
//! address input floats or is at a level nobody knows, are the outputs. An
//! address input that floats or is at a level nobody knows when a write
//! starts is a finding, and the write leaves every word unknown. So is a
//! floating data input when a write ends, and a CS or WE that floats or is
//! at a level nobody knows while the other would make a write of it: TTL
//! inputs left open tend to read high, but the datasheet gives them no
//! level. While CS or WE is not a plain 0 or 1, the outputs are driven to
//! levels nobody knows.
//!
//! # Timing
//!
//! The outputs follow the address after the access time, and are enabled
//! and disabled after the delays from CS or WE, whichever changed (page
//! 4). A change of the address while an output is still being enabled
//! shows once that is done, if its own delay is shorter.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_core::units::Voltage;

use crate::bits::drive;
use crate::buffer::Disable;
use crate::description::{Column, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

/// The outputs, from "DC Electrical Characteristics". The absolute maximum
/// ratings name a current for a low output, but give no value. As with a 74LS
/// part, VOH is not that of a resistance to VCC.
const OUTPUT: Output = Output::new(&[Voltages::low(4_500, Loaded::limit(500, 24_000))]);

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A3, A0 the least significant.
    pub a: [NetId; 4],
    /// CS, chip select, active low.
    pub cs: NetId,
    /// WE, write enable, active low.
    pub we: NetId,
    /// D0 to D3.
    pub d: [NetId; 4],
    /// Ō0 to Ō3, the complement of the stored data.
    pub o: [NetId; 4],
}

/// Propagation delays, from the datasheet's AC electrical characteristics
/// at VCC = 5 V and 25 °C (page 4), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, access time from An to Ōn.
    pub access: Delays,
    /// tPZH and tPZL, access time from CS to Ōn.
    pub cs_enable: Delays,
    /// tPHZ and tPLZ, disable time from CS to Ōn.
    pub cs_disable: Disable,
    /// tPZH and tPZL, write recovery time from WE to Ōn.
    pub we_enable: Delays,
    /// tPHZ and tPLZ, disable time from WE to Ōn.
    pub we_disable: Disable,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Setup and hold times and the write pulse width, from the AC operating
/// requirements at VCC = 5 V and 25 °C (page 4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tS, An to WE: the address before WE falls.
    pub address_before_we: Time,
    /// tH, An to WE: the address after WE rises.
    pub address_after_we: Time,
    /// tS, Dn to WE: the data before WE rises.
    pub data_before_we: Time,
    /// tH, Dn to WE: the data after WE rises.
    pub data_after_we: Time,
    /// tS, CS to WE: CS low before WE falls.
    pub cs_before_we: Time,
    /// tH, CS to WE: CS low after WE rises.
    pub cs_after_we: Time,
    /// tW, WE pulse width, low.
    pub we_low: Time,
}

impl Requirements {
    /// The 74F189's minimum at 25 °C.
    pub const F189_25C: Requirements = Requirements {
        address_before_we: Time::ZERO,
        address_after_we: Time::from_ps(2_000),
        data_before_we: Time::from_ns(10),
        data_after_we: Time::ZERO,
        cs_before_we: Time::ZERO,
        cs_after_we: Time::from_ns(6),
        we_low: Time::from_ns(6),
    };
}

/// Disable times of `high` and `low` picoseconds.
const fn disable(high: u64, low: u64) -> Disable {
    Disable { from_high: Time::from_ps(high), from_low: Time::from_ps(low) }
}

/// Delays of `rise` and `fall` picoseconds, for the datasheet's halves of
/// a nanosecond.
const fn delays(rise: u64, fall: u64) -> Delays {
    Delays { rise: Time::from_ps(rise), fall: Time::from_ps(fall) }
}

impl Timing {
    /// Typical, with the minimum requirements.
    pub const TYPICAL_5V: Timing = Timing {
        access: delays(18_500, 13_500),
        cs_enable: delays(6_000, 9_000),
        cs_disable: disable(4_000, 5_500),
        we_enable: delays(15_000, 11_000),
        we_disable: disable(7_000, 9_000),
        requirements: Requirements::F189_25C,
    };

    /// The maximum, with the minimum requirements.
    pub const MAX_5V: Timing = Timing {
        access: delays(26_000, 19_000),
        cs_enable: delays(8_500, 13_000),
        cs_disable: disable(6_000, 8_000),
        we_enable: delays(28_000, 15_500),
        we_disable: disable(10_000, 13_000),
        requirements: Requirements::F189_25C,
    };

    /// The maximum over 0 °C to 70 °C, with the minimum requirements, which are
    /// the same there as at 25 °C.
    pub const MAX_0_TO_70C: Timing = Timing {
        access: delays(27_000, 20_000),
        cs_enable: delays(9_500, 14_000),
        cs_disable: disable(7_000, 9_000),
        we_enable: delays(29_000, 16_500),
        we_disable: disable(11_000, 14_000),
        requirements: Requirements::F189_25C,
    };

    /// The delays of one part, whose `parameters` are those of [`static@F189`],
    /// for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        let enable = |rise, fall| Delays { rise: time(rise), fall: time(fall) };
        let disable = |high, low| Disable { from_high: time(high), from_low: time(low) };
        Timing {
            access: enable("tPLH(A-O)", "tPHL(A-O)"),
            cs_enable: enable("tPZH(CS-O)", "tPZL(CS-O)"),
            cs_disable: disable("tPHZ(CS-O)", "tPLZ(CS-O)"),
            we_enable: enable("tPZH(WE-O)", "tPZL(WE-O)"),
            we_disable: disable("tPHZ(WE-O)", "tPLZ(WE-O)"),
            requirements: Requirements::F189_25C,
        }
    }
}

/// What findings name the inputs and outputs by.
const A: [&str; 4] = ["A0", "A1", "A2", "A3"];
const D: [&str; 4] = ["D0", "D1", "D2", "D3"];
const O: [&str; 4] = ["Ō0", "Ō1", "Ō2", "Ō3"];

/// A word, each bit `None` if nobody knows it.
type Word = [Option<bool>; 4];

/// The address A0 to A3 give, if every one is a plain 0 or 1.
fn address(a: [In; 4]) -> Option<usize> {
    a.iter()
        .enumerate()
        .try_fold(0, |address, (bit, input)| Some(address | usize::from(input.bit()?) << bit))
}

/// Whether CS and WE make a write: both low. Where one of them floats or
/// is at a level nobody knows while the other is low, it is sampled, which
/// is a finding.
fn writing(cs: In, we: In) -> bool {
    if cs.bit() == Some(true) || we.bit() == Some(true) {
        return false;
    }
    let cs_low = cs.sample() == Some(false);
    let we_low = we.sample() == Some(false);
    cs_low && we_low
}

/// Whether the outputs are enabled: CS low and WE high. `None` while CS or
/// WE leaves it unknown.
fn enabled(cs: Level, we: Level) -> Option<bool> {
    match (cs.bit(), we.bit()) {
        (Some(true), _) | (_, Some(false)) => Some(false),
        (Some(false), Some(true)) => Some(true),
        _ => None,
    }
}

/// How the outputs are driven while `enabled` says, to show `inside`.
fn shows(enabled: Option<bool>, inside: Word) -> [Drive; 4] {
    match enabled {
        Some(true) => inside.map(drive),
        Some(false) => [Drive::HighZ; 4],
        None => [Drive::Unknown; 4],
    }
}

/// Put a 74F189 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = OUTPUT.of(sim);
    let chip = F189 {
        a: std::array::from_fn(|bit| In::new(sim, pins.a[bit]).named(A[bit])),
        d: std::array::from_fn(|bit| In::new(sim, pins.d[bit]).named(D[bit])),
        cs: In::new(sim, pins.cs).named("CS"),
        we: In::new(sim, pins.we).named("WE"),
        o: (0..4)
            .map(|bit| Out::delayed(sim, pins.o[bit], Time::ZERO, &through).push_pull(sim, O[bit]))
            .collect(),
        timing,
        memory: [[None; 4]; 16],
        enabled: None,
        driven: [Drive::HighZ; 4],
        switched: Time::ZERO,
        write: None,
        ended_at: None,
        before: Levels {
            a: [Level::Unknown; 4],
            d: [Level::Unknown; 4],
            cs: Level::Unknown,
            we: Level::Unknown,
        },
    };
    sim.powered_spawn(move |cx| {
        let mut chip = chip.clone();
        async move {
            chip.power_up();
            loop {
                first(chip.inputs().map(In::changed)).await;
                chip.step(cx);
            }
        }
    });
}

/// The levels of the 74F189's inputs at one instant.
#[derive(Clone, Copy)]
struct Levels {
    a: [Level; 4],
    d: [Level; 4],
    cs: Level,
    we: Level,
}

/// A write in progress.
#[derive(Clone, Copy)]
struct Write {
    started: Time,
    /// The address it latched, if every bit was known.
    latched: Option<usize>,
}

/// A 74F189 on the board: its pins, its memory and what its task has seen
/// of its inputs.
#[derive(Clone)]
struct F189 {
    a: [In; 4],
    d: [In; 4],
    cs: In,
    we: In,
    o: Vec<Out>,
    timing: Timing,
    memory: [Word; 16],
    /// Whether the outputs were enabled, after this instant's changes.
    enabled: Option<bool>,
    /// How each output was last driven.
    driven: [Drive; 4],
    /// When the last enable is done.
    switched: Time,
    write: Option<Write>,
    /// When the last write ended.
    ended_at: Option<Time>,
    /// The levels of the inputs before this instant's changes.
    before: Levels,
}

impl F189 {
    /// Every input, each of whose changes the chip looks at.
    fn inputs(&self) -> impl Iterator<Item = In> + use<> {
        self.a.into_iter().chain(self.d).chain([self.cs, self.we])
    }

    fn levels(&self) -> Levels {
        Levels {
            a: self.a.map(In::level),
            d: self.d.map(In::level),
            cs: self.cs.level(),
            we: self.we.level(),
        }
    }

    /// What the outputs show while enabled: the complement of the word at
    /// the address.
    fn inside(&self) -> Word {
        match address(self.a) {
            Some(address) => self.memory[address].map(|bit| bit.map(|bit| !bit)),
            None => [None; 4],
        }
    }

    /// Drive the outputs as they are from power-up.
    fn power_up(&mut self) {
        self.enabled = enabled(self.cs.level(), self.we.level());
        self.driven = shows(self.enabled, self.inside());
        for (output, drive) in self.o.iter_mut().zip(self.driven) {
            output.drive_after(drive, Time::ZERO);
        }
        self.before = self.levels();
    }

    /// Act on the inputs' changes at this instant.
    fn step(&mut self, cx: TaskCx) {
        let now = self.levels();
        let (cs_changed, we_changed) = (self.before.cs != now.cs, self.before.we != now.we);
        self.check_holds(cx, now, cs_changed);
        self.before = now;
        match (self.write, writing(self.cs, self.we)) {
            (None, true) => self.write_start(cx, we_changed),
            (Some(write), false) => self.write_end(cx, write, cs_changed),
            _ => {}
        }
        self.outputs_drive(cx, cs_changed, we_changed);
    }

    /// Report the inputs that changed during a write or too soon after it.
    ///
    /// The address must be steady from the start of a write to tH after its
    /// end.
    fn check_holds(&self, cx: TaskCx, now: Levels, cs_changed: bool) {
        let (required, before) = (self.timing.requirements, self.before);
        let at = cx.now();
        let soon_after = |limit: Time| self.ended_at.is_some_and(|end| at - end < limit);
        if self.write.is_some() || soon_after(required.address_after_we) {
            for (input, (was, is)) in self.a.iter().zip(before.a.iter().zip(&now.a)) {
                if was != is {
                    cx.report(Finding::hold_time(input.net(), at, "An after WE↑"));
                }
            }
        }
        if soon_after(required.data_after_we) {
            for (input, (was, is)) in self.d.iter().zip(before.d.iter().zip(&now.d)) {
                if was != is {
                    cx.report(Finding::hold_time(input.net(), at, "Dn after WE↑"));
                }
            }
        }
        if cs_changed && soon_after(required.cs_after_we) {
            cx.report(Finding::hold_time(self.cs.net(), at, "CS after WE↑"));
        }
    }

    /// Start a write: check the set-up times and latch the address.
    fn write_start(&mut self, cx: TaskCx, we_changed: bool) {
        let required = self.timing.requirements;
        let at = cx.now();
        let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
        for input in self.a {
            if too_soon(input, required.address_before_we) {
                cx.report(Finding::setup_time(input.net(), at, "An before WE↓"));
            }
        }
        // A write started by CS falling, after WE, has CS late.
        if !we_changed || too_soon(self.cs, required.cs_before_we) {
            cx.report(Finding::setup_time(self.cs.net(), at, "CS before WE↓"));
        }
        let mut latched = Some(0);
        for (bit, input) in self.a.iter().enumerate() {
            latched = match (latched, input.sample()) {
                (Some(address), Some(high)) => Some(address | usize::from(high) << bit),
                _ => None,
            };
        }
        self.write = Some(Write { started: at, latched });
    }

    /// End a write: check its timing and store D at the latched address, or
    /// lose the whole memory if nobody knows the address.
    fn write_end(&mut self, cx: TaskCx, write: Write, cs_changed: bool) {
        let required = self.timing.requirements;
        let at = cx.now();
        self.write = None;
        self.ended_at = Some(at);
        if cs_changed {
            // CS rose before WE: it was not low tH after WE rose.
            cx.report(Finding::hold_time(self.cs.net(), at, "CS after WE↑"));
        } else if at - write.started < required.we_low {
            cx.report(Finding::pulse_duration(self.we.net(), at, "WE low"));
        }
        for input in self.d {
            if at - input.changed_at() < required.data_before_we {
                cx.report(Finding::setup_time(input.net(), at, "Dn before WE↑"));
            }
        }
        let word: Word = self.d.map(|input| match input.level() {
            Level::Unknown => None,
            _ => Some(input.is_high()),
        });
        match write.latched {
            Some(address) => self.memory[address] = word,
            None => self.memory = [[None; 4]; 16],
        }
    }

    /// Drive the outputs to show the word at the address, after the access
    /// time, or after the enable or disable time of the control that
    /// changed.
    fn outputs_drive(&mut self, cx: TaskCx, cs_changed: bool, we_changed: bool) {
        let timing = self.timing;
        let at = cx.now();
        let was = self.enabled;
        let is = enabled(self.cs.level(), self.we.level());
        let drives = shows(is, self.inside());
        for ((output, drive), was_driving) in self.o.iter_mut().zip(drives).zip(&mut self.driven) {
            let delay = if was == is {
                timing.access.to(drive).max(self.switched.max(at) - at)
            } else {
                // The control that changed, or the slower if both did.
                let by_cs = cs_changed.then_some((timing.cs_enable, timing.cs_disable));
                let by_we = we_changed.then_some((timing.we_enable, timing.we_disable));
                [by_cs, by_we]
                    .into_iter()
                    .flatten()
                    .map(|(enable, disable)| match (is, *was_driving) {
                        (Some(false), Drive::High) => disable.from_high,
                        (Some(false), Drive::Low) => disable.from_low,
                        (Some(false), _) => disable.from_high.min(disable.from_low),
                        _ => enable.to(drive),
                    })
                    .max()
                    .unwrap_or(Time::ZERO)
            };
            if was != is && is != Some(false) {
                self.switched = self.switched.max(at + delay);
            }
            output.drive_after(drive, delay);
            *was_driving = drive;
        }
        self.enabled = is;
    }
}

/// The delays at VCC = 5 V and a 50 pF load: typical at 25 °C, and the least
/// and the most over 0 °C to 70 °C.
const DELAYS: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_0_TO_70C;
    const fn row(symbol: &'static str, minimum: u64, typical: Time, maximum: Time) -> Row {
        Row::within(symbol, Time::from_ps(minimum), typical, maximum)
    }
    Table {
        rows: &[
            row("tPLH(A-O)", 10000, TYPICAL.access.rise, MAX.access.rise),
            row("tPHL(A-O)", 8000, TYPICAL.access.fall, MAX.access.fall),
            row("tPZH(CS-O)", 3500, TYPICAL.cs_enable.rise, MAX.cs_enable.rise),
            row("tPZL(CS-O)", 5000, TYPICAL.cs_enable.fall, MAX.cs_enable.fall),
            row("tPHZ(CS-O)", 2000, TYPICAL.cs_disable.from_high, MAX.cs_disable.from_high),
            row("tPLZ(CS-O)", 3000, TYPICAL.cs_disable.from_low, MAX.cs_disable.from_low),
            row("tPZH(WE-O)", 6500, TYPICAL.we_enable.rise, MAX.we_enable.rise),
            row("tPZL(WE-O)", 6500, TYPICAL.we_enable.fall, MAX.we_enable.fall),
            row("tPHZ(WE-O)", 4000, TYPICAL.we_disable.from_high, MAX.we_disable.from_high),
            row("tPLZ(WE-O)", 5000, TYPICAL.we_disable.from_low, MAX.we_disable.from_low),
        ],
    }
};

/// Fairchild's 74F189.
///
/// Its names are those of the ordering code on page 1, its pins those of the
/// connection diagram there, and its supply that of page 3. The datasheet gives
/// its timing for 5 V alone.
pub static F189: Description = Description {
    names: &[("74F189SC", "M16B"), ("74F189SJ", "M16D"), ("74F189PC", "N16E")],
    pins: &[
        "A0", "CS", "WE", "D0", "O0", "D1", "O1", "GND", "O2", "D2", "O3", "D3", "A3", "A2", "A1",
        "VCC",
    ],
    supply: Some(Supply::vcc_to_gnd(4_500, 5_000, 5_500)),
    outputs: &[&OUTPUT],
    contents: None,
    documents: &[Document::new(
        "DS009493",
        "2002-06",
        "74F189 64-Bit Random Access Memory with 3-STATE Outputs",
        "https://web.archive.org/web/20031213194544id_/http://www.fairchildsemi.com:80/ds/74/74F189.pdf",
    )],
    symbols: &[
        ("tPLH(A-O)", "Delay from the address to O rising"),
        ("tPHL(A-O)", "Delay from the address to O falling"),
        ("tPZH(CS-O)", "Delay from CS to O driven high"),
        ("tPZL(CS-O)", "Delay from CS to O driven low"),
        ("tPHZ(CS-O)", "Delay from CS to O released from high"),
        ("tPLZ(CS-O)", "Delay from CS to O released from low"),
        ("tPZH(WE-O)", "Delay from WE to O driven high"),
        ("tPZL(WE-O)", "Delay from WE to O driven low"),
        ("tPHZ(WE-O)", "Delay from WE to O released from high"),
        ("tPLZ(WE-O)", "Delay from WE to O released from low"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4500),
        parameters: DELAYS,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of
/// [`static@F189`] by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        a: A.map(pin),
        cs: pin("CS"),
        we: pin("WE"),
        d: D.map(pin),
        o: ["O0", "O1", "O2", "O3"].map(pin),
    }
}

#[cfg(test)]
mod tests;
