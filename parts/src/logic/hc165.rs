//! The 74HC165: an 8-bit shift register with parallel load, for reading
//! many inputs through few pins.
//!
//! Written from Texas Instruments' SNx4HC165 datasheet, SCLS116 rev H.
//! Other makers' parts behave the same, with their own timing.
//!
//! What happens is in table 1 of the datasheet, and in section 8.1. While
//! SH/LD is low, the register takes A to H, and follows them: the load
//! does not wait for a clock. While SH/LD is high, the register shifts on a
//! rising edge of CLK while CLK INH is low, or of CLK INH while CLK is
//! low: the two are interchangeable, and a rise of CLK INH while CLK is low
//! shifts too. A shift moves each stage towards H, and SER into stage A.
//! QH shows stage H and QH̄ its complement. Both are always driven.
//!
//! The inputs are checked against the minimum pulse durations, set-up times
//! and hold times of section 6.11, and what misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met: on hardware, what
//! happens is not known. The datasheet gives these times for CLK only, so
//! a shift clocked by CLK INH is not checked.
//!
//! The datasheet does not say what the register holds after power-up. The
//! model does not know either: until a stage is loaded or shifted into,
//! nobody knows its bit, and an output that shows it is driven to a level
//! nobody knows. So is a stage while SH/LD floats or is at a level nobody
//! knows. A SER or a parallel input driven to such a level, as by another
//! chip's QH, gives a bit nobody knows. One that floats is a finding when
//! the register takes it: SER at a shift, A to H when SH/LD returns high.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::pulse_check;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_core::units::Voltage;

use super::outputs::HC_STANDARD;
use super::supply::HC;
use crate::bits::{Bits, drive};
use crate::description::{Column, Description};

/// The nets the chip's pins are on. Pin names as in the datasheet's
/// section 5. SH/LD is low to load.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub sh_ld: NetId,
    pub clk: NetId,
    pub clk_inh: NetId,
    pub ser: NetId,
    /// The parallel inputs, A to H.
    pub data: [NetId; 8],
    pub qh: NetId,
    /// QH̄, the complement of QH.
    pub qh_bar: NetId,
}

/// Propagation delays, from the datasheet's sections 6.8 and 6.10, and what
/// the chip asks of its inputs, from sections 6.11 and 6.13.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, SH/LD to QH or QH̄.
    pub load_to_qh: Time,
    /// tpd, CLK to QH or QH̄.
    pub clock_to_qh: Time,
    /// tpd, H to QH or QH̄.
    pub h_to_qh: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse durations, set-up times and hold times, from the
/// datasheet's sections 6.11 and 6.13.
///
/// The maximum clock frequency is not checked on its own: it is the one
/// that two minimum clock pulses make, 31 MHz from 16 ns and 25 MHz from
/// 20 ns, and those are checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tw, CLK high or low.
    pub clock_pulse: Time,
    /// tw, SH/LD low.
    pub load_pulse: Time,
    /// tsu, SH/LD high before CLK↑.
    pub load_high_before_clk: Time,
    /// tsu, SER before CLK↑.
    pub ser_before_clk: Time,
    /// tsu, CLK INH low before CLK↑.
    pub inhibit_low_before_clk: Time,
    /// tsu, CLK INH high before CLK↑.
    pub inhibit_high_before_clk: Time,
    /// tsu, data before SH/LD↓.
    pub data_before_load: Time,
    /// th, SER data after CLK↑.
    pub ser_after_clk: Time,
    /// th, PAR data after SH/LD↓.
    pub data_after_load: Time,
}

impl Requirements {
    /// The minimum at VCC = 4.5 V and 25 °C.
    pub const AT_25C_4V5: Requirements = Requirements {
        clock_pulse: Time::from_ns(16),
        load_pulse: Time::from_ns(16),
        load_high_before_clk: Time::from_ns(16),
        ser_before_clk: Time::from_ns(8),
        inhibit_low_before_clk: Time::from_ns(20),
        inhibit_high_before_clk: Time::from_ns(8),
        data_before_load: Time::from_ns(20),
        ser_after_clk: Time::from_ns(5),
        data_after_load: Time::from_ns(5),
    };

    /// The SN74HC165's minimum over −40 °C to 85 °C, at VCC = 2 V.
    pub const SN74_2V: Requirements = Requirements {
        clock_pulse: Time::from_ns(100),
        load_pulse: Time::from_ns(100),
        load_high_before_clk: Time::from_ns(100),
        ser_before_clk: Time::from_ns(50),
        inhibit_low_before_clk: Time::from_ns(125),
        inhibit_high_before_clk: Time::from_ns(50),
        data_before_load: Time::from_ns(125),
        ser_after_clk: Time::from_ns(5),
        data_after_load: Time::from_ns(5),
    };

    /// The SN74HC165's minimum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const SN74_4V5: Requirements = Requirements {
        clock_pulse: Time::from_ns(20),
        load_pulse: Time::from_ns(20),
        load_high_before_clk: Time::from_ns(20),
        ser_before_clk: Time::from_ns(10),
        inhibit_low_before_clk: Time::from_ns(25),
        inhibit_high_before_clk: Time::from_ns(10),
        data_before_load: Time::from_ns(25),
        ser_after_clk: Time::from_ns(5),
        data_after_load: Time::from_ns(5),
    };
}

impl Timing {
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load, with the minimum
    /// requirements at 25 °C.
    pub const TYPICAL_4V5: Timing = Timing {
        load_to_qh: Time::from_ns(20),
        clock_to_qh: Time::from_ns(15),
        h_to_qh: Time::from_ns(15),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The SN74HC165's maximum over −40 °C to 85 °C, at VCC = 4.5 V and a
    /// 50 pF load, with its minimum requirements over that range.
    pub const MAX_SN74_4V5: Timing = Timing {
        load_to_qh: Time::from_ns(38),
        clock_to_qh: Time::from_ns(38),
        h_to_qh: Time::from_ns(38),
        requirements: Requirements::SN74_4V5,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            load_to_qh: time("tpd(SH/LD-QH)"),
            clock_to_qh: time("tpd(CLK-QH)"),
            h_to_qh: time("tpd(H-QH)"),
            requirements,
        }
    }
}

/// What findings name the parallel inputs by, and their timing.
const DATA: [[&str; 3]; 8] = [
    ["A", "A before SH/LD↓", "A after SH/LD↓"],
    ["B", "B before SH/LD↓", "B after SH/LD↓"],
    ["C", "C before SH/LD↓", "C after SH/LD↓"],
    ["D", "D before SH/LD↓", "D after SH/LD↓"],
    ["E", "E before SH/LD↓", "E after SH/LD↓"],
    ["F", "F before SH/LD↓", "F after SH/LD↓"],
    ["G", "G before SH/LD↓", "G after SH/LD↓"],
    ["H", "H before SH/LD↓", "H after SH/LD↓"],
];

/// The bit an input gives the register: none for a level nobody knows. A
/// floating input is a finding, and reads as low.
fn take(input: In) -> Option<bool> {
    match input.level() {
        Level::Unknown => None,
        _ => Some(input.is_high()),
    }
}

/// The level of the clock that CLK and CLK INH make together: either
/// clocks while the other is low.
fn gated_clock(clk: Level, clk_inh: Level) -> Level {
    match (clk, clk_inh) {
        (Level::High, _) | (_, Level::High) => Level::High,
        (Level::Low, Level::Low) => Level::Low,
        _ => Level::Unknown,
    }
}

/// Put a 74HC165 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = HC_STANDARD.of(sim);
    let ser = In::new(sim, pins.ser).named("SER");
    let mut data = [ser; 8];
    for ((input, &net), [name, ..]) in data.iter_mut().zip(&pins.data).zip(DATA) {
        *input = In::new(sim, net).named(name);
    }
    let chip = Hc165 {
        sh_ld: In::new(sim, pins.sh_ld).named("SH/LD"),
        clk: In::new(sim, pins.clk).named("CLK"),
        clk_inh: In::new(sim, pins.clk_inh).named("CLK INH"),
        ser,
        data,
        qh: Out::delayed(sim, pins.qh, timing.clock_to_qh, &through).push_pull(sim, "QH"),
        qh_bar: Out::delayed(sim, pins.qh_bar, timing.clock_to_qh, &through).push_pull(sim, "QH̄"),
        timing,
        register: Bits::UNKNOWN,
        before: Levels { controls: [Level::Unknown; 4], data: [Level::Unknown; 8] },
        clocked_at: None,
        loaded_at: None,
    };
    sim.powered_spawn(move |cx| {
        let mut chip = chip.clone();
        async move {
            chip.power_up();
            loop {
                // Changes are found here rather than waited for one by one, so
                // that changes at the same instant are all seen.
                first(chip.inputs().map(In::changed)).await;
                chip.step(cx);
            }
        }
    });
}

/// The levels of the 74HC165's inputs at one instant.
#[derive(Clone, Copy)]
struct Levels {
    /// SH/LD, CLK, CLK INH and SER.
    controls: [Level; 4],
    /// A to H.
    data: [Level; 8],
}

/// A 74HC165 on the board: its pins, its register and what its task has
/// seen of its inputs.
#[derive(Clone)]
struct Hc165 {
    sh_ld: In,
    clk: In,
    clk_inh: In,
    ser: In,
    /// A to H.
    data: [In; 8],
    qh: Out,
    qh_bar: Out,
    timing: Timing,
    register: Bits,
    /// The levels of the inputs before this instant's changes.
    before: Levels,
    /// When CLK last shifted, for the hold time of SER.
    clocked_at: Option<Time>,
    /// When SH/LD last fell, for the hold time of A to H.
    loaded_at: Option<Time>,
}

impl Hc165 {
    /// SH/LD, CLK, CLK INH and SER.
    fn controls(&self) -> [In; 4] {
        [self.sh_ld, self.clk, self.clk_inh, self.ser]
    }

    /// Every input, each of whose changes the chip looks at.
    fn inputs(&self) -> impl Iterator<Item = In> + use<> {
        self.controls().into_iter().chain(self.data)
    }

    fn levels(&self) -> Levels {
        Levels { controls: self.controls().map(In::level), data: self.data.map(In::level) }
    }

    /// What the register holds while SH/LD is low: A to H, followed without
    /// findings. Those come when the load ends.
    fn following(&self) -> Bits {
        Bits::new(self.data.map(In::bit))
    }

    /// Drive QH and QH̄ as they are from power-up: to stage H, or to a level
    /// nobody knows.
    fn power_up(&mut self) {
        self.before = self.levels();
        if self.sh_ld.level() == Level::Low {
            self.register = self.following();
        }
        self.outputs_drive(Time::ZERO);
    }

    /// Act on the inputs' changes at this instant.
    fn step(&mut self, cx: TaskCx) {
        let now = self.levels();
        self.pulses_check(cx);
        self.check_holds(cx, now);
        let [sh_ld_was, clk_was, clk_inh_was, _] = self.before.controls;
        let [_, clk_is, clk_inh_is, _] = now.controls;
        let load_fell = sh_ld_was != Level::Low && self.sh_ld.level() == Level::Low;
        let load_rose = sh_ld_was != Level::High && self.sh_ld.level() == Level::High;
        let clocked = gated_clock(clk_was, clk_inh_was) != Level::High
            && gated_clock(clk_is, clk_inh_is) == Level::High;
        let clk_rose = clk_was != Level::High && clk_is == Level::High;
        self.before = now;

        let held = self.register.bit(7);
        let delay = self.load(cx, load_fell, load_rose);
        self.clock(cx, clocked, clk_rose);
        if self.register.bit(7) != held {
            self.outputs_drive(delay);
        }
    }

    /// Report the CLK and SH/LD pulses that just ended too short.
    fn pulses_check(&self, cx: TaskCx) {
        let [sh_ld_was, clk_was, ..] = self.before.controls;
        let required = self.timing.requirements;
        let clock = required.clock_pulse;
        let (clk_low, clk_high) = (("CLK low", clock), ("CLK high", clock));
        pulse_check(cx, self.clk, clk_was, Some(clk_low), Some(clk_high));
        let load_low = ("SH/LD low", required.load_pulse);
        pulse_check(cx, self.sh_ld, sh_ld_was, Some(load_low), None);
    }

    /// Report the inputs that changed too soon after the edge that sampled
    /// them.
    fn check_holds(&self, cx: TaskCx, now: Levels) {
        let (required, before) = (self.timing.requirements, self.before);
        let at = cx.now();
        let soon_after = |edge: Option<Time>, hold: Time| edge.is_some_and(|edge| at - edge < hold);
        if before.controls[3] != now.controls[3]
            && soon_after(self.clocked_at, required.ser_after_clk)
        {
            cx.report(Finding::hold_time(self.ser.net(), at, "SER after CLK↑"));
        }
        for ((input, [_, _, after]), (was, is)) in
            self.data.iter().zip(DATA).zip(before.data.iter().zip(&now.data))
        {
            if was != is && soon_after(self.loaded_at, required.data_after_load) {
                cx.report(Finding::hold_time(input.net(), at, after));
            }
        }
    }

    /// Load the register from A to H while SH/LD is low, and take them when
    /// it rises. Gives the delay after which QH follows what this instant
    /// did.
    fn load(&mut self, cx: TaskCx, load_fell: bool, load_rose: bool) -> Time {
        let required = self.timing.requirements;
        let at = cx.now();
        let mut delay = self.timing.clock_to_qh;
        if load_fell {
            for (&input, [_, before_load, _]) in self.data.iter().zip(DATA) {
                if at - input.changed_at() < required.data_before_load {
                    cx.report(Finding::setup_time(input.net(), at, before_load));
                }
            }
            self.loaded_at = Some(at);
            delay = self.timing.load_to_qh;
        }
        if load_rose {
            self.register = Bits::new(self.data.map(take));
        }
        match self.sh_ld.level() {
            Level::Low => {
                self.register = self.following();
                if !load_fell {
                    delay = self.timing.h_to_qh;
                }
            }
            Level::High => {}
            _ => self.register = Bits::UNKNOWN,
        }
        delay
    }

    /// Shift on an edge of the gated clock while SH/LD is high. Only a shift
    /// that CLK clocks is checked for its set-up times.
    fn clock(&mut self, cx: TaskCx, clocked: bool, clk_rose: bool) {
        let required = self.timing.requirements;
        let at = cx.now();
        let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
        let clk_inh = self.clk_inh;
        if clk_rose
            && clk_inh.level() == Level::High
            && too_soon(clk_inh, required.inhibit_high_before_clk)
        {
            let by = "CLK INH high before CLK↑";
            cx.report(Finding::setup_time(clk_inh.net(), at, by));
        }
        if !(clocked && self.sh_ld.is_high()) {
            return;
        }
        if clk_rose {
            if too_soon(self.ser, required.ser_before_clk) {
                cx.report(Finding::setup_time(self.ser.net(), at, "SER before CLK↑"));
            }
            if too_soon(self.sh_ld, required.load_high_before_clk) {
                let by = "SH/LD high before CLK↑";
                cx.report(Finding::setup_time(self.sh_ld.net(), at, by));
            }
            if too_soon(clk_inh, required.inhibit_low_before_clk) {
                let by = "CLK INH low before CLK↑";
                cx.report(Finding::setup_time(clk_inh.net(), at, by));
            }
            self.clocked_at = Some(at);
        }
        self.register = self.register.shift(take(self.ser));
    }

    /// Drive QH to stage H and QH̄ to its complement, after `delay`.
    fn outputs_drive(&mut self, delay: Time) {
        let bit = self.register.bit(7);
        self.qh.drive_after(drive(bit), delay);
        self.qh_bar.drive_after(drive(bit.map(|bit| !bit)), delay);
    }
}

/// The SN74HC165's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd(SH/LD-QH)", Time::from_ns(80), Time::from_ns(190)),
        Row::delay("tpd(CLK-QH)", Time::from_ns(75), Time::from_ns(190)),
        Row::delay("tpd(H-QH)", Time::from_ns(75), Time::from_ns(190)),
    ],
};

/// The SN74HC165's delays at VCC = 4.5 V: typical at 25 °C, and at most over
/// −40 °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_SN74_4V5;
    Table {
        rows: &[
            Row::delay("tpd(SH/LD-QH)", TYPICAL.load_to_qh, MAX.load_to_qh),
            Row::delay("tpd(CLK-QH)", TYPICAL.clock_to_qh, MAX.clock_to_qh),
            Row::delay("tpd(H-QH)", TYPICAL.h_to_qh, MAX.h_to_qh),
        ],
    }
};

/// TI's SN74HC165, from sections 5, 6.3, 6.8, 6.10 and 6.13 of its
/// datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC165: Description = Description {
    names: &[
        ("SN74HC165D", "D16"),
        ("SN74HC165DB", "DB16"),
        ("SN74HC165N", "N16"),
        ("SN74HC165NS", "NS16"),
        ("SN74HC165PW", "PW16"),
    ],
    pins: &[
        "SH/LD", "CLK", "E", "F", "G", "H", "QH_BAR", "GND", "QH", "SER", "A", "B", "C", "D",
        "CLK INH", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCLS116",
        "H",
        "SNx4HC165 8-bit parallel-load shift registers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc165.pdf",
    )],
    symbols: &[
        ("tpd(SH/LD-QH)", "Delay from SH/LD to QH or its complement"),
        ("tpd(CLK-QH)", "Delay from CLK to QH or its complement"),
        ("tpd(H-QH)", "Delay from H to QH or its complement"),
    ],
    columns: &[
        Column {
            from: Voltage::from_volts(2),
            parameters: SN74_2V,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74_2V, sim));
                None
            },
        },
        Column {
            from: Voltage::from_mv(4500),
            parameters: SN74_4V5,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74_4V5, sim));
                None
            },
        },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74HC165`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        sh_ld: pin("SH/LD"),
        clk: pin("CLK"),
        clk_inh: pin("CLK INH"),
        ser: pin("SER"),
        data: DATA.map(|[name, ..]| pin(name)),
        qh: pin("QH"),
        qh_bar: pin("QH_BAR"),
    }
}

#[cfg(test)]
mod tests;
