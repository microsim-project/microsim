//! The 74HC595: an 8-bit shift register that feeds an 8-bit storage
//! register with 3-state outputs.
//!
//! Written from Texas Instruments' SNx4HC595 datasheet, SCLS041 rev J.
//! Other makers' parts behave the same, with their own timing.
//!
//! What happens is in table 8-1 of the datasheet. Both clocks act on their
//! rising edges. The shift register shifts on SRCLK, from SER into stage A
//! and on towards stage H, and only while SRCLR is high: while it is low the
//! shift register is held clear. On RCLK the storage register takes what
//! the shift register holds, and QA to QH show it while OE is low. QH′ is
//! stage H of the shift register, for cascading, and is always driven.
//!
//! When both clocks are tied together, the storage register takes the
//! shift register as it was before the shift: it is one clock pulse behind
//! (section 8.1).
//!
//! The inputs are checked against the minimum pulse durations and set-up
//! times of section 6.6, and what misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) or
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding. The model
//! still acts on such an input as if it had been met: on hardware, what
//! happens is not known.
//!
//! The datasheet does not say what the registers hold after power-up. The
//! model does not know either: until a bit is known, the output that shows
//! it is driven to a level nobody knows. A SER driven to such a level, as
//! by another chip's QH′ before it is loaded, shifts an unknown bit in. A
//! SER that floats is a finding.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::pulse_check;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_core::units::Voltage;

use super::outputs::{HC_BUS, HC_STANDARD};
use super::supply::HC;
use crate::bits::Bits;
use crate::description::{Column, Description};
use crate::output::Output;

/// QH′. Section 6.5 has it at 4 mA, and section 6.1 has one maximum for every
/// output.
const SERIAL: Output = HC_STANDARD.at_most(35);

/// The nets the chip's pins are on. Pin names as in the datasheet's table
/// 5-1. SRCLR and OE are active low.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub ser: NetId,
    pub srclk: NetId,
    pub srclr: NetId,
    pub rclk: NetId,
    pub oe: NetId,
    /// QA to QH.
    pub q: [NetId; 8],
    /// QH′, the serial output.
    pub qh_serial: NetId,
}

/// Propagation delays, from the datasheet's section 6.7, and what the
/// chip asks of its inputs, from section 6.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, SRCLK to QH′.
    pub srclk_to_qh_serial: Time,
    /// tPHL, SRCLR to QH′.
    pub srclr_to_qh_serial: Time,
    /// tpd, RCLK to QA – QH.
    pub rclk_to_q: Time,
    /// ten, OE to QA – QH.
    pub enable: Time,
    /// tdis, OE to QA – QH.
    pub disable: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse durations and set-up times, from the datasheet's section
/// 6.6.
///
/// The hold time of SER after SRCLK↑ is 0 ns in every column, so a change
/// at the edge itself is a set-up time missed, and nothing else is checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tw, SRCLK or RCLK high or low.
    pub clock_pulse: Time,
    /// tw, SRCLR low.
    pub clear_pulse: Time,
    /// tsu, SER before SRCLK↑.
    pub ser_before_srclk: Time,
    /// tsu, SRCLK↑ before RCLK↑. Edges at the same instant are allowed: the
    /// clocks may be tied together (footnote 1).
    pub srclk_before_rclk: Time,
    /// tsu, SRCLR low before RCLK↑.
    pub srclr_low_before_rclk: Time,
    /// tsu, SRCLR high (inactive) before SRCLK↑.
    pub srclr_high_before_srclk: Time,
}

impl Requirements {
    /// The minimum at VCC = 4.5 V and 25 °C.
    pub const AT_25C_4V5: Requirements = Requirements {
        clock_pulse: Time::from_ns(16),
        clear_pulse: Time::from_ns(16),
        ser_before_srclk: Time::from_ns(20),
        srclk_before_rclk: Time::from_ns(15),
        srclr_low_before_rclk: Time::from_ns(10),
        srclr_high_before_srclk: Time::from_ns(10),
    };

    /// The SN74HC595's minimum over its temperature range, at VCC = 2 V.
    pub const SN74_2V: Requirements = Requirements {
        clock_pulse: Time::from_ns(100),
        clear_pulse: Time::from_ns(100),
        ser_before_srclk: Time::from_ns(125),
        srclk_before_rclk: Time::from_ns(94),
        srclr_low_before_rclk: Time::from_ns(65),
        srclr_high_before_srclk: Time::from_ns(60),
    };

    /// The SN74HC595's minimum over its temperature range, at VCC = 4.5 V.
    pub const SN74_4V5: Requirements = Requirements {
        clock_pulse: Time::from_ns(20),
        clear_pulse: Time::from_ns(20),
        ser_before_srclk: Time::from_ns(25),
        srclk_before_rclk: Time::from_ns(19),
        srclr_low_before_rclk: Time::from_ns(13),
        srclr_high_before_srclk: Time::from_ns(12),
    };
}

impl Timing {
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load, with the minimum
    /// requirements at 25 °C.
    pub const TYPICAL_4V5: Timing = Timing {
        srclk_to_qh_serial: Time::from_ns(17),
        srclr_to_qh_serial: Time::from_ns(18),
        rclk_to_q: Time::from_ns(17),
        enable: Time::from_ns(15),
        disable: Time::from_ns(23),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The SN74HC595's maximum over its temperature range, at VCC = 4.5 V
    /// and a 50 pF load, with its minimum requirements over that range.
    pub const MAX_SN74_4V5: Timing = Timing {
        srclk_to_qh_serial: Time::from_ns(40),
        srclr_to_qh_serial: Time::from_ns(44),
        rclk_to_q: Time::from_ns(37),
        enable: Time::from_ns(37),
        disable: Time::from_ns(50),
        requirements: Requirements::SN74_4V5,
    };

    /// The delays of one part, whose `parameters` are of a table of this
    /// module, such as [`SN74_4V5`], for the component that `sim` builds.
    pub fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            srclk_to_qh_serial: time("tpd(SRCLK-QH')"),
            srclr_to_qh_serial: time("tPHL"),
            rclk_to_q: time("tpd(RCLK-Q)"),
            enable: time("ten"),
            disable: time("tdis"),
            requirements,
        }
    }
}

/// The SN74HC595's delays at VCC = 4.5 V and a 50 pF load: typical at 25 °C,
/// and at most over its temperature range. They go with
/// [`Requirements::SN74_4V5`].
///
/// The datasheet gives no minimum, so a random delay is not below the
/// typical one.
pub const SN74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_SN74_4V5;
    Table {
        rows: &[
            Row::delay("tpd(SRCLK-QH')", TYPICAL.srclk_to_qh_serial, MAX.srclk_to_qh_serial),
            Row::delay("tpd(RCLK-Q)", TYPICAL.rclk_to_q, MAX.rclk_to_q),
            Row::delay("tPHL", TYPICAL.srclr_to_qh_serial, MAX.srclr_to_qh_serial),
            Row::delay("ten", TYPICAL.enable, MAX.enable),
            Row::delay("tdis", TYPICAL.disable, MAX.disable),
        ],
    }
};

/// The SN74HC595's delays as [`SN74_4V5`] has them, but at VCC = 2 V. They go
/// with [`Requirements::SN74_2V`].
pub const SN74_2V: Table = {
    const fn row(symbol: &'static str, typical: u64, maximum: u64) -> Row {
        Row::delay(symbol, Time::from_ns(typical), Time::from_ns(maximum))
    }
    Table {
        rows: &[
            row("tpd(SRCLK-QH')", 50, 200),
            row("tpd(RCLK-Q)", 50, 187),
            row("tPHL", 51, 219),
            row("ten", 40, 187),
            row("tdis", 42, 250),
        ],
    }
};

/// TI's SN74HC595.
///
/// Its names are those of the datasheet's device information table, its pins
/// those of section 5 and its supply that of section 6.3. The datasheet's
/// column for 6 V, the highest supply, is left out: there the part is a little
/// faster than its model.
pub static SN74HC595: Description = Description {
    names: &[
        ("SN74HC595N", "N16"),
        ("SN74HC595D", "D16"),
        ("SN74HC595DW", "DW16"),
        ("SN74HC595DB", "DB16"),
        ("SN74HC595PW", "PW16"),
    ],
    pins: &[
        "QB", "QC", "QD", "QE", "QF", "QG", "QH", "GND", "QH'", "SRCLR", "SRCLK", "RCLK", "OE",
        "SER", "QA", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_BUS, &SERIAL],
    contents: None,
    documents: &[Document::new(
        "SCLS041",
        "J",
        "SNx4HC595 8-bit shift registers with 3-state output registers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc595.pdf",
    )],
    symbols: &[
        ("tpd(SRCLK-QH')", "Delay from SRCLK to QH'"),
        ("tpd(RCLK-Q)", "Delay from RCLK to the outputs QA to QH"),
        ("tPHL", "Delay from SRCLR to QH' low"),
        ("ten", "Delay from OE to the outputs QA to QH driven"),
        ("tdis", "Delay from OE to the outputs QA to QH released"),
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

/// The nets of the chip's pins, from the net on each pin of
/// [`SN74HC595`] by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        ser: pin("SER"),
        srclk: pin("SRCLK"),
        srclr: pin("SRCLR"),
        rclk: pin("RCLK"),
        oe: pin("OE"),
        q: Q.map(pin),
        qh_serial: pin("QH'"),
    }
}

/// What contention findings name QA to QH by.
const Q: [&str; 8] = ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH"];

/// Put a 74HC595 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = HC_BUS.of(sim);
    let mut names = Q.into_iter();
    let q = pins.q.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.rclk_to_q, &through).push_pull(sim, name)
    });
    let chip = Hc595 {
        ser: In::new(sim, pins.ser).named("SER"),
        srclk: In::new(sim, pins.srclk).named("SRCLK"),
        srclr: In::new(sim, pins.srclr).named("SRCLR"),
        rclk: In::new(sim, pins.rclk).named("RCLK"),
        oe: In::new(sim, pins.oe).named("OE"),
        q,
        qh_serial: Out::delayed(sim, pins.qh_serial, timing.srclk_to_qh_serial, SERIAL.of(sim))
            .push_pull(sim, "QH′"),
        timing,
        shift: Bits::UNKNOWN,
        storage: Bits::UNKNOWN,
        srclk_rose_at: None,
        before: [Level::Unknown; 4],
    };
    sim.powered_spawn(move |cx| {
        let mut chip = chip.clone();
        async move {
            chip.power_up();
            loop {
                // Edges are found here rather than waited for one by one, so
                // that edges at the same instant, as of tied clocks, are all
                // seen.
                first(chip.controls().map(In::changed)).await;
                chip.step(cx);
            }
        }
    });
}

/// A 74HC595 on the board: its pins, its registers and what its task has
/// seen of its inputs.
#[derive(Clone)]
struct Hc595 {
    ser: In,
    srclk: In,
    srclr: In,
    rclk: In,
    oe: In,
    q: [Out; 8],
    qh_serial: Out,
    timing: Timing,
    shift: Bits,
    storage: Bits,
    /// When SRCLK last rose.
    srclk_rose_at: Option<Time>,
    /// The levels of [`Hc595::controls`] before this instant's changes.
    before: [Level; 4],
}

/// What the control inputs did at one instant.
#[derive(Clone, Copy)]
struct Edges {
    srclk_rose: bool,
    rclk_rose: bool,
    oe_changed: bool,
}

impl Hc595 {
    /// The inputs whose changes the chip acts on: SRCLK, SRCLR, RCLK and OE.
    fn controls(&self) -> [In; 4] {
        [self.srclk, self.srclr, self.rclk, self.oe]
    }

    /// Drive the outputs as they are from power-up.
    ///
    /// QH′ is driven, and so are QA – QH if OE is low, to levels nobody
    /// knows, but for QH′ if SRCLR is low: that clears the shift register.
    fn power_up(&mut self) {
        self.before = self.controls().map(In::level);
        if self.srclr.level() == Level::Low {
            self.shift = Bits::CLEAR;
        }
        self.qh_serial.drive_after(self.shift.drive(7), Time::ZERO);
        if self.oe.level() == Level::Low {
            for output in &mut self.q {
                output.drive_after(Drive::Unknown, Time::ZERO);
            }
        }
    }

    /// Act on the control inputs' changes at this instant.
    fn step(&mut self, cx: TaskCx) {
        self.pulses_check(cx);
        let now = self.controls().map(In::level);
        let rose = |index: usize| self.before[index] != Level::High && now[index] == Level::High;
        let edges =
            Edges { srclk_rose: rose(0), rclk_rose: rose(2), oe_changed: self.before[3] != now[3] };
        self.before = now;
        self.setup_check(cx, edges);
        self.clock(edges);
        self.outputs_drive(edges);
    }

    /// Report the clock and clear pulses that just ended too short.
    fn pulses_check(&self, cx: TaskCx) {
        let required = self.timing.requirements;
        let clock = required.clock_pulse;
        pulse_check(
            cx,
            self.srclk,
            self.before[0],
            Some(("SRCLK low", clock)),
            Some(("SRCLK high", clock)),
        );
        pulse_check(
            cx,
            self.srclr,
            self.before[1],
            Some(("SRCLR low", required.clear_pulse)),
            None,
        );
        pulse_check(
            cx,
            self.rclk,
            self.before[2],
            Some(("RCLK low", clock)),
            Some(("RCLK high", clock)),
        );
    }

    /// Report the inputs that changed too soon before a clock edge, and
    /// note when SRCLK rose.
    fn setup_check(&mut self, cx: TaskCx, edges: Edges) {
        let required = self.timing.requirements;
        let at = cx.now();
        let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
        let srclr = self.srclr;
        if edges.srclk_rose && srclr.level() == Level::High {
            if too_soon(self.ser, required.ser_before_srclk) {
                cx.report(Finding::setup_time(self.ser.net(), at, "SER before SRCLK↑"));
            }
            let recovered = srclr.previous().is_some_and(|(_, level)| level == Level::Low);
            if recovered && too_soon(srclr, required.srclr_high_before_srclk) {
                let by = "SRCLR high before SRCLK↑";
                cx.report(Finding::setup_time(srclr.net(), at, by));
            }
        }
        if edges.rclk_rose {
            if self
                .srclk_rose_at
                .is_some_and(|rose| rose < at && at - rose < required.srclk_before_rclk)
            {
                let by = "SRCLK↑ before RCLK↑";
                cx.report(Finding::setup_time(self.srclk.net(), at, by));
            }
            if srclr.level() == Level::Low && too_soon(srclr, required.srclr_low_before_rclk) {
                let by = "SRCLR low before RCLK↑";
                cx.report(Finding::setup_time(srclr.net(), at, by));
            }
        }
        if edges.srclk_rose {
            self.srclk_rose_at = Some(at);
        }
    }

    /// Take the clock edges and the clear into the registers, and drive QH′.
    ///
    /// The storage register takes the shift register as it was before this
    /// instant's shift, so that tied clocks leave it one pulse behind.
    fn clock(&mut self, edges: Edges) {
        if edges.rclk_rose {
            self.storage = self.shift;
        }
        let shifted = self.shift;
        if edges.srclk_rose && self.srclr.is_high() {
            let bit = match self.ser.level() {
                Level::Unknown => None,
                _ => Some(self.ser.is_high()),
            };
            self.shift = self.shift.shift(bit);
            self.qh_serial.drive_after(self.shift.drive(7), self.timing.srclk_to_qh_serial);
        }
        if self.srclr.level() == Level::Low {
            self.shift = Bits::CLEAR;
            if shifted != self.shift {
                self.qh_serial.drive_after(self.shift.drive(7), self.timing.srclr_to_qh_serial);
            }
        }
    }

    /// Drive QA – QH from the storage register after RCLK, or after OE
    /// changes.
    fn outputs_drive(&mut self, edges: Edges) {
        if !(edges.rclk_rose || edges.oe_changed) {
            return;
        }
        let enabled = !self.oe.is_high();
        let delay = match (edges.oe_changed, enabled) {
            (false, _) => self.timing.rclk_to_q,
            (true, true) => self.timing.enable,
            (true, false) => self.timing.disable,
        };
        for (stage, output) in self.q.iter_mut().enumerate() {
            let drive = if enabled { self.storage.drive(stage) } else { Drive::HighZ };
            output.drive_after(drive, delay);
        }
    }
}

#[cfg(test)]
mod tests;
