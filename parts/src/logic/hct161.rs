//! The 74HCT161: a synchronous 4-bit binary counter with direct reset.
//!
//! Written from Texas Instruments' CDx4HC161 datasheet, SCHS154D, revised
//! October 2003, which covers the CD74HCT161, by page, as it has no section
//! numbers. Other makers' parts behave the same, with their own timing.
//!
//! MR is active low and acts at once: "reset action occurs regardless of
//! the level of the SPE, PE and TE inputs (and the clock input, CP, in the
//! 'HC161 and 'HCT161 types)" (page 1). While MR is high, on a rising edge
//! of CP, the counter takes P0 to P3 while SPE is low, whatever PE and TE
//! are. While SPE is high, it counts up, from 15 to 0, if PE and TE are
//! both high, and holds its count if either is low. TC is high while TE is
//! high and the count is 15 (page 3, function table and note 1).
//!
//! The inputs are checked against the prerequisites for switching
//! specifications (page 7), and what misses them is reported as a
//! [`ClockFrequency`](microsim_core::FindingKind::ClockFrequency),
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met. The function table
//! asks SPE, PE and TE to be steady one setup time before the edge, at
//! either level, so the inputs are checked around the edges at which they
//! decide anything: SPE at every edge, P0 to P3 at an edge that loads, and
//! PE and TE at an edge that does not. The datasheet gives a minimum width
//! for CP low only, so nothing is checked of CP high but the clock
//! frequency, which is checked between the edges that clock the counter.
//!
//! Notes 2 and 3 on page 3 ask more: PE and TE should fall, and SPE should
//! rise, "only while CP is HIGH for conventional operation". Such a change
//! while CP is low is reported as a setup time finding at the next rising
//! edge of CP. With CP low for its minimum width, this asks more than the
//! setup times of these changes do.
//!
//! The datasheet does not say what the counter holds after power-up. The
//! model does not know either: until it is loaded or reset, its outputs
//! are driven to levels nobody knows. A count that is partly unknown still
//! counts: a bit whose carry in is known stays known. A data input driven
//! to a level nobody knows is loaded as a bit nobody knows. While MR floats
//! or is at a level nobody knows, so is the count. An MR, SPE, PE, TE or
//! data input that floats or is at a level nobody knows when an edge
//! samples it is a finding.
//!
//! # Timing
//!
//! The outputs follow CP, MR and TE after the delays of the switching
//! specifications for the HCT types (page 8), which give tPLH and tPHL as
//! one figure. The typical delays there are at a load of 15 pF and give
//! none from MR to TC, so the model offers the maximum delays alone.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{Delays, In};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, Time, first};
use microsim_core::units::Voltage;

use super::counter;
use super::outputs::CD74_STANDARD;
use super::supply::HCT;
use crate::description::{Column, Description};

/// The nets the chip's pins are on, by the names of the datasheet's page 2.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// MR, the master reset, active low.
    pub mr: NetId,
    /// CP, the clock.
    pub cp: NetId,
    /// SPE, the synchronous parallel enable, active low.
    pub spe: NetId,
    /// PE, a count enable.
    pub pe: NetId,
    /// TE, the other count enable, which also enables TC.
    pub te: NetId,
    /// P0 to P3, P0 the least significant.
    pub p: [NetId; 4],
    /// Q0 to Q3, Q0 the least significant.
    pub q: [NetId; 4],
    /// TC, the terminal count.
    pub tc: NetId,
}

/// The maximum propagation delays, from the datasheet's switching
/// specifications for the HCT types at VCC = 4.5 V and a load of 50 pF
/// (page 8), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From CP to any Q.
    pub clock_to_q: Time,
    /// From CP to TC.
    pub clock_to_tc: Time,
    /// From TE to TC.
    pub te_to_tc: Time,
    /// tPHL, from MR to any Q.
    pub reset_to_q: Time,
    /// tPHL, from MR to TC.
    pub reset_to_tc: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// The maximum clock frequency, and minimum pulse widths, setup, hold and
/// recovery times, from the prerequisites for switching specifications for
/// the HCT types at VCC = 4.5 V (page 7).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fMAX, the clock frequency, at most.
    pub max_clock_hz: u64,
    /// tW(L), CP low.
    pub clock_low: Time,
    /// tW, MR low.
    pub reset_pulse: Time,
    /// tSU, P0 to P3 before CP↑.
    pub data_before_cp: Time,
    /// tSU, PE or TE before CP↑.
    pub enable_before_cp: Time,
    /// tSU, SPE before CP↑.
    pub spe_before_cp: Time,
    /// tREC, MR inactive before CP↑.
    pub mr_before_cp: Time,
    /// tH, P0 to P3 after CP↑.
    pub data_after_cp: Time,
    /// tH, PE or TE after CP↑.
    pub enable_after_cp: Time,
    /// tH, SPE after CP↑.
    pub spe_after_cp: Time,
}

impl Requirements {
    /// What the chip asks at 25 °C.
    pub const AT_25C_4V5: Requirements = Requirements {
        max_clock_hz: 30_000_000,
        clock_low: Time::from_ns(16),
        reset_pulse: Time::from_ns(20),
        data_before_cp: Time::from_ns(10),
        enable_before_cp: Time::from_ns(13),
        spe_before_cp: Time::from_ns(12),
        mr_before_cp: Time::from_ns(15),
        data_after_cp: Time::from_ns(5),
        enable_after_cp: Time::from_ns(3),
        spe_after_cp: Time::from_ns(3),
    };

    /// What the chip asks over −40 °C to 85 °C.
    pub const AT_85C_4V5: Requirements = Requirements {
        max_clock_hz: 24_000_000,
        clock_low: Time::from_ns(20),
        reset_pulse: Time::from_ns(25),
        data_before_cp: Time::from_ns(13),
        enable_before_cp: Time::from_ns(16),
        spe_before_cp: Time::from_ns(15),
        mr_before_cp: Time::from_ns(19),
        data_after_cp: Time::from_ns(5),
        enable_after_cp: Time::from_ns(3),
        spe_after_cp: Time::from_ns(3),
    };

    /// What the chip asks over −55 °C to 125 °C.
    pub const AT_125C_4V5: Requirements = Requirements {
        max_clock_hz: 20_000_000,
        clock_low: Time::from_ns(24),
        reset_pulse: Time::from_ns(30),
        data_before_cp: Time::from_ns(15),
        enable_before_cp: Time::from_ns(20),
        spe_before_cp: Time::from_ns(18),
        mr_before_cp: Time::from_ns(22),
        data_after_cp: Time::from_ns(5),
        enable_after_cp: Time::from_ns(3),
        spe_after_cp: Time::from_ns(3),
    };
}

impl Timing {
    /// The maximum at 25 °C, with what the chip asks at 25 °C.
    pub const MAX_25C_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(39),
        clock_to_tc: Time::from_ns(42),
        te_to_tc: Time::from_ns(32),
        reset_to_q: Time::from_ns(50),
        reset_to_tc: Time::from_ns(50),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The maximum over −40 °C to 85 °C, with what the chip asks there.
    pub const MAX_85C_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(49),
        clock_to_tc: Time::from_ns(53),
        te_to_tc: Time::from_ns(40),
        reset_to_q: Time::from_ns(63),
        reset_to_tc: Time::from_ns(63),
        requirements: Requirements::AT_85C_4V5,
    };

    /// The maximum over −55 °C to 125 °C, with what the chip asks there.
    pub const MAX_125C_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(59),
        clock_to_tc: Time::from_ns(63),
        te_to_tc: Time::from_ns(48),
        reset_to_q: Time::from_ns(75),
        reset_to_tc: Time::from_ns(75),
        requirements: Requirements::AT_125C_4V5,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_tc: time("tPHL,tPLH(CP-TC)"),
            clock_to_q: time("tPHL,tPLH(CP-Q)"),
            te_to_tc: time("tPHL,tPLH(TE-TC)"),
            reset_to_q: time("tPHL(MR-Q)"),
            reset_to_tc: time("tPHL(MR-TC)"),
            requirements,
        }
    }
}

/// What findings name the chip's pins and requirements by.
const NAMES: counter::Names = counter::Names {
    clr: "MR",
    clk: "CP",
    load: "SPE",
    enables: [["PE", "PE before CP↑", "PE after CP↑"], ["TE", "TE before CP↑", "TE after CP↑"]],
    data: [
        ["P0", "P0 before CP↑", "P0 after CP↑", "Q0"],
        ["P1", "P1 before CP↑", "P1 after CP↑", "Q1"],
        ["P2", "P2 before CP↑", "P2 after CP↑", "Q2"],
        ["P3", "P3 before CP↑", "P3 after CP↑", "Q3"],
    ],
    rco: "TC",
    clr_low: "MR low",
    clk_low: "CP low",
    clk_high: "CP high",
    clk_frequency: "CP frequency",
    clr_before_clk: "MR inactive before CP↑",
    load_before_clk: "SPE before CP↑",
    load_after_clk: "SPE after CP↑",
};

/// What findings name the changes that notes 2 and 3 ask for while CP is
/// high, by PE, TE and SPE.
const WHILE_CP_LOW: [&str; 3] =
    ["PE falling while CP low", "TE falling while CP low", "SPE rising while CP low"];

/// Put a 74HCT161 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let counter_pins = counter::Pins {
        clr: pins.mr,
        clk: pins.cp,
        load: pins.spe,
        enp: pins.pe,
        ent: pins.te,
        data: pins.p,
        q: pins.q,
        rco: pins.tc,
    };
    let required = timing.requirements;
    let counter_required = counter::Requirements {
        max_clock_hz: required.max_clock_hz,
        clock_low: required.clock_low,
        clock_high: None,
        clear_pulse: required.reset_pulse,
        data_before_clk: required.data_before_cp,
        enable_before_clk: required.enable_before_cp,
        load_before_clk: required.spe_before_cp,
        clr_before_clk: required.mr_before_cp,
        data_after_clk: required.data_after_cp,
        enable_after_clk: required.enable_after_cp,
        load_after_clk: required.spe_after_cp,
    };
    let both = |time: Time| Delays { rise: time, fall: time };
    let counter_timing = counter::Timing {
        clock_to_q: both(timing.clock_to_q),
        clock_to_rco: both(timing.clock_to_tc),
        ent_to_rco: both(timing.te_to_tc),
        clear_to_q: timing.reset_to_q,
        clear_to_rco: timing.reset_to_tc,
    };
    counter::add(sim, counter_pins, &NAMES, counter_timing, counter_required, &CD74_STANDARD);
    changes_check_while_cp_high(sim, pins);
}

/// Report PE or TE falling, or SPE rising, while CP is not high, at the
/// next rising edge of CP: page 3, notes 2 and 3.
fn changes_check_while_cp_high(sim: &mut Builder, pins: Pins) {
    let cp = In::new(sim, pins.cp);
    let inputs = [pins.pe, pins.te, pins.spe].map(|net| In::new(sim, net));
    // The level each input leaves when it makes the change the notes ask
    // for while CP is high.
    let from = [Level::High, Level::High, Level::Low];
    sim.powered_spawn(move |cx| async move {
        let mut before = (cp.level(), inputs.map(In::level));
        let mut pending = [false; 3];
        loop {
            first([cp].into_iter().chain(inputs).map(In::changed)).await;
            let now = (cp.level(), inputs.map(In::level));
            for index in 0..3 {
                let changed = before.1[index] == from[index] && now.1[index] != from[index];
                if changed && now.0 != Level::High {
                    pending[index] = true;
                }
            }
            if before.0 != Level::High && now.0 == Level::High {
                for index in 0..3 {
                    if pending[index] {
                        let net = inputs[index].net();
                        cx.report(Finding::setup_time(net, cx.now(), WHILE_CP_LOW[index]));
                    }
                }
                pending = [false; 3];
            }
            before = now;
        }
    });
}

/// The CD74HCT161's delays: typical at VCC = 5 V, 25 °C and 15 pF, and at most
/// at VCC = 4.5 V and 50 pF over −40 °C to 85 °C. MR to TC has no typical one.
pub const CD74_4V5: Table = {
    const MAX: Timing = Timing::MAX_85C_4V5;
    Table {
        rows: &[
            Row::delay("tPHL,tPLH(CP-TC)", Time::from_ns(18), MAX.clock_to_tc),
            Row::delay("tPHL,tPLH(CP-Q)", Time::from_ns(16), MAX.clock_to_q),
            Row::delay("tPHL,tPLH(TE-TC)", Time::from_ns(13), MAX.te_to_tc),
            Row::delay("tPHL(MR-Q)", Time::from_ns(21), MAX.reset_to_q),
            Row::at_most("tPHL(MR-TC)", MAX.reset_to_tc),
        ],
    }
};

/// TI's CD74HCT161, from pages 1, 2, 5, 7 and 8 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static CD74HCT161: Description = Description {
    names: &[("CD74HCT161E", "N16"), ("CD74HCT161M", "D16")],
    pins: &[
        "MR", "CP", "P0", "P1", "P2", "P3", "PE", "GND", "SPE", "TE", "Q3", "Q2", "Q1", "Q0", "TC",
        "VCC",
    ],
    supply: Some(HCT),
    outputs: &[&CD74_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCHS154",
        "D",
        "CD54/74HC161, CD54/74HCT161, CD54/74HC163, CD54/74HCT163 presettable counters, datasheet",
        "https://www.ti.com/lit/ds/symlink/cd74hct161.pdf",
    )],
    symbols: &[
        ("tPHL,tPLH(CP-TC)", "Delay from CP to TC"),
        ("tPHL,tPLH(CP-Q)", "Delay from CP to Q"),
        ("tPHL,tPLH(TE-TC)", "Delay from TE to TC"),
        ("tPHL(MR-Q)", "Delay from MR to Q"),
        ("tPHL(MR-TC)", "Delay from MR to TC"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4500),
        parameters: CD74_4V5,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, Requirements::AT_85C_4V5, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`CD74HCT161`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        mr: pin("MR"),
        cp: pin("CP"),
        spe: pin("SPE"),
        pe: pin("PE"),
        te: pin("TE"),
        p: ["P0", "P1", "P2", "P3"].map(pin),
        q: ["Q0", "Q1", "Q2", "Q3"].map(pin),
        tc: pin("TC"),
    }
}

#[cfg(test)]
mod tests;
