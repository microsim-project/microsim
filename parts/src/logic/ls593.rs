//! The 74LS593: an 8-bit binary counter with an input register and 3-state
//! I/O.
//!
//! Written from Texas Instruments' SN54LS592/SN54LS593/SN74LS592/SN74LS593
//! datasheet, SDLS004, revised March 1988, a scan, by page, as it has no
//! section numbers. Other makers' parts behave the same, with their own
//! timing.
//!
//! The eight pins A/QA to H/QH are both the register's inputs and the
//! counter's outputs. They drive the count while G is high and G̅ low, and
//! are inputs otherwise (page 1, output enable control). On a rising edge
//! of RCK while R̅C̅K̅E̅N̅ is low, the register takes the pins, whatever drives
//! them (page 2, logic symbol: RCK clocks the register while G1 is active).
//!
//! The counter has a direct, overriding load and clear (page 1). While
//! C̅L̅O̅A̅D̅ is low, the count is the register's, and follows it when RCK
//! clocks the register (page 8: RCK↑ to RCO with C̅L̅O̅A̅D̅ low). While C̅C̅L̅R̅ is
//! low, the count is 0. While both are low, the logic diagram (page 4) both
//! sets and resets the flip-flops whose register bit is 1, and the model
//! does not know what those hold. While neither is low, on a rising edge of
//! CCK, the counter counts up, from 255 to 0, if CCKEN is high or C̅C̅K̅E̅N̅
//! low (page 1, counter clock enable control). R̅C̅O̅ is low while the count is
//! 255 (page 1: "A low-going RCO pulse will be obtained when the counter
//! reaches the hex word FF", and the logic diagram on page 4, which gates
//! R̅C̅O̅ from the count alone).
//!
//! The inputs are checked against the recommended operating conditions
//! (page 6), and what misses them is reported as a
//! [`ClockFrequency`](microsim_core::FindingKind::ClockFrequency),
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) or
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding. The model
//! still acts on such an input as if it had been met. Every hold time is
//! 0 ns, which nothing misses. The datasheet gives tw for the clocks
//! without saying high or low, and the model asks it of both. It gives
//! setup times for R̅C̅K̅E̅N̅ low and for the count enables enabling, and the
//! model asks the same of their changes the other way, which decide just as
//! much whether an edge clocks. The clock frequency, 20 MHz, is checked
//! too, between the edges of CCK that the direct inputs leave to clock the
//! counter, though two minimum clock pulses of 25 ns make 20 MHz, so a
//! clock too fast misses those first.
//!
//! The datasheet does not say what the register or the counter holds after
//! power-up. The model does not know either: until they are loaded or
//! cleared, they hold bits nobody knows. A count that is partly unknown
//! still counts: a bit whose carry in is known stays known. A pin at a
//! level nobody knows is taken into the register as a bit nobody knows.
//! While a direct input or a count enable is at a level nobody knows, so
//! are the bits of the count that it decides. While G or G̅ is, and the
//! other does not turn the outputs off, the pins are driven to a level
//! nobody knows. An input that floats where it decides anything, when an
//! edge samples it, is a finding: TTL inputs left open tend to read high,
//! but the datasheet gives them no level. The pins A/QA to H/QH are the
//! exception: each has a pull-up of 25 kΩ nominal to VCC (page 2, the
//! equivalent of the A thru H inputs), which the model has too.
//!
//! # Timing
//!
//! The outputs follow CCK, C̅L̅O̅A̅D̅, C̅C̅L̅R̅, G, G̅ and RCK after the delays of
//! the switching characteristics, at VCC = 5 V and 25 °C, the only
//! conditions they are given for (page 8). When several of them change at
//! once, an output follows after the longest of their delays. The
//! datasheet gives no delay from RCK to the count while C̅L̅O̅A̅D̅ is low, only
//! to R̅C̅O̅, which is gated from the count (page 4): the count has settled
//! by then, and the model takes the longer of RCK's two delays to R̅C̅O̅ for
//! the pins too.

use microsim_core::Finding;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::{frequency_check, pulse_check};
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_core::units::Voltage;

use super::counter::next;
use super::outputs::LS_BUS;
use super::supply::LS;
use crate::bits::drive;
use crate::description::{Column, Description};
use crate::output::{Loaded, Output, Voltages};

/// RCO, from the electrical characteristics on page 7, at 16 mA.
const RIPPLE_CARRY: Output = Output::new(&[Voltages::low(4_750, Loaded::volts(350, 500, 16_000))]);

/// The pull-up of each of A to H, nominally 25 kΩ (page 2).
const PULL_UP: Electrical = Electrical { pull_up: 25_000.0, ..Electrical::PLACEHOLDER };

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A/QA to H/QH, A/QA the least significant: the register's inputs and
    /// the counter's outputs.
    pub io: [NetId; 8],
    /// C̅L̅O̅A̅D̅, the counter's direct load, active low.
    pub cload: NetId,
    /// C̅C̅L̅R̅, the counter's direct clear, active low.
    pub cclr: NetId,
    /// CCK, the counter's clock.
    pub cck: NetId,
    /// CCKEN, a counter clock enable, active high.
    pub ccken: NetId,
    /// C̅C̅K̅E̅N̅, the other counter clock enable, active low.
    pub ccken_bar: NetId,
    /// RCK, the register's clock.
    pub rck: NetId,
    /// R̅C̅K̅E̅N̅, the register clock enable, active low.
    pub rcken: NetId,
    /// G, an output enable, active high.
    pub g: NetId,
    /// G̅, the other output enable, active low.
    pub g_bar: NetId,
    /// R̅C̅O̅, the ripple carry output, active low.
    pub rco: NetId,
}

/// The delays from an output enable to an output that it turns on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Enable {
    /// tPZH, to high.
    pub zh: Time,
    /// tPZL, to low.
    pub zl: Time,
}

/// The delays from an output enable to an output that it turns off.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Disable {
    /// tPHZ, from high.
    pub hz: Time,
    /// tPLZ, from low.
    pub lz: Time,
}

/// The propagation delays of the SN74LS593, from the switching
/// characteristics at VCC = 5 V and 25 °C (page 8), and what the chip asks
/// of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from CCK↑ to Q.
    pub clock_to_q: Delays,
    /// tPLH and tPHL, from C̅L̅O̅A̅D̅↓ to Q.
    pub load_to_q: Delays,
    /// tPHL, from C̅C̅L̅R̅↓ to Q.
    pub clear_to_q: Time,
    /// From G↑.
    pub g_enable: Enable,
    /// From G̅↓.
    pub g_bar_enable: Enable,
    /// From G↓.
    pub g_disable: Disable,
    /// From G̅↑.
    pub g_bar_disable: Disable,
    /// tPLH and tPHL, from CCK↑ to R̅C̅O̅.
    pub clock_to_rco: Delays,
    /// tPLH and tPHL, from C̅L̅O̅A̅D̅↓ to R̅C̅O̅.
    pub load_to_rco: Delays,
    /// tPLH, from C̅C̅L̅R̅↓ to R̅C̅O̅.
    pub clear_to_rco: Time,
    /// tPLH and tPHL, from RCK↑ to R̅C̅O̅ while C̅L̅O̅A̅D̅ is low.
    pub register_to_rco: Delays,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// The maximum clock frequency, and minimum pulse durations and setup
/// times, from the SN74LS593's recommended operating conditions (page 6).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fCCK, the counter clock frequency, at most.
    pub max_clock_hz: u64,
    /// tw(CCK), CCK high or low.
    pub counter_clock_pulse: Time,
    /// tw(C̅C̅L̅R̅), C̅C̅L̅R̅ low.
    pub clear_pulse: Time,
    /// tw(RCK), RCK high or low.
    pub register_clock_pulse: Time,
    /// tw(C̅L̅O̅A̅D̅), C̅L̅O̅A̅D̅ low.
    pub load_pulse: Time,
    /// tsu, R̅C̅K̅E̅N̅ before RCK↑.
    pub rcken_before_rck: Time,
    /// tsu, CCKEN and C̅C̅K̅E̅N̅ before CCK↑.
    pub enable_before_cck: Time,
    /// tsu, C̅C̅L̅R̅ inactive before CCK↑.
    pub cclr_before_cck: Time,
    /// tsu, C̅L̅O̅A̅D̅ inactive before CCK↑.
    pub cload_before_cck: Time,
    /// tsu, RCK↑ before C̅L̅O̅A̅D̅↑: page 6, note 2, "This time insures the
    /// data saved by RCK ↑ will also be loaded into the counter."
    pub rck_before_cload: Time,
    /// tsu, A to H before RCK↑.
    pub data_before_rck: Time,
}

impl Requirements {
    /// The SN74LS593's minimum.
    pub const SN74LS593: Requirements = Requirements {
        max_clock_hz: 20_000_000,
        counter_clock_pulse: Time::from_ns(25),
        clear_pulse: Time::from_ns(20),
        register_clock_pulse: Time::from_ns(20),
        load_pulse: Time::from_ns(40),
        rcken_before_rck: Time::from_ns(20),
        enable_before_cck: Time::from_ns(30),
        cclr_before_cck: Time::from_ns(20),
        cload_before_cck: Time::from_ns(20),
        rck_before_cload: Time::from_ns(30),
        data_before_rck: Time::from_ns(20),
    };
}

impl Timing {
    /// Typical, with the minimum requirements.
    pub const TYPICAL_5V: Timing = Timing {
        clock_to_q: Delays::ns(14, 26),
        load_to_q: Delays::ns(34, 28),
        clear_to_q: Time::from_ns(25),
        g_enable: Enable { zh: Time::from_ns(31), zl: Time::from_ns(27) },
        g_bar_enable: Enable { zh: Time::from_ns(29), zl: Time::from_ns(31) },
        g_disable: Disable { hz: Time::from_ns(33), lz: Time::from_ns(35) },
        g_bar_disable: Disable { hz: Time::from_ns(26), lz: Time::from_ns(28) },
        clock_to_rco: Delays::ns(14, 20),
        load_to_rco: Delays::ns(31, 27),
        clear_to_rco: Time::from_ns(30),
        register_to_rco: Delays::ns(42, 33),
        requirements: Requirements::SN74LS593,
    };

    /// The maximum, with the minimum requirements.
    pub const MAX_5V: Timing = Timing {
        clock_to_q: Delays::ns(21, 39),
        load_to_q: Delays::ns(51, 42),
        clear_to_q: Time::from_ns(38),
        g_enable: Enable { zh: Time::from_ns(47), zl: Time::from_ns(40) },
        g_bar_enable: Enable { zh: Time::from_ns(45), zl: Time::from_ns(47) },
        g_disable: Disable { hz: Time::from_ns(50), lz: Time::from_ns(52) },
        g_bar_disable: Disable { hz: Time::from_ns(39), lz: Time::from_ns(42) },
        clock_to_rco: Delays::ns(21, 30),
        load_to_rco: Delays::ns(47, 41),
        clear_to_rco: Time::from_ns(45),
        register_to_rco: Delays::ns(63, 50),
        requirements: Requirements::SN74LS593,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_q: Delays { rise: time("tPLH(CCK-Q)"), fall: time("tPHL(CCK-Q)") },
            load_to_q: Delays { rise: time("tPLH(CLOAD-Q)"), fall: time("tPHL(CLOAD-Q)") },
            clear_to_q: time("tPHL(CCLR-Q)"),
            g_enable: Enable { zh: time("tPZH(G-Q)"), zl: time("tPZL(G-Q)") },
            g_bar_enable: Enable { zh: time("tPZH(G_BAR-Q)"), zl: time("tPZL(G_BAR-Q)") },
            g_disable: Disable { hz: time("tPHZ(G-Q)"), lz: time("tPLZ(G-Q)") },
            g_bar_disable: Disable { hz: time("tPHZ(G_BAR-Q)"), lz: time("tPLZ(G_BAR-Q)") },
            clock_to_rco: Delays { rise: time("tPLH(CCK-RCO)"), fall: time("tPHL(CCK-RCO)") },
            load_to_rco: Delays { rise: time("tPLH(CLOAD-RCO)"), fall: time("tPHL(CLOAD-RCO)") },
            clear_to_rco: time("tPLH(CCLR-RCO)"),
            register_to_rco: Delays { rise: time("tPLH(RCK-RCO)"), fall: time("tPHL(RCK-RCO)") },
            requirements,
        }
    }
}

/// What findings name the pins A/QA to H/QH by: the input, before RCK↑,
/// and the output.
const IO: [[&str; 3]; 8] = [
    ["A/QA", "A/QA before RCK↑", "QA"],
    ["B/QB", "B/QB before RCK↑", "QB"],
    ["C/QC", "C/QC before RCK↑", "QC"],
    ["D/QD", "D/QD before RCK↑", "QD"],
    ["E/QE", "E/QE before RCK↑", "QE"],
    ["F/QF", "F/QF before RCK↑", "QF"],
    ["G/QG", "G/QG before RCK↑", "QG"],
    ["H/QH", "H/QH before RCK↑", "QH"],
];

/// Eight bits, bit 0 for A/QA, each `None` if nobody knows it.
type Byte = [Option<bool>; 8];

/// Each bit that `a` and `b` agree on, and `None` for the others: what is
/// known when either may hold.
fn merge(a: Byte, b: Byte) -> Byte {
    std::array::from_fn(|bit| if a[bit] == b[bit] { a[bit] } else { None })
}

/// Whether a direct input at `level`, active low, is active, if anyone
/// knows.
fn active_low(level: Level) -> Option<bool> {
    level.bit().map(|high| !high)
}

/// The count that the direct inputs leave of `count`: 0 while C̅C̅L̅R̅ is
/// active, the register while C̅L̅O̅A̅D̅ is, and for each bit, what every way
/// an unknown input could be agrees on.
fn overridden(count: Byte, register: Byte, clear: Option<bool>, load: Option<bool>) -> Byte {
    let ways = |known: Option<bool>| match known {
        Some(active) => vec![active],
        None => vec![false, true],
    };
    std::array::from_fn(|bit| {
        let mut results = Vec::new();
        for &clear in &ways(clear) {
            for &load in &ways(load) {
                results.push(match (clear, load) {
                    (false, false) => count[bit],
                    (true, false) => Some(false),
                    (false, true) => register[bit],
                    // Set and reset at once where the register bit is 1.
                    (true, true) => register[bit].filter(|&high| !high),
                });
            }
        }
        let first = results[0];
        if results.iter().all(|&result| result == first) { first } else { None }
    })
}

/// Whether CCKEN at `ccken` and C̅C̅K̅E̅N̅ at `ccken_bar` let CCK clock the
/// counter, if anyone knows: page 1, counter clock enable control.
fn count_enabled(ccken: Level, ccken_bar: Level) -> Option<bool> {
    match (ccken, ccken_bar) {
        (Level::High, _) | (_, Level::Low) => Some(true),
        (Level::Low, Level::High) => Some(false),
        _ => None,
    }
}

/// Whether G at `g` and G̅ at `g_bar` turn the outputs on, if anyone knows:
/// page 1, output enable control.
fn outputs_on(g: Level, g_bar: Level) -> Option<bool> {
    match (g, g_bar) {
        (Level::Low, _) | (_, Level::High) => Some(false),
        (Level::High, Level::Low) => Some(true),
        _ => None,
    }
}

/// How a pin that shows `bit` is driven while the outputs are `on`.
fn output(on: Option<bool>, bit: Option<bool>) -> Drive {
    match on {
        Some(true) => drive(bit),
        Some(false) => Drive::HighZ,
        None => Drive::Unknown,
    }
}

/// R̅C̅O̅ for `count`: low while it is 255.
fn ripple_carry(count: Byte) -> Drive {
    if count.contains(&Some(false)) {
        Drive::High
    } else if count.iter().all(|&bit| bit == Some(true)) {
        Drive::Low
    } else {
        Drive::Unknown
    }
}

/// The delay from an output enable to an output that goes from `was` to
/// `is`: the shorter of two where the level is not known.
fn switch(enable: Enable, disable: Disable, was: Drive, is: Drive) -> Time {
    match (was, is) {
        (Drive::High, Drive::HighZ) => disable.hz,
        (Drive::Low, Drive::HighZ) => disable.lz,
        (_, Drive::HighZ) => disable.hz.min(disable.lz),
        (Drive::HighZ, Drive::High) => enable.zh,
        (Drive::HighZ, Drive::Low) => enable.zl,
        _ => enable.zh.min(enable.zl),
    }
}

/// Put a 74LS593 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = LS_BUS.of(sim);
    let named = |net, name| In::new(sim, net).named(name);
    let cload = named(pins.cload, "CLOAD");
    let cclr = named(pins.cclr, "CCLR");
    let cck = named(pins.cck, "CCK");
    let ccken = named(pins.ccken, "CCKEN");
    let ccken_bar = named(pins.ccken_bar, "CCKEN bar");
    let rck = named(pins.rck, "RCK");
    let rcken = named(pins.rcken, "RCKEN");
    let g = named(pins.g, "G");
    let g_bar = named(pins.g_bar, "G bar");
    let mut io = [cload; 8];
    let mut q = Vec::with_capacity(8);
    for (index, [name, _, q_name]) in IO.into_iter().enumerate() {
        let net = pins.io[index];
        io[index] = In::new(sim, net).named(name);
        q.push(Out::delayed(sim, net, Time::ZERO, &through).push_pull(sim, q_name));
        let pull_up = sim.driver_add(net, PULL_UP);
        sim.drive(pull_up, Drive::PullUp);
    }
    let chip = Ls593 {
        cload,
        cclr,
        cck,
        ccken,
        ccken_bar,
        rck,
        rcken,
        g,
        g_bar,
        io,
        q,
        rco: Out::delayed(sim, pins.rco, Time::ZERO, RIPPLE_CARRY.of(sim)).push_pull(sim, "RCO"),
        timing,
        register: [None; 8],
        count: [None; 8],
        before: [Level::Unknown; 9],
        counted_at: None,
        registered_at: None,
    };
    sim.powered_spawn(move |cx| {
        let mut chip = chip.clone();
        async move {
            chip.power_up();
            loop {
                first(chip.controls().into_iter().chain(chip.io).map(In::changed)).await;
                chip.step(cx);
            }
        }
    });
}

/// Where [`Ls593::controls`] has each input.
const CLOAD: usize = 0;
const CCLR: usize = 1;
const CCK: usize = 2;
const RCK: usize = 5;
const G: usize = 7;
const G_BAR: usize = 8;

/// A 74LS593 on the board: its pins, its counter and register, and what
/// its task has seen of its inputs.
#[derive(Clone)]
struct Ls593 {
    cload: In,
    cclr: In,
    cck: In,
    ccken: In,
    ccken_bar: In,
    rck: In,
    rcken: In,
    g: In,
    g_bar: In,
    /// A to H, as inputs.
    io: [In; 8],
    /// A to H, as outputs.
    q: Vec<Out>,
    rco: Out,
    timing: Timing,
    register: Byte,
    count: Byte,
    /// The levels of [`Ls593::controls`] before this instant's changes.
    before: [Level; 9],
    /// When CCK last clocked the counter.
    counted_at: Option<Time>,
    /// When RCK last clocked the register.
    registered_at: Option<Time>,
}

impl Ls593 {
    /// The inputs other than A to H.
    fn controls(&self) -> [In; 9] {
        [
            self.cload,
            self.cclr,
            self.cck,
            self.ccken,
            self.ccken_bar,
            self.rck,
            self.rcken,
            self.g,
            self.g_bar,
        ]
    }

    /// Drive the outputs as they are from power-up: to what the direct
    /// inputs say, or to levels nobody knows.
    fn power_up(&mut self) {
        let (clear, load) = (active_low(self.cclr.level()), active_low(self.cload.level()));
        self.count = overridden([None; 8], self.register, clear, load);
        let on = outputs_on(self.g.level(), self.g_bar.level());
        for (bit, pin) in self.q.iter_mut().enumerate() {
            pin.drive_after(output(on, self.count[bit]), Time::ZERO);
        }
        self.rco.drive_after(ripple_carry(self.count), Time::ZERO);
        self.before = self.controls().map(In::level);
    }

    /// Act on the inputs' changes at this instant.
    fn step(&mut self, cx: TaskCx) {
        let before = self.before;
        let now = self.controls().map(In::level);
        self.pulses_check(cx, before);
        self.load_recovery_check(cx, before, now);
        let (was_register, was_count) = (self.register, self.count);
        self.clock_register(cx, before, now);
        let counted = self.clock_counter(cx, before, now);
        // The direct inputs.
        self.count =
            overridden(self.count, self.register, active_low(now[CCLR]), active_low(now[CLOAD]));
        self.outputs_drive(before, now, was_register, was_count, counted);
        self.before = now;
    }

    /// Report the clock, clear and load pulses that just ended too short.
    fn pulses_check(&self, cx: TaskCx, before: [Level; 9]) {
        let required = self.timing.requirements;
        let clock = required.counter_clock_pulse;
        let (low, high) = (("CCK low", clock), ("CCK high", clock));
        pulse_check(cx, self.cck, before[CCK], Some(low), Some(high));
        let register_clock = required.register_clock_pulse;
        let (low, high) = (("RCK low", register_clock), ("RCK high", register_clock));
        pulse_check(cx, self.rck, before[RCK], Some(low), Some(high));
        let clear = ("CCLR low", required.clear_pulse);
        pulse_check(cx, self.cclr, before[CCLR], Some(clear), None);
        let load = ("CLOAD low", required.load_pulse);
        pulse_check(cx, self.cload, before[CLOAD], Some(load), None);
    }

    /// Report an RCK↑ too soon before CLOAD rises.
    fn load_recovery_check(&self, cx: TaskCx, before: [Level; 9], now: [Level; 9]) {
        let at = cx.now();
        let cload_rose = before[CLOAD] == Level::Low && now[CLOAD] == Level::High;
        let limit = self.timing.requirements.rck_before_cload;
        if cload_rose && self.registered_at.is_some_and(|edge| at - edge < limit) {
            cx.report(Finding::setup_time(self.rck.net(), at, "RCK↑ before CLOAD↑"));
        }
    }

    /// Take A to H into the register on RCK↑ while RCKEN is low.
    fn clock_register(&mut self, cx: TaskCx, before: [Level; 9], now: [Level; 9]) {
        let required = self.timing.requirements;
        let at = cx.now();
        let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
        if before[RCK] == Level::Low && now[RCK] == Level::High {
            if too_soon(self.rcken, required.rcken_before_rck) {
                cx.report(Finding::setup_time(self.rcken.net(), at, "RCKEN before RCK↑"));
            }
            let taken = self.io.map(|input| match input.level() {
                Level::Unknown => None,
                _ => input.sample(),
            });
            match self.rcken.sample() {
                Some(false) => {
                    for (&input, [_, before_rck, _]) in self.io.iter().zip(IO) {
                        if too_soon(input, required.data_before_rck) {
                            cx.report(Finding::setup_time(input.net(), at, before_rck));
                        }
                    }
                    self.registered_at = Some(at);
                    self.register = taken;
                }
                Some(true) => {}
                None => self.register = merge(self.register, taken),
            }
        } else if before[RCK] != now[RCK]
            && now[RCK].bit().is_none()
            && self.rcken.level() != Level::High
        {
            // Nobody knows whether RCK rose.
            self.register = [None; 8];
        }
    }

    /// Count on CCK↑ while CCKEN and CCKEN bar enable it, unless a direct
    /// input overrides the counter. Gives whether CCK clocked it.
    fn clock_counter(&mut self, cx: TaskCx, before: [Level; 9], now: [Level; 9]) -> bool {
        let enabled = || count_enabled(self.ccken.level(), self.ccken_bar.level());
        let not_overridden = now[CLOAD] != Level::Low && now[CCLR] != Level::Low;
        if before[CCK] == Level::Low && now[CCK] == Level::High && not_overridden {
            // The edge samples the direct inputs and the enables.
            let direct = [self.cload.sample(), self.cclr.sample()];
            let enabled = match enabled() {
                None => {
                    self.ccken.sample();
                    self.ccken_bar.sample();
                    None
                }
                known => known,
            };
            if direct == [Some(true); 2] {
                self.count_setup_check(cx);
            }
            match enabled {
                Some(true) => self.count = next(self.count),
                Some(false) => {}
                None => self.count = merge(self.count, next(self.count)),
            }
            true
        } else {
            if before[CCK] != now[CCK]
                && now[CCK].bit().is_none()
                && not_overridden
                && enabled() != Some(false)
            {
                // Nobody knows whether CCK rose.
                self.count = merge(self.count, next(self.count));
            }
            false
        }
    }

    /// Report a CCK↑ that came too fast, or before the inputs it samples
    /// were set up.
    fn count_setup_check(&mut self, cx: TaskCx) {
        let required = self.timing.requirements;
        let at = cx.now();
        let by = "CCK frequency";
        frequency_check(cx, self.cck, self.counted_at, required.max_clock_hz, by);
        self.counted_at = Some(at);
        let setups = [
            (self.cload, required.cload_before_cck, "CLOAD inactive before CCK↑"),
            (self.cclr, required.cclr_before_cck, "CCLR inactive before CCK↑"),
            (self.ccken, required.enable_before_cck, "CCKEN before CCK↑"),
            (self.ccken_bar, required.enable_before_cck, "CCKEN bar before CCK↑"),
        ];
        for (input, limit, by) in setups {
            if at - input.changed_at() < limit {
                cx.report(Finding::setup_time(input.net(), at, by));
            }
        }
    }

    /// Drive A to H and RCO where they changed, each after the longest delay
    /// of what changed it.
    fn outputs_drive(
        &mut self,
        before: [Level; 9],
        now: [Level; 9],
        was_register: Byte,
        was_count: Byte,
        counted: bool,
    ) {
        let timing = self.timing;
        let changed = |input: usize| before[input] != now[input];
        let both = |time| Delays { rise: time, fall: time };
        let register_to_q = both(timing.register_to_rco.rise.max(timing.register_to_rco.fall));
        // What changed the count, with its delays to the pins and to R̅C̅O̅.
        let causes = [
            (counted, timing.clock_to_q, timing.clock_to_rco),
            (changed(CLOAD), timing.load_to_q, timing.load_to_rco),
            (changed(CCLR), both(timing.clear_to_q), both(timing.clear_to_rco)),
            (
                self.register != was_register && now[CLOAD] != Level::High,
                register_to_q,
                timing.register_to_rco,
            ),
        ];
        let count_delay = |to_rco: bool, drive: Drive| {
            causes
                .iter()
                .filter(|cause| cause.0)
                .map(|&(_, q, rco)| (if to_rco { rco } else { q }).to(drive))
                .max()
                .unwrap_or_else(|| {
                    (if to_rco { timing.clock_to_rco } else { timing.clock_to_q }).to(drive)
                })
        };

        let was_on = outputs_on(before[G], before[G_BAR]);
        let on = outputs_on(now[G], now[G_BAR]);
        for (bit, pin) in self.q.iter_mut().enumerate() {
            let (was, is) = (output(was_on, was_count[bit]), output(on, self.count[bit]));
            if was == is {
                continue;
            }
            let mut delays = Vec::new();
            if changed(G) {
                delays.push(switch(timing.g_enable, timing.g_disable, was, is));
            }
            if changed(G_BAR) {
                delays.push(switch(timing.g_bar_enable, timing.g_bar_disable, was, is));
            }
            if self.count[bit] != was_count[bit] && is != Drive::HighZ {
                delays.push(count_delay(false, is));
            }
            pin.drive_after(is, delays.into_iter().max().unwrap_or(Time::ZERO));
        }
        let carry = ripple_carry(self.count);
        if carry != ripple_carry(was_count) {
            self.rco.drive_after(carry, count_delay(true, carry));
        }
    }
}

/// The SN74LS593's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH(CCK-Q)", TYPICAL.clock_to_q.rise, MAX.clock_to_q.rise),
            Row::delay("tPHL(CCK-Q)", TYPICAL.clock_to_q.fall, MAX.clock_to_q.fall),
            Row::delay("tPLH(CLOAD-Q)", TYPICAL.load_to_q.rise, MAX.load_to_q.rise),
            Row::delay("tPHL(CLOAD-Q)", TYPICAL.load_to_q.fall, MAX.load_to_q.fall),
            Row::delay("tPHL(CCLR-Q)", TYPICAL.clear_to_q, MAX.clear_to_q),
            Row::delay("tPZH(G-Q)", TYPICAL.g_enable.zh, MAX.g_enable.zh),
            Row::delay("tPZL(G-Q)", TYPICAL.g_enable.zl, MAX.g_enable.zl),
            Row::delay("tPZH(G_BAR-Q)", TYPICAL.g_bar_enable.zh, MAX.g_bar_enable.zh),
            Row::delay("tPZL(G_BAR-Q)", TYPICAL.g_bar_enable.zl, MAX.g_bar_enable.zl),
            Row::delay("tPHZ(G-Q)", TYPICAL.g_disable.hz, MAX.g_disable.hz),
            Row::delay("tPLZ(G-Q)", TYPICAL.g_disable.lz, MAX.g_disable.lz),
            Row::delay("tPHZ(G_BAR-Q)", TYPICAL.g_bar_disable.hz, MAX.g_bar_disable.hz),
            Row::delay("tPLZ(G_BAR-Q)", TYPICAL.g_bar_disable.lz, MAX.g_bar_disable.lz),
            Row::delay("tPLH(CCK-RCO)", TYPICAL.clock_to_rco.rise, MAX.clock_to_rco.rise),
            Row::delay("tPHL(CCK-RCO)", TYPICAL.clock_to_rco.fall, MAX.clock_to_rco.fall),
            Row::delay("tPLH(CLOAD-RCO)", TYPICAL.load_to_rco.rise, MAX.load_to_rco.rise),
            Row::delay("tPHL(CLOAD-RCO)", TYPICAL.load_to_rco.fall, MAX.load_to_rco.fall),
            Row::delay("tPLH(CCLR-RCO)", TYPICAL.clear_to_rco, MAX.clear_to_rco),
            Row::delay("tPLH(RCK-RCO)", TYPICAL.register_to_rco.rise, MAX.register_to_rco.rise),
            Row::delay("tPHL(RCK-RCO)", TYPICAL.register_to_rco.fall, MAX.register_to_rco.fall),
        ],
    }
};

/// TI's SN74LS593, from pages 1, 6 and 8 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS593: Description = Description {
    names: &[("SN74LS593DW", "DW20"), ("SN74LS593N", "N20")],
    pins: &[
        "A/QA",
        "B/QB",
        "C/QC",
        "D/QD",
        "E/QE",
        "F/QF",
        "G/QG",
        "H/QH",
        "CLOAD",
        "GND",
        "RCO",
        "CCLR",
        "CCK",
        "CCKEN_BAR",
        "CCKEN",
        "RCK",
        "RCKEN",
        "G_BAR",
        "G",
        "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_BUS, &RIPPLE_CARRY],
    contents: None,
    documents: &[Document::new(
        "SDLS004",
        "1988-03",
        "SN54LS592, SN54LS593, SN74LS592, SN74LS593 8-bit binary counters with input registers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls593.pdf",
    )],
    symbols: &[
        ("tPLH(CCK-Q)", "Delay from CCK to Q rising"),
        ("tPHL(CCK-Q)", "Delay from CCK to Q falling"),
        ("tPLH(CLOAD-Q)", "Delay from CLOAD to Q rising"),
        ("tPHL(CLOAD-Q)", "Delay from CLOAD to Q falling"),
        ("tPHL(CCLR-Q)", "Delay from CCLR to Q falling"),
        ("tPZH(G-Q)", "Delay from G to Q driven high"),
        ("tPZL(G-Q)", "Delay from G to Q driven low"),
        ("tPZH(G_BAR-Q)", "Delay from G_BAR to Q driven high"),
        ("tPZL(G_BAR-Q)", "Delay from G_BAR to Q driven low"),
        ("tPHZ(G-Q)", "Delay from G to Q released from high"),
        ("tPLZ(G-Q)", "Delay from G to Q released from low"),
        ("tPHZ(G_BAR-Q)", "Delay from G_BAR to Q released from high"),
        ("tPLZ(G_BAR-Q)", "Delay from G_BAR to Q released from low"),
        ("tPLH(CCK-RCO)", "Delay from CCK to RCO rising"),
        ("tPHL(CCK-RCO)", "Delay from CCK to RCO falling"),
        ("tPLH(CLOAD-RCO)", "Delay from CLOAD to RCO rising"),
        ("tPHL(CLOAD-RCO)", "Delay from CLOAD to RCO falling"),
        ("tPLH(CCLR-RCO)", "Delay from CCLR to RCO rising"),
        ("tPLH(RCK-RCO)", "Delay from RCK to RCO rising"),
        ("tPHL(RCK-RCO)", "Delay from RCK to RCO falling"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4750),
        parameters: TABLE,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74LS593, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS593`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        io: IO.map(|[name, ..]| pin(name)),
        cload: pin("CLOAD"),
        cclr: pin("CCLR"),
        cck: pin("CCK"),
        ccken: pin("CCKEN"),
        ccken_bar: pin("CCKEN_BAR"),
        rck: pin("RCK"),
        rcken: pin("RCKEN"),
        g: pin("G"),
        g_bar: pin("G_BAR"),
        rco: pin("RCO"),
    }
}

#[cfg(test)]
mod tests;
