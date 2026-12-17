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
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::check::{check_frequency, check_pulse};
use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

use super::counter::next;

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
}

/// What findings name the pins A/QA to H/QH by: the input, before RCK↑,
/// and the output.
const IO: [[&str; 3]; 8] = [
    ["74LS593 A/QA", "74LS593 A/QA before RCK↑", "74LS593 QA"],
    ["74LS593 B/QB", "74LS593 B/QB before RCK↑", "74LS593 QB"],
    ["74LS593 C/QC", "74LS593 C/QC before RCK↑", "74LS593 QC"],
    ["74LS593 D/QD", "74LS593 D/QD before RCK↑", "74LS593 QD"],
    ["74LS593 E/QE", "74LS593 E/QE before RCK↑", "74LS593 QE"],
    ["74LS593 F/QF", "74LS593 F/QF before RCK↑", "74LS593 QF"],
    ["74LS593 G/QG", "74LS593 G/QG before RCK↑", "74LS593 QG"],
    ["74LS593 H/QH", "74LS593 H/QH before RCK↑", "74LS593 QH"],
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
#[expect(
    clippy::too_many_lines,
    reason = "the part's behaviour is one task whose loop keeps its state in locals"
)]
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let named = |net, name| In::new(sim, net).named(name);
    let cload = named(pins.cload, "74LS593 CLOAD");
    let cclr = named(pins.cclr, "74LS593 CCLR");
    let cck = named(pins.cck, "74LS593 CCK");
    let ccken = named(pins.ccken, "74LS593 CCKEN");
    let ccken_bar = named(pins.ccken_bar, "74LS593 CCKEN bar");
    let rck = named(pins.rck, "74LS593 RCK");
    let rcken = named(pins.rcken, "74LS593 RCKEN");
    let g = named(pins.g, "74LS593 G");
    let g_bar = named(pins.g_bar, "74LS593 G bar");
    let mut io = [cload; 8];
    let mut q = Vec::with_capacity(8);
    for (index, [name, _, q_name]) in IO.into_iter().enumerate() {
        let net = pins.io[index];
        io[index] = In::new(sim, net).named(name);
        q.push(Out::delayed(sim, net, Time::ZERO).push_pull(sim, q_name));
        // Page 2: the 25 kΩ pull-up of each of A to H.
        let pull_up = sim.add_driver(net);
        sim.drive(pull_up, Drive::PullUp);
    }
    let mut rco = Out::delayed(sim, pins.rco, Time::ZERO).push_pull(sim, "74LS593 RCO");
    let both = |time| Delays { rise: time, fall: time };
    let register_to_q = both(timing.register_to_rco.rise.max(timing.register_to_rco.fall));
    let required = timing.requirements;

    sim.spawn(move |cx| async move {
        let mut register: Byte = [None; 8];
        let mut count =
            overridden([None; 8], register, active_low(cclr.level()), active_low(cload.level()));
        // From power-up, the outputs are driven, to what the direct inputs
        // say or to levels nobody knows.
        let on = outputs_on(g.level(), g_bar.level());
        for (bit, pin) in q.iter_mut().enumerate() {
            pin.drive_after(output(on, count[bit]), Time::ZERO);
        }
        rco.drive_after(ripple_carry(count), Time::ZERO);

        let inputs = [cload, cclr, cck, ccken, ccken_bar, rck, rcken, g, g_bar];
        let levels = || inputs.map(In::level);
        let mut before = levels();
        // When CCK last clocked the counter, and RCK the register.
        let (mut counted_at, mut registered_at): (Option<Time>, Option<Time>) = (None, None);
        loop {
            first(inputs.into_iter().chain(io).map(In::changed)).await;
            let now = levels();
            let at = cx.now();
            let changed = |input: usize| before[input] != now[input];
            let [was_cload, was_cclr, was_cck, .., was_rck, _, was_g, was_g_bar] = before;

            let clock = required.counter_clock_pulse;
            check_pulse(
                cx,
                cck,
                was_cck,
                Some(("74LS593 CCK low", clock)),
                Some(("74LS593 CCK high", clock)),
            );
            let register_clock = required.register_clock_pulse;
            let (low, high) =
                (("74LS593 RCK low", register_clock), ("74LS593 RCK high", register_clock));
            check_pulse(cx, rck, was_rck, Some(low), Some(high));
            check_pulse(cx, cclr, was_cclr, Some(("74LS593 CCLR low", required.clear_pulse)), None);
            check_pulse(
                cx,
                cload,
                was_cload,
                Some(("74LS593 CLOAD low", required.load_pulse)),
                None,
            );
            let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
            let cload_rose = was_cload == Level::Low && now[0] == Level::High;
            if cload_rose && registered_at.is_some_and(|edge| at - edge < required.rck_before_cload)
            {
                cx.report(Finding::setup_time(rck.net(), at, "74LS593 RCK↑ before CLOAD↑"));
            }

            // The register.
            let was_register = register;
            if was_rck == Level::Low && now[5] == Level::High {
                if too_soon(rcken, required.rcken_before_rck) {
                    cx.report(Finding::setup_time(rcken.net(), at, "74LS593 RCKEN before RCK↑"));
                }
                let taken = io.map(|input| match input.level() {
                    Level::Unknown => None,
                    _ => input.sample(),
                });
                match rcken.sample() {
                    Some(false) => {
                        for (&input, [_, before_rck, _]) in io.iter().zip(IO) {
                            if too_soon(input, required.data_before_rck) {
                                cx.report(Finding::setup_time(input.net(), at, before_rck));
                            }
                        }
                        registered_at = Some(at);
                        register = taken;
                    }
                    Some(true) => {}
                    None => register = merge(register, taken),
                }
            } else if changed(5) && now[5].bit().is_none() && rcken.level() != Level::High {
                // Nobody knows whether RCK rose.
                register = [None; 8];
            }

            // The counter's clock.
            let was_count = count;
            let mut counted = false;
            let enabled = || count_enabled(ccken.level(), ccken_bar.level());
            let not_overridden = now[0] != Level::Low && now[1] != Level::Low;
            if was_cck == Level::Low && now[2] == Level::High && not_overridden {
                // The edge samples the direct inputs and the enables.
                let direct = [cload.sample(), cclr.sample()];
                let enabled = match enabled() {
                    None => {
                        ccken.sample();
                        ccken_bar.sample();
                        None
                    }
                    known => known,
                };
                if direct == [Some(true); 2] {
                    check_frequency(
                        cx,
                        cck,
                        counted_at,
                        required.max_clock_hz,
                        "74LS593 CCK frequency",
                    );
                    counted_at = Some(at);
                    let setups = [
                        (cload, required.cload_before_cck, "74LS593 CLOAD inactive before CCK↑"),
                        (cclr, required.cclr_before_cck, "74LS593 CCLR inactive before CCK↑"),
                        (ccken, required.enable_before_cck, "74LS593 CCKEN before CCK↑"),
                        (ccken_bar, required.enable_before_cck, "74LS593 CCKEN bar before CCK↑"),
                    ];
                    for (input, limit, by) in setups {
                        if too_soon(input, limit) {
                            cx.report(Finding::setup_time(input.net(), at, by));
                        }
                    }
                }
                match enabled {
                    Some(true) => count = next(count),
                    Some(false) => {}
                    None => count = merge(count, next(count)),
                }
                counted = true;
            } else if changed(2)
                && now[2].bit().is_none()
                && not_overridden
                && enabled() != Some(false)
            {
                // Nobody knows whether CCK rose.
                count = merge(count, next(count));
            }

            // The direct inputs.
            count = overridden(count, register, active_low(now[1]), active_low(now[0]));

            // What changed the count, with its delays to the pins and to
            // R̅C̅O̅.
            let causes = [
                (counted, timing.clock_to_q, timing.clock_to_rco),
                (changed(0), timing.load_to_q, timing.load_to_rco),
                (changed(1), both(timing.clear_to_q), both(timing.clear_to_rco)),
                (
                    register != was_register && now[0] != Level::High,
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

            let was_on = outputs_on(was_g, was_g_bar);
            let on = outputs_on(now[7], now[8]);
            for (bit, pin) in q.iter_mut().enumerate() {
                let (was, is) = (output(was_on, was_count[bit]), output(on, count[bit]));
                if was == is {
                    continue;
                }
                let mut delays = Vec::new();
                if changed(7) {
                    delays.push(switch(timing.g_enable, timing.g_disable, was, is));
                }
                if changed(8) {
                    delays.push(switch(timing.g_bar_enable, timing.g_bar_disable, was, is));
                }
                if count[bit] != was_count[bit] && is != Drive::HighZ {
                    delays.push(count_delay(false, is));
                }
                pin.drive_after(is, delays.into_iter().max().unwrap_or(Time::ZERO));
            }
            let carry = ripple_carry(count);
            if carry != ripple_carry(was_count) {
                rco.drive_after(carry, count_delay(true, carry));
            }
            before = now;
        }
    });
}

/// The pins of the SN74LS593's DW and N packages: 20, with VCC on 20 and
/// GND on 10.
pub const PACKAGE: Package = Package::dip(20);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        io: [1, 2, 3, 4, 5, 6, 7, 8].map(&pin),
        cload: pin(9),
        rco: pin(11),
        cclr: pin(12),
        cck: pin(13),
        ccken_bar: pin(14),
        ccken: pin(15),
        rck: pin(16),
        rcken: pin(17),
        g_bar: pin(18),
        g: pin(19),
    }
}

#[cfg(test)]
mod tests;
