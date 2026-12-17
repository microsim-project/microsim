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
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Sim, Time, first};

use microsim_logic::bits::{Bits, drive};
use microsim_logic::check::check_pulse;
use microsim_logic::{In, Out};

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
}

/// What findings name the parallel inputs by, and their timing.
const DATA: [[&str; 3]; 8] = [
    ["74HC165 A", "74HC165 A before SH/LD↓", "74HC165 A after SH/LD↓"],
    ["74HC165 B", "74HC165 B before SH/LD↓", "74HC165 B after SH/LD↓"],
    ["74HC165 C", "74HC165 C before SH/LD↓", "74HC165 C after SH/LD↓"],
    ["74HC165 D", "74HC165 D before SH/LD↓", "74HC165 D after SH/LD↓"],
    ["74HC165 E", "74HC165 E before SH/LD↓", "74HC165 E after SH/LD↓"],
    ["74HC165 F", "74HC165 F before SH/LD↓", "74HC165 F after SH/LD↓"],
    ["74HC165 G", "74HC165 G before SH/LD↓", "74HC165 G after SH/LD↓"],
    ["74HC165 H", "74HC165 H before SH/LD↓", "74HC165 H after SH/LD↓"],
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
#[expect(
    clippy::too_many_lines,
    reason = "the part's behaviour is one task whose loop keeps its state in locals"
)]
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let sh_ld = In::new(sim, pins.sh_ld).named("74HC165 SH/LD");
    let clk = In::new(sim, pins.clk).named("74HC165 CLK");
    let clk_inh = In::new(sim, pins.clk_inh).named("74HC165 CLK INH");
    let ser = In::new(sim, pins.ser).named("74HC165 SER");
    let mut data = [ser; 8];
    for ((input, &net), [name, ..]) in data.iter_mut().zip(&pins.data).zip(DATA) {
        *input = In::new(sim, net).named(name);
    }
    let mut qh = Out::delayed(sim, pins.qh, timing.clock_to_qh).push_pull(sim, "74HC165 QH");
    let mut qh_bar =
        Out::delayed(sim, pins.qh_bar, timing.clock_to_qh).push_pull(sim, "74HC165 QH̄");

    let required = timing.requirements;
    sim.spawn(move |cx| async move {
        let controls = [sh_ld, clk, clk_inh, ser];
        let mut before = (controls.map(In::level), data.map(In::level));
        // What the register holds while SH/LD is low: A to H, followed
        // without findings. Those come when the load ends.
        let following = || Bits::new(data.map(In::bit));
        // From power-up, QH and QH̄ are driven, to stage H or to a level
        // nobody knows.
        let mut register = if sh_ld.level() == Level::Low { following() } else { Bits::UNKNOWN };
        qh.drive_after(register.drive(7), Time::ZERO);
        qh_bar.drive_after(drive(register.bit(7).map(|bit| !bit)), Time::ZERO);
        // When CLK last shifted, and SH/LD last fell, for the hold times.
        let (mut clocked_at, mut loaded_at) = (None, None);
        loop {
            // Changes are found here rather than waited for one by one, so
            // that changes at the same instant are all seen.
            first(controls.into_iter().chain(data).map(In::changed)).await;
            let now = (controls.map(In::level), data.map(In::level));
            let at = cx.now();
            let [sh_ld_was, clk_was, clk_inh_was, ser_was] = before.0;
            let [_, clk_is, clk_inh_is, ser_is] = now.0;
            let clock = required.clock_pulse;
            let (clk_low, clk_high) = (("74HC165 CLK low", clock), ("74HC165 CLK high", clock));
            check_pulse(cx, clk, clk_was, Some(clk_low), Some(clk_high));
            check_pulse(
                cx,
                sh_ld,
                sh_ld_was,
                Some(("74HC165 SH/LD low", required.load_pulse)),
                None,
            );

            // Hold times: a change soon after the edge that sampled it.
            let soon_after =
                |edge: Option<Time>, hold: Time| edge.is_some_and(|edge: Time| at - edge < hold);
            if ser_was != ser_is && soon_after(clocked_at, required.ser_after_clk) {
                cx.report(Finding::hold_time(ser.net(), at, "74HC165 SER after CLK↑"));
            }
            for ((input, [_, _, after]), (was, is)) in
                data.iter().zip(DATA).zip(before.1.iter().zip(&now.1))
            {
                if was != is && soon_after(loaded_at, required.data_after_load) {
                    cx.report(Finding::hold_time(input.net(), at, after));
                }
            }

            let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
            let load_fell = sh_ld_was != Level::Low && sh_ld.level() == Level::Low;
            let load_rose = sh_ld_was != Level::High && sh_ld.level() == Level::High;
            let clocked = gated_clock(clk_was, clk_inh_was) != Level::High
                && gated_clock(clk_is, clk_inh_is) == Level::High;
            let clk_rose = clk_was != Level::High && clk_is == Level::High;
            before = now;

            let held = register;
            let mut delay = timing.clock_to_qh;
            if load_fell {
                for (&input, [_, before_load, _]) in data.iter().zip(DATA) {
                    if too_soon(input, required.data_before_load) {
                        cx.report(Finding::setup_time(input.net(), at, before_load));
                    }
                }
                loaded_at = Some(at);
                delay = timing.load_to_qh;
            }
            if load_rose {
                register = Bits::new(data.map(take));
            }
            match sh_ld.level() {
                Level::Low => {
                    register = following();
                    if !load_fell {
                        delay = timing.h_to_qh;
                    }
                }
                Level::High => {}
                _ => register = Bits::UNKNOWN,
            }
            if clk_rose
                && clk_inh_is == Level::High
                && too_soon(clk_inh, required.inhibit_high_before_clk)
            {
                let by = "74HC165 CLK INH high before CLK↑";
                cx.report(Finding::setup_time(clk_inh.net(), at, by));
            }
            if clocked && sh_ld.is_high() {
                if clk_rose {
                    if too_soon(ser, required.ser_before_clk) {
                        cx.report(Finding::setup_time(ser.net(), at, "74HC165 SER before CLK↑"));
                    }
                    if too_soon(sh_ld, required.load_high_before_clk) {
                        let by = "74HC165 SH/LD high before CLK↑";
                        cx.report(Finding::setup_time(sh_ld.net(), at, by));
                    }
                    if too_soon(clk_inh, required.inhibit_low_before_clk) {
                        let by = "74HC165 CLK INH low before CLK↑";
                        cx.report(Finding::setup_time(clk_inh.net(), at, by));
                    }
                    clocked_at = Some(at);
                }
                register = register.shift(take(ser));
            }

            if register.bit(7) != held.bit(7) {
                qh.drive_after(register.drive(7), delay);
                qh_bar.drive_after(drive(register.bit(7).map(|bit| !bit)), delay);
            }
        }
    });
}

#[cfg(test)]
mod tests;
