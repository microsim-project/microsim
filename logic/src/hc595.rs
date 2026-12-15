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
//! The datasheet does not say what the registers hold after power-up. The
//! model does not know either: until a bit is known, the output that shows
//! it is driven to a level nobody knows. A SER driven to such a level, as
//! by another chip's QH′ before it is loaded, shifts an unknown bit in. A
//! SER that floats is a finding.

use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, Time, first};

use crate::{In, Out};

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

/// Propagation delays, from the datasheet's section 6.7.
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
}

impl Timing {
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load.
    pub const TYPICAL_4V5: Timing = Timing {
        srclk_to_qh_serial: Time::from_ns(17),
        srclr_to_qh_serial: Time::from_ns(18),
        rclk_to_q: Time::from_ns(17),
        enable: Time::from_ns(15),
        disable: Time::from_ns(23),
    };

    /// The SN74HC595's maximum over its temperature range, at VCC = 4.5 V
    /// and a 50 pF load.
    pub const MAX_SN74_4V5: Timing = Timing {
        srclk_to_qh_serial: Time::from_ns(40),
        srclr_to_qh_serial: Time::from_ns(44),
        rclk_to_q: Time::from_ns(37),
        enable: Time::from_ns(37),
        disable: Time::from_ns(50),
    };
}

/// Eight bits of a register, each of which may not be known.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Bits {
    value: u8,
    known: u8,
}

impl Bits {
    const UNKNOWN: Bits = Bits { value: 0, known: 0 };
    const CLEAR: Bits = Bits { value: 0, known: 0xff };

    /// Shift towards stage H, with `bit` into stage A, if anyone knows it.
    fn shift(self, bit: Option<bool>) -> Bits {
        Bits {
            value: self.value << 1 | u8::from(bit == Some(true)),
            known: self.known << 1 | u8::from(bit.is_some()),
        }
    }

    /// How an output that shows a stage is driven.
    fn drive(self, stage: usize) -> Drive {
        match (self.known >> stage & 1 != 0, self.value >> stage & 1 != 0) {
            (false, _) => Drive::Unknown,
            (true, false) => Drive::Low,
            (true, true) => Drive::High,
        }
    }
}

/// Put a 74HC595 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let ser = In::new(sim, pins.ser).named("74HC595 SER");
    let srclk = In::new(sim, pins.srclk).named("74HC595 SRCLK");
    let srclr = In::new(sim, pins.srclr).named("74HC595 SRCLR");
    let rclk = In::new(sim, pins.rclk).named("74HC595 RCLK");
    let oe = In::new(sim, pins.oe).named("74HC595 OE");
    let mut q = pins.q.map(|net| Out::delayed(sim, net, timing.rclk_to_q));
    let mut qh_serial = Out::delayed(sim, pins.qh_serial, timing.srclk_to_qh_serial);

    sim.spawn(move |_| async move {
        let controls = [srclk, srclr, rclk, oe];
        let (mut shift, mut storage) = (Bits::UNKNOWN, Bits::UNKNOWN);
        let mut before = controls.map(In::level);
        // From power-up, QH′ is driven, and so are QA – QH if OE is low,
        // to levels nobody knows.
        qh_serial.drive_after(Drive::Unknown, Time::ZERO);
        if oe.level() == Level::Low {
            for output in &mut q {
                output.drive_after(Drive::Unknown, Time::ZERO);
            }
        }
        loop {
            // Edges are found here rather than waited for one by one, so
            // that edges at the same instant, as of tied clocks, are all
            // seen.
            first(controls.map(In::changed)).await;
            let now = controls.map(In::level);
            let rose = |index: usize| before[index] != Level::High && now[index] == Level::High;
            let (srclk_rose, rclk_rose, oe_changed) = (rose(0), rose(2), before[3] != now[3]);
            before = now;

            if rclk_rose {
                storage = shift;
            }
            let shifted = shift;
            if srclk_rose && srclr.is_high() {
                let bit = match ser.level() {
                    Level::Unknown => None,
                    _ => Some(ser.is_high()),
                };
                shift = shift.shift(bit);
                qh_serial.drive_after(shift.drive(7), timing.srclk_to_qh_serial);
            }
            if srclr.level() == Level::Low {
                shift = Bits::CLEAR;
                if shifted != shift {
                    qh_serial.drive_after(shift.drive(7), timing.srclr_to_qh_serial);
                }
            }

            if rclk_rose || oe_changed {
                let enabled = !oe.is_high();
                let delay = match (oe_changed, enabled) {
                    (false, _) => timing.rclk_to_q,
                    (true, true) => timing.enable,
                    (true, false) => timing.disable,
                };
                for (stage, output) in q.iter_mut().enumerate() {
                    let drive = if enabled { storage.drive(stage) } else { Drive::HighZ };
                    output.drive_after(drive, delay);
                }
            }
        }
    });
}

#[cfg(test)]
mod tests;
