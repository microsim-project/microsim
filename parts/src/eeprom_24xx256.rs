//! The 24XX256: a 256 Kbit EEPROM on I²C, as the 24AA256, 24LC256 and
//! 24FC256.
//!
//! Written from Microchip's data sheet DS20001203W. The parts differ in
//! supply range and speed only, which [`Timing`] has.
//!
//! The chip answers to a control byte of `1010`, the levels of its A2, A1
//! and A0 pins, and the R/W bit (section 5.0). A write sets the address
//! counter from two address bytes and takes up to a page of data, which
//! it writes in a write cycle after the STOP (section 6.0). A read sends
//! from the address counter for as long as the controller acknowledges
//! (section 8.0).
//!
//! # What the datasheet leaves open
//!
//! These stop the run with [`Fault::Undefined`], which names them:
//!
//! - a read before anything has set the address counter, which the
//!   datasheet gives no value at power-up, or after a read that a START or
//!   STOP cut short in the middle of a byte;
//! - a write cut short by a START or STOP before both address bytes, or in
//!   the middle of a data byte;
//! - a write whose data is followed by a START rather than a STOP.
//!
//! A write of no data, the address bytes followed by a STOP, sets the
//! address counter and starts no write cycle, as there is nothing to
//! write. The datasheet describes this only with a START after the address
//! bytes (section 8.2).
//!
//! After a byte write, section 6.1 has the counter point to the "address
//! location following the one that was just written". Section 6.2 has the
//! page write increment only the counter's six lower bits. The model
//! follows section 6.2 for both, which differs only after writing the last
//! byte of a page.
//!
//! # Timing
//!
//! A write cycle takes [`Timing::write_cycle`], the most the datasheet
//! allows. The memory holds what was written from the STOP that started
//! the cycle on, but the chip answers nothing on the bus until the cycle
//! is over. WP is checked for its set-up time before that STOP, not for
//! its hold time after it.

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Sim, State, TaskCx, Time};
use microsim_core::{Fault, Finding};
use microsim_logic::In;

use crate::i2c::{self, Condition, Interrupted, Labels, Requirements, Target};

/// The size of the memory: 32 Kbytes.
pub const SIZE: usize = 32 * 1024;

/// The size of a page, which a write stays within (section 6.2).
pub const PAGE: usize = 64;

/// The nets the chip's pins are on, by their names in table 2-1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub a0: NetId,
    pub a1: NetId,
    pub a2: NetId,
    pub scl: NetId,
    pub sda: NetId,
    pub wp: NetId,
}

/// The chip's timing, from table 1-2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub bus: i2c::Timing,
    /// TSU:WP, from WP to the STOP of a write.
    pub wp_setup: Time,
    /// TWC, the write cycle.
    pub write_cycle: Time,
}

impl Timing {
    /// The 24AA256 and 24LC256 at VCC = 2.5 V to 5.5 V, where SCL runs at
    /// up to 400 kHz.
    pub const VCC_2V5: Timing = Timing {
        bus: i2c::Timing {
            output_valid: Time::from_ns(900),
            requirements: Requirements {
                clock_period: Time::from_ns(2500),
                clock_high: Time::from_ns(600),
                clock_low: Time::from_ns(1300),
                start_hold: Time::from_ns(600),
                start_setup: Time::from_ns(600),
                data_setup: Time::from_ns(100),
                stop_setup: Time::from_ns(600),
                bus_free: Time::from_ns(1300),
            },
        },
        wp_setup: Time::from_ns(600),
        write_cycle: Time::from_ms(5),
    };
}

const LABELS: Labels = Labels {
    scl: "24XX256 SCL",
    sda: "24XX256 SDA",
    clock_period: "24XX256 FCLK, SCL period",
    clock_high: "24XX256 THIGH, SCL high",
    clock_low: "24XX256 TLOW, SCL low",
    start_hold: "24XX256 THD:STA, START to SCL falling",
    start_setup: "24XX256 TSU:STA, SCL rising to START",
    data_setup: "24XX256 TSU:DAT, SDA to SCL rising",
    stop_setup: "24XX256 TSU:STO, SCL rising to STOP",
    bus_free: "24XX256 TBUF, STOP to START",
};

/// A 24XX256 on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Eeprom {
    memory: State<Vec<u8>>,
}

impl Eeprom {
    /// What the memory holds.
    pub fn memory(&self, sim: &mut Sim) -> Vec<u8> {
        sim.with_state(&self.memory, |memory| memory.clone())
    }
}

/// Put a 24XX256 on the board, holding `memory`. The datasheet does not
/// say what a new chip holds, so the test says.
///
/// # Panics
///
/// If `memory` is not [`SIZE`] bytes.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing, memory: Vec<u8>) -> Eeprom {
    assert_eq!(memory.len(), SIZE, "a 24XX256 holds {SIZE} bytes");
    let memory = sim.state(memory);
    let mut chip = Chip {
        cx: sim.cx(),
        bus: Target::new(sim, i2c::Pins { scl: pins.scl, sda: pins.sda }, timing.bus, &LABELS),
        address_pins: [
            In::new(sim, pins.a0).named("24XX256 A0"),
            In::new(sim, pins.a1).named("24XX256 A1"),
            In::new(sim, pins.a2).named("24XX256 A2"),
        ],
        wp: In::new(sim, pins.wp).named("24XX256 WP"),
        timing,
        memory: memory.clone(),
        counter: None,
        busy_until: Time::ZERO,
    };
    sim.spawn(move |cx| async move {
        loop {
            chip.bus.start().await;
            if let Err(what) = chip.transfer().await {
                cx.fault(Fault::Undefined { what });
            }
        }
    });
    Eeprom { memory }
}

struct Chip {
    cx: TaskCx,
    bus: Target,
    /// A0, A1 and A2.
    address_pins: [In; 3],
    wp: In,
    timing: Timing,
    memory: State<Vec<u8>>,
    /// The address counter, if anything has set it (section 8.1).
    counter: Option<u16>,
    /// The end of the write cycle in progress, or of the last one.
    busy_until: Time,
}

/// The address counter's bits: A14 to A0 (section 5.0).
const ADDRESS_MASK: u16 = 0x7FFF;

/// The bits of the address counter that count within a page.
const PAGE_MASK: u16 = PAGE as u16 - 1;

impl Chip {
    /// Take part in a transfer, from just after its START to the START or
    /// STOP that ends it. What the datasheet does not say is an error.
    async fn transfer(&mut self) -> Result<(), &'static str> {
        let Ok(control) = self.bus.receive().await else {
            return Ok(());
        };
        // Section 5.0, and the note in section 4.5: the chip does not
        // acknowledge during a write cycle.
        if !self.selected_by(control) || self.cx.now() < self.busy_until {
            return Ok(());
        }
        if self.bus.respond(true).await.is_err() {
            return Ok(());
        }
        if control & 1 == 1 { self.read().await } else { self.write().await }
    }

    /// Whether a control byte is for this chip: the control code `1010`,
    /// then the levels of A2, A1 and A0.
    fn selected_by(&self, control: u8) -> bool {
        let [a0, a1, a2] = self.address_pins.map(|pin| u8::from(pin.is_high()));
        control >> 4 == 0b1010 && control >> 1 & 0b111 == a2 << 2 | a1 << 1 | a0
    }

    /// A read, from the address counter (sections 8.1 and 8.3).
    async fn read(&mut self) -> Result<(), &'static str> {
        loop {
            let Some(address) = self.counter else {
                return Err("what a 24XX256 reads before its address counter is set");
            };
            let byte = self.memory.get(|memory| memory[usize::from(address)]);
            match self.bus.send(byte).await {
                Ok(acknowledged) => {
                    self.counter = Some(address.wrapping_add(1) & ADDRESS_MASK);
                    if !acknowledged {
                        return Ok(());
                    }
                }
                // The byte did not start.
                Err(Interrupted { bits: 0, .. }) => return Ok(()),
                // The controller had all of it, but not its acknowledge.
                Err(Interrupted { bits: 8, .. }) => {
                    self.counter = Some(address.wrapping_add(1) & ADDRESS_MASK);
                    return Ok(());
                }
                // Not a byte the controller took, nor one it missed.
                Err(_) => {
                    self.counter = None;
                    return Ok(());
                }
            }
        }
    }

    /// A write: two address bytes, then the data (section 6.0).
    async fn write(&mut self) -> Result<(), &'static str> {
        const CUT_SHORT: &str = "what a 24XX256 does with a write cut short in its address";
        // Section 7.0: a control byte on its own, followed by a START or
        // STOP, polls for the end of a write cycle.
        let high = match self.bus.receive().await {
            Ok(byte) => byte,
            Err(Interrupted { bits: 0, .. }) => return Ok(()),
            Err(_) => return Err(CUT_SHORT),
        };
        self.bus.respond(true).await.map_err(|_| CUT_SHORT)?;
        let low = self.bus.receive().await.map_err(|_| CUT_SHORT)?;
        self.bus.respond(true).await.map_err(|_| CUT_SHORT)?;
        let mut counter = u16::from_be_bytes([high, low]) & ADDRESS_MASK;
        self.counter = Some(counter);
        let mut page = Vec::new();
        loop {
            match self.bus.receive().await {
                Ok(byte) => {
                    page.retain(|&(at, _)| at != counter);
                    page.push((counter, byte));
                    counter = counter & !PAGE_MASK | counter.wrapping_add(1) & PAGE_MASK;
                    self.counter = Some(counter);
                    if self.bus.respond(true).await.is_err() {
                        return Err("what a 24XX256 does with a write cut short in a data byte");
                    }
                }
                Err(Interrupted { bits: 0, by: Condition::Stop }) => break,
                Err(Interrupted { bits: 0, by: Condition::Start }) if page.is_empty() => {
                    return Ok(());
                }
                Err(Interrupted { bits: 0, by: Condition::Start }) => {
                    return Err("what a 24XX256 does with a write ended by a START, not a STOP");
                }
                Err(_) => return Err("what a 24XX256 does with a write cut short in a data byte"),
            }
        }
        self.write_cycle(&page);
        Ok(())
    }

    /// Start the write cycle of a write that a STOP ended (sections 6.1 to
    /// 6.3).
    fn write_cycle(&mut self, page: &[(u16, u8)]) {
        if page.is_empty() {
            return;
        }
        let now = self.cx.now();
        if now - self.wp.changed_at() < self.timing.wp_setup {
            let by = "24XX256 TSU:WP, WP to STOP";
            self.cx.report(Finding::setup_time(self.wp.net(), now, by));
        }
        // Section 6.3: the chip acknowledges a write while WP is high, but
        // writes nothing and is ready at once.
        if self.wp.is_high() {
            return;
        }
        self.memory.with(|memory| {
            for &(address, byte) in page {
                memory[usize::from(address)] = byte;
            }
        });
        self.busy_until = now + self.timing.write_cycle;
    }
}

#[cfg(test)]
mod tests;
