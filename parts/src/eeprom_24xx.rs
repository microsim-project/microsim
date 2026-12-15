//! Microchip's 24XX EEPROMs on I²C, from 1 Kbit to 512 Kbit.
//!
//! Each size, a [`Size`], is written from its own data sheet, which also
//! covers the 24AA, 24LC and, for most sizes, 24FC parts of that size.
//! They differ in supply range and speed only, which [`Timing`] has. The
//! data sheets number their sections alike, and the documentation here
//! cites them by number:
//!
//! | Size                | Data sheet  | Memory    | Page      |
//! |---------------------|-------------|-----------|-----------|
//! | [`Size::Kbit1`]     | DS20001711P | 128 bytes | 8 bytes   |
//! | [`Size::Kbit2`]     | DS20001709P | 256 bytes | 8 bytes   |
//! | [`Size::Kbit4`]     | DS20001708R | 512 bytes | 16 bytes  |
//! | [`Size::Kbit8`]     | DS20001710Q | 1 Kbyte   | 16 bytes  |
//! | [`Size::Kbit16`]    | DS20001703R | 2 Kbyte   | 16 bytes  |
//! | [`Size::Kbit32`]    | DS20001713P | 4 Kbyte   | 32 bytes  |
//! | [`Size::Kbit64`]    | DS20001189V | 8 Kbyte   | 32 bytes  |
//! | [`Size::Kbit128`]   | DS20001191V | 16 Kbyte  | 64 bytes  |
//! | [`Size::Kbit256`]   | DS20001203W | 32 Kbyte  | 64 bytes  |
//! | [`Size::Kbit512`]   | DS20001754R | 64 Kbyte  | 128 bytes |
//!
//! The chip answers to a control byte of `1010`, three bits, and the R/W
//! bit (section 5.0). A write sets the address counter and takes up to a
//! page of data, which it writes in a write cycle after the STOP (section
//! 6.0). A read sends from the address counter for as long as the
//! controller acknowledges (section 8.0). Address bits above the memory's
//! are ignored.
//!
//! The sizes differ in how they address the memory:
//!
//! - From 32 Kbit up, the three bits are compared with the levels of the
//!   A2, A1 and A0 pins, and two address bytes follow. Packages without
//!   some of the address pins have them at 0, so a board with such a
//!   package ties those pins low. A read rolls over from the last address
//!   to the first (section 8.3).
//! - Up to 16 Kbit, the A pins are not used, and one address byte follows.
//!   Of the three bits, the 24XX04 takes the lowest, the 24XX08 the two
//!   lowest and the 24XX16 all three as block select bits, the address
//!   bits above the address byte. The rest are ignored. The data sheets
//!   give the memory as shipped as FFh (section 3.1).
//!
//! # What the data sheets leave open
//!
//! These stop the run with [`Fault::Undefined`], which names them:
//!
//! - a read before anything has set the address counter, which the
//!   data sheets give no value at power-up, or after a read that a START
//!   or STOP cut short in the middle of a byte;
//! - a write cut short by a START or STOP before both address bytes, or in
//!   the middle of a data byte;
//! - a write whose data is followed by a START rather than a STOP;
//! - up to 16 Kbit, a read whose block select bits differ from the address
//!   counter's. The data sheets give a current address read the address
//!   counter, and show block select bits in its control byte, without
//!   saying which wins.
//!
//! Up to 16 Kbit, the data sheets do not say what a read sends after the
//! last address. The chip drives such bytes to a level nobody knows, which
//! is a finding for whoever samples them, until a write sets the address
//! counter again.
//!
//! A write of no data, the address bytes followed by a STOP, sets the
//! address counter and starts no write cycle, as there is nothing to
//! write. The data sheets describe this only with a START after the
//! address bytes (section 8.2).
//!
//! After a byte write, section 6.1 has the counter point to the "address
//! location following the one that was just written". Section 6.2 has the
//! page write increment only the counter's bits within a page. The model
//! follows section 6.2 for both, which differs only after writing the last
//! byte of a page.
//!
//! # Timing
//!
//! A write cycle takes [`Timing::write_cycle`], the most the data sheets
//! allow. The memory holds what was written from the STOP that started
//! the cycle on, but the chip answers nothing on the bus until the cycle
//! is over. WP is checked for its set-up time before that STOP, where the
//! data sheet gives one, and not for its hold time after it.

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Sim, State, TaskCx, Time};
use microsim_core::{Fault, Finding};
use microsim_logic::In;

use crate::i2c::{self, Condition, Interrupted, Labels, Requirements, Target};

/// Which of the sizes a chip is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    /// The 24AA01, 24LC01B and 24FC01.
    Kbit1,
    /// The 24AA02, 24LC02B and 24FC02.
    Kbit2,
    /// The 24AA04, 24LC04B and 24FC04.
    Kbit4,
    /// The 24AA08, 24LC08B and 24FC08.
    Kbit8,
    /// The 24AA16, 24LC16B and 24FC16.
    Kbit16,
    /// The 24AA32A and 24LC32A.
    Kbit32,
    /// The 24AA64, 24LC64 and 24FC64.
    Kbit64,
    /// The 24AA128, 24LC128 and 24FC128.
    Kbit128,
    /// The 24AA256, 24LC256 and 24FC256.
    Kbit256,
    /// The 24AA512, 24LC512 and 24FC512.
    Kbit512,
}

impl Size {
    /// The size of the memory in bytes.
    pub const fn bytes(self) -> usize {
        match self {
            Size::Kbit1 => 128,
            Size::Kbit2 => 256,
            Size::Kbit4 => 512,
            Size::Kbit8 => 1024,
            Size::Kbit16 => 2 * 1024,
            Size::Kbit32 => 4 * 1024,
            Size::Kbit64 => 8 * 1024,
            Size::Kbit128 => 16 * 1024,
            Size::Kbit256 => 32 * 1024,
            Size::Kbit512 => 64 * 1024,
        }
    }

    /// The size of a page, which a write stays within (section 6.2).
    pub const fn page(self) -> usize {
        match self {
            Size::Kbit1 | Size::Kbit2 => 8,
            Size::Kbit4 | Size::Kbit8 | Size::Kbit16 => 16,
            Size::Kbit32 | Size::Kbit64 => 32,
            Size::Kbit128 | Size::Kbit256 => 64,
            Size::Kbit512 => 128,
        }
    }

    /// Whether the chip has two address bytes and compares the three bits
    /// of the control byte with its A pins, rather than one address byte
    /// and block select bits (section 5.0).
    const fn two_address_bytes(self) -> bool {
        !matches!(self, Size::Kbit1 | Size::Kbit2 | Size::Kbit4 | Size::Kbit8 | Size::Kbit16)
    }

    /// How many of the control byte's three bits, from the lowest, select
    /// the block (section 5.0).
    const fn block_bits(self) -> u32 {
        match self {
            Size::Kbit4 => 1,
            Size::Kbit8 => 2,
            Size::Kbit16 => 3,
            _ => 0,
        }
    }
}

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

/// The chip's timing, from table 1-2 of its data sheet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub bus: i2c::Timing,
    /// TSU:WP, from WP to the STOP of a write, or `None` where the data
    /// sheet gives none.
    pub wp_setup: Option<Time>,
    /// TWC, the write cycle.
    pub write_cycle: Time,
}

impl Timing {
    /// The 24AA and 24LC parts from 32 Kbit up at VCC = 2.5 V to 5.5 V,
    /// where SCL runs at up to 400 kHz.
    ///
    /// The data sheets of these sizes give the same values.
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
        wp_setup: Some(Time::from_ns(600)),
        write_cycle: Time::from_ms(5),
    };

    /// The 24AA and 24LC parts up to 16 Kbit at VCC = 2.5 V to 5.5 V.
    ///
    /// The same as [`Timing::VCC_2V5`], except that table 1-2 of these
    /// data sheets gives TSU:WP for the 24FC parts only, so WP is not
    /// checked.
    pub const VCC_2V5_UP_TO_16_KBIT: Timing = Timing { wp_setup: None, ..Timing::VCC_2V5 };
}

const LABELS: Labels = Labels {
    scl: "24XX SCL",
    sda: "24XX SDA",
    clock_period: "24XX FCLK, SCL period",
    clock_high: "24XX THIGH, SCL high",
    clock_low: "24XX TLOW, SCL low",
    start_hold: "24XX THD:STA, START to SCL falling",
    start_setup: "24XX TSU:STA, SCL rising to START",
    data_setup: "24XX TSU:DAT, SDA to SCL rising",
    stop_setup: "24XX TSU:STO, SCL rising to STOP",
    bus_free: "24XX TBUF, STOP to START",
};

/// A 24XX EEPROM on the board, as seen by a test.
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

/// Put a 24XX EEPROM of `size` on the board, holding `memory`.
///
/// The data sheets do not say what a new chip holds, so the test says.
///
/// # Panics
///
/// If `memory` is not [`Size::bytes`] long.
pub fn add(sim: &mut Sim, pins: Pins, size: Size, timing: Timing, memory: Vec<u8>) -> Eeprom {
    let bytes = size.bytes();
    assert_eq!(memory.len(), bytes, "a {size:?} 24XX EEPROM holds {bytes} bytes");
    let memory = sim.state(memory);
    let mut chip = Chip {
        cx: sim.cx(),
        bus: Target::new(sim, i2c::Pins { scl: pins.scl, sda: pins.sda }, timing.bus, &LABELS),
        address_pins: [
            In::new(sim, pins.a0).named("24XX A0"),
            In::new(sim, pins.a1).named("24XX A1"),
            In::new(sim, pins.a2).named("24XX A2"),
        ],
        wp: In::new(sim, pins.wp).named("24XX WP"),
        timing,
        size,
        address_mask: bytes - 1,
        page_mask: size.page() - 1,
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
    size: Size,
    /// The address counter's bits, those of an address in the memory
    /// (section 5.0).
    address_mask: usize,
    /// The bits of the address counter that count within a page (section
    /// 6.2).
    page_mask: usize,
    memory: State<Vec<u8>>,
    /// The address counter, if anything has set it (section 8.1). Past the
    /// last address, up to 16 Kbit, it is the size of the memory.
    counter: Option<usize>,
    /// The end of the write cycle in progress, or of the last one.
    busy_until: Time,
}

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
        let block = usize::from(control >> 1) & ((1 << self.size.block_bits()) - 1);
        if control & 1 == 1 { self.read(block).await } else { self.write(block).await }
    }

    /// Whether a control byte is for this chip: the control code `1010`,
    /// then, from 32 Kbit up, the levels of A2, A1 and A0.
    fn selected_by(&self, control: u8) -> bool {
        if !self.size.two_address_bytes() {
            return control >> 4 == 0b1010;
        }
        let [a0, a1, a2] = self.address_pins.map(|pin| u8::from(pin.is_high()));
        control >> 4 == 0b1010 && control >> 1 & 0b111 == a2 << 2 | a1 << 1 | a0
    }

    /// The address after `address` in a read: the first after the last
    /// from 32 Kbit up, and past the end below.
    fn next(&self, address: usize) -> usize {
        let bytes = self.size.bytes();
        if self.size.two_address_bytes() { (address + 1) % bytes } else { (address + 1).min(bytes) }
    }

    /// A read, from the address counter (sections 8.1 and 8.3), with the
    /// block select bits of its control byte.
    async fn read(&mut self, block: usize) -> Result<(), &'static str> {
        if let Some(address) = self.counter
            && address < self.size.bytes()
            && address >> 8 != block
            && self.size.block_bits() > 0
        {
            return Err("what a 24XX EEPROM reads with block select bits other than its counter's");
        }
        loop {
            let Some(address) = self.counter else {
                return Err("what a 24XX EEPROM reads before its address counter is set");
            };
            let byte = self.memory.get(|memory| memory.get(address).copied());
            let sent = match byte {
                Some(byte) => self.bus.send(byte).await,
                None => match self.bus.transmit(0, 0xFF).await {
                    Ok(()) => self.bus.acknowledged().await,
                    Err(interrupted) => Err(interrupted),
                },
            };
            match sent {
                Ok(acknowledged) => {
                    self.counter = Some(self.next(address));
                    if !acknowledged {
                        return Ok(());
                    }
                }
                // The byte did not start.
                Err(Interrupted { bits: 0, .. }) => return Ok(()),
                // The controller had all of it, but not its acknowledge.
                Err(Interrupted { bits: 8, .. }) => {
                    self.counter = Some(self.next(address));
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

    /// A write: one or two address bytes, then the data (section 6.0).
    /// `block` is the block select bits of its control byte.
    async fn write(&mut self, block: usize) -> Result<(), &'static str> {
        const CUT_SHORT: &str = "what a 24XX EEPROM does with a write cut short in its address";
        // Section 7.0: a control byte on its own, followed by a START or
        // STOP, polls for the end of a write cycle.
        let first = match self.bus.receive().await {
            Ok(byte) => byte,
            Err(Interrupted { bits: 0, .. }) => return Ok(()),
            Err(_) => return Err(CUT_SHORT),
        };
        self.bus.respond(true).await.map_err(|_| CUT_SHORT)?;
        let mut address = block << 8 | usize::from(first);
        if self.size.two_address_bytes() {
            let low = self.bus.receive().await.map_err(|_| CUT_SHORT)?;
            self.bus.respond(true).await.map_err(|_| CUT_SHORT)?;
            address = usize::from(first) << 8 | usize::from(low);
        }
        let mut counter = address & self.address_mask;
        self.counter = Some(counter);
        let mut page = Vec::new();
        loop {
            match self.bus.receive().await {
                Ok(byte) => {
                    page.retain(|&(at, _)| at != counter);
                    page.push((counter, byte));
                    counter = counter & !self.page_mask | (counter + 1) & self.page_mask;
                    self.counter = Some(counter);
                    if self.bus.respond(true).await.is_err() {
                        return Err(
                            "what a 24XX EEPROM does with a write cut short in a data byte",
                        );
                    }
                }
                Err(Interrupted { bits: 0, by: Condition::Stop }) => break,
                Err(Interrupted { bits: 0, by: Condition::Start }) if page.is_empty() => {
                    return Ok(());
                }
                Err(Interrupted { bits: 0, by: Condition::Start }) => {
                    return Err(
                        "what a 24XX EEPROM does with a write ended by a START, not a STOP",
                    );
                }
                Err(_) => {
                    return Err("what a 24XX EEPROM does with a write cut short in a data byte");
                }
            }
        }
        self.write_cycle(&page);
        Ok(())
    }

    /// Start the write cycle of a write that a STOP ended (sections 6.1 to
    /// 6.3).
    fn write_cycle(&mut self, page: &[(usize, u8)]) {
        if page.is_empty() {
            return;
        }
        let now = self.cx.now();
        if let Some(wp_setup) = self.timing.wp_setup
            && now - self.wp.changed_at() < wp_setup
        {
            let by = "24XX TSU:WP, WP to STOP";
            self.cx.report(Finding::setup_time(self.wp.net(), now, by));
        }
        // Section 6.3: the chip acknowledges a write while WP is high, but
        // writes nothing and is ready at once.
        if self.wp.is_high() {
            return;
        }
        self.memory.with(|memory| {
            for &(address, byte) in page {
                memory[address] = byte;
            }
        });
        self.busy_until = now + self.timing.write_cycle;
    }
}

#[cfg(test)]
mod tests;
