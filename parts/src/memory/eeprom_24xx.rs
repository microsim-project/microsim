//! Microchip's 24XX EEPROMs on I²C, from 1 Kbit to 1024 Kbit.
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
//! | [`Size::Kbit1024`]  | DS20001941M | 128 Kbyte | 128 bytes |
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
//! - From 32 Kbit to 512 Kbit, the three bits are compared with the levels of
//!   the A2, A1 and A0 pins, and two address bytes follow. Packages without
//!   some of the address pins have them at 0, so a board with such a package
//!   ties those pins low. A read rolls over from the last address to the first
//!   (section 8.3).
//! - The 24XX1025 takes the highest of the three bits as block select bit B0,
//!   address bit 16, and compares the other two with A1 and A0. Two address
//!   bytes follow. A2 must be tied high (section 2.2). A read rolls over within
//!   each half of the memory, from 0FFFFh to 00000h and from 1FFFFh to 10000h
//!   (section 8.3).
//! - Up to 16 Kbit, the A pins are not used, and one address byte follows. Of
//!   the three bits, the 24XX04 takes the lowest, the 24XX08 the two lowest and
//!   the 24XX16 all three as block select bits, the address bits above the
//!   address byte. The rest are ignored. The data sheets give the memory as
//!   shipped as FFh (section 3.1).
//!
//! # What the data sheets leave open
//!
//! These stop the run with [`ComponentFault::Undefined`], which names them:
//!
//! - a read before anything has set the address counter, which the data sheets
//!   give no value at power-up, or after a read that a START or STOP cut short
//!   in the middle of a byte;
//! - a write cut short by a START or STOP before both address bytes, or in the
//!   middle of a data byte;
//! - a write whose data is followed by a START rather than a STOP;
//! - a read whose block select bits differ from the address counter's. The data
//!   sheets give a current address read the address counter, and show block
//!   select bits in its control byte, without saying which wins;
//! - a 24XX1025 whose A2 is not high when it takes a control byte, where
//!   section 2.2 has its "operation will be undefined";
//! - during a 24XX1025's write cycle, a control byte for it other than the one
//!   that started the cycle. Section 6.1 has the chip not acknowledge "as long
//!   as the control byte being polled matches", and section 7.0 says "Care must
//!   be taken".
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
//!
//! # Power
//!
//! The memory keeps what it holds without power, and the address counter is
//! lost. The data sheets do not say what a write cycle does that a loss of
//! power cuts short, so the run stops when the power returns after one.

use microsim_core::param::Parameters;
use microsim_core::pin::In;
use microsim_core::sim::net::NetId;
use microsim_core::sim::task::Signal;
use microsim_core::sim::{Builder, Sim, State, TaskCx, Time};
use microsim_core::{ComponentFault, Finding};
use microsim_proto::i2c::{self, Condition, Interrupted, Labels, Requirements, Target};

use crate::output::{Loaded, Output, Voltages};

mod described;

pub use described::*;

/// SDA of the sizes up to 16 Kbit, from table 1-1 of the data sheets. They give
/// no maximum current.
const UP_TO_16_KBIT: Output = Output::new(&[Voltages::low(2_500, Loaded::limit(400, 3_000))]);

/// SDA of the larger sizes, from table 1-1 of the data sheets. They give no
/// maximum current.
const ABOVE_16_KBIT: Output = Output::new(&[
    Voltages::low(2_500, Loaded::limit(400, 2_100)),
    Voltages::low(4_500, Loaded::limit(400, 3_000)),
]);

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
    /// The 24AA1025, 24LC1025 and 24FC1025.
    Kbit1024,
}

impl Size {
    /// SDA, which is the chip's only output.
    const fn output(self) -> &'static Output {
        if self.two_address_bytes() { &ABOVE_16_KBIT } else { &UP_TO_16_KBIT }
    }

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
            Size::Kbit1024 => 128 * 1024,
        }
    }

    /// The size of a page, which a write stays within (section 6.2).
    pub const fn page(self) -> usize {
        match self {
            Size::Kbit1 | Size::Kbit2 => 8,
            Size::Kbit4 | Size::Kbit8 | Size::Kbit16 => 16,
            Size::Kbit32 | Size::Kbit64 => 32,
            Size::Kbit128 | Size::Kbit256 => 64,
            Size::Kbit512 | Size::Kbit1024 => 128,
        }
    }

    /// Whether the chip has two address bytes rather than one (section
    /// 5.0).
    const fn two_address_bytes(self) -> bool {
        !matches!(self, Size::Kbit1 | Size::Kbit2 | Size::Kbit4 | Size::Kbit8 | Size::Kbit16)
    }

    /// Which of the control byte's three bits are compared with the A2, A1
    /// and A0 pins (section 5.0).
    const fn chip_select_bits(self) -> u8 {
        match self {
            Size::Kbit1 | Size::Kbit2 | Size::Kbit4 | Size::Kbit8 | Size::Kbit16 => 0,
            Size::Kbit1024 => 0b011,
            _ => 0b111,
        }
    }

    /// Which of the control byte's three bits select the block, the
    /// address bits above the address bytes (section 5.0).
    const fn block_bits(self) -> u8 {
        match self {
            Size::Kbit4 => 0b001,
            Size::Kbit8 => 0b011,
            Size::Kbit16 => 0b111,
            Size::Kbit1024 => 0b100,
            _ => 0,
        }
    }

    /// The span within which a sequential read rolls over, or `None` where
    /// the data sheet does not say what follows the last address (section
    /// 8.3).
    const fn read_span(self) -> Option<usize> {
        match self {
            Size::Kbit1 | Size::Kbit2 | Size::Kbit4 | Size::Kbit8 | Size::Kbit16 => None,
            Size::Kbit1024 => Some(64 * 1024),
            _ => Some(self.bytes()),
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
    /// The 24AA parts from 32 Kbit up below 2.5 V, where SCL runs at up to
    /// 100 kHz, and the 24LC1025 at extended temperatures below 4.5 V.
    pub const VCC_1V7: Timing = Timing {
        bus: i2c::Timing {
            output_valid: Time::from_ns(3500),
            requirements: Requirements {
                clock_period: Time::from_us(10),
                clock_high: Time::from_ns(4000),
                clock_low: Time::from_ns(4700),
                start_hold: Time::from_ns(4000),
                start_setup: Time::from_ns(4700),
                data_setup: Time::from_ns(250),
                stop_setup: Time::from_ns(4000),
                bus_free: Time::from_ns(4700),
            },
        },
        wp_setup: Some(Time::from_ns(4000)),
        write_cycle: Time::from_ms(5),
    };

    /// The 24AA parts up to 16 Kbit below 2.5 V, without a TSU:WP.
    pub const VCC_1V7_UP_TO_16_KBIT: Timing = Timing { wp_setup: None, ..Timing::VCC_1V7 };

    /// The 24AA and 24LC parts from 32 Kbit up at VCC = 2.5 V to 5.5 V,
    /// where SCL runs at up to 400 kHz.
    ///
    /// The data sheets of these sizes give the same values, except for the
    /// 24LC1025 at extended temperatures, which holds them from 4.5 V.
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

    /// The 24FC parts from 64 Kbit up below 2.5 V, where SCL runs at up to
    /// 400 kHz. The same as [`Timing::VCC_2V5`].
    pub const FC_1V7: Timing = Timing::VCC_2V5;

    /// The 24FC parts from 64 Kbit up at VCC = 2.5 V to 5.5 V, where SCL runs
    /// at up to 1 MHz.
    pub const FC_2V5: Timing = Timing {
        bus: i2c::Timing {
            output_valid: Time::from_ns(400),
            requirements: Requirements {
                clock_period: Time::from_ns(1000),
                clock_high: Time::from_ns(500),
                clock_low: Time::from_ns(500),
                start_hold: Time::from_ns(250),
                start_setup: Time::from_ns(250),
                data_setup: Time::from_ns(100),
                stop_setup: Time::from_ns(250),
                bus_free: Time::from_ns(500),
            },
        },
        wp_setup: Some(Time::from_ns(600)),
        write_cycle: Time::from_ms(5),
    };

    /// The 24FC04, 24FC08 and 24FC16, at 1 MHz over their whole supply range.
    pub const FC_4_TO_16_KBIT: Timing = Timing {
        bus: i2c::Timing {
            output_valid: Time::from_ns(450),
            requirements: Requirements {
                clock_high: Time::from_ns(260),
                data_setup: Time::from_ns(50),
                ..Timing::FC_2V5.bus.requirements
            },
        },
        ..Timing::FC_2V5
    };

    /// The 24FC01 and 24FC02, whose WP needs no set-up time.
    pub const FC_UP_TO_2_KBIT: Timing =
        Timing { wp_setup: Some(Time::ZERO), ..Timing::FC_4_TO_16_KBIT };

    /// This timing with the TAA and TWC of `parameters`, for the component
    /// that `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let output_valid = parameters.time("TAA", sim);
        let bus = i2c::Timing { output_valid, ..self.bus };
        Timing { bus, write_cycle: parameters.time("TWC", sim), ..self }
    }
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

/// What the chip holds.
#[derive(Clone, Debug)]
struct Memory {
    bytes: Vec<u8>,
    /// Whether a write cycle has started and not ended, which a loss of power
    /// cuts short.
    writing: bool,
}

/// A 24XX EEPROM on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Eeprom {
    memory: State<Memory>,
}

impl Eeprom {
    /// What the memory holds.
    pub fn memory(&self, sim: &mut Sim) -> Vec<u8> {
        sim.with_state(&self.memory, |memory| memory.bytes.clone())
    }
}

/// Put a 24XX EEPROM of `size` on the board, holding `memory`.
///
/// Up to 16 Kbit, a new chip holds FFh. The data sheets of the others do not
/// say what theirs do.
///
/// # Panics
///
/// If `memory` is not [`Size::bytes`] long.
pub fn add(sim: &mut Builder, pins: Pins, size: Size, timing: Timing, memory: Vec<u8>) -> Eeprom {
    let bytes = size.bytes();
    assert_eq!(memory.len(), bytes, "a {size:?} 24XX EEPROM holds {bytes} bytes");
    let memory = sim.state(Memory { bytes: memory, writing: false });
    let writes = sim.signal();
    let sda = size.output().of(sim);
    let chip = Chip {
        cx: sim.cx(),
        bus: Target::new(sim, i2c::Pins { scl: pins.scl, sda: pins.sda }, timing.bus, &LABELS, sda),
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
        writes,
        counter: None,
        control: 0,
        busy_until: Time::ZERO,
        busy_control: 0,
    };
    sim.spawn_powered(move |cx| {
        let mut chip = chip.clone();
        async move {
            if chip.memory.get(|memory| memory.writing) {
                let what = "a write that a loss of power cut short";
                cx.fault(ComponentFault::Unmodelled { what });
            }
            loop {
                chip.bus.start().await;
                if let Err(what) = chip.transfer().await {
                    cx.fault(ComponentFault::Undefined { what });
                }
            }
        }
    });
    let written = memory.clone();
    sim.spawn_powered(move |cx| {
        let mut memory = written.clone();
        async move {
            loop {
                writes.wait().await;
                cx.delay(timing.write_cycle).await;
                memory.with(|memory| memory.writing = false);
            }
        }
    });
    Eeprom { memory }
}

#[derive(Clone)]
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
    memory: State<Memory>,
    /// Raised when a write cycle starts.
    writes: Signal,
    /// The address counter, if anything has set it (section 8.1). Past the
    /// last address, up to 16 Kbit, it is the size of the memory.
    counter: Option<usize>,
    /// The control byte of the transfer in progress.
    control: u8,
    /// The end of the write cycle in progress, or of the last one.
    busy_until: Time,
    /// The control byte of the write that started the last write cycle.
    busy_control: u8,
}

impl Chip {
    /// Take part in a transfer, from just after its START to the START or
    /// STOP that ends it. What the datasheet does not say is an error.
    async fn transfer(&mut self) -> Result<(), &'static str> {
        let Ok(control) = self.bus.receive().await else {
            return Ok(());
        };
        if control >> 4 == 0b1010
            && self.size == Size::Kbit1024
            && self.address_pins[2].sample() != Some(true)
        {
            return Err("what a 24XX1025 does with A2 not tied high");
        }
        if !self.selected_by(control) {
            return Ok(());
        }
        // Sections 6.1 and 7.0, and the note in section 4.5: the chip does
        // not acknowledge during a write cycle.
        if self.cx.now() < self.busy_until {
            if self.size == Size::Kbit1024 && control != self.busy_control {
                return Err("what a 24XX1025 does with another control byte in a write cycle");
            }
            return Ok(());
        }
        if self.bus.respond(true).await.is_err() {
            return Ok(());
        }
        self.control = control;
        let mask = self.size.block_bits();
        let block = if mask == 0 { 0 } else { (control >> 1 & mask) >> mask.trailing_zeros() };
        let block = usize::from(block);
        if control & 1 == 1 { self.read(block).await } else { self.write(block).await }
    }

    /// Whether a control byte is for this chip: the control code `1010`,
    /// then the levels of those of A2, A1 and A0 that are compared.
    fn selected_by(&self, control: u8) -> bool {
        let mask = self.size.chip_select_bits();
        let pins = (0..3)
            .filter(|bit| mask >> bit & 1 != 0)
            .fold(0, |pins, bit| pins | u8::from(self.address_pins[bit].is_high()) << bit);
        control >> 4 == 0b1010 && control >> 1 & mask == pins
    }

    /// How far the block select bits are shifted in an address.
    fn block_shift(&self) -> u32 {
        if self.size.two_address_bytes() { 16 } else { 8 }
    }

    /// The address after `address` in a read: within the span the read
    /// rolls over in, or past the end where it does not.
    fn next(&self, address: usize) -> usize {
        match self.size.read_span() {
            Some(span) => address & !(span - 1) | (address + 1) & (span - 1),
            None => (address + 1).min(self.size.bytes()),
        }
    }

    /// A read, from the address counter (sections 8.1 and 8.3), with the
    /// block select bits of its control byte.
    async fn read(&mut self, block: usize) -> Result<(), &'static str> {
        if let Some(address) = self.counter
            && self.size.block_bits() != 0
            && address < self.size.bytes()
            && address >> self.block_shift() != block
        {
            return Err("what a 24XX EEPROM reads with block select bits other than its counter's");
        }
        loop {
            let Some(address) = self.counter else {
                return Err("what a 24XX EEPROM reads before its address counter is set");
            };
            let byte = self.memory.get(|memory| memory.bytes.get(address).copied());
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
        let mut address = usize::from(first);
        if self.size.two_address_bytes() {
            let low = self.bus.receive().await.map_err(|_| CUT_SHORT)?;
            self.bus.respond(true).await.map_err(|_| CUT_SHORT)?;
            address = address << 8 | usize::from(low);
        }
        address |= block << self.block_shift();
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
                memory.bytes[address] = byte;
            }
            memory.writing = true;
        });
        self.writes.raise();
        self.busy_until = now + self.timing.write_cycle;
        self.busy_control = self.control;
    }
}

#[cfg(test)]
mod tests;
