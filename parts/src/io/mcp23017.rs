//! The MCP23017: a 16-bit I/O expander on I²C.
//!
//! Written from Microchip's data sheet DS20001952D. Of its two parts, this
//! is the MCP23017. The MCP23S17, on SPI, is [`mcp23s17`](super::mcp23s17).
//!
//! The chip answers to `0100` and the levels of its A2, A1 and A0 pins
//! (section 3.3.1). A write sets the register pointer and writes data from
//! there. A read sends from the pointer (section 3.2.2). The pointer moves
//! as IOCON.SEQOP and IOCON.BANK say (section 3.2.1). The registers are
//! those of tables 3-4 and 3-5, in both IOCON.BANK layouts. Port A is
//! GPA0 to GPA7, port B GPB0 to GPB7.
//!
//! # GPA7 and GPB7
//!
//! The data sheet makes GPA7 and GPB7 output only on the MCP23017 (table
//! 2-1), and says IO7 "must be set via I2C interface to '0' (output)"
//! (section 3.5.1). IODIR resets to all inputs, and what the chip reads
//! from pin 7 while it is an input, nobody says. Its bit in GPIO and
//! INTCAP is sent as a level nobody knows. Interrupt-on-change on it as an
//! input stops the run.
//!
//! # What the datasheet leaves open
//!
//! These stop the run with [`Fault::Undefined`], which names them:
//!
//! - a read before anything has set the register pointer, which the data sheet
//!   gives no value at power-on or after RESET, or after a read that a START or
//!   STOP cut short in the middle of a byte;
//! - an address with no register in the layout IOCON.BANK selects, such as 0Bh
//!   with BANK = 1 (section 3.5.6);
//! - a transfer addressed to the chip while RESET holds it in reset.
//!
//! INTCAP is 0 at power-on in tables 3-4 and 3-5, but "x", unknown, in
//! register 3-8. The model takes the tables. INTF is cleared with the
//! interrupt, which section 3.5.8 implies but does not say. INTCAP and the
//! comparison with DEFVAL take the levels on the pins, as registers 3-3
//! and 3-8 describe them, without IPOL.
//!
//! # Timing
//!
//! [`Timing`] has the delays of table 1-5 and the reset of table 1-2, all
//! at their worst. GPIO reads the pins as they were TGPIV before. The
//! glitch filter on the GP pins is not modelled.

use microsim_core::Fault;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Sim, Time};

use super::mcp23x17::{self, Expander, Variant};
use microsim_logic::i2c::registers::{self, Byte, RegisterMap};
use microsim_logic::i2c::{self, Labels, Requirements, Target};

/// The nets the chip's pins are on, by their names in table 2-1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub a0: NetId,
    pub a1: NetId,
    pub a2: NetId,
    pub scl: NetId,
    pub sda: NetId,
    /// RESET, active low.
    pub reset: NetId,
    pub int_a: NetId,
    pub int_b: NetId,
    /// GPA0 to GPA7.
    pub gpa: [NetId; 8],
    /// GPB0 to GPB7.
    pub gpb: [NetId; 8],
}

/// The chip's timing, from tables 1-2, 1-3 and 1-5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub bus: i2c::Timing,
    /// TGPOV, from the last bit of a byte written to a GP output valid.
    pub output_valid: Time,
    /// TGPIV, from a GP input changing to GPIO reading it.
    pub input_valid: Time,
    /// TGPINT, from an interrupt-on-change event to INT active, and
    /// TINTD, from the read that clears it to INT inactive. Both are
    /// 600 ns.
    pub interrupt: Time,
    /// TRSTL, the shortest low pulse on RESET.
    pub reset_pulse: Time,
    /// TIOZ, from RESET low to the outputs at high impedance.
    pub reset_release: Time,
}

impl Timing {
    /// The chip at VDD = 2.7 V to 5.5 V, where SCL runs at up to
    /// 400 kHz.
    pub const VDD_2V7: Timing = Timing {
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
        output_valid: Time::from_ns(500),
        input_valid: Time::from_ns(450),
        interrupt: Time::from_ns(600),
        reset_pulse: Time::from_us(1),
        reset_release: Time::from_us(1),
    };
}

const LABELS: Labels = Labels {
    scl: "MCP23017 SCL",
    sda: "MCP23017 SDA",
    clock_period: "MCP23017 FCLK, SCL period",
    clock_high: "MCP23017 THIGH, SCL high",
    clock_low: "MCP23017 TLOW, SCL low",
    start_hold: "MCP23017 THD:STA, START to SCL falling",
    start_setup: "MCP23017 TSU:STA, SCL rising to START",
    data_setup: "MCP23017 TSU:DAT, SDA to SCL rising",
    stop_setup: "MCP23017 TSU:STO, SCL rising to STOP",
    bus_free: "MCP23017 TBUF, STOP to START",
};

const GP_NAMES: [&str; 16] = [
    "MCP23017 GPA0",
    "MCP23017 GPA1",
    "MCP23017 GPA2",
    "MCP23017 GPA3",
    "MCP23017 GPA4",
    "MCP23017 GPA5",
    "MCP23017 GPA6",
    "MCP23017 GPA7",
    "MCP23017 GPB0",
    "MCP23017 GPB1",
    "MCP23017 GPB2",
    "MCP23017 GPB3",
    "MCP23017 GPB4",
    "MCP23017 GPB5",
    "MCP23017 GPB6",
    "MCP23017 GPB7",
];

static VARIANT: Variant = Variant {
    gp_names: GP_NAMES,
    address_names: ["MCP23017 A0", "MCP23017 A1", "MCP23017 A2"],
    reset: "MCP23017 RESET",
    reset_pulse: "MCP23017 TRSTL, RESET low",
    pin_7_output_only: true,
    no_register: "an MCP23017 register address that the IOCON.BANK layout does not have",
    in_reset: "what an MCP23017 in reset does on the bus",
};

/// Put an MCP23017 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let shared = mcp23x17::Pins {
        address: [pins.a0, pins.a1, pins.a2],
        reset: pins.reset,
        int: [pins.int_a, pins.int_b],
        gp: std::array::from_fn(
            |index| if index < 8 { pins.gpa[index] } else { pins.gpb[index - 8] },
        ),
    };
    let pin_timing = mcp23x17::Timing {
        output_valid: timing.output_valid,
        input_valid: timing.input_valid,
        interrupt: timing.interrupt,
        reset_pulse: timing.reset_pulse,
        reset_release: timing.reset_release,
    };
    let mut chip = Chip(Expander::add(sim, shared, pin_timing, &VARIANT));
    let mut bus = Target::new(sim, i2c::Pins { scl: pins.scl, sda: pins.sda }, timing.bus, &LABELS);
    sim.spawn(move |cx| async move { registers::serve(cx, &mut bus, &mut chip).await });
}

/// The chip on I²C.
struct Chip(Expander);

impl RegisterMap for Chip {
    const UNSET_POINTER: Fault =
        Fault::Undefined { what: "what an MCP23017 reads before its register pointer is set" };

    /// Section 3.3.1: `0100` and the levels of A2, A1 and A0.
    fn answers_to(&mut self, address: u8) -> Result<bool, Fault> {
        if address != 0b010_0000 | self.0.hardware_address() {
            return Ok(false);
        }
        self.0.check_reset()?;
        Ok(true)
    }

    fn pointer(&self) -> Option<u8> {
        self.0.pointer()
    }

    fn set_pointer(&mut self, pointer: Option<u8>) {
        self.0.set_pointer(pointer);
    }

    fn next(&self, register: u8) -> u8 {
        self.0.next(register)
    }

    fn write(&mut self, register: u8, value: u8) -> Result<(), Fault> {
        self.0.write(register, value)
    }

    fn read(&mut self, register: u8) -> Result<Byte, Fault> {
        self.0.read(register)
    }

    fn read_over(&mut self, register: u8) -> Result<(), Fault> {
        self.0.read_over(register)
    }
}

#[cfg(test)]
mod tests;
