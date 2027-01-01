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
//! These stop the run with [`ComponentFault::Undefined`], which names them:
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
//!
//! From 4.5 V, table 1-3 also has a mode of 1.7 MHz, in which "spike
//! suppression" is "off". The data sheet does not say how the chip enters it,
//! so it is not modelled: a clock faster than 400 kHz is a finding.
//!
//! # Power
//!
//! Without power, the chip forgets its registers. It is reset when the power
//! returns (section 3.1).

use microsim_core::ComponentFault;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;
use microsim_proto::i2c::registers::{self, Byte, RegisterMap};
use microsim_proto::i2c::{self, Labels, Requirements, Target};

use super::mcp23x17::{self, Expander, Variant, port};
use crate::description::{Column, Description};
use crate::output::{Loaded, Output, Voltages};

/// SDA, from section 1.1, D080, and the absolute maximum ratings.
const SDA: Output = Output::new(&[
    Voltages::low(1_800, Loaded::limit(600, 3_000)),
    Voltages::low(4_500, Loaded::limit(800, 3_000)),
])
.at_most(mcp23x17::MOST);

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
    /// The chip at VDD = 1.8 V to 2.7 V, where SCL runs at up to 100 kHz.
    pub const VDD_1V8: Timing = Timing {
        bus: i2c::Timing {
            output_valid: Time::from_ns(3450),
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
        ..Timing::VDD_2V7
    };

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

    /// This timing with the delays of `parameters`, for the component that
    /// `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            bus: i2c::Timing { output_valid: time("TAA"), ..self.bus },
            output_valid: time("TGPOV"),
            input_valid: time("TGPIV"),
            interrupt: time("TINTD,TGPINT"),
            reset_pulse: self.reset_pulse,
            reset_release: time("TIOZ"),
        }
    }
}

const LABELS: Labels = Labels {
    scl: "SCL",
    sda: "SDA",
    clock_period: "FCLK, SCL period",
    clock_high: "THIGH, SCL high",
    clock_low: "TLOW, SCL low",
    start_hold: "THD:STA, START to SCL falling",
    start_setup: "TSU:STA, SCL rising to START",
    data_setup: "TSU:DAT, SDA to SCL rising",
    stop_setup: "TSU:STO, SCL rising to STOP",
    bus_free: "TBUF, STOP to START",
};

const GP_NAMES: [&str; 16] = [
    "GPA0", "GPA1", "GPA2", "GPA3", "GPA4", "GPA5", "GPA6", "GPA7", "GPB0", "GPB1", "GPB2", "GPB3",
    "GPB4", "GPB5", "GPB6", "GPB7",
];

static VARIANT: Variant = Variant {
    gp_names: GP_NAMES,
    address_names: ["A0", "A1", "A2"],
    reset: "RESET",
    reset_pulse: "TRSTL, RESET low",
    pin_7_output_only: true,
    no_register: "an MCP23017 register address that the IOCON.BANK layout does not have",
    in_reset: "what an MCP23017 in reset does on the bus",
};

/// Put an MCP23017 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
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
    let chip = Chip(Expander::add(sim, shared, pin_timing, &VARIANT));
    let bus = Target::new(
        sim,
        i2c::Pins { scl: pins.scl, sda: pins.sda },
        timing.bus,
        &LABELS,
        SDA.of(sim),
    );
    sim.powered_spawn(move |cx| {
        let (mut bus, mut chip) = (bus.clone(), chip.clone());
        async move { registers::serve(cx, &mut bus, &mut chip).await }
    });
}

/// The chip on I²C.
#[derive(Clone)]
struct Chip(Expander);

impl RegisterMap for Chip {
    const UNSET_POINTER: ComponentFault = ComponentFault::Undefined {
        what: "what an MCP23017 reads before its register pointer is set",
    };

    /// Section 3.3.1: `0100` and the levels of A2, A1 and A0.
    fn answers_to(&mut self, address: u8) -> Result<bool, ComponentFault> {
        if address != 0b010_0000 | self.0.hardware_address() {
            return Ok(false);
        }
        self.0.reset_check()?;
        Ok(true)
    }

    fn pointer(&self) -> Option<u8> {
        self.0.pointer()
    }

    fn pointer_set(&mut self, pointer: Option<u8>) {
        self.0.pointer_set(pointer);
    }

    fn next(&self, register: u8) -> u8 {
        self.0.next(register)
    }

    fn write(&mut self, register: u8, value: u8) -> Result<(), ComponentFault> {
        self.0.write(register, value)
    }

    fn read(&mut self, register: u8) -> Result<Byte, ComponentFault> {
        self.0.read(register)
    }

    fn read_over(&mut self, register: u8) -> Result<(), ComponentFault> {
        self.0.read_over(register)
    }
}

/// The delays of tables 1-2, 1-3 and 1-5, of which each has the longest only.
macro_rules! parameters {
    ($timing:expr) => {
        Table {
            rows: &[
                Row::at_most("TAA", $timing.bus.output_valid),
                Row::at_most("TGPOV", $timing.output_valid),
                Row::at_most("TGPIV", $timing.input_valid),
                Row::at_most("TINTD,TGPINT", $timing.interrupt),
                Row::at_most("TIOZ", $timing.reset_release),
            ],
        }
    };
}

/// Microchip's MCP23017.
///
/// Its names are those of the product identification system, without the QFN,
/// whose pins are numbered otherwise. Table 2-1 calls the clock SCK, which the
/// rest of the data sheet calls SCL.
pub static MCP23017: Description = Description {
    names: &[("MCP23017-E/SO", "SO"), ("MCP23017-E/SP", "SP"), ("MCP23017-E/SS", "SS")],
    pins: mcp23x17::pins!("NC" "SCL" "SDA" "NC"),
    supply: Some(mcp23x17::SUPPLY),
    outputs: &[&mcp23x17::GPIO, &mcp23x17::INT, &SDA],
    contents: None,
    documents: &[Document::new(
        "DS20001952",
        "D",
        "MCP23017/MCP23S17 16-Bit I/O Expander with Serial Interface data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/APID/ProductDocuments/DataSheets/MCP23017-Data-Sheet-DS20001952.pdf",
    )],
    symbols: &[
        ("TAA", "Delay from SCL low to SDA valid"),
        ("TGPOV", "Delay from the last bit of a written byte to a GP output valid"),
        ("TGPIV", "Delay from a change of a GP input to GPIO reading it"),
        (
            "TINTD,TGPINT",
            "Delay from an interrupt-on-change event, or the read that clears it, to INT",
        ),
        ("TIOZ", "Delay from RESET low to the outputs released"),
    ],
    columns: &[
        Column {
            from: Voltage::from_mv(1_800),
            parameters: parameters!(Timing::VDD_1V8),
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::VDD_1V8.with(parameters, sim));
                None
            },
        },
        Column {
            from: Voltage::from_mv(2_700),
            parameters: parameters!(Timing::VDD_2V7),
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::VDD_2V7.with(parameters, sim));
                None
            },
        },
    ],
};

/// The nets of the chip's pins, from the net on each pin by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        a0: pin("A0"),
        a1: pin("A1"),
        a2: pin("A2"),
        scl: pin("SCL"),
        sda: pin("SDA"),
        reset: pin("RESET"),
        int_a: pin("INTA"),
        int_b: pin("INTB"),
        gpa: port(pin, 'A'),
        gpb: port(pin, 'B'),
    }
}

#[cfg(test)]
mod tests;
