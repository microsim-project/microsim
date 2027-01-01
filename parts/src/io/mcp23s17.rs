//! The MCP23S17: a 16-bit I/O expander on SPI.
//!
//! Written from Microchip's data sheet DS20001952D, which covers it with
//! the MCP23017. The two "differ only in the serial interface" (section
//! 3.0). The registers, the pins and what the data sheet leaves open about
//! them are as [`mcp23017`](super::mcp23017) describes, but for GPA7 and
//! GPB7, which on this part are inputs and outputs (table 2-1).
//!
//! # The bus
//!
//! A transfer starts when CS falls and ends when it rises. Its first byte
//! is the opcode, `0100`, A2, A1, A0 and R/W (figure 3-7). A2 to A0 are
//! compared with the levels of the chip's address pins while IOCON.HAEN
//! is set, and with 0 while it is clear (register 3-5). The pins are read
//! either way, as they "must be externally biased" (table 2-1), and one
//! that floats is a finding. A chip that the opcode does not address
//! ignores the rest of the transfer.
//!
//! The second byte is a register's address. A write writes the bytes that
//! follow from there, and a read sends them, the address moving on after
//! each byte as IOCON.SEQOP and IOCON.BANK say (sections 3.2.1 and 3.2.3).
//! A byte that CS cuts short is not written. The chip takes SI on the
//! rising edges of SCK and shifts SO out on the falling ones, in SPI mode
//! 0,0 or 1,1 (figures 1-5 and 1-6). SO is at high impedance otherwise.
//!
//! A read loads each byte at the falling edge of SCK that shifts out its
//! first bit. Reading GPIO or INTCAP clears the interrupt at the rising
//! edge that takes its last bit (section 3.6.4). A controller in mode 0,0 lets
//! SCK fall after the last bit it wants, so the chip loads a byte nobody takes:
//! the findings of reading it, or the fault of an address with no
//! register, wait for the controller to clock in its first bit.
//!
//! # What the data sheet leaves open
//!
//! Besides what the MCP23017's documentation lists, this stops the run
//! with [`ComponentFault::Undefined`]: an opcode clocked in in SPI mode 1,1
//! before CS has been toggled once after power-up, which note 1 of figure 1-5
//! asks for.
//!
//! # Timing
//!
//! [`Timing`] has the SPI timing of table 1-4, at its worst, and that of
//! the pins as the MCP23017's. Of table 1-4, these are not checked: the
//! clock frequency other than through the clock's high and low times, the
//! times of CS relative to SCK (TCSS, TCSH, TCLD and TCLE), the data hold
//! time and the clock's rise and fall times.
//!
//! # Power
//!
//! Without power, the chip forgets its registers, as the MCP23017 does, and
//! whether CS has been toggled.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::In;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, Finding};
use microsim_proto::spi::{self, Clock, ClockLabels, Labels, Requirements, Target};

use super::mcp23x17::{self, Expander, Variant, port};
use crate::description::{Column, Description};
use crate::output::{Loaded, Output, Voltages};

/// SO, from section 1.1, D080 and D090, and the absolute maximum ratings. VOL
/// is given at 1.8 V only.
const SO: Output = Output::new(&[
    Voltages::new(1_800, Loaded::limit(600, 3_000), Loaded::limit(1_100, 400)),
    Voltages::new(4_500, Loaded::limit(600, 3_000), Loaded::limit(3_800, 3_000)),
])
.at_most(mcp23x17::MOST);

/// The nets the chip's pins are on, by their names in table 2-1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CS, active low.
    pub cs: NetId,
    pub sck: NetId,
    pub si: NetId,
    pub so: NetId,
    pub a0: NetId,
    pub a1: NetId,
    pub a2: NetId,
    /// RESET, active low.
    pub reset: NetId,
    pub int_a: NetId,
    pub int_b: NetId,
    /// GPA0 to GPA7.
    pub gpa: [NetId; 8],
    /// GPB0 to GPB7.
    pub gpb: [NetId; 8],
}

/// The chip's timing, from tables 1-2, 1-4 and 1-5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// TV, TDIS, THI, TLO, TSU and TCSD.
    pub bus: spi::Timing,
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
    /// The chip at VDD = 1.8 V to 5.5 V, where SCK runs at up to 5 MHz.
    pub const VDD_1V8: Timing = Timing {
        bus: spi::Timing {
            output_valid: Time::from_ns(90),
            disable: Time::from_ns(100),
            requirements: Requirements {
                clock: Clock { high: Time::from_ns(90), low: Time::from_ns(90) },
                data_setup: Time::from_ns(20),
                deselect: Time::from_ns(100),
            },
        },
        ..Timing::VDD_2V7
    };

    /// The chip at VDD = 2.7 V to 5.5 V, where SCK runs at up to 10 MHz.
    pub const VDD_2V7: Timing = Timing {
        bus: spi::Timing {
            output_valid: Time::from_ns(45),
            disable: Time::from_ns(100),
            requirements: Requirements {
                clock: Clock { high: Time::from_ns(45), low: Time::from_ns(45) },
                data_setup: Time::from_ns(10),
                deselect: Time::from_ns(50),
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
            bus: spi::Timing { output_valid: time("TV"), disable: time("TDIS"), ..self.bus },
            output_valid: time("TGPOV"),
            input_valid: time("TGPIV"),
            interrupt: time("TINTD,TGPINT"),
            reset_pulse: self.reset_pulse,
            reset_release: time("TIOZ"),
        }
    }
}

const LABELS: Labels = Labels {
    cs: "MCP23S17 CS",
    clk: "MCP23S17 SCK",
    di: "MCP23S17 SI",
    clock: ClockLabels { high: "MCP23S17 THI, SCK high", low: "MCP23S17 TLO, SCK low" },
    data_setup: "MCP23S17 TSU, SI to SCK rising",
    deselect: "MCP23S17 TCSD, CS high",
};

static VARIANT: Variant = Variant {
    gp_names: [
        "MCP23S17 GPA0",
        "MCP23S17 GPA1",
        "MCP23S17 GPA2",
        "MCP23S17 GPA3",
        "MCP23S17 GPA4",
        "MCP23S17 GPA5",
        "MCP23S17 GPA6",
        "MCP23S17 GPA7",
        "MCP23S17 GPB0",
        "MCP23S17 GPB1",
        "MCP23S17 GPB2",
        "MCP23S17 GPB3",
        "MCP23S17 GPB4",
        "MCP23S17 GPB5",
        "MCP23S17 GPB6",
        "MCP23S17 GPB7",
    ],
    address_names: ["MCP23S17 A0", "MCP23S17 A1", "MCP23S17 A2"],
    reset: "MCP23S17 RESET",
    reset_pulse: "MCP23S17 TRSTL, RESET low",
    pin_7_output_only: false,
    no_register: "an MCP23S17 register address that the IOCON.BANK layout does not have",
    in_reset: "what an MCP23S17 in reset does on the bus",
};

/// Put an MCP23S17 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let shared = mcp23x17::Pins {
        address: [pins.a0, pins.a1, pins.a2],
        reset: pins.reset,
        int: [pins.int_a, pins.int_b],
        gp: std::array::from_fn(
            |index| {
                if index < 8 { pins.gpa[index] } else { pins.gpb[index - 8] }
            },
        ),
    };
    let pin_timing = mcp23x17::Timing {
        output_valid: timing.output_valid,
        input_valid: timing.input_valid,
        interrupt: timing.interrupt,
        reset_pulse: timing.reset_pulse,
        reset_release: timing.reset_release,
    };
    let chip = Expander::add(sim, shared, pin_timing, &VARIANT);
    let sck = In::new(sim, pins.sck).named(LABELS.clk);
    let bus = spi::Pins { cs: pins.cs, clk: pins.sck, di: pins.si, r#do: pins.so };
    let bus = Target::new(sim, bus, timing.bus, &LABELS, SO.of(sim));
    sim.powered_spawn(move |cx| {
        let (mut bus, mut chip) = (bus.clone(), chip.clone());
        async move {
            // Whether CS has fallen and risen since power-up.
            let mut toggled = false;
            loop {
                bus.select().await;
                // SCK's level as CS fell, before any change at the same time.
                let sck_was = match sck.previous() {
                    Some((_, level)) if sck.changed_at() == cx.now() => level,
                    _ => sck.level(),
                };
                let untoggled_mode_1_1 = !toggled && sck_was == Level::High;
                if let Err(fault) = transfer(cx, &mut bus, &mut chip, untoggled_mode_1_1).await {
                    cx.fault(fault);
                }
                toggled = true;
            }
        }
    });
}

/// One transfer, from CS falling to CS rising.
async fn transfer(
    cx: TaskCx,
    bus: &mut Target,
    chip: &mut Expander,
    untoggled_mode_1_1: bool,
) -> Result<(), ComponentFault> {
    let Ok(opcode) = bus.receive().await else { return Ok(()) };
    if untoggled_mode_1_1 {
        return Err(ComponentFault::Undefined {
            what: "an MCP23S17 transfer in SPI mode 1,1 before CS has been toggled once after \
                   power-up",
        });
    }
    let pins = chip.hardware_address();
    let address = if chip.hardware_addressing() { pins } else { 0 };
    if opcode >> 1 != 0b010_0000 | address {
        bus.ignore().await;
        return Ok(());
    }
    chip.reset_check()?;
    let Ok(mut register) = bus.receive().await else { return Ok(()) };
    if opcode & 1 == 0 {
        // Section 3.2.3.1: a write.
        while let Ok(value) = bus.receive().await {
            chip.write(register, value)?;
            register = chip.next(register);
        }
    } else {
        // Section 3.2.3.2: a read.
        loop {
            let load = || match chip.load(register) {
                Ok((byte, findings)) => (byte.value, byte.unknown, Ok(findings)),
                Err(fault) => (0, 0xFF, Err(fault)),
            };
            let taken = |loaded: Result<Vec<Finding<()>>, ComponentFault>| match loaded {
                Ok(findings) => findings.into_iter().for_each(|finding| cx.report(finding)),
                Err(fault) => cx.fault(fault),
            };
            // The LSb is clocked out at the rising edge that takes it.
            if bus.transmit_loaded(load, taken).await.is_err() || bus.skip(1).await.is_err() {
                break;
            }
            chip.read_over(register)?;
            register = chip.next(register);
        }
    }
    Ok(())
}

/// The delays of tables 1-2, 1-4 and 1-5, of which each has the longest only.
macro_rules! parameters {
    ($timing:expr) => {
        Table {
            rows: &[
                Row::at_most("TV", $timing.bus.output_valid),
                Row::at_most("TDIS", $timing.bus.disable),
                Row::at_most("TGPOV", $timing.output_valid),
                Row::at_most("TGPIV", $timing.input_valid),
                Row::at_most("TINTD,TGPINT", $timing.interrupt),
                Row::at_most("TIOZ", $timing.reset_release),
            ],
        }
    };
}

/// Microchip's MCP23S17.
///
/// Its names are those of the product identification system, without the QFN,
/// whose pins are numbered otherwise.
pub static MCP23S17: Description = Description {
    names: &[("MCP23S17-E/SO", "SO"), ("MCP23S17-E/SP", "SP"), ("MCP23S17-E/SS", "SS")],
    pins: mcp23x17::pins!("CS" "SCK" "SI" "SO"),
    supply: Some(mcp23x17::SUPPLY),
    outputs: &[&mcp23x17::GPIO, &mcp23x17::INT, &SO],
    contents: None,
    documents: &[Document::new(
        "DS20001952",
        "D",
        "MCP23017/MCP23S17 16-Bit I/O Expander with Serial Interface data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/APID/ProductDocuments/DataSheets/MCP23017-Data-Sheet-DS20001952.pdf",
    )],
    symbols: &[
        ("TV", "Delay from SCK low to SO valid"),
        ("TDIS", "Delay from CS high to SO released"),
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
        cs: pin("CS"),
        sck: pin("SCK"),
        si: pin("SI"),
        so: pin("SO"),
        a0: pin("A0"),
        a1: pin("A1"),
        a2: pin("A2"),
        reset: pin("RESET"),
        int_a: pin("INTA"),
        int_b: pin("INTB"),
        gpa: port(pin, 'A'),
        gpb: port(pin, 'B'),
    }
}

#[cfg(test)]
mod tests;
