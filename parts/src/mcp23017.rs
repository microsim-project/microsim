//! The MCP23017: a 16-bit I/O expander on I²C.
//!
//! Written from Microchip's data sheet DS20001952D. Of its two parts, this
//! is the MCP23017. The MCP23S17, on SPI, is not modelled.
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
//! - a read before anything has set the register pointer, which the data
//!   sheet gives no value at power-on or after RESET, or after a read that
//!   a START or STOP cut short in the middle of a byte;
//! - an address with no register in the layout IOCON.BANK selects, such as
//!   0Bh with BANK = 1 (section 3.5.6);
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

use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, State, TaskCx, Time, first};
use microsim_core::{Fault, Finding};
use microsim_logic::{In, Out};

use crate::i2c::registers::{self, Byte, RegisterMap};
use crate::i2c::{self, Labels, Requirements, Target};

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

/// The registers of a port, in the order of table 3-4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Iodir,
    Ipol,
    Gpinten,
    Defval,
    Intcon,
    Iocon,
    Gppu,
    Intf,
    Intcap,
    Gpio,
    Olat,
}

const REGISTERS: [Register; 11] = [
    Register::Iodir,
    Register::Ipol,
    Register::Gpinten,
    Register::Defval,
    Register::Intcon,
    Register::Iocon,
    Register::Gppu,
    Register::Intf,
    Register::Intcap,
    Register::Gpio,
    Register::Olat,
];

/// IOCON's bits (register 3-5).
const BANK: u8 = 1 << 7;
const MIRROR: u8 = 1 << 6;
const SEQOP: u8 = 1 << 5;
const ODR: u8 = 1 << 2;
const INTPOL: u8 = 1 << 1;

/// Pin 7 of a port: output only (table 2-1).
const PIN_7: u8 = 1 << 7;

/// The chip's state, shared by the task on the bus and the one on the
/// pins.
#[derive(Clone, Debug)]
struct Registers {
    iodir: [u8; 2],
    ipol: [u8; 2],
    gpinten: [u8; 2],
    defval: [u8; 2],
    intcon: [u8; 2],
    iocon: u8,
    gppu: [u8; 2],
    intf: [u8; 2],
    intcap: [u8; 2],
    /// The bits of INTCAP whose level nobody knows.
    intcap_unknown: [u8; 2],
    olat: [u8; 2],
    /// What interrupt-on-pin-change compares a port with: its levels when
    /// last looked at, and while an interrupt is active, as captured.
    reference: [u8; 2],
    /// An interrupt is active on the port.
    active: [bool; 2],
    pointer: Option<u8>,
}

/// The registers at power-on and after RESET (tables 3-4 and 3-5).
const POWER_ON: Registers = Registers {
    iodir: [0xFF; 2],
    ipol: [0; 2],
    gpinten: [0; 2],
    defval: [0; 2],
    intcon: [0; 2],
    iocon: 0,
    gppu: [0; 2],
    intf: [0; 2],
    intcap: [0; 2],
    intcap_unknown: [0; 2],
    olat: [0; 2],
    reference: [0; 2],
    active: [false; 2],
    pointer: None,
};

/// The levels of a port's pins, as bits, and which of them are not a
/// plain 0 or 1.
#[derive(Clone, Copy, Debug, Default)]
struct Levels {
    bits: u8,
    unclear: u8,
}

impl Registers {
    fn bank(&self) -> bool {
        self.iocon & BANK != 0
    }

    /// The register and port at an address, in the layout IOCON.BANK
    /// selects (tables 3-4 and 3-5).
    fn decode(&self, address: u8) -> Option<(Register, usize)> {
        if self.bank() {
            let index = usize::from(address & 0x0F);
            let port = usize::from(address >> 4);
            (port < 2).then_some(())?;
            REGISTERS.get(index).map(|&register| (register, port))
        } else {
            let index = usize::from(address >> 1);
            REGISTERS.get(index).map(|&register| (register, usize::from(address & 1)))
        }
    }

    /// The pins of a port that can interrupt: inputs with
    /// interrupt-on-change on (section 3.6.4).
    fn can_interrupt(&self, port: usize) -> u8 {
        self.gpinten[port] & self.iodir[port]
    }

    /// Look at a port's levels for an interrupt (sections 3.6.2 to
    /// 3.6.5). The first condition captures the port. Later ones wait
    /// until the interrupt is cleared.
    fn evaluate(&mut self, port: usize, levels: Levels) -> Result<(), Fault> {
        let enabled = self.can_interrupt(port);
        if enabled & PIN_7 != 0 {
            return Err(Fault::Undefined {
                what: "interrupt-on-change on the MCP23017's pin 7 as an input, which it does \
                       not have",
            });
        }
        if self.active[port] {
            return Ok(());
        }
        let intcon = self.intcon[port];
        let against = intcon & self.defval[port] | !intcon & self.reference[port];
        let condition = enabled & (levels.bits ^ against);
        if condition != 0 {
            self.active[port] = true;
            self.intf[port] = condition;
            self.intcap[port] = levels.bits;
            self.intcap_unknown[port] = levels.unclear | self.iodir[port] & PIN_7;
        }
        self.reference[port] = levels.bits;
        Ok(())
    }

    fn evaluate_ports(&mut self, levels: [Levels; 2]) -> Result<(), Fault> {
        self.evaluate(0, levels[0])?;
        self.evaluate(1, levels[1])
    }

    /// Clear a port's interrupt, after a read of its GPIO or INTCAP, and
    /// look again: a condition that remains raises it again (section
    /// 3.6.4 and figure 3-9).
    fn clear(&mut self, port: usize, levels: Levels) -> Result<(), Fault> {
        if self.active[port] {
            self.active[port] = false;
            self.intf[port] = 0;
            self.evaluate(port, levels)?;
        }
        Ok(())
    }

    /// What drives the pins.
    fn drives(&self) -> Drives {
        let mut gp = [Drive::HighZ; 16];
        for (index, drive) in gp.iter_mut().enumerate() {
            let (port, bit) = (index / 8, index % 8);
            let is = |register: [u8; 2]| register[port] >> bit & 1 != 0;
            *drive = match (is(self.iodir), is(self.olat), is(self.gppu)) {
                (false, true, _) => Drive::High,
                (false, false, _) => Drive::Low,
                (true, _, true) => Drive::PullUp,
                (true, _, false) => Drive::HighZ,
            };
        }
        let mirror = self.iocon & MIRROR != 0;
        let active = |port: usize| self.active[port] || mirror && self.active[1 - port];
        let int = [0, 1].map(|port| match (self.iocon & ODR != 0, self.iocon & INTPOL != 0) {
            (true, _) if active(port) => Drive::Low,
            (true, _) => Drive::HighZ,
            (false, high) if active(port) == high => Drive::High,
            (false, _) => Drive::Low,
        });
        Drives { gp, int }
    }
}

/// What drives the GP and INT pins.
struct Drives {
    gp: [Drive; 16],
    int: [Drive; 2],
}

/// The chip's outputs, shared by its tasks.
#[derive(Clone)]
struct Outputs {
    gp: [Out; 16],
    int: [Out; 2],
}

impl Outputs {
    /// Drive the pins as the registers say, after `delay` rather than
    /// TGPOV and TGPINT if given.
    fn apply(&mut self, drives: Drives, delay: Option<Time>) {
        let pins = self.gp.iter_mut().zip(drives.gp);
        for (out, drive) in pins.chain(self.int.iter_mut().zip(drives.int)) {
            match delay {
                Some(delay) => out.drive_after(drive, delay),
                None => out.drive(drive),
            }
        }
    }
}

/// The pins the chip reads, shared by its tasks.
#[derive(Clone, Copy)]
struct Inputs {
    gp: [In; 16],
}

impl Inputs {
    /// A port's levels now. Those of pins that can interrupt are sampled,
    /// so that a floating one is a finding.
    fn port(&self, port: usize, can_interrupt: u8) -> Levels {
        let mut levels = Levels::default();
        for bit in 0..8 {
            let input = self.gp[port * 8 + bit];
            let level = if can_interrupt >> bit & 1 != 0 { input.sample() } else { input.bit() };
            levels.bits |= u8::from(level == Some(true)) << bit;
            levels.unclear |= u8::from(level.is_none()) << bit;
        }
        levels
    }

    /// Both ports' levels now, for the registers as they are.
    fn ports(&self, registers: &State<Registers>) -> [Levels; 2] {
        [0, 1].map(|port| self.port(port, registers.get(|r| r.can_interrupt(port))))
    }
}

/// Put an MCP23017 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let gp_nets: Vec<NetId> = pins.gpa.into_iter().chain(pins.gpb).collect();
    let inputs = Inputs {
        gp: std::array::from_fn(|index| In::new(sim, gp_nets[index]).named(GP_NAMES[index])),
    };
    let outputs = Outputs {
        gp: std::array::from_fn(|index| Out::delayed(sim, gp_nets[index], timing.output_valid)),
        int: [pins.int_a, pins.int_b].map(|net| Out::delayed(sim, net, timing.interrupt)),
    };
    let registers = sim.state(POWER_ON);
    let reset = In::new(sim, pins.reset).named("MCP23017 RESET");
    let mut chip = Chip {
        cx: sim.cx(),
        address_pins: [
            In::new(sim, pins.a0).named("MCP23017 A0"),
            In::new(sim, pins.a1).named("MCP23017 A1"),
            In::new(sim, pins.a2).named("MCP23017 A2"),
        ],
        reset,
        inputs,
        outputs: outputs.clone(),
        registers: registers.clone(),
        input_valid: timing.input_valid,
    };
    let mut bus = Target::new(sim, i2c::Pins { scl: pins.scl, sda: pins.sda }, timing.bus, &LABELS);
    sim.spawn(move |cx| async move { registers::serve(cx, &mut bus, &mut chip).await });
    sim.spawn(move |cx| watch(cx, inputs, reset, registers, outputs, timing));
}

/// Watch the GP inputs for interrupts, and RESET.
async fn watch(
    cx: TaskCx,
    inputs: Inputs,
    reset: In,
    mut registers: State<Registers>,
    mut outputs: Outputs,
    timing: Timing,
) {
    let evaluate = |registers: &mut State<Registers>| {
        let levels = inputs.ports(registers);
        if let Err(fault) = registers.with(|r| r.evaluate_ports(levels)) {
            cx.fault(fault);
        }
    };
    // Power-on.
    evaluate(&mut registers);
    outputs.apply(registers.get(Registers::drives), Some(Time::ZERO));
    loop {
        first(inputs.gp.iter().chain([&reset]).map(|input| input.changed())).await;
        if reset.changed_at() == cx.now() {
            match reset.sample() {
                Some(false) => {
                    registers.with(|r| *r = POWER_ON);
                    outputs.apply(registers.get(Registers::drives), Some(timing.reset_release));
                    continue;
                }
                Some(true) => {
                    if let Some((began, Level::Low)) = reset.previous()
                        && cx.now() - began < timing.reset_pulse
                    {
                        let by = "MCP23017 TRSTL, RESET low";
                        cx.report(Finding::pulse_duration(reset.net(), cx.now(), by));
                    }
                }
                None => {}
            }
        }
        evaluate(&mut registers);
        outputs.apply(registers.get(Registers::drives), None);
    }
}

/// The chip as the bus sees it.
struct Chip {
    cx: TaskCx,
    address_pins: [In; 3],
    reset: In,
    inputs: Inputs,
    outputs: Outputs,
    registers: State<Registers>,
    input_valid: Time,
}

impl Chip {
    /// The register at an address, or the fault of one with none.
    fn decode(&self, address: u8) -> Result<(Register, usize), Fault> {
        self.registers.get(|r| r.decode(address)).ok_or(Fault::Undefined {
            what: "an MCP23017 register address that the IOCON.BANK layout does not have",
        })
    }

    /// What GPIO reads for a port: the pins as they were TGPIV ago, with
    /// IPOL applied to the inputs (sections 3.5.2 and 3.5.10).
    fn gpio(&self, port: usize) -> Byte {
        let now = self.cx.now();
        let at = if now > self.input_valid { now - self.input_valid } else { Time::ZERO };
        let (iodir, ipol) = self.registers.get(|r| (r.iodir[port], r.ipol[port]));
        let mut byte = Byte { value: 0, unknown: 0 };
        for bit in 0..8 {
            let input = self.inputs.gp[port * 8 + bit];
            if bit == 7 && iodir & PIN_7 != 0 {
                byte.unknown |= PIN_7;
                continue;
            }
            let level = self.cx.nets(|nets| nets.level_at(input.net(), at));
            if let Some(finding) =
                Finding::unclear_input(level, input.net(), now, GP_NAMES[port * 8 + bit])
            {
                self.cx.report(finding);
            }
            match level.bit() {
                Some(high) => byte.value |= u8::from(high) << bit,
                None => byte.unknown |= 1 << bit,
            }
        }
        byte.value ^= ipol & iodir & !byte.unknown;
        byte
    }

    fn apply(&mut self) {
        self.outputs.apply(self.registers.get(Registers::drives), None);
    }

    /// Look at both ports for interrupts, after a register changed.
    fn evaluate(&mut self) -> Result<(), Fault> {
        let levels = self.inputs.ports(&self.registers);
        self.registers.with(|r| r.evaluate_ports(levels))?;
        self.apply();
        Ok(())
    }
}

impl RegisterMap for Chip {
    const UNSET_POINTER: Fault =
        Fault::Undefined { what: "what an MCP23017 reads before its register pointer is set" };

    fn answers_to(&mut self, address: u8) -> Result<bool, Fault> {
        let [a0, a1, a2] = self.address_pins.map(|pin| u8::from(pin.is_high()));
        if address != 0b010_0000 | a2 << 2 | a1 << 1 | a0 {
            return Ok(false);
        }
        if self.reset.sample() == Some(false) {
            return Err(Fault::Undefined { what: "what an MCP23017 in reset does on the bus" });
        }
        Ok(true)
    }

    fn pointer(&self) -> Option<u8> {
        self.registers.get(|r| r.pointer)
    }

    fn set_pointer(&mut self, pointer: Option<u8>) {
        self.registers.with(|r| r.pointer = pointer);
    }

    /// Section 3.2.1: with SEQOP set the pointer stays, or with BANK clear
    /// toggles between the registers of a pair. Otherwise it moves on, and
    /// rolls over to 00h after the last register.
    fn next(&self, register: u8) -> u8 {
        let iocon = self.registers.get(|r| r.iocon);
        let last = if iocon & BANK != 0 { 0x1A } else { 0x15 };
        match (iocon & SEQOP != 0, iocon & BANK != 0) {
            (true, true) => register,
            (true, false) => register ^ 1,
            (false, _) if register >= last => 0,
            (false, _) => register + 1,
        }
    }

    fn write(&mut self, address: u8, value: u8) -> Result<(), Fault> {
        let (register, port) = self.decode(address)?;
        self.registers.with(|r| match register {
            Register::Iodir => r.iodir[port] = value,
            Register::Ipol => r.ipol[port] = value,
            Register::Gpinten => r.gpinten[port] = value,
            Register::Defval => r.defval[port] = value,
            Register::Intcon => r.intcon[port] = value,
            // Bit 0 is not implemented.
            Register::Iocon => r.iocon = value & !1,
            Register::Gppu => r.gppu[port] = value,
            // Read only (sections 3.5.8 and 3.5.9).
            Register::Intf | Register::Intcap => {}
            // Section 3.4: a write to GPIO writes OLAT.
            Register::Gpio | Register::Olat => r.olat[port] = value,
        });
        self.evaluate()
    }

    fn read(&mut self, address: u8) -> Result<Byte, Fault> {
        let (register, port) = self.decode(address)?;
        if register == Register::Gpio {
            return Ok(self.gpio(port));
        }
        Ok(self.registers.get(|r| match register {
            Register::Iodir => r.iodir[port].into(),
            Register::Ipol => r.ipol[port].into(),
            Register::Gpinten => r.gpinten[port].into(),
            Register::Defval => r.defval[port].into(),
            Register::Intcon => r.intcon[port].into(),
            Register::Iocon => r.iocon.into(),
            Register::Gppu => r.gppu[port].into(),
            Register::Intf => r.intf[port].into(),
            Register::Intcap => Byte { value: r.intcap[port], unknown: r.intcap_unknown[port] },
            Register::Olat => r.olat[port].into(),
            Register::Gpio => unreachable!("read from the pins"),
        }))
    }

    /// Section 3.6.4: "The interrupt condition is cleared after the LSb
    /// of the data is clocked out during a read command of GPIO or
    /// INTCAP."
    fn read_over(&mut self, address: u8) -> Result<(), Fault> {
        let (register, port) = self.decode(address)?;
        if matches!(register, Register::Gpio | Register::Intcap) {
            let levels = self.inputs.ports(&self.registers);
            self.registers.with(|r| r.clear(port, levels[port]))?;
            self.apply();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
