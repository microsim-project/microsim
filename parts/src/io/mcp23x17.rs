//! What the MCP23017 and the MCP23S17 share: their registers and pins.
//!
//! The two parts "differ only in the serial interface" (DS20001952D
//! section 3.0). [`Expander`] is the chip without its bus. The modules of
//! the parts put it on one and document what it does.

use microsim_core::param::Limits;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Builder, State, TaskCx, Time, first};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Finding};
use microsim_proto::i2c::registers::Byte;

use crate::description::Supply;
use crate::output::{Loaded, Output, Voltages};

/// GP0 to GP7 of both ports, from section 1.1, D070 to D090, and the absolute
/// maximum ratings. VOL is given at 4.5 V only.
pub(crate) const GPIO: Output = Output {
    pull_up: Some(PULL_UP),
    ..Output::new(&[
        Voltages::new(1_800, Loaded::limit(600, 8_000), Loaded::limit(1_100, 400)),
        Voltages::new(4_500, Loaded::limit(600, 8_000), Loaded::limit(3_800, 3_000)),
    ])
    .at_most(MOST)
};

/// INT, from D080 and D090, as [`GPIO`].
pub(crate) const INT: Output = Output::new(&[
    Voltages::new(1_800, Loaded::limit(600, 1_600), Loaded::limit(1_100, 400)),
    Voltages::new(4_500, Loaded::limit(600, 1_600), Loaded::limit(3_800, 3_000)),
])
.at_most(MOST);

/// The maximum output current sunk or sourced by any output pin, in
/// milliamperes.
pub(crate) const MOST: u64 = 25;

/// The pull-ups: 40 to 115 µA into a pin at VSS with 5 V, typically 75 µA
/// (D070).
const PULL_UP: Limits<Resistance> = Limits {
    minimum: Some(Resistance::from_ohms(43_478)),
    typical: Some(Resistance::from_ohms(66_667)),
    maximum: Some(Resistance::from_ohms(125_000)),
};

/// The nets of the pins the parts share, by their names in table 2-1.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pins {
    /// A0, A1 and A2.
    pub(crate) address: [NetId; 3],
    pub(crate) reset: NetId,
    /// INTA and INTB.
    pub(crate) int: [NetId; 2],
    /// GPA0 to GPA7, then GPB0 to GPB7.
    pub(crate) gp: [NetId; 16],
}

/// The pins of a part that share their number and name, by the names of table
/// 2-1. Those between are of the bus.
macro_rules! pins {
    ($($bus:literal)*) => {
        &[
            "GPB0", "GPB1", "GPB2", "GPB3", "GPB4", "GPB5", "GPB6", "GPB7", "VDD", "VSS", $($bus,)*
            "A0", "A1", "A2", "RESET", "INTB", "INTA", "GPA0", "GPA1", "GPA2", "GPA3", "GPA4",
            "GPA5", "GPA6", "GPA7",
        ]
    };
}
pub(crate) use pins;

/// The supply, from table 1-1, which names no typical one.
pub(crate) const SUPPLY: Supply =
    Supply { vcc: "VDD", gnd: "VSS", ..Supply::vcc_to_gnd_between(1_800, 5_500) };

/// The nets of GPA0 to GPA7 or GPB0 to GPB7, from the net on each pin by name.
pub(crate) fn port(pin: &dyn Fn(&str) -> NetId, port: char) -> [NetId; 8] {
    std::array::from_fn(|bit| pin(&format!("GP{port}{bit}")))
}

/// The timing of the GP, INT and RESET pins, from tables 1-2 and 1-5.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timing {
    pub(crate) output_valid: Time,
    pub(crate) input_valid: Time,
    pub(crate) interrupt: Time,
    pub(crate) reset_pulse: Time,
    pub(crate) reset_release: Time,
}

/// What sets a part apart besides its bus: the names of its pins and
/// faults, and its pin 7.
pub(crate) struct Variant {
    pub(crate) gp_names: [&'static str; 16],
    pub(crate) address_names: [&'static str; 3],
    pub(crate) reset: &'static str,
    /// What a RESET pulse too short is reported by.
    pub(crate) reset_pulse: &'static str,
    /// GPA7 and GPB7 are outputs only, as on the MCP23017 (table 2-1).
    pub(crate) pin_7_output_only: bool,
    /// What the [`ComponentFault::Undefined`] of an address with no register in
    /// the layout names.
    pub(crate) no_register: &'static str,
    /// What the [`ComponentFault::Undefined`] of a transfer to the chip while
    /// it is in reset names.
    pub(crate) in_reset: &'static str,
}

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
const HAEN: u8 = 1 << 3;
const ODR: u8 = 1 << 2;
const INTPOL: u8 = 1 << 1;

/// Pin 7 of a port.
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
    /// The pins of each port that are outputs only. Not a register.
    output_only: u8,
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
    output_only: 0,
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

    /// Put the registers back to their power-on values.
    fn reset(&mut self) {
        *self = Registers { output_only: self.output_only, ..POWER_ON };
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
    fn evaluate(&mut self, port: usize, levels: Levels) -> Result<(), ComponentFault> {
        let enabled = self.can_interrupt(port);
        if enabled & self.output_only != 0 {
            return Err(ComponentFault::Undefined {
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
            self.intcap_unknown[port] = levels.unclear | self.iodir[port] & self.output_only;
        }
        self.reference[port] = levels.bits;
        Ok(())
    }

    fn evaluate_ports(&mut self, levels: [Levels; 2]) -> Result<(), ComponentFault> {
        self.evaluate(0, levels[0])?;
        self.evaluate(1, levels[1])
    }

    /// Clear a port's interrupt, after a read of its GPIO or INTCAP, and
    /// look again: a condition that remains raises it again (section
    /// 3.6.4 and figure 3-9).
    fn clear(&mut self, port: usize, levels: Levels) -> Result<(), ComponentFault> {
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
#[derive(Clone, Copy)]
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

/// The chip as its bus sees it: registers behind an address, and the
/// pins they act on.
#[derive(Clone)]
pub(crate) struct Expander {
    cx: TaskCx,
    address_pins: [In; 3],
    reset: In,
    inputs: Inputs,
    outputs: Outputs,
    registers: State<Registers>,
    input_valid: Time,
    variant: &'static Variant,
}

impl Expander {
    /// Put the chip's registers and pins on the board, with a task that
    /// watches its inputs and RESET.
    pub(crate) fn add(
        sim: &mut Builder,
        pins: Pins,
        timing: Timing,
        variant: &'static Variant,
    ) -> Expander {
        let inputs = Inputs {
            gp: std::array::from_fn(|index| {
                In::new(sim, pins.gp[index]).named(variant.gp_names[index])
            }),
        };
        let (gpio, int) = (GPIO.of(sim), INT.of(sim));
        let outputs = Outputs {
            gp: pins.gp.map(|net| Out::delayed(sim, net, timing.output_valid, &gpio)),
            int: pins.int.map(|net| Out::delayed(sim, net, timing.interrupt, &int)),
        };
        let output_only = if variant.pin_7_output_only { PIN_7 } else { 0 };
        let registers = sim.state(Registers { output_only, ..POWER_ON });
        let reset = In::new(sim, pins.reset).named(variant.reset);
        let address_pins: [In; 3] = std::array::from_fn(|index| {
            In::new(sim, pins.address[index]).named(variant.address_names[index])
        });
        let watched = (registers.clone(), outputs.clone());
        sim.spawn_powered(move |cx| {
            let (registers, outputs) = watched.clone();
            watch(cx, inputs, reset, registers, outputs, timing, variant)
        });
        Expander {
            cx: sim.cx(),
            address_pins,
            reset,
            inputs,
            outputs,
            registers,
            input_valid: timing.input_valid,
            variant,
        }
    }

    /// The levels of A2, A1 and A0, as the low three bits of an address.
    ///
    /// Table 2-1: they "must be externally biased". One that floats is a
    /// finding.
    pub(crate) fn hardware_address(&self) -> u8 {
        let [a0, a1, a2] = self.address_pins.map(|pin| u8::from(pin.is_high()));
        a2 << 2 | a1 << 1 | a0
    }

    /// Whether IOCON.HAEN is set (register 3-5).
    pub(crate) fn hardware_addressing(&self) -> bool {
        self.registers.get(|r| r.iocon & HAEN != 0)
    }

    /// The fault of a transfer to the chip while RESET holds it in reset.
    pub(crate) fn check_reset(&self) -> Result<(), ComponentFault> {
        match self.reset.sample() {
            Some(false) => Err(ComponentFault::Undefined { what: self.variant.in_reset }),
            _ => Ok(()),
        }
    }

    /// The register the pointer is at, if anything has set it.
    pub(crate) fn pointer(&self) -> Option<u8> {
        self.registers.get(|r| r.pointer)
    }

    pub(crate) fn set_pointer(&mut self, pointer: Option<u8>) {
        self.registers.with(|r| r.pointer = pointer);
    }

    /// Where the pointer goes after an access to `register`.
    ///
    /// Section 3.2.1: with SEQOP set the pointer stays, or with BANK clear
    /// toggles between the registers of a pair. Otherwise it moves on, and
    /// rolls over to 00h after the last register.
    pub(crate) fn next(&self, register: u8) -> u8 {
        let iocon = self.registers.get(|r| r.iocon);
        let last = if iocon & BANK != 0 { 0x1A } else { 0x15 };
        match (iocon & SEQOP != 0, iocon & BANK != 0) {
            (true, true) => register,
            (true, false) => register ^ 1,
            (false, _) if register >= last => 0,
            (false, _) => register + 1,
        }
    }

    /// Write a register, at the last bit of the byte.
    pub(crate) fn write(&mut self, address: u8, value: u8) -> Result<(), ComponentFault> {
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

    /// Read a register, just before its first bit is sent.
    pub(crate) fn read(&mut self, address: u8) -> Result<Byte, ComponentFault> {
        let (byte, findings) = self.load(address)?;
        for finding in findings {
            self.cx.report(finding);
        }
        Ok(byte)
    }

    /// Read a register as [`Expander::read`] does, but return the
    /// findings of reading it rather than report them.
    pub(crate) fn load(&self, address: u8) -> Result<(Byte, Vec<Finding<()>>), ComponentFault> {
        let (register, port) = self.decode(address)?;
        if register == Register::Gpio {
            return Ok(self.gpio(port));
        }
        let byte = self.registers.get(|r| match register {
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
        });
        Ok((byte, Vec::new()))
    }

    /// What reading a register does once its last bit is sent.
    ///
    /// Section 3.6.4: "The interrupt condition is cleared after the LSb
    /// of the data is clocked out during a read command of GPIO or
    /// INTCAP."
    pub(crate) fn read_over(&mut self, address: u8) -> Result<(), ComponentFault> {
        let (register, port) = self.decode(address)?;
        if matches!(register, Register::Gpio | Register::Intcap) {
            let levels = self.inputs.ports(&self.registers);
            self.registers.with(|r| r.clear(port, levels[port]))?;
            self.apply();
        }
        Ok(())
    }

    /// The register at an address, or the fault of one with none.
    fn decode(&self, address: u8) -> Result<(Register, usize), ComponentFault> {
        self.registers
            .get(|r| r.decode(address))
            .ok_or(ComponentFault::Undefined { what: self.variant.no_register })
    }

    /// What GPIO reads for a port: the pins as they were TGPIV ago, with
    /// IPOL applied to the inputs (sections 3.5.2 and 3.5.10), and the
    /// findings of reading them.
    fn gpio(&self, port: usize) -> (Byte, Vec<Finding<()>>) {
        let now = self.cx.now();
        let at = if now > self.input_valid { now - self.input_valid } else { Time::ZERO };
        let (iodir, ipol, output_only) =
            self.registers.get(|r| (r.iodir[port], r.ipol[port], r.output_only));
        let mut byte = Byte { value: 0, unknown: 0 };
        let mut findings = Vec::new();
        for bit in 0..8 {
            let index = port * 8 + bit;
            if (iodir & output_only) >> bit & 1 != 0 {
                byte.unknown |= 1 << bit;
                continue;
            }
            let net = self.inputs.gp[index].net();
            let level = self.cx.nets(|nets| nets.level_at(net, at));
            findings.extend(Finding::unclear_input(level, net, now, self.variant.gp_names[index]));
            match level.bit() {
                Some(high) => byte.value |= u8::from(high) << bit,
                None => byte.unknown |= 1 << bit,
            }
        }
        byte.value ^= ipol & iodir & !byte.unknown;
        (byte, findings)
    }

    fn apply(&mut self) {
        self.outputs.apply(self.registers.get(Registers::drives), None);
    }

    /// Look at both ports for interrupts, after a register changed.
    fn evaluate(&mut self) -> Result<(), ComponentFault> {
        let levels = self.inputs.ports(&self.registers);
        self.registers.with(|r| r.evaluate_ports(levels))?;
        self.apply();
        Ok(())
    }
}

/// Watch the GP inputs for interrupts, and RESET.
async fn watch(
    cx: TaskCx,
    inputs: Inputs,
    reset: In,
    mut registers: State<Registers>,
    mut outputs: Outputs,
    timing: Timing,
    variant: &'static Variant,
) {
    let evaluate = |registers: &mut State<Registers>| {
        let levels = inputs.ports(registers);
        if let Err(fault) = registers.with(|r| r.evaluate_ports(levels)) {
            cx.fault(fault);
        }
    };
    // Power-on.
    registers.with(Registers::reset);
    evaluate(&mut registers);
    outputs.apply(registers.get(Registers::drives), Some(Time::ZERO));
    loop {
        first(inputs.gp.iter().chain([&reset]).map(|input| input.changed())).await;
        if reset.changed_at() == cx.now() {
            match reset.sample() {
                Some(false) => {
                    registers.with(Registers::reset);
                    outputs.apply(registers.get(Registers::drives), Some(timing.reset_release));
                    continue;
                }
                Some(true) => {
                    if let Some((began, Level::Low)) = reset.previous()
                        && cx.now() - began < timing.reset_pulse
                    {
                        cx.report(Finding::pulse_duration(
                            reset.net(),
                            cx.now(),
                            variant.reset_pulse,
                        ));
                    }
                }
                None => {}
            }
        }
        evaluate(&mut registers);
        outputs.apply(registers.get(Registers::drives), None);
    }
}
