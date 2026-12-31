//! The GPIO ports: reference manual V1.9 sections 7.2 and 7.3.1.
//!
//! GPIOx_CFGLR has four bits for each pin, MODE and CNF: an input, analog,
//! floating or with the pull that GPIOx_OUTDR selects, or an output, push-pull
//! or open-drain, of GPIOx_OUTDR or of a peripheral. An output has no pull
//! (section 7.2.7). The three speeds of an output act alike.
//!
//! No peripheral drives a pin yet, so a pin with a "multiplexed function" is at
//! an unknown level.
// TODO: connect the peripherals, by AFIO_PCFR1's remap fields, once they have
// models.
//!
//! AFIO may give a pad to the debug interface or to the HSE, and the option
//! bytes may make PD7 the reset pin. The port does not drive such a pad, and
//! setting it up otherwise than it is after a reset is a fault. See
//! [`crate::afio`].
//!
//! Not modelled, and a fault: locking the configuration (GPIOx_LCKR), the
//! reserved input mode, reserved bits, and accesses other than words, as the
//! registers "must be operated as words" (section 7.3.1).
//!
//! Every port has eight pins here. Those without a pad are on nets inside the
//! chip.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::Gate;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Pin, PortInputs, Shared,
    Taken,
};

use crate::afio;
use crate::rcc::word_check;

const CFGLR: u32 = 0x00;
const INDR: u32 = 0x08;
const OUTDR: u32 = 0x0C;
const BSHR: u32 = 0x10;
const BCR: u32 = 0x14;
const LCKR: u32 = 0x18;

/// The pins of a port.
const PINS: usize = 8;

/// Every pin a floating input.
const CFGLR_RESET: u32 = 0x4444_4444;

/// The registers the model implements.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGLR", offset: CFGLR, reset: Some(CFGLR_RESET) },
    ModelledRegister { name: "INDR", offset: INDR, reset: None },
    ModelledRegister { name: "OUTDR", offset: OUTDR, reset: Some(0) },
    ModelledRegister { name: "BSHR", offset: BSHR, reset: Some(0) },
    ModelledRegister { name: "BCR", offset: BCR, reset: Some(0) },
    ModelledRegister { name: "LCKR", offset: LCKR, reset: Some(0) },
];

/// What a pin's MODE and CNF make of it: section 7.3.1.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Analog,
    Floating,
    Pulled,
    /// CNF 11 in input mode.
    Reserved,
    PushPull,
    OpenDrain,
    /// An output of a peripheral, push-pull or open-drain.
    Multiplexed,
}

/// The mode of pin `pin`.
fn mode(cfglr: u32, pin: usize) -> Mode {
    let field = field(cfglr, pin);
    match (field & 0b11, field >> 2) {
        (0, 0b00) => Mode::Analog,
        (0, 0b01) => Mode::Floating,
        (0, 0b10) => Mode::Pulled,
        (0, _) => Mode::Reserved,
        (_, 0b00) => Mode::PushPull,
        (_, 0b01) => Mode::OpenDrain,
        _ => Mode::Multiplexed,
    }
}

/// CNF and MODE of pin `pin`.
fn field(cfglr: u32, pin: usize) -> u32 {
    cfglr >> (4 * pin) & 0xF
}

/// The pins that `cfglr` has in one of `modes`, one bit each.
fn in_mode(cfglr: u32, modes: &[Mode]) -> u16 {
    let pins = (0..PINS).filter(|&pin| modes.contains(&mode(cfglr, pin)));
    pins.fold(0, |bits, pin| bits | 1 << pin)
}

/// A port's registers.
#[derive(Clone)]
struct Regs {
    base: u32,
    names: Names,
    /// The port's letter, such as `'A'`.
    letter: char,
    gate: Gate,
    cfglr: u32,
    outdr: u32,
}

/// A port's side of its pins.
#[derive(Clone)]
struct Pads {
    drivers: [DriverId; PINS],
    /// What each driver was last asked to do.
    driven: [Drive; PINS],
    /// The nets that are high while something else has some of the pads, and
    /// those pads, one bit each.
    taken: Vec<(NetId, u16)>,
}

/// Add a port, with a net per pin named like `PA1`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let letter = description.name.chars().last().expect("a port name ends in its letter");
    let pins: [Pin; 16] = std::array::from_fn(|pin| {
        let name = format!("P{letter}{pin}");
        let thresholds = chip.inputs.of_pad(&name);
        if !chip.pins.contains(&name) {
            let net = cx.sim.net_add(name);
            return cx.input(net, thresholds);
        }
        let net = cx.pin(&name);
        cx.builder.pad(name, net);
        cx.input(net, thresholds)
    });
    let drivers = std::array::from_fn(|pin| {
        cx.sim.driver_add(pins[pin].net, cx.pad_drivers.of(&format!("P{letter}{pin}")))
    });
    let mut reserved = [None; 16];
    let mut taken = Vec::new();
    for (signal, by, port, pads) in afio::TAKEN {
        if port == letter {
            taken.push((cx.signal(signal), pads.iter().fold(0, |bits, pad| bits | 1 << pad)));
            // The debug interface has its pad after a reset.
            if by == Taken::Debug {
                pads.iter().for_each(|&pad| reserved[pad] = Some(by));
            }
        }
    }
    let inputs = PortInputs {
        pins,
        pads: pins,
        loose: [None; 16],
        analog: 0,
        reserved,
        tamper: 0,
        timestamp: 0,
        rtc_output: 0,
        rtc_needs_input: 0,
        input_mode: in_mode(CFGLR_RESET, &[Mode::Floating]),
        alternate: 0,
        afr: [0; 2],
    };
    cx.shared.inputs.insert(letter, inputs);
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        letter,
        gate: cx.gate(&description.name),
        cfglr: CFGLR_RESET,
        outdr: 0,
    };
    let pads = Pads { drivers, driven: [Drive::HighZ; PINS], taken };
    let last = description.base + description.size - 1;
    // The paths through the port have no clock.
    let port = Async::new(regs, move |cx| behaviour(cx, pads.clone())).between_edges();
    cx.builder.peripheral(&description.name, description.base, last, port);
}

/// Drive the pins as the registers say, again after each write and whenever
/// something takes a pad or lets go of it.
async fn behaviour(cx: Cx<Regs>, mut pads: Pads) {
    loop {
        let (cfglr, outdr) = cx.regs(|regs| (regs.cfglr, regs.outdr));
        let taken = pads.taken.iter().filter(|&&(net, _)| cx.level(net) == Level::High);
        let taken = taken.fold(0, |all, (_, bits)| all | bits);
        for (pin, driven) in pads.driven.iter_mut().enumerate() {
            let drive = match taken >> pin & 1 {
                0 => drive_of(cfglr, outdr, pin),
                _ => Drive::HighZ,
            };
            if drive != *driven {
                *driven = drive;
                cx.pass_on(pads.drivers[pin], drive);
            }
        }
        let changes = pads.taken.iter().map(|&(net, _)| cx.changed(net));
        first(changes.chain([cx.written()]).collect::<Vec<_>>()).await;
    }
}

/// What the port drives pin `pin` with.
fn drive_of(cfglr: u32, outdr: u32, pin: usize) -> Drive {
    let high = outdr >> pin & 1 != 0;
    match (mode(cfglr, pin), high) {
        // Section 7.3.1.3: "1: Pull-up input; 0: Pull-down input."
        (Mode::Pulled, true) => Drive::PullUp,
        (Mode::Pulled, false) => Drive::PullDown,
        (Mode::PushPull, true) => Drive::High,
        (Mode::PushPull | Mode::OpenDrain, false) => Drive::Low,
        (Mode::Multiplexed, _) => Drive::Unknown,
        (Mode::Analog | Mode::Floating | Mode::Reserved | Mode::OpenDrain, _) => Drive::HighZ,
    }
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The fault of setting up a pad that something else has.
fn taken_fault(taken: Taken) -> &'static str {
    match taken {
        Taken::Nrst => "a GPIO pin that the option bytes make the NRST pin (USER RST_MODE)",
        Taken::Debug => "a GPIO pin that is the debug interface's SWIO (AFIO_PCFR1 SWCFG)",
        Taken::Hse => "a GPIO pin that is the HSE's (AFIO_PCFR1 PA1PA2_RM)",
        other => other.gpio(),
    }
}

impl Regs {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("a GPIO port with its clock disabled in RCC");
        }
        word_check(size)
    }

    fn inputs<'a>(&self, cx: &'a BusCx) -> &'a PortInputs {
        let inputs = cx.shared::<Shared>().inputs.get(&self.letter);
        inputs.expect("the port is in the shared state")
    }

    /// The input data register. Pins in analog mode read as 0 (section 7.2.9).
    ///
    /// A floating pin reads as 0 too, but on hardware it would be noise: if
    /// something on the board is connected to it, that is a finding. A pin at a
    /// level nobody knows, or at a voltage between VIL and VIH, reads as 0 and
    /// is always a finding.
    fn indr(&self, cx: &mut BusCx) -> u32 {
        const BY: &str = "a GPIO input data register";
        let time = cx.time();
        let pins = self.inputs(cx).pins;
        let mut value = 0;
        for pin in (0..PINS).filter(|&pin| mode(self.cfglr, pin) != Mode::Analog) {
            let Pin { net, input } = pins[pin];
            match cx.nets.reading_at(input, time) {
                Level::High => value |= 1 << pin,
                Level::Floating if cx.nets.component_count(net) > 1 => {
                    cx.report(Finding::floating_input(net, time, BY));
                }
                Level::Unknown | Level::Conflict => {
                    cx.report(Finding::unknown_input(net, time, BY));
                }
                _ => {}
            }
        }
        value
    }

    /// Take a new GPIOx_CFGLR.
    fn cfglr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if in_mode(value, &[Mode::Reserved]) != 0 {
            return refused("the reserved input mode, CNF 11, in GPIO CFGLR");
        }
        let reserved = self.inputs(cx).reserved;
        let changed = |&pin: &usize| field(value, pin) != field(self.cfglr, pin);
        if let Some(taken) = (0..PINS).filter(changed).find_map(|pin| reserved[pin]) {
            return refused(taken_fault(taken));
        }
        self.cfglr = value;
        self.modes_publish(cx);
        Ok(())
    }

    /// Tell the others which mode the pins are in.
    fn modes_publish(&self, cx: &mut BusCx) {
        let inputs = cx.shared_mut::<Shared>().inputs.get_mut(&self.letter);
        let inputs = inputs.expect("the port is in the shared state");
        inputs.analog = in_mode(self.cfglr, &[Mode::Analog]);
        inputs.input_mode = in_mode(self.cfglr, &[Mode::Floating, Mode::Pulled]);
        inputs.alternate = in_mode(self.cfglr, &[Mode::Multiplexed]);
    }

    /// Change the output data register to `outdr`.
    fn outdr_set(&mut self, outdr: u32) -> Result<(), PeripheralFault> {
        if outdr > 0xFF {
            return refused("setting a reserved bit in GPIO OUTDR");
        }
        self.outdr = outdr;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        Ok(match addr - self.base {
            CFGLR => self.cfglr,
            INDR => self.indr(cx),
            OUTDR => self.outdr,
            BSHR | BCR | LCKR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        match addr - self.base {
            CFGLR => self.cfglr_write(value, cx),
            // Read-only.
            INDR => Ok(()),
            OUTDR => self.outdr_set(value),
            BSHR if value & 0xFF00_FF00 != 0 => refused("setting a reserved bit in GPIO BSHR"),
            // Section 7.3.1.4: "If both BR and BS bits are set, the BS bit
            // takes effect."
            BSHR => self.outdr_set(self.outdr & !(value >> 16) | value & 0xFF),
            BCR if value > 0xFF => refused("setting a reserved bit in GPIO BCR"),
            BCR => self.outdr_set(self.outdr & !value),
            LCKR => refused("locking the GPIO configuration (LCKR)"),
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        self.modes_publish(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
