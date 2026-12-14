//! A megaAVR device as its ATDF describes it, and which of our models take
//! which of its registers.
//!
//! [`Device::from_atdf`] works out the whole chip from the file: the
//! memories, the pins, and for each peripheral instance whose module has a
//! model, the registers and vectors that model takes. Every problem shows
//! here, so that building a chip from a [`Device`] cannot fail.
//!
//! A model claims registers by their names in the ATDF. Every register no
//! model claims stays a fault that names it, as does every address in the
//! I/O range with no register at all.

use std::collections::BTreeMap;
use std::fmt;

use microsim_atdf as atdf;

use crate::eeprom::Eeprom;
use crate::gpior::Gpior;
use crate::layout::Layout;
use crate::system::System;
use crate::{exint, timer0, usart};

/// The first data-space address after the CPU's registers r0 to r31.
const IO_START: u16 = 0x20;

/// The registers the CPU core handles itself, before the bus, at the
/// addresses the core has them (`cpu.rs`).
const CORE_REGISTERS: [(&str, &[u16]); 2] = [("SP", &[0x5D, 0x5E]), ("SREG", &[0x5F])];

/// A megaAVR device that a chip can be built from.
#[derive(Debug)]
pub struct Device {
    pub name: String,
    /// Flash size in 16-bit words.
    pub flash_words: u32,
    /// The first address of SRAM. Everything below is registers and I/O.
    pub ram_start: u16,
    /// The last address of SRAM.
    pub ram_end: u16,
    /// The name of each I/O register, by address from 0x20 up to SRAM.
    io_names: Vec<Option<String>>,
    pub(crate) ports: Vec<PlannedPort>,
    pub(crate) models: Vec<Planned>,
}

/// A pin, by its port and bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub port: char,
    pub bit: u8,
}

impl Pin {
    /// A pin from its name in the ATDF, such as `PD1`.
    fn from_pad(pad: &str) -> Option<Pin> {
        let mut chars = pad.chars();
        let (Some('P'), Some(port), Some(bit), None) =
            (chars.next(), chars.next(), chars.next(), chars.next())
        else {
            return None;
        };
        let bit = bit.to_digit(10).filter(|&bit| bit < 8)?;
        port.is_ascii_uppercase().then_some(Pin { port, bit: bit as u8 })
    }
}

/// An I/O port: PINx, with DDRx and PORTx after it.
#[derive(Debug)]
pub(crate) struct PlannedPort {
    pub name: String,
    pub letter: char,
    pub pinx: u16,
    /// Which bits have a pin.
    pub pins: u8,
}

/// A peripheral with a model, and the addresses it claims.
#[derive(Debug)]
pub(crate) struct Planned {
    pub name: String,
    pub addresses: Vec<u16>,
    pub model: Model,
}

#[derive(Debug)]
pub(crate) enum Model {
    Timer0 { layout: Layout, vectors: timer0::Vectors },
    Usart { layout: Layout, vectors: usart::Vectors, txd: Pin, rxd: Pin },
    System { layout: Layout },
    Gpior { layout: Layout },
    Exint { layout: Layout, vectors: exint::Vectors, int: [Pin; 2], pcint: Vec<(u32, Pin)> },
    Eeprom { layout: Layout, vector: u32, size: usize },
}

/// Why a chip cannot be built from an ATDF.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The file could not be read.
    Atdf(atdf::Error),
    /// The file describes something our models do not fit.
    Unsupported(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Atdf(error) => write!(f, "cannot read the ATDF: {error}"),
            Error::Unsupported(why) => write!(f, "cannot build the chip: {why}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<atdf::Error> for Error {
    fn from(error: atdf::Error) -> Self {
        Error::Atdf(error)
    }
}

#[cfg(test)]
mod tests;

fn unsupported<T>(why: impl Into<String>) -> Result<T, Error> {
    Err(Error::Unsupported(why.into()))
}

impl Device {
    /// Work out a chip from the text of its ATDF.
    ///
    /// A chip keeps a `&'static Device`, for the names in its faults. To
    /// build chips from a device read at run time, leak it once with
    /// `Box::leak`.
    pub fn from_atdf(xml: &str) -> Result<Device, Error> {
        let atdf = atdf::parse(xml)?;
        if atdf.architecture != "AVR8" {
            return unsupported(format!("{} is not an AVR8 but {}", atdf.name, atdf.architecture));
        }
        let mut planner = Planner::new(&atdf)?;
        for (module, plan) in MODELS {
            for instance in atdf.peripherals.iter().filter(|instance| instance.module == module) {
                plan(&mut planner, instance)?;
            }
        }
        planner.finish()
    }

    /// The name of the I/O register at a data-space address, if there is
    /// one. A register of two bytes is named by its bytes, as in the
    /// datasheet's register summary: `UBRR0L` and `UBRR0H`.
    pub fn io_name(&self, addr: u16) -> Option<&str> {
        let index = usize::from(addr.checked_sub(IO_START)?);
        self.io_names.get(index)?.as_deref()
    }
}

/// How a model takes an instance of its module.
type Plan = fn(&mut Planner, &atdf::Peripheral) -> Result<(), Error>;

/// The models, by the module they model. The ports come first: other
/// models take pins over.
const MODELS: [(&str, Plan); 6] = [
    ("PORT", plan_port),
    ("EXINT", plan_exint),
    ("EEPROM", plan_eeprom),
    ("TC8", plan_timer0),
    ("USART", plan_usart),
    ("CPU", plan_cpu),
];

fn plan_port(planner: &mut Planner, instance: &atdf::Peripheral) -> Result<(), Error> {
    let name = &instance.name;
    let Some(letter) = name.strip_prefix("PORT").and_then(single_char) else {
        return unsupported(format!("a port named {name}, not PORT and a letter"));
    };
    let names = ["PIN", "DDR", "PORT"].map(|register| format!("{register}{letter}"));
    let registers = planner.claim(instance, name, &names)?;
    let pinx = registers[0];
    if registers != [pinx, pinx + 1, pinx + 2] {
        return unsupported(format!("{name}'s registers are not PINx, DDRx and PORTx in a row"));
    }
    let mut pins = 0;
    for signal in instance.signals.iter().filter(|signal| signal.group == "P") {
        match Pin::from_pad(&signal.pad) {
            Some(pin) if pin.port == letter => pins |= 1 << pin.bit,
            _ => return unsupported(format!("{name} has a pin {}", signal.pad)),
        }
    }
    planner.ports.push(PlannedPort { name: name.clone(), letter, pinx, pins });
    Ok(())
}

/// INT0 and INT1, and the pin change interrupts in three groups of eight,
/// as on the ATmega48 to 328 family.
fn plan_exint(planner: &mut Planner, instance: &atdf::Peripheral) -> Result<(), Error> {
    let name = &instance.name;
    let (layout, addresses) = planner.layout(instance, name, &exint::REGISTERS)?;
    let [int0, int1, pcint0, pcint1, pcint2] =
        exint::Vectors::NAMES.map(|name| planner.vector(&[name]));
    let vectors = exint::Vectors { int: [int0?, int1?], pcint: [pcint0?, pcint1?, pcint2?] };
    let int = planner.signals(instance, "INT")?;
    let int = match int[..] {
        [(0, int0), (1, int1)] => [int0, int1],
        _ => return unsupported(format!("{name}'s INT signals are not INT0 and INT1")),
    };
    let pcint = planner.signals(instance, "PCINT")?;
    if let Some(&(index, _)) = pcint.iter().find(|&&(index, _)| index >= 24) {
        return unsupported(format!("{name} has PCINT{index}, past the three groups of eight"));
    }
    planner.add(name, addresses, Model::Exint { layout, vectors, int, pcint });
    Ok(())
}

/// The EEPROM, which the ATDF has as an address space of its own.
fn plan_eeprom(planner: &mut Planner, instance: &atdf::Peripheral) -> Result<(), Error> {
    let name = &instance.name;
    let size = match planner.atdf.address_space("eeprom") {
        Some(space) if space.start == 0 && space.size.is_power_of_two() && space.size <= 0x400 => {
            space.size as usize
        }
        Some(space) => {
            return unsupported(format!(
                "EEPROM of {:#x} bytes from {:#x}",
                space.size, space.start
            ));
        }
        None => return unsupported(format!("{name} but no address space eeprom")),
    };
    let (layout, addresses) = planner.layout(instance, name, &Eeprom::REGISTERS)?;
    let vector = planner.vector(&["EE_READY"])?;
    planner.add(name, addresses, Model::Eeprom { layout, vector, size });
    Ok(())
}

fn plan_timer0(planner: &mut Planner, instance: &atdf::Peripheral) -> Result<(), Error> {
    let (layout, addresses) = planner.layout(instance, &instance.name, &timer0::REGISTERS)?;
    let [compa, compb, ovf] = timer0::Vectors::NAMES.map(|name| planner.vector(&[name]));
    let vectors = timer0::Vectors { compa: compa?, compb: compb?, ovf: ovf? };
    planner.add(&instance.name, addresses, Model::Timer0 { layout, vectors });
    Ok(())
}

fn plan_usart(planner: &mut Planner, instance: &atdf::Peripheral) -> Result<(), Error> {
    let name = &instance.name;
    let (layout, addresses) = planner.layout(instance, name, &usart::REGISTERS)?;
    let [rx, udre, tx] = usart::Vectors::NAMES
        .map(|event| planner.vector(&[&format!("{name}_{event}"), &format!("USART_{event}")]));
    let vectors = usart::Vectors { rx: rx?, udre: udre?, tx: tx? };
    let [txd, rxd] = ["TXD", "RXD"].map(|group| planner.signal(instance, group));
    let model = Model::Usart { layout, vectors, txd: txd?, rxd: rxd? };
    planner.add(name, addresses, model);
    Ok(())
}

/// The CPU module has the core's own registers, and some that our
/// [`System`] and [`Gpior`] models have.
fn plan_cpu(planner: &mut Planner, instance: &atdf::Peripheral) -> Result<(), Error> {
    let (layout, _) = planner.layout(instance, "the CPU core", &CORE_REGISTERS)?;
    if layout != Layout::as_on_the_atmega328p() {
        return unsupported("SP and SREG are not where the CPU core has them");
    }
    let (layout, addresses) = planner.layout(instance, "SYSTEM", &System::REGISTERS)?;
    planner.add("SYSTEM", addresses, Model::System { layout });
    let (layout, addresses) = planner.layout(instance, "GPIOR", &Gpior::REGISTERS)?;
    planner.add("GPIOR", addresses, Model::Gpior { layout });
    Ok(())
}

fn bytes(count: u32) -> String {
    if count == 1 { "1 byte".to_owned() } else { format!("{count} bytes") }
}

fn single_char(text: &str) -> Option<char> {
    let mut chars = text.chars();
    chars.next().filter(|_| chars.next().is_none())
}

/// Where a register is.
struct Placed {
    address: u16,
    size: u32,
}

struct Planner<'a> {
    atdf: &'a atdf::Device,
    /// The registers of each instance in data memory.
    registers: BTreeMap<&'a str, BTreeMap<&'a str, Placed>>,
    /// Who has claimed each address.
    claimed: BTreeMap<u16, String>,
    flash_words: u32,
    ram_start: u16,
    ram_end: u16,
    io_names: Vec<Option<String>>,
    ports: Vec<PlannedPort>,
    models: Vec<Planned>,
}

impl<'a> Planner<'a> {
    /// Work out the memories and the registers.
    fn new(atdf: &'a atdf::Device) -> Result<Self, Error> {
        let name = &atdf.name;
        let space = |id| {
            atdf.address_space(id)
                .ok_or_else(|| Error::Unsupported(format!("{name} has no address space {id}")))
        };
        let prog = space("prog")?;
        let flash_words = prog.size / 2;
        if prog.start != 0 || !flash_words.is_power_of_two() {
            return unsupported(format!("flash of {:#x} bytes from {:#x}", prog.size, prog.start));
        }
        let data = space("data")?;
        let segment = |name| {
            data.segment(name)
                .ok_or_else(|| Error::Unsupported(format!("data memory has no {name}")))
        };
        let (io, ram) = (segment("MAPPED_IO")?, segment("IRAM")?);
        let ram_end = ram.start + ram.size - 1;
        if io.start != u32::from(IO_START) || io.start + io.size != ram.start || ram_end > 0xFFFF {
            return unsupported(format!(
                "I/O at {:#x}..{:#x} and SRAM at {:#x}..={ram_end:#x}, \
                 where the chip has I/O from 0x20 up to SRAM",
                io.start,
                io.start + io.size,
                ram.start,
            ));
        }
        let (ram_start, ram_end) = (ram.start as u16, ram_end as u16);

        let mut registers: BTreeMap<_, BTreeMap<_, _>> = BTreeMap::new();
        let mut io_names = vec![None; usize::from(ram_start - IO_START)];
        for placed in atdf.registers("data") {
            let register = placed.register;
            let address = u16::try_from(placed.address)
                .ok()
                .filter(|&address| address >= IO_START)
                .filter(|&address| u32::from(address) + register.size <= u32::from(ram_start));
            let Some(address) = address else {
                return unsupported(format!("{} is not in the I/O range", register.name));
            };
            let names = match register.size {
                1 => vec![register.name.clone()],
                2 => vec![format!("{}L", register.name), format!("{}H", register.name)],
                size => return unsupported(format!("{} has {}", register.name, bytes(size))),
            };
            for (byte, name) in (address..).zip(names) {
                let slot = &mut io_names[usize::from(byte - IO_START)];
                match slot {
                    Some(other) if *other != name => {
                        return unsupported(format!("{byte:#x} is both {other} and {name}"));
                    }
                    _ => *slot = Some(name),
                }
            }
            let size = register.size;
            registers
                .entry(&placed.peripheral.name[..])
                .or_default()
                .insert(&register.name[..], Placed { address, size });
        }
        Ok(Planner {
            atdf,
            registers,
            claimed: BTreeMap::new(),
            flash_words,
            ram_start,
            ram_end,
            io_names,
            ports: Vec::new(),
            models: Vec::new(),
        })
    }

    /// Claim registers of one byte of an instance for `by`, by name, and
    /// return their addresses.
    fn claim(
        &mut self,
        instance: &atdf::Peripheral,
        by: &str,
        names: &[String],
    ) -> Result<Vec<u16>, Error> {
        let mut addresses = Vec::new();
        for name in names {
            let placed = self.register(instance, name)?;
            if placed.size != 1 {
                let width = bytes(placed.size);
                return unsupported(format!("{name} of {} has {width}", instance.name));
            }
            addresses.push(placed.address);
        }
        for &address in &addresses {
            self.take(address, by)?;
        }
        Ok(addresses)
    }

    /// Claim the registers a model has, by name, and return where they are
    /// on this device and every address they cover.
    fn layout(
        &mut self,
        instance: &atdf::Peripheral,
        by: &str,
        registers: &[(&str, &[u16])],
    ) -> Result<(Layout, Vec<u16>), Error> {
        let mut pairs = Vec::new();
        for &(name, bytes) in registers {
            let placed = self.register(instance, name)?;
            if placed.size as usize != bytes.len() {
                return unsupported(format!(
                    "{name} of {}: {} in the ATDF, {} in our model",
                    instance.name,
                    self::bytes(placed.size),
                    self::bytes(bytes.len() as u32),
                ));
            }
            pairs.extend((placed.address..).zip(bytes.iter().copied()));
        }
        let addresses: Vec<u16> = pairs.iter().map(|&(address, _)| address).collect();
        for &address in &addresses {
            self.take(address, by)?;
        }
        Ok((Layout::new(pairs), addresses))
    }

    fn register(&self, instance: &atdf::Peripheral, name: &str) -> Result<&Placed, Error> {
        let registers = self.registers.get(&instance.name[..]);
        match registers.and_then(|registers| registers.get(name)) {
            Some(placed) => Ok(placed),
            None => unsupported(format!("{} has no register {name}", instance.name)),
        }
    }

    fn take(&mut self, address: u16, by: &str) -> Result<(), Error> {
        if let Some(other) = self.claimed.insert(address, by.to_owned()) {
            let name = self.io_names[usize::from(address - IO_START)].as_deref().unwrap_or("");
            return unsupported(format!("both {other} and {by} claim {name} at {address:#x}"));
        }
        Ok(())
    }

    /// The number of the first vector in `names` that the device has.
    fn vector(&self, names: &[&str]) -> Result<u32, Error> {
        match names.iter().find_map(|&name| self.atdf.interrupt(name)) {
            Some(interrupt) => Ok(interrupt.index),
            None => unsupported(format!("no interrupt named {}", names.join(" or "))),
        }
    }

    /// The pin of an instance's signal, which has to be on a port that has
    /// it.
    fn signal(&self, instance: &atdf::Peripheral, group: &str) -> Result<Pin, Error> {
        let name = &instance.name;
        let Some(signal) = instance.signals.iter().find(|signal| signal.group == group) else {
            return unsupported(format!("{name} has no signal {group}"));
        };
        match Pin::from_pad(&signal.pad).filter(|&pin| self.on_a_port(pin)) {
            Some(pin) => Ok(pin),
            None => unsupported(format!("{name}'s {group} is on {}, not a port pin", signal.pad)),
        }
    }

    /// The pins of every signal of an instance in a group, by index, which
    /// each signal has to have, in order of index.
    fn signals(&self, instance: &atdf::Peripheral, group: &str) -> Result<Vec<(u32, Pin)>, Error> {
        let name = &instance.name;
        let mut signals = Vec::new();
        for signal in instance.signals.iter().filter(|signal| signal.group == group) {
            let Some(index) = signal.index else {
                return unsupported(format!("{name}'s {group} on {} has no index", signal.pad));
            };
            let pin = Pin::from_pad(&signal.pad).filter(|&pin| self.on_a_port(pin));
            let Some(pin) = pin else {
                return unsupported(format!(
                    "{name}'s {group}{index} is on {}, not a port pin",
                    signal.pad
                ));
            };
            signals.push((index, pin));
        }
        signals.sort_by_key(|&(index, _)| index);
        if let Some(pair) = signals.windows(2).find(|pair| pair[0].0 == pair[1].0) {
            return unsupported(format!("{name} has {group}{} twice", pair[0].0));
        }
        Ok(signals)
    }

    fn on_a_port(&self, pin: Pin) -> bool {
        self.ports.iter().any(|port| port.letter == pin.port && port.pins & 1 << pin.bit != 0)
    }

    fn add(&mut self, name: &str, addresses: Vec<u16>, model: Model) {
        self.models.push(Planned { name: name.to_owned(), addresses, model });
    }

    fn finish(self) -> Result<Device, Error> {
        if !self.models.iter().any(|planned| matches!(planned.model, Model::System { .. })) {
            return unsupported("there are no system registers: SMCR, MCUCR and CLKPR");
        }
        Ok(Device {
            name: self.atdf.name.clone(),
            flash_words: self.flash_words,
            ram_start: self.ram_start,
            ram_end: self.ram_end,
            io_names: self.io_names,
            ports: self.ports,
            models: self.models,
        })
    }
}
