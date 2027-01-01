//! What a tinyAVR 0-, 1- or 2-series chip is built from: one part of a chip, as
//! its description files give it, checked against what the models implement.

use microsim_core::chip::SupplyPin;
use microsim_core::sim::net::Thresholds;
use microsim_desc::{Chip, Core, Fuse, Interrupt, Outputs, Parameter, Part, Register};

use super::{
    ac, adc, adc12, bod, ccl, clkctrl, cpuint, crcscan, dac, evsys, identity, nvmctrl, port,
    rstctrl, rtc, slpctrl, spi, storage, tca, tcb, tcd, twi, usart, vref, wdt,
};
use crate::error::Error;

/// The instruction set of the chips that this describes, as a description
/// names it.
pub const INSTRUCTION_SET: &str = "AVRxt";

/// Which peripherals a chip has, where those of one kind differ in what their
/// registers mean.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Series {
    /// The tinyAVR 0- and 1-series.
    ZeroAndOne,
    /// The tinyAVR 2-series.
    Two,
}

impl Series {
    /// That of `chip`, by the registers of its event system.
    fn of(chip: &Chip) -> Series {
        let mut peripherals = chip.peripherals.iter().filter(|other| other.kind == "evsys");
        let has = peripherals.any(|evsys| evsys.registers.iter().any(|r| r.name == "CHANNEL0"));
        if has { Series::Two } else { Series::ZeroAndOne }
    }
}

/// A part, such as the ATtiny1614-SSN: what a model of it is built from.
#[derive(Clone, Debug)]
pub struct Description {
    /// The part, such as `"ATtiny1614-SSN"`.
    pub name: String,
    /// The chip's name, such as `"ATtiny1614"`.
    pub(crate) chip: String,
    pub(crate) series: Series,
    /// The signature bytes, which are the device ID in SIGROW.
    pub(crate) signature: [u8; 3],
    /// The words that a vector takes in the vector table.
    pub(crate) vector_words: u32,
    /// The bytes in a page of flash.
    pub(crate) page: u16,
    pub(crate) memories: Memories,
    /// In the order of the description's.
    pub(crate) peripherals: Vec<PeripheralDescription>,
    /// The pads that the part's package bonds to pins.
    pub(crate) pads: Vec<PadDescription>,
    /// The fuse bytes, in the order of their addresses.
    pub(crate) fuses: Vec<Fuse>,
    /// The lock byte.
    pub(crate) lock: Fuse,
    /// The silicon revisions, by name, with what SYSCFG.REVID reads, the
    /// oldest first.
    pub(crate) revisions: Vec<(String, u8)>,
    /// The parameters of the chip's datasheet that are checked.
    pub(crate) parameters: Vec<Parameter>,
    /// What the pads drive through.
    pub(crate) outputs: Outputs,
    /// The supply pins of the part's package.
    pub(crate) supplies: Vec<SupplyPin>,
    /// The input thresholds of the pads, by supply.
    pub(crate) thresholds: Vec<(f64, Thresholds)>,
    /// Those of PA0 as the RESET pin.
    pub(crate) reset_thresholds: Vec<(f64, Thresholds)>,
}

/// Where a memory is in the data space, and its size in bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Memory {
    pub start: u16,
    pub size: u16,
}

impl Memory {
    /// The offset of `addr` in it, if it is there.
    pub fn offset(self, addr: u16) -> Option<usize> {
        let offset = addr.checked_sub(self.start)?;
        (offset < self.size).then_some(offset.into())
    }
}

/// The memories of a part, by their names in its description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Memories {
    pub flash: Memory,
    pub sram: Memory,
    pub eeprom: Memory,
    pub user_row: Memory,
    pub fuses: Memory,
}

/// A pad of a port that the part's package bonds to a pin.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PadDescription {
    /// Such as `"PA3"`.
    pub name: String,
    /// The port, such as `"PORTA"`.
    pub port: String,
    pub bit: u8,
    /// The signals of peripherals that it can have, such as `"USART0.TXD"`,
    /// and whether it is the alternative pad for it that PORTMUX selects.
    pub functions: Vec<(String, bool)>,
}

/// One peripheral of a part.
#[derive(Clone, Debug)]
pub struct PeripheralDescription {
    /// Such as `"TCB0"`.
    pub name: String,
    /// The name of its kind file, such as `"tcb"`.
    pub kind: String,
    /// That of its chip.
    pub series: Series,
    pub base: u16,
    pub interrupts: Vec<Interrupt>,
    /// In the order of their addresses.
    pub registers: Vec<Register>,
}

impl PeripheralDescription {
    /// The register named `name`, such as `"CTRLA"`.
    pub fn register(&self, name: &str) -> Option<&Register> {
        self.registers.iter().find(|register| register.name == name)
    }

    /// The vector number of its interrupt named `name`, or why it is wrong
    /// without.
    pub fn interrupt(&self, name: &str) -> Result<u32, String> {
        let mut interrupts = self.interrupts.iter();
        let found = interrupts.find(|interrupt| interrupt.name == name);
        found
            .map(|interrupt| interrupt.number)
            .ok_or_else(|| format!("{} needs an interrupt {name}", self.name))
    }

    /// Its addresses as ranges, the first and the last of each, without those
    /// of the registers that its model has and this chip has not.
    pub fn addresses(&self) -> Vec<(u32, u32)> {
        let registers = model(&self.kind, self.series).unwrap_or_default().iter();
        let missing = registers.filter(|modelled| self.register(modelled.name).is_none());
        let mut missing: Vec<_> =
            missing.map(|modelled| u32::from(self.base) + modelled.offset).collect();
        missing.sort_unstable();
        let mut ranges = Vec::new();
        let mut first = self.base.into();
        for addr in missing.into_iter().filter(|&addr| addr <= self.last()) {
            if first < addr {
                ranges.push((first, addr - 1));
            }
            first = addr + 1;
        }
        if first <= self.last() {
            ranges.push((first, self.last()));
        }
        ranges
    }

    /// The address of its last register's last byte.
    pub fn last(&self) -> u32 {
        let ends = self.registers.iter().map(|register| register.address + register.size / 8 - 1);
        ends.max().unwrap_or_else(|| self.base.into())
    }
}

fn error<T>(why: impl Into<String>) -> Result<T, Error> {
    Err(Error::Unsupported(why.into()))
}

/// A register that a model implements, which a peripheral's description has
/// to give at the same offset.
#[derive(Clone, Copy, Debug)]
pub struct ModelledRegister {
    pub name: &'static str,
    pub offset: u32,
    /// Its value after reset, which has to agree with the bits the
    /// description defines. None where it depends on the chip or its fuses.
    pub reset: Option<u8>,
}

/// The registers that the model of the kind `kind` implements on a chip of
/// `series`, if it has one.
///
/// The CPU's registers are the core's.
pub fn model(kind: &str, series: Series) -> Option<&'static [ModelledRegister]> {
    if series == Series::Two {
        match kind {
            "adc" => return Some(adc12::REGISTERS),
            "ccl" => return Some(ccl::FOUR_LUTS),
            "evsys" => return Some(evsys::ROUTED),
            "portmux" => return Some(storage::ROUTES),
            _ => {}
        }
    }
    Some(match kind {
        "ac" => ac::REGISTERS,
        "adc" => adc::REGISTERS,
        "bod" => bod::REGISTERS,
        "clkctrl" => clkctrl::REGISTERS,
        "cpu" => super::cpu::REGISTERS,
        "cpuint" => cpuint::REGISTERS,
        "crcscan" => crcscan::REGISTERS,
        "dac" => dac::REGISTERS,
        "ccl" => ccl::REGISTERS,
        "evsys" => evsys::REGISTERS,
        "gpio" => storage::GPIOR,
        "nvmctrl" => nvmctrl::REGISTERS,
        "port" => port::REGISTERS,
        "portmux" => storage::PORTMUX,
        "rstctrl" => rstctrl::REGISTERS,
        "rtc" => rtc::REGISTERS,
        "sigrow" => identity::SIGROW,
        "slpctrl" => slpctrl::REGISTERS,
        "spi" => spi::REGISTERS,
        "syscfg" => identity::SYSCFG,
        "tca" => tca::REGISTERS,
        "tcb" => tcb::REGISTERS,
        "tcd" => tcd::REGISTERS,
        "twi" => twi::REGISTERS,
        "usart" => usart::REGISTERS,
        "vport" => port::VPORT_REGISTERS,
        "vref" => vref::REGISTERS,
        "wdt" => wdt::REGISTERS,
        _ => return None,
    })
}

/// The registers of the model of the kind `kind` that only some chips have, of
/// one byte each.
fn only_some_have(kind: &str) -> &'static [&'static str] {
    match kind {
        "ac" => &["DACREF"],
        "clkctrl" => &["XOSC32KCTRLA"],
        "evsys" => &["ASYNCCH2", "ASYNCCH3", "SYNCCH1", "ASYNCUSER11", "ASYNCUSER12"],
        "port" => &["PORTCTRL"],
        "rtc" => &["CALIB"],
        "sigrow" => &[
            "OSCCAL16M0",
            "OSCCAL16M1",
            "OSCCAL20M0",
            "OSCCAL20M1",
            "OSC16ERR3V",
            "OSC16ERR5V",
            "OSC20ERR3V",
            "OSC20ERR5V",
        ],
        "usart" => &["CTRLD"],
        "vref" => &["CTRLC", "CTRLD"],
        _ => &[],
    }
}

impl Description {
    /// The description of `part`, one of `chip`'s.
    ///
    /// Everything a model uses has to be checked: the core, the part, the
    /// memories, the fuses, the pads, and each peripheral whose kind has a
    /// model, with its registers. A peripheral without a model faults when it
    /// is touched, and may be unchecked.
    pub fn new(chip: &Chip, part: &str) -> Result<Description, Error> {
        let name = &chip.name;
        let core = match &chip.core {
            Core::Avr(core) if core.instruction_set != INSTRUCTION_SET => {
                return error(format!("{name} does not have an AVRxt core"));
            }
            Core::Avr(core) if core.checked => core,
            Core::Avr(_) => return error(format!("{name}'s core is not checked")),
            _ => return error(format!("{name} does not have an AVR core")),
        };
        let Ok(signature) = core.signature[..].try_into() else {
            return error(format!("{name}'s signature is not three bytes"));
        };
        let page = core.page_words.and_then(|words| u16::try_from(words * 2).ok());
        let Some(page) = page.filter(|page| page.is_power_of_two()) else {
            return error(format!("{name} needs the size of a page of flash"));
        };
        let Some(part) = chip.part(part) else {
            return error(format!("{name} has no part {part}"));
        };
        if !part.checked {
            return error(format!("part {} is not checked", part.name));
        }
        let (fuses, locks) = (chip.fuses_of(part), chip.locks_of(part));
        if let Some(fuse) = fuses.iter().chain(&locks).find(|f| !f.checked || f.size != 8) {
            return error(format!("the fuse {} is not checked, or no byte", fuse.name));
        }
        let [lock] = &locks[..] else {
            return error(format!("{name} has to have one lock byte"));
        };
        let memories = Memories::of(chip, part)?;
        let revision = |revision: &microsim_desc::Revision| {
            let number = u8::try_from(revision.number).ok()?;
            Some((revision.name.clone(), number))
        };
        let revisions = chip.revisions.iter().map(revision).collect::<Option<Vec<_>>>();
        let Some(revisions) = revisions.filter(|revisions| !revisions.is_empty()) else {
            return error(format!("{name} needs silicon revisions, numbered as REVID reads"));
        };
        let reset_thresholds = match chip.signal_thresholds.get("RESET") {
            Some(given) => thresholds(name, "RESET", given)?,
            None => return error(format!("{name} gives no input thresholds for RESET")),
        };
        let description = Description {
            name: part.name.clone(),
            chip: name.clone(),
            series: Series::of(chip),
            signature,
            vector_words: core.vector_words,
            page,
            memories,
            peripherals: peripherals(chip)?,
            pads: pads(chip, &part.package)?,
            fuses,
            lock: lock.clone(),
            revisions,
            parameters: chip.checked_parameters_of(part),
            outputs: chip.checked_outputs_of(part).or_else(error)?,
            supplies: chip.supply_pins_of(part),
            thresholds: thresholds(name, "pads", &chip.thresholds)?,
            reset_thresholds,
        };
        description.check_overlaps()?;
        Ok(description)
    }

    /// The checked parameter `symbol`.
    pub(crate) fn parameter(&self, symbol: &str) -> Result<&Parameter, String> {
        let found = self.parameters.iter().find(|parameter| parameter.symbol == symbol);
        found.ok_or_else(|| format!("its description needs a checked parameter {symbol}"))
    }

    /// The peripheral of the kind `kind`, the first if there are several.
    pub(crate) fn peripheral(&self, kind: &str) -> Option<&PeripheralDescription> {
        self.peripherals.iter().find(|peripheral| peripheral.kind == kind)
    }

    /// Whether it has the 32.768 kHz crystal oscillator, which the chips of the
    /// 0-series do not have.
    pub(crate) fn has_crystal(&self) -> bool {
        self.peripheral("clkctrl").is_some_and(|clkctrl| clkctrl.register("XOSC32KCTRLA").is_some())
    }

    /// Whether the comparator has its low-power mode, and so the parameters of
    /// it.
    pub(crate) fn has_low_power_comparator(&self) -> bool {
        self.parameters.iter().any(|parameter| parameter.symbol == "tPD(AC,LP)")
    }

    /// Where the registers of its ports are.
    pub(crate) fn port_bases(&self) -> Vec<u16> {
        let ports = self.peripherals.iter().filter(|peripheral| peripheral.kind == "port");
        ports.map(|port| port.base).collect()
    }

    /// The interrupt request lines that wake the chip from the sleep mode its
    /// description names `mode`, one bit each. DS40002204A table 11-1.
    pub(crate) fn wake_lines(&self, mode: &str) -> u64 {
        let interrupts = self.peripherals.iter().flat_map(|peripheral| &peripheral.interrupts);
        let waking = interrupts.filter(|interrupt| interrupt.wakeup.iter().any(|m| m == mode));
        waking.fold(0, |lines, interrupt| lines | 1 << interrupt.number)
    }

    /// Check that no two memories or peripherals share an address.
    fn check_overlaps(&self) -> Result<(), Error> {
        let Memories { flash, sram, eeprom, user_row, fuses } = self.memories;
        let memories = [
            ("flash", flash),
            ("sram", sram),
            ("eeprom", eeprom),
            ("user_row", user_row),
            ("fuses", fuses),
        ];
        let memories = memories.iter().map(|&(name, memory)| {
            let start = u32::from(memory.start);
            (start, start + u32::from(memory.size) - 1, name)
        });
        let peripherals = self
            .peripherals
            .iter()
            .map(|peripheral| (peripheral.base.into(), peripheral.last(), &peripheral.name[..]));
        let mut blocks: Vec<_> = memories.chain(peripherals).collect();
        blocks.sort_unstable();
        for pair in blocks.windows(2) {
            let [(_, last, before), (first, _, after)] = pair else { unreachable!() };
            if first <= last {
                return error(format!("{before} and {after} overlap"));
            }
        }
        Ok(())
    }
}

/// The input thresholds `given` for `what` of the chip `chip`, which must all
/// be checked.
fn thresholds(
    chip: &str,
    what: &str,
    given: &[microsim_desc::Thresholds],
) -> Result<Vec<(f64, Thresholds)>, Error> {
    if given.is_empty() {
        return error(format!("{chip} gives no input thresholds for its {what}"));
    }
    if let Some(given) = given.iter().find(|given| !given.checked) {
        return error(format!("{chip}'s {what} thresholds from {} V are not checked", given.vcc));
    }
    Ok(given.iter().map(microsim_desc::Thresholds::by_supply).collect())
}

impl Memories {
    /// The memories of `part`, one of `chip`'s, each of them checked.
    fn of(chip: &Chip, part: &Part) -> Result<Memories, Error> {
        let find = |name: &str| {
            let Some(memory) = chip.memories.iter().find(|memory| memory.name == name) else {
                return error(format!("{} has no memory {name}", chip.name));
            };
            if !memory.checked {
                return error(format!("memory {name} is not checked"));
            }
            let size = part.memory.get(name).copied().or(memory.size).unwrap_or(0);
            match (u16::try_from(memory.start), u16::try_from(size)) {
                (Ok(start), Ok(size)) if size > 0 && start.checked_add(size - 1).is_some() => {
                    Ok(Memory { start, size })
                }
                _ => error(format!("memory {name} is not in the data space")),
            }
        };
        let memories = Memories {
            flash: find("flash")?,
            sram: find("sram")?,
            eeprom: find("eeprom")?,
            user_row: find("user_row")?,
            fuses: find("fuses")?,
        };
        if !memories.flash.size.is_power_of_two() {
            return error("the flash's size is no power of two");
        }
        Ok(memories)
    }
}

/// The peripherals of `chip`, those with a model checked against it.
fn peripherals(chip: &Chip) -> Result<Vec<PeripheralDescription>, Error> {
    let mut peripherals = Vec::new();
    let series = Series::of(chip);
    for peripheral in &chip.peripherals {
        let name = &peripheral.name;
        let Some(base) = peripheral.base.and_then(|base| u16::try_from(base).ok()) else {
            return error(format!("{name} has no base address in the data space"));
        };
        let description = PeripheralDescription {
            name: name.clone(),
            kind: peripheral.kind.clone(),
            series,
            base,
            interrupts: peripheral.interrupts.clone(),
            registers: peripheral.registers.clone(),
        };
        if let Some(registers) = model(&peripheral.kind, series) {
            if !peripheral.checked {
                return error(format!("{name}, which has a model, is not checked"));
            }
            if let Some(register) = peripheral.registers.iter().find(|r| !r.checked) {
                return error(format!(
                    "{name}.{}, which has a model, is not checked",
                    register.name
                ));
            }
            check(&description, registers)?;
        }
        peripherals.push(description);
    }
    Ok(peripherals)
}

/// Check that `description` gives each of a model's `registers` at the same
/// offset, and with a reset value that agrees with the model's, but for those
/// that only some chips have, and that it has no others.
fn check(description: &PeripheralDescription, registers: &[ModelledRegister]) -> Result<(), Error> {
    let peripheral = &description.name;
    for modelled in registers {
        let name = modelled.name;
        let Some(register) = description.register(name) else {
            if only_some_have(&description.kind).contains(&name) {
                continue;
            }
            return error(format!("{peripheral} has no {name}, which its model implements"));
        };
        let offset = register.address - u32::from(description.base);
        if offset != modelled.offset {
            return error(format!(
                "{peripheral}.{name} is at offset {offset:#x}, but its model has it at {:#x}",
                modelled.offset
            ));
        }
        let reset = register.reset;
        if let Some(value) = modelled.reset
            && (u32::from(value) ^ reset.value) & reset.defined != 0
        {
            return error(format!(
                "{peripheral}.{name} resets to {:#04x}, but its model to {value:#04x}",
                reset.value
            ));
        }
    }
    let known = |register: &&Register| registers.iter().any(|m| m.name == register.name);
    if let Some(register) = description.registers.iter().find(|register| !known(register)) {
        return error(format!("{peripheral}'s model has no {}", register.name));
    }
    Ok(())
}

/// The pads that `package` bonds to pins, each of which has to be a checked
/// bit of a port.
fn pads(chip: &Chip, package: &str) -> Result<Vec<PadDescription>, Error> {
    let Some(package) = chip.packages.iter().find(|candidate| candidate.name == package) else {
        return error(format!("{} has no package {package}", chip.name));
    };
    if !package.checked {
        return error(format!("package {} is not checked", package.name));
    }
    let mut pads = Vec::new();
    for (pin, names) in &package.pins {
        let [name] = &names[..] else {
            return error(format!("pin {pin} of {} has several pads", package.name));
        };
        let Some(pad) = chip.pad(name).filter(|pad| pad.checked) else {
            return error(format!("pad {name} is not described, or not checked"));
        };
        let Some((port, bit)) = pad.port.as_ref().and_then(|port| {
            let bit = u8::try_from(port.bit).ok().filter(|&bit| bit < 8)?;
            Some((port.peripheral.clone(), bit))
        }) else {
            return error(format!("pad {name} is no bit of a port"));
        };
        let functions = pad.functions.iter().filter_map(|function| {
            let is_other = function.af.is_some();
            match &function.peripheral {
                Some(peripheral) => Some((format!("{peripheral}.{}", function.signal), is_other)),
                // Which pad has it, a fuse says.
                None if is_other && function.signal == "RESET" => Some(("RESET".into(), true)),
                None => None,
            }
        });
        let functions = functions.collect();
        pads.push(PadDescription { name: name.clone(), port, bit, functions });
    }
    Ok(pads)
}
