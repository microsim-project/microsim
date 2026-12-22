//! What an STM8 chip is built from: one part of a chip, as its description
//! files give it, checked against what the models implement.

use std::collections::BTreeMap;
use std::fmt;

use microsim_core::chip::SupplyPin;
use microsim_core::sim::Time;
use microsim_core::sim::net::Thresholds;
use microsim_core::units::Frequency;
use microsim_desc::{Chip, Core, Fuse, Interrupt, Limits, Outputs, Parameter, Part, Register};

use crate::gate::Gate;
use crate::{
    adc, awu, beep, cfg, clk, exti, flash, gpio, i2c, itc, iwdg, rst, spi, tim2, tim4, uart, wwdg,
};

/// Where the vector table starts, with reset's vector: the start of flash.
/// PM0044 rev 3, section 4.1.
pub const VECTORS: u32 = 0x8000;

/// A part, such as the STM8S103F3P: what a model of it is built from.
#[derive(Clone, Debug)]
pub struct Description {
    /// The part, such as `"STM8S103F3P"`.
    pub name: String,
    /// SP after reset, the top of RAM.
    pub sp_reset: u16,
    pub memories: Vec<MemoryDescription>,
    /// In the order of the description's.
    pub peripherals: Vec<PeripheralDescription>,
    /// The pads of ports that the part's package bonds to pins.
    pub pads: Vec<PadDescription>,
    /// The pad that carries NRST, such as `"NRST"`, if the package bonds
    /// it to a pin.
    pub nrst: Option<String>,
    /// The option bytes, in the memory `option`. Its other bytes are
    /// reserved.
    pub options: Vec<OptionByte>,
    /// tTEMP, the reset release delay after power-on, as the chip's
    /// parameter of that name gives it: see [`crate::reset`].
    pub t_temp: Limits<Time>,
    /// tINFP(NRST), the shortest pulse on NRST that is not filtered, the
    /// chip's parameter of that name.
    pub t_infp: Limits<Time>,
    /// tOP(NRST), how long the chip drives NRST low for an internal reset, the
    /// chip's parameter of that name.
    pub t_op: Limits<Time>,
    /// fHSI, the chip's parameter of that name: see [`crate::hsi`].
    pub hsi_frequency: Limits<Frequency>,
    /// tsu(HSI), the HSI's start-up time, the chip's parameter of that name.
    pub hsi_start_up: Limits<Time>,
    /// fLSI, the chip's parameter of that name: see [`crate::lsi`].
    pub lsi_frequency: Limits<Frequency>,
    /// tsu(LSI), the LSI's start-up time, the chip's parameter of that name.
    pub lsi_start_up: Limits<Time>,
    /// The chip's name, such as `"STM8S103"`.
    pub chip: String,
    /// The parameters of the chip's datasheet that are checked.
    pub parameters: Vec<Parameter>,
    /// What the pads drive through.
    pub outputs: Outputs,
    /// The supply pins of the part's package.
    pub supplies: Vec<SupplyPin>,
    /// The input thresholds of the pads, NRST's among them, by supply, as
    /// [`Nets::add_input`](microsim_core::sim::net::Nets::add_input) takes
    /// them: see [`gpio::input`].
    pub thresholds: Vec<(f64, Thresholds)>,
}

/// An option byte: a setting the chip loads at reset, which a programmer
/// or the program writes. RM0016 rev 14 section 4.4.6.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OptionByte {
    /// Such as `"OPT1"`, or `"NOPT1"` for its complement.
    pub name: String,
    pub addr: u32,
    /// Its value as the chip is shipped.
    pub shipped: u8,
    /// Sets of its bits that the datasheet forbids setting together.
    pub forbidden: Vec<u8>,
    /// Its fields, by name, each with the bits it takes. The other bits
    /// are reserved.
    pub fields: Vec<(String, u8)>,
}

impl OptionByte {
    /// The bits that its fields take, which the datasheet does not reserve.
    pub fn defined(&self) -> u8 {
        self.fields.iter().fold(0, |defined, &(_, mask)| defined | mask)
    }
}

/// A bit of an option byte, which a model reads at reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OptionBit {
    /// The option byte's address.
    pub addr: u32,
    pub mask: u8,
}

/// A pad of a port that the part's package bonds to a pin.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PadDescription {
    /// Such as `"PD5"`.
    pub name: String,
    /// The port, such as `"PD"`.
    pub port: String,
    pub bit: u32,
    /// The pad can only pull its pin low: it has no P-buffer and no
    /// pull-up.
    pub open_drain: bool,
    /// What it carries with the option bytes as shipped, such as
    /// `"SWIM.SWIM"`.
    pub functions: Vec<String>,
    /// What an AFR bit of OPT2 moves here, by the bit: see
    /// [`crate::remap`].
    pub remapped: BTreeMap<u8, String>,
}

/// A memory of a part, with its size for the part.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MemoryDescription {
    /// Such as `"flash"`.
    pub name: String,
    pub kind: MemoryKind,
    pub start: u32,
    pub size: u32,
}

/// What a memory is, by its name in the description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MemoryKind {
    /// `ram`.
    Ram,
    /// `flash`, the program memory.
    Flash,
    /// `eeprom`, the data EEPROM.
    Eeprom,
    /// `option`, the option bytes.
    Option,
    /// `uid`, the unique ID, which production programs: see
    /// [`Config::unique_id`](crate::chip::Config::unique_id).
    UniqueId,
    /// A memory whose contents are not modelled, such as `uid`, the
    /// unique ID: touching it faults with this.
    Unmodelled(&'static str),
}

impl MemoryKind {
    /// The kind of the memory called `name`, if it has one.
    fn of(name: &str) -> Option<MemoryKind> {
        Some(match name {
            "ram" => MemoryKind::Ram,
            "flash" => MemoryKind::Flash,
            "eeprom" => MemoryKind::Eeprom,
            "option" => MemoryKind::Option,
            "uid" => MemoryKind::UniqueId,
            "boot" => MemoryKind::Unmodelled("access to the boot ROM"),
            _ => return None,
        })
    }
}

/// One peripheral of a part.
#[derive(Clone, Debug)]
pub struct PeripheralDescription {
    /// Such as `"UART1"`.
    pub name: String,
    /// The name of its kind file, such as `"uart1"`.
    pub kind: String,
    /// The variant of its kind, such as TIM4's `"spaced"`.
    pub variant: Option<String>,
    pub base: u32,
    /// Its interrupts, in the order its kind names them.
    pub interrupts: Vec<Interrupt>,
    /// Its clock gate, if it has one.
    pub gate: Option<Gate>,
    /// In the order of their addresses.
    pub registers: Vec<Register>,
}

impl PeripheralDescription {
    /// The register named `name`, such as `"ODR"`.
    pub fn register(&self, name: &str) -> Option<&Register> {
        self.registers.iter().find(|register| register.name == name)
    }

    /// The IRQ number of its interrupt named `name`, such as `"PA"`.
    pub fn interrupt(&self, name: &str) -> Option<u32> {
        let mut interrupts = self.interrupts.iter();
        interrupts.find(|interrupt| interrupt.name == name).map(|interrupt| interrupt.number)
    }

    /// The address of its last register's last byte.
    pub fn last(&self) -> u32 {
        let ends = self.registers.iter().map(|register| register.address + register.size / 8 - 1);
        ends.max().unwrap_or(self.base)
    }
}

/// Why a description cannot be built into a chip.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    pub message: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for Error {}

impl From<microsim_desc::Error> for Error {
    fn from(error: microsim_desc::Error) -> Error {
        Error { message: error.to_string() }
    }
}

fn error<T>(message: impl Into<String>) -> Result<T, Error> {
    Err(Error { message: message.into() })
}

/// A register that a model implements, which a peripheral's description has
/// to give at the same offset.
#[derive(Clone, Copy, Debug)]
pub struct ModelledRegister {
    pub name: &'static str,
    pub offset: u32,
    /// Its value after reset, which has to agree with the bits the
    /// description defines. None where the model takes it from the
    /// description, or from the pins.
    pub reset: Option<u8>,
}

/// The registers that the model of the kind `kind` implements in its variant
/// `variant`, if the kind has a model of the variant.
pub fn model(kind: &str, variant: Option<&str>) -> Option<&'static [ModelledRegister]> {
    match kind {
        "adc1" | "adc2" => adc::Kind::of(kind).map(adc::Kind::registers),
        "awu" => Some(awu::REGISTERS),
        "beep" => Some(beep::REGISTERS),
        "cfg" => Some(cfg::REGISTERS),
        "gpio" => Some(gpio::REGISTERS),
        "i2c" => i2c::variant(variant).map(|_| i2c::REGISTERS),
        "clk" => clk::Kind::of(variant).map(|_| clk::REGISTERS),
        "exti" => Some(exti::REGISTERS),
        "flash" => flash::Density::of(variant).map(|_| flash::REGISTERS),
        "itc" => Some(itc::REGISTERS),
        "iwdg" => Some(iwdg::REGISTERS),
        "rst" => Some(rst::REGISTERS),
        "spi" => Some(spi::REGISTERS),
        "tim1" | "tim2" | "tim3" => tim2::Kind::of(kind, variant).map(tim2::Kind::registers),
        "tim4" => tim4::Layout::of(variant).map(tim4::Layout::registers),
        "uart1" | "uart2" | "uart3" => uart::Kind::of(kind).map(uart::Kind::registers),
        "wwdg" => Some(wwdg::REGISTERS),
        _ => None,
    }
}

/// The parameter `symbol` as `chip`'s description gives it, which has to be
/// checked, and a time.
/// The input thresholds of the pads, which the chip must give, checked.
fn thresholds(chip: &Chip) -> Result<Vec<(f64, Thresholds)>, Error> {
    let name = &chip.name;
    if chip.thresholds.is_empty() {
        return error(format!("{name} gives no input thresholds for its pads"));
    }
    if let Some(given) = chip.thresholds.iter().find(|given| !given.checked) {
        return error(format!("{name}'s thresholds from {} V are not checked", given.vcc));
    }
    Ok(chip.thresholds.iter().map(microsim_desc::Thresholds::by_supply).collect())
}

fn time(chip: &Chip, symbol: &str) -> Result<Limits<Time>, Error> {
    let parameter = chip.parameter(symbol).filter(|parameter| parameter.checked);
    match parameter.and_then(Parameter::time) {
        Some(limits) => Ok(limits),
        None => error(format!("{} needs a checked parameter {symbol}, a time", chip.name)),
    }
}

/// The parameter `symbol` as `chip`'s description gives it, which has to be
/// checked, and a frequency.
fn frequency(chip: &Chip, symbol: &str) -> Result<Limits<Frequency>, Error> {
    let parameter = chip.parameter(symbol).filter(|parameter| parameter.checked);
    match parameter.and_then(Parameter::frequency) {
        Some(limits) => Ok(limits),
        None => error(format!("{} needs a checked parameter {symbol}, a frequency", chip.name)),
    }
}

/// The memories of `part`, one of `chip`'s, each with a model and
/// checked: one of RAM and one of flash, where reset goes.
fn memories(chip: &Chip, part: &Part) -> Result<Vec<MemoryDescription>, Error> {
    let name = &chip.name;
    let mut memories = Vec::new();
    for memory in &chip.memories {
        let Some(kind) = MemoryKind::of(&memory.name) else {
            return error(format!("memory {} has no model", memory.name));
        };
        if !memory.checked {
            return error(format!("memory {} is not checked", memory.name));
        }
        let Some(size) = part.memory.get(&memory.name).copied().or(memory.size) else {
            return error(format!("{} gives no size for its {}", part.name, memory.name));
        };
        let start = memory.start;
        memories.push(MemoryDescription { name: memory.name.clone(), kind, start, size });
    }
    for kind in [MemoryKind::Ram, MemoryKind::Flash] {
        if memories.iter().filter(|memory| memory.kind == kind).count() != 1 {
            return error(format!("{name} has to have one memory of kind {kind:?}"));
        }
    }
    let flash = memories.iter().find(|memory| memory.kind == MemoryKind::Flash);
    if flash.is_none_or(|flash| flash.start != VECTORS) {
        return error(format!("{name}'s flash does not start at {VECTORS:#x}"));
    }
    Ok(memories)
}

impl Description {
    /// The description of `part`, one of `chip`'s.
    ///
    /// Everything a model uses has to be checked: the core, the part, the
    /// memories, and each peripheral whose kind has a model, with its
    /// registers. A peripheral without a model faults when it is touched,
    /// and may be unchecked.
    pub fn new(chip: &Chip, part: &str) -> Result<Description, Error> {
        let name = &chip.name;
        let core = match &chip.core {
            Core::Stm8(core) if core.checked => core,
            Core::Stm8(_) => return error(format!("{name}'s core is not checked")),
            _ => return error(format!("{name} does not have an STM8 core")),
        };
        let Some(part) = chip.parts.iter().find(|candidate| candidate.name == part) else {
            return error(format!("{name} has no part {part}"));
        };
        if !part.checked {
            return error(format!("part {} is not checked", part.name));
        }
        let memories = memories(chip, part)?;
        let mut peripherals = Vec::new();
        for peripheral in &chip.peripherals {
            let Some(base) = peripheral.base else {
                return error(format!("{} has no base address", peripheral.name));
            };
            let description = PeripheralDescription {
                name: peripheral.name.clone(),
                kind: peripheral.kind.clone(),
                variant: peripheral.variant.clone(),
                base,
                interrupts: peripheral.interrupts.clone(),
                gate: gate(chip, peripheral)?,
                registers: peripheral.registers.clone(),
            };
            if let Some(registers) = model(&peripheral.kind, peripheral.variant.as_deref()) {
                if !peripheral.checked {
                    return error(format!(
                        "{}, which has a model, is not checked",
                        peripheral.name
                    ));
                }
                if let Some(register) = peripheral.registers.iter().find(|r| !r.checked) {
                    return error(format!(
                        "{}.{}, which has a model, is not checked",
                        peripheral.name, register.name
                    ));
                }
                check(&description, registers)?;
            }
            peripherals.push(description);
        }
        let (pads, nrst) = pads(chip, &part.package)?;
        let options = options(&chip.fuses_of(part), &memories)?;
        let description = Description {
            name: part.name.clone(),
            sp_reset: core.sp_reset,
            memories,
            peripherals,
            pads,
            nrst,
            options,
            t_temp: time(chip, "tTEMP")?,
            t_infp: time(chip, "tINFP(NRST)")?,
            t_op: time(chip, "tOP(NRST)")?,
            hsi_frequency: frequency(chip, "fHSI")?,
            hsi_start_up: time(chip, "tsu(HSI)")?,
            lsi_frequency: frequency(chip, "fLSI")?,
            lsi_start_up: time(chip, "tsu(LSI)")?,
            chip: chip.name.clone(),
            parameters: chip.checked_parameters(),
            outputs: chip.checked_outputs().or_else(error)?,
            supplies: chip.supply_pins_of(part),
            thresholds: thresholds(chip)?,
        };
        description.check_overlaps()?;
        Ok(description)
    }

    /// The peripheral named `name`.
    pub fn peripheral(&self, name: &str) -> Option<&PeripheralDescription> {
        self.peripherals.iter().find(|peripheral| peripheral.name == name)
    }

    /// The option bit `field`, such as `"IWDG_HW"`, if the chip has it.
    pub fn option_bit(&self, field: &str) -> Option<OptionBit> {
        self.options.iter().find_map(|option| {
            let (_, mask) = option.fields.iter().find(|(name, _)| name == field)?;
            Some(OptionBit { addr: option.addr, mask: *mask })
        })
    }

    /// The memory of kind `kind`, the first if there are several.
    pub fn memory(&self, kind: MemoryKind) -> Option<&MemoryDescription> {
        self.memories.iter().find(|memory| memory.kind == kind)
    }

    /// Check that no two memories or peripherals share an address, and that
    /// all of them are in the core's 16 Mbyte.
    fn check_overlaps(&self) -> Result<(), Error> {
        let memories = self.memories.iter().map(|memory| {
            (memory.start, u64::from(memory.start) + u64::from(memory.size) - 1, &memory.name)
        });
        let peripherals = self
            .peripherals
            .iter()
            .map(|peripheral| (peripheral.base, u64::from(peripheral.last()), &peripheral.name));
        let mut blocks: Vec<_> = memories.chain(peripherals).collect();
        blocks.sort();
        for pair in blocks.windows(2) {
            let [(_, last, before), (first, _, after)] = pair else { unreachable!() };
            if u64::from(*first) <= *last {
                return error(format!("{before} and {after} overlap"));
            }
        }
        if let Some((_, last, name)) = blocks.iter().find(|(_, last, _)| *last >= 1 << 24) {
            return error(format!("{name} ends at {last:#x}, past the core's 16 Mbyte"));
        }
        Ok(())
    }
}

/// The option bytes that `fuses` describe, each in the memory `option` at
/// its offset. Each has to be checked, as the FLASH loads them.
fn options(fuses: &[Fuse], memories: &[MemoryDescription]) -> Result<Vec<OptionByte>, Error> {
    let memory = memories.iter().find(|memory| memory.kind == MemoryKind::Option);
    let mut options = Vec::new();
    for fuse in fuses {
        let name = &fuse.name;
        if !fuse.checked {
            return error(format!("option byte {name} is not checked"));
        }
        let Some(memory) = memory.filter(|memory| fuse.address < memory.size) else {
            return error(format!("option byte {name} is not in the memory option"));
        };
        let (8, Ok(shipped)) = (fuse.size, u8::try_from(fuse.shipped)) else {
            return error(format!("option byte {name} is not a byte"));
        };
        let mask = |set: &Vec<String>| {
            let fields = fuse.fields.iter().filter(|field| set.contains(&field.name));
            fields.fold(0, |mask, field| mask | field.mask() as u8)
        };
        let forbidden = fuse.forbidden.iter().map(mask).collect();
        let addr = memory.start + fuse.address;
        let fields = fuse.fields.iter().map(|field| (field.name.clone(), field.mask() as u8));
        let fields = fields.collect();
        options.push(OptionByte { name: name.clone(), addr, shipped, forbidden, fields });
    }
    Ok(options)
}

/// Check that `description` gives each of a model's `registers` at the same
/// offset, and with a reset value that agrees with the model's.
fn check(description: &PeripheralDescription, registers: &[ModelledRegister]) -> Result<(), Error> {
    let peripheral = &description.name;
    for modelled in registers {
        let name = modelled.name;
        let Some(register) = description.register(name) else {
            return error(format!("{peripheral} has no {name}, which its model implements"));
        };
        let offset = register.address - description.base;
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
    Ok(())
}

/// The pads of ports that `package` bonds to pins, and the pad that carries
/// NRST if it bonds that. Each has to be described and checked, as the
/// models take what it carries from there.
fn pads(chip: &Chip, package: &str) -> Result<(Vec<PadDescription>, Option<String>), Error> {
    let Some(package) = chip.packages.iter().find(|candidate| candidate.name == package) else {
        return error(format!("{} has no package {package}", chip.name));
    };
    if !package.checked {
        return error(format!("package {} is not checked", package.name));
    }
    let mut pads = Vec::new();
    let mut nrst = None;
    for (pin, names) in &package.pins {
        let [name] = &names[..] else {
            return error(format!("pin {pin} of {} has several pads", package.name));
        };
        let Some(pad) = chip.pad(name) else {
            return error(format!(
                "pad {name}, on pin {pin} of {}, is not described",
                package.name
            ));
        };
        if !pad.checked {
            return error(format!("pad {name} is not checked"));
        }
        let name_of = |function: &microsim_desc::Function| {
            let peripheral = function.peripheral.as_deref().unwrap_or("");
            format!("{peripheral}.{}", function.signal)
        };
        let shipped = pad.functions.iter().filter(|function| function.af.is_none());
        let mut functions = shipped.map(name_of);
        let remapped =
            pad.functions.iter().filter_map(|function| Some((function.af?, name_of(function))));
        let Some(port) = &pad.port else {
            if functions.any(|function| function == "RST.NRST") {
                nrst = Some(name.clone());
            }
            continue;
        };
        pads.push(PadDescription {
            name: name.clone(),
            port: port.peripheral.clone(),
            bit: port.bit,
            open_drain: pad.open_drain,
            functions: functions.collect(),
            remapped: remapped.collect(),
        });
    }
    Ok((pads, nrst))
}

/// The clock gate of `peripheral`, if it has one: a bit of CLK_PCKENR1 or
/// CLK_PCKENR2, which is set to run the clock and is after reset. RM0016 rev
/// 14, section 9.5.
fn gate(chip: &Chip, peripheral: &microsim_desc::Peripheral) -> Result<Option<Gate>, Error> {
    let Some(gate) = &peripheral.gate else { return Ok(None) };
    let name = &peripheral.name;
    let clk = chip.peripheral(&gate.peripheral).is_some_and(|owner| owner.kind == "clk");
    let register = match &gate.register[..] {
        "PCKENR1" if clk => 0,
        "PCKENR2" if clk => 1,
        _ => {
            return error(format!(
                "{name}'s gate is in {}.{}, not CLK_PCKENR1 or CLK_PCKENR2",
                gate.peripheral, gate.register
            ));
        }
    };
    if gate.bit >= 8 || !gate.on_when_set || !gate.on_at_reset {
        return error(format!("{name}'s gate is not a bit that is set to run, as after reset"));
    }
    Ok(Some(Gate { register, bit: gate.bit as u8 }))
}
