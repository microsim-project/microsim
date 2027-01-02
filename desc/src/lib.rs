#![doc = include_str!("../FORMAT.md")]

use std::collections::{BTreeMap, BTreeSet};
use std::{fmt, iter};

use microsim_core::ComponentId;
use microsim_core::chip::{SpeedGrade, SupplyPin};
use microsim_core::param::{self, Params};
pub use microsim_core::param::{Limits, Values};
pub use microsim_core::part::Document;
use microsim_core::part::{Item, SetupError};
use microsim_core::sim::{Sim, Time, net};
use microsim_core::units::{Frequency, Ratio, Resistance, Voltage};

mod file;
mod output;
mod pads;

pub use output::{Level, Levels, Output, Outputs};
pub use pads::PadDrivers;

/// The kind of output of the pads that do not say another: see [`Outputs`].
pub const STANDARD: &str = "standard";

/// A chip, resolved from its family, kind and chip files.
#[derive(Clone, Debug, PartialEq)]
pub struct Chip {
    /// Such as `"STM32C031"`.
    pub name: String,
    /// Its datasheet, and then its manuals, errata and application notes.
    pub documents: Vec<Document>,
    /// Its silicon revisions that a model can be built as, in the order of
    /// their numbers.
    pub revisions: Vec<Revision>,
    pub core: Core,
    /// The core that the chip can run in place of `core`, if it has two
    /// architectures, as the RP2350 has a Hazard3 next to each Cortex-M33.
    pub alternative_core: Option<Core>,
    pub memories: Vec<Memory>,
    pub parts: Vec<Part>,
    /// In the order of their names.
    pub peripherals: Vec<Peripheral>,
    /// Registers that several peripherals use.
    pub shared: Vec<Shared>,
    pub pads: Vec<Pad>,
    /// The pads that a package bonds and that are a port's bit and nothing
    /// else, without an entry of their own, in the order of their names.
    /// They carry no functions.
    pub bare_pads: Vec<Pad>,
    /// What the chip is supplied through, in the order of the names.
    pub supplies: Vec<Supply>,
    pub packages: Vec<Package>,
    /// In the order of their addresses.
    pub fuses: Vec<Fuse>,
    /// The lock bit bytes, in the order of their addresses. They are
    /// described as fuses are.
    pub locks: Vec<Fuse>,
    /// The input thresholds of the pads that are ports' bits, or of all
    /// digital pads on a chip without such ports, by supply, in the order of
    /// their supplies.
    pub thresholds: Vec<Thresholds>,
    /// The input thresholds of signals that have their own, by signal and
    /// supply: of the chip's, such as `"RESET"`, and of its peripherals', such
    /// as `"CPU.XTAL1"`.
    pub signal_thresholds: BTreeMap<String, Vec<Thresholds>>,
    /// The input thresholds that firmware can select in place of
    /// [`Chip::thresholds`], by the register that selects them, such as
    /// `"VOLTAGE_SELECT"`, and supply.
    pub alternative_thresholds: BTreeMap<String, Vec<Thresholds>>,
    /// What the pads drive through.
    pub outputs: Outputs,
    /// The parameters of its datasheet, in the order of their symbols.
    pub parameters: Vec<Parameter>,
}

/// A silicon revision of a chip.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Revision {
    /// As the chip is marked, such as `"B"`.
    pub name: String,
    /// The number that firmware reads the revision as, such as an STM32's
    /// REV_ID.
    pub number: u32,
}

/// A parameter of the chip's datasheet, such as tRSTTEMPO: a time, a
/// frequency, a voltage, a resistance or a ratio that differs from one chip to
/// the next, between the limits the datasheet gives.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Parameter {
    /// The datasheet's symbol in ASCII, such as `"tRSTTEMPO"`.
    pub symbol: String,
    /// What it stands for, such as `"Reset temporization after the power-on
    /// reset"`.
    pub description: String,
    pub values: Values,
    /// The conditions the values hold under, as the datasheet gives them.
    pub conditions: Option<String>,
    pub checked: bool,
}

impl Parameter {
    /// Its values, if it is a time.
    pub fn time(&self) -> Option<Limits<Time>> {
        match self.values {
            Values::Time(limits) => Some(limits),
            _ => None,
        }
    }

    /// Its values, if it is a frequency.
    pub fn frequency(&self) -> Option<Limits<Frequency>> {
        match self.values {
            Values::Frequency(limits) => Some(limits),
            _ => None,
        }
    }

    /// Its values, if it is a voltage.
    pub fn voltage(&self) -> Option<Limits<Voltage>> {
        match self.values {
            Values::Voltage(limits) => Some(limits),
            _ => None,
        }
    }

    /// Its values, if it is a resistance.
    pub fn resistance(&self) -> Option<Limits<Resistance>> {
        match self.values {
            Values::Resistance(limits) => Some(limits),
            _ => None,
        }
    }

    /// Its values, if it is a ratio.
    pub fn ratio(&self) -> Option<Limits<Ratio>> {
        match self.values {
            Values::Ratio(limits) => Some(limits),
            _ => None,
        }
    }
}

impl Parameter {
    /// Set it in `params` to `value`, which has to be of its quantity, and
    /// within its limits unless `force`. See [`Params::set`].
    pub fn set(
        &self,
        params: &mut Params,
        value: &dyn param::Parameter,
        force: bool,
    ) -> Result<(), SetupError> {
        self.values.set(params, &self.symbol, value, force)
    }

    /// Its value for `component` in `sim`, if it is a frequency, as
    /// `params` choose it. See [`Params::value`].
    pub fn frequency_in(
        &self,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Frequency, String> {
        let Some(limits) = self.frequency() else {
            return Err(format!("parameter {} is not a frequency", self.symbol));
        };
        params
            .value(&self.symbol, &limits, sim, component)
            .map_err(|error| format!("parameter {}: {error}", self.symbol))
    }

    /// Its value for `component` in `sim`, if it is a voltage, as `params`
    /// choose it. See [`Params::value`].
    pub fn voltage_in(
        &self,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Voltage, String> {
        let Some(limits) = self.voltage() else {
            return Err(format!("parameter {} is not a voltage", self.symbol));
        };
        params
            .value(&self.symbol, &limits, sim, component)
            .map_err(|error| format!("parameter {}: {error}", self.symbol))
    }

    /// Its value for `component` in `sim`, if it is a time, as `params`
    /// choose it. See [`Params::value`].
    pub fn time_in(
        &self,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Time, String> {
        let Some(limits) = self.time() else {
            return Err(format!("parameter {} is not a time", self.symbol));
        };
        params
            .value(&self.symbol, &limits, sim, component)
            .map_err(|error| format!("parameter {}: {error}", self.symbol))
    }

    /// Its value for `component` in `sim`, if it is a resistance, as `params`
    /// choose it. See [`Params::value`].
    pub fn resistance_in(
        &self,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Resistance, String> {
        let Some(limits) = self.resistance() else {
            return Err(format!("parameter {} is not a resistance", self.symbol));
        };
        params
            .value(&self.symbol, &limits, sim, component)
            .map_err(|error| format!("parameter {}: {error}", self.symbol))
    }

    /// Its value for `component` in `sim`, if it is a ratio, as `params`
    /// choose it. See [`Params::value`].
    pub fn ratio_in(
        &self,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Ratio, String> {
        let Some(limits) = self.ratio() else {
            return Err(format!("parameter {} is not a ratio", self.symbol));
        };
        params
            .value(&self.symbol, &limits, sim, component)
            .map_err(|error| format!("parameter {}: {error}", self.symbol))
    }
}

/// Set the parameter `symbol`, one of `parameters`, in `params`, as
/// [`Parameter::set`] does. `chip` names the chip in the error for a
/// symbol it has no parameter of.
///
/// A resistance can also be set for one of the chip's `pads` alone, as
/// `RPU(PD2)`: see [`PadDrivers`].
pub fn param_set(
    chip: &str,
    parameters: &[Parameter],
    pads: &[String],
    params: &mut Params,
    symbol: &str,
    value: &dyn param::Parameter,
    force: bool,
) -> Result<(), SetupError> {
    let described = |symbol| parameters.iter().find(|parameter| parameter.symbol == symbol);
    if let Some(parameter) = described(symbol) {
        return parameter.set(params, value, force);
    }
    let of_pad = symbol.strip_suffix(')').and_then(|symbol| symbol.split_once('('));
    let of_pad = of_pad.and_then(|(symbol, pad)| {
        let parameter = described(symbol).filter(|parameter| parameter.resistance().is_some())?;
        pads.iter().any(|other| other == pad).then_some(parameter)
    });
    match of_pad {
        Some(parameter) => parameter.values.set(params, symbol, value, force),
        None => {
            let known = parameters.iter().map(|parameter| &parameter.symbol[..]);
            Err(SetupError::unknown(chip, Item::Parameter, symbol, known))
        }
    }
}

/// An input's thresholds, VIL and VIH, from a supply voltage up to the next
/// one's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thresholds {
    /// The lowest VCC, in volts, that they apply at.
    pub vcc: f64,
    /// VIL, the highest voltage that is sure to read as low.
    pub low: Threshold,
    /// VIH, the lowest voltage that is sure to read as high.
    pub high: Threshold,
    pub checked: bool,
}

impl Thresholds {
    /// The lowest VCC they apply at, and the thresholds, as
    /// [`Nets::input_add`](net::Nets::input_add) takes them.
    pub fn by_supply(&self) -> (f64, net::Thresholds) {
        let threshold = |t: Threshold| net::Threshold { of_supply: t.of_vcc, volts: t.volts };
        (self.vcc, net::Thresholds { low: threshold(self.low), high: threshold(self.high) })
    }
}

/// A voltage above GND: `of_vcc` times VCC, and `volts` more.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Threshold {
    pub of_vcc: f64,
    pub volts: f64,
}

impl Threshold {
    /// The voltage above GND at a VCC of `vcc` volts.
    pub fn at(self, vcc: f64) -> f64 {
        self.of_vcc * vcc + self.volts
    }
}

/// The processor of a chip.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Core {
    Arm(ArmCore),
    Armv7m(Armv7mCore),
    Armv8m(Armv8mCore),
    Avr(AvrCore),
    W65c02s(W65c02sCore),
    Stm8(Stm8Core),
    Msp430(Msp430Core),
    Msp430x(Msp430Core),
    Hazard3(Hazard3Core),
    QingkeV2a(QingkeV2aCore),
    EspRv(EspRvCore),
}

impl Core {
    /// Whether its description has been checked against the datasheet.
    pub fn checked(&self) -> bool {
        match self {
            Core::Arm(core) => core.checked,
            Core::Armv7m(core) => core.checked,
            Core::Armv8m(core) => core.checked,
            Core::Avr(core) => core.checked,
            Core::W65c02s(core) => core.checked,
            Core::Stm8(core) => core.checked,
            Core::Msp430(core) | Core::Msp430x(core) => core.checked,
            Core::Hazard3(core) => core.checked,
            Core::QingkeV2a(core) => core.checked,
            Core::EspRv(core) => core.checked,
        }
    }
}

/// An ARMv6-M core, such as the Cortex-M0+, and the options the chip's
/// designer chose for it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ArmCore {
    pub cpuid: u32,
    /// The bits of priority the NVIC implements.
    pub priority_bits: u32,
    /// The number of external interrupts.
    pub interrupts: u32,
    /// Whether the vector table can move.
    pub vtor: bool,
    /// The cycles a multiplication takes.
    pub multiply_cycles: u32,
    /// The first and the last address of the single-cycle I/O port, if the
    /// core has it.
    pub io_port: Option<(u32, u32)>,
    pub systick: Option<Systick>,
    /// The core clock after reset.
    pub reset_hz: u64,
    pub checked: bool,
}

/// An ARMv7-M core, such as the Cortex-M4, and the options the chip's
/// designer chose for it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Armv7mCore {
    pub cpuid: u32,
    /// The bits of priority the NVIC implements, 3 to 8, as the Cortex-M4
    /// allows (100166 0001-04 section 2.2).
    pub priority_bits: u32,
    /// The number of external interrupts, 1 to 240, as the Cortex-M4 allows
    /// (100166 0001-04 section 2.2). The architecture allows up to 496
    /// (DDI 0403E.e B3.4), which no core that the emulator has takes.
    pub interrupts: u32,
    /// Whether the core has the DSP extension, which makes it ARMv7E-M.
    pub dsp: bool,
    /// Whether the core has the single-precision floating-point extension.
    pub fpu: bool,
    /// Whether the core has an MPU.
    pub mpu: bool,
    /// Whether the core has the bit-band aliases, an option of the Cortex-M4
    /// (100166 0001-04 section 3.7).
    pub bit_band: bool,
    pub systick: Option<Systick>,
    /// The core clock after reset.
    pub reset_hz: u64,
    pub checked: bool,
}

/// An ARMv8-M core with the Main Extension, such as the Cortex-M33, and the
/// options the chip's designer chose for it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Armv8mCore {
    pub cpuid: u32,
    /// The bits of priority the NVIC implements, 3 to 8, as the Cortex-M33
    /// allows (100230 0004-00 section A1.3).
    pub priority_bits: u32,
    /// The number of external interrupts, 1 to 480, as the Cortex-M33 allows
    /// (100230 0004-00 section A1.3).
    pub interrupts: u32,
    /// Whether the core has the DSP extension.
    pub dsp: bool,
    /// Whether the core has the single-precision floating-point extension.
    pub fpu: bool,
    /// The regions of the MPU, or of the Non-secure one if the core has the
    /// Security Extension: 0, 4, 8, 12 or 16, where 0 is no MPU.
    pub mpu_regions: u32,
    /// The Security Extension, Arm's TrustZone, if the core has it.
    pub security: Option<Security>,
    pub systick: Option<Systick>,
    /// The core clock after reset.
    pub reset_hz: u64,
    pub checked: bool,
}

/// The options of an ARMv8-M core's Security Extension.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Security {
    /// The regions of the Security Attribution Unit: 0, 4 or 8.
    pub sau_regions: u32,
    /// The regions of the Secure MPU: 0, 4, 8, 12 or 16, where 0 is no MPU.
    pub mpu_regions: u32,
}

/// The SysTick's external reference clock and calibration value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Systick {
    /// The core clock divided by this is the reference clock.
    pub divider: u32,
    /// What SYST_CALIB's TENMS reads.
    pub calibration: u32,
}

/// An AVR core.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AvrCore {
    /// Such as `"AVRe+"`.
    pub instruction_set: String,
    /// The signature bytes, which name the chip to a programmer and to
    /// avr-gcc's `.signature` section.
    pub signature: Vec<u8>,
    /// How many words an interrupt vector takes, and so how far it is from the
    /// next. Two unless described.
    pub vector_words: u32,
    /// The boot loader section's size in words, for each value of the
    /// BOOTSZ fuse from 0. Empty for a chip without one.
    pub boot_words: Vec<u32>,
    /// The size of a flash page in words, which self-programming erases and
    /// writes at once, if described.
    pub page_words: Option<u32>,
    /// The size in words of the No Read-While-Write section at the end of
    /// the flash, which the CPU halts to program, if described.
    pub nrww_words: Option<u32>,
    /// The bits of the lock byte that self-programming can program, if
    /// described.
    pub spm_lock_bits: Option<u8>,
    /// Whether the words that SPM has loaded into the temporary page buffer
    /// survive a write of the EEPROM. Unless described, they are lost.
    pub spm_buffer_survives_eeprom_write: bool,
    /// Whether a write of SPMCSR that enables SPM along with a combination of
    /// bits that is no command has no effect. Unless described, nothing says
    /// what it does.
    pub spm_ignores_other_commands: bool,
    /// How many pages self-programming erases at once, from a multiple of as
    /// many.
    pub spm_erase_pages: u32,
    /// The first and the last address of the chip's unique serial number in
    /// its signature row, if it has one.
    pub serial_number: Option<(u32, u32)>,
    /// The clock sources that the CKSEL fuses select from, if described.
    pub clocks: Option<AvrClocks>,
    pub checked: bool,
}

/// The clock sources of an AVR core, which its CKSEL fuses select from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AvrClocks {
    /// The clock source that each value of CKSEL selects, from 0, such as
    /// `"rc"` or `"low_power_crystal"`.
    pub cksel: Vec<String>,
    /// The fastest clock that may be driven into XTAL1.
    pub external_max_hz: u64,
    /// The lowest and highest frequency of a crystal for the full swing
    /// crystal oscillator, where CKSEL selects one.
    pub full_swing_crystal_hz: Option<(u64, u64)>,
    /// How many cycles of the low-frequency crystal oscillator the delay
    /// from reset takes before the time-out, where CKSEL selects one.
    pub low_frequency_crystal_ck: Option<u64>,
    /// How many cycles of any other clock source the delay from reset takes
    /// before the time-out, if given.
    pub reset_ck: Option<u64>,
    /// The typical frequency in hertz of the calibrated RC oscillator by the
    /// value of OSCCAL, as points of the datasheet's curve. Empty if not
    /// described.
    pub rc_by_osccal: Vec<(u8, u64)>,
}

/// A WDC W65C02S core, which has no options.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct W65c02sCore {
    pub checked: bool,
}

/// An STM8 core.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Stm8Core {
    /// The stack pointer after reset, which is the top of RAM.
    pub sp_reset: u16,
    pub checked: bool,
}

/// A TI MSP430 core, the 16-bit CPU or CPUX, which has no options.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Msp430Core {
    pub checked: bool,
}

/// A Hazard3, a RISC-V core, with the options of the RP2350's.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Hazard3Core {
    /// The address of the first instruction after reset.
    pub reset_vector: u32,
    /// What the CSR mtvec resets to, where traps go until firmware sets it.
    pub mtvec: u32,
    /// The number of external interrupts, 1 to 512, as the Hazard3 allows
    /// (86fc4e3 section 2.1.4).
    pub interrupts: u32,
    /// The core clock after reset.
    pub reset_hz: u64,
    pub checked: bool,
}

/// WCH's QingKe V2A, a RISC-V core.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct QingkeV2aCore {
    /// The core clock after reset.
    pub reset_hz: u64,
    pub checked: bool,
}

/// Espressif's ESP-RISC-V CPU, the core of the ESP32-C3.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EspRvCore {
    /// The address of the first instruction after reset.
    pub reset_vector: u32,
    /// The core clock after reset.
    pub reset_hz: u64,
    pub checked: bool,
}

/// A range of memory in one of the family's address spaces.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Memory {
    /// Such as `"flash"`.
    pub name: String,
    pub space: String,
    pub start: u32,
    /// In bytes. None where each part gives it.
    pub size: Option<u32>,
    pub checked: bool,
}

/// A part that is sold: a chip in a package, with its memory sizes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Part {
    /// Such as `"STM32C031F6"`.
    pub name: String,
    pub package: String,
    /// The size of each memory that differs between parts.
    pub memory: BTreeMap<String, u32>,
    /// The fuse bytes it is shipped with where they differ from the chip's,
    /// by name.
    pub fuses: BTreeMap<String, u32>,
    /// The lock bit bytes it is shipped with where they differ from the
    /// chip's, by name.
    pub locks: BTreeMap<String, u32>,
    /// The voltages of each supply whose range differs from the chip's, by
    /// name.
    pub supplies: BTreeMap<String, Limits<Voltage>>,
    /// The speed grade of each supply where it differs from the chip's, by
    /// name.
    pub speeds: BTreeMap<String, SpeedGrade>,
    /// The parameters that differ from the chip's, in the order of their
    /// symbols.
    pub parameters: Vec<Parameter>,
    /// The kind of output of the pads that do not say another, if it is not
    /// the chip's: see [`Outputs`].
    pub output: Option<String>,
    pub checked: bool,
}

/// One peripheral of a chip, with its registers placed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Peripheral {
    /// Such as `"USART2"`.
    pub name: String,
    /// The name of its kind file, such as `"usart"`.
    pub kind: String,
    pub variant: Option<String>,
    /// What takes the place of `{n}` in its registers' names: a number, such as
    /// `"0"` in `UCSR0A`, or a letter, such as `"B"` in `PINB`.
    pub n: Option<String>,
    pub base: Option<u32>,
    pub size: Option<u32>,
    /// Where the registers repeat through the block, the bytes from one
    /// copy to the next. A board that decodes only some of the address
    /// lines sees a peripheral's registers many times over.
    pub repeat: Option<u32>,
    /// The peripheral whose addresses this one shares, such as `"UART0"` for
    /// Nordic's UARTE0. Their registers may be at the same addresses.
    pub shares: Option<String>,
    /// The frequency in hertz of a clock of the peripheral's own, apart
    /// from the chip's, such as the crystal on a W65C51N's XTLI.
    pub clock: Option<u64>,
    /// In the order the kind names them.
    pub interrupts: Vec<Interrupt>,
    pub gate: Option<Gate>,
    /// In the order of their addresses.
    pub registers: Vec<Register>,
    pub checked: bool,
}

/// One of a peripheral's interrupts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Interrupt {
    /// As its kind names it, such as `"OVF"`.
    pub name: String,
    /// Its number, counted from 0, as the core counts them: an Arm core's
    /// IRQ number, an AVR's vector index.
    pub number: u32,
    /// The sleep modes it wakes the chip from, as the family names them.
    pub wakeup: Vec<String>,
    /// The bit of the peripheral's first source of it in the register that
    /// shows which sources request it, such as an STM32's SYSCFG_ITLINEx, for
    /// an interrupt that several peripherals share. 0 unless the chip's file
    /// says otherwise.
    pub source: u32,
}

/// The clock enable bit of a peripheral.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Gate {
    /// The peripheral the enable register belongs to, such as `"RCC"`.
    pub peripheral: String,
    /// Such as `"APBENR1"`.
    pub register: String,
    pub bit: u32,
    /// Whether the clock runs when the bit is set, not clear.
    pub on_when_set: bool,
    /// Whether the clock runs after reset.
    pub on_at_reset: bool,
}

/// A register at its address.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Register {
    /// With `{n}` replaced, such as `"UCSR0A"`.
    pub name: String,
    /// In the family's register space.
    pub address: u32,
    /// In bits.
    pub size: u32,
    pub reset: Reset,
    /// The bits that the chip has, where the description says.
    ///
    /// The others are reserved. They may still read as 1 after reset.
    pub bits: Option<u32>,
    /// Bits by their names, the lowest first, where the description gives them:
    /// those that a peripheral has at other places on other chips.
    pub fields: Vec<Field>,
    /// The widths of the accesses it takes, in bits.
    pub widths: Vec<u32>,
    /// The names of its bytes, from the lowest, where the family names a
    /// wide register's bytes. Empty otherwise.
    pub byte_names: Vec<String>,
    pub checked: bool,
}

/// A register's value after reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reset {
    pub value: u32,
    /// The bits that the reset defines. A model has to supply the others.
    pub defined: u32,
}

/// A register that several peripherals use.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Shared {
    pub register: Register,
    /// The peripherals that use it.
    pub by: Vec<String>,
}

/// A pad: what a pin carries, a port's bit and other functions, or other
/// functions only.
#[derive(Clone, Debug, PartialEq)]
pub struct Pad {
    /// Such as `"PA2"`, or `"ADC6"` for a pad of no port.
    pub name: String,
    /// The port bit it is, if any.
    pub port: Option<PortBit>,
    pub functions: Vec<Function>,
    /// The pad can only pull its pin low: it has no P-buffer and no pull-up,
    /// as the STM8S's true open-drain pads.
    pub open_drain: bool,
    /// The pad's own input thresholds, by supply, where they differ from
    /// those of the chip's other pads.
    pub thresholds: Vec<Thresholds>,
    pub checked: bool,
}

/// A bit of a port.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PortBit {
    /// The port peripheral, such as `"GPIOA"`.
    pub peripheral: String,
    pub bit: u32,
}

/// A signal a pad can carry.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Function {
    /// The alternate function number that selects it, where the family has
    /// them: on an STM32, the number in GPIOx_AFR. On an STM8, the AFR bit
    /// of option byte OPT2 that moves it to this pad. On a CH32V003, the value
    /// of the field of AFIO_PCFR1 that maps it there.
    pub af: Option<u8>,
    /// None for a signal of the chip's own, which belongs to no peripheral.
    pub peripheral: Option<String>,
    /// Such as `"TX"`, or `"EVENTOUT"`.
    pub signal: String,
    /// None for a signal of the chip's own.
    pub direction: Option<Direction>,
}

/// Which way a signal goes, seen from its peripheral.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// From the pin to the peripheral.
    In,
    /// From the peripheral to the pin.
    Out,
    /// Either way, as the peripheral is configured.
    InOut,
}

/// Something a chip is supplied through, which pins of its packages carry:
/// a supply, a ground, or a pin for a reference or a capacitor.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Supply {
    /// As the datasheet names it, such as `"VDD"`.
    pub name: String,
    pub role: Role,
    /// Whether it may be on a net of its own, apart from the other supplies,
    /// as no modelled pad is on it.
    pub apart: bool,
    /// The name of the pin that the chip itself drives with this supply, if
    /// it can, such as `"VREG_VOUT"` for DVDD.
    pub from: Option<String>,
    /// The voltages above the ground it may have, if the datasheet gives
    /// them.
    pub range: Option<Limits<Voltage>>,
    /// How fast the chip may be clocked at a voltage of the supply, if the
    /// datasheet limits it by that.
    pub speed: Option<SpeedGrade>,
    pub checked: bool,
}

impl Supply {
    /// What a pin with this supply is to a chip that is built: as its role
    /// says, or separate from the other supplies if it may be apart, as a
    /// backup supply or not.
    pub fn kind(&self) -> microsim_core::chip::Supply {
        match (self.apart, self.role) {
            (true, Role::Backup) => microsim_core::chip::Supply::Backup,
            (true, _) => microsim_core::chip::Supply::Separate,
            (false, role) => role.kind(),
        }
    }
}

/// What a [`Supply`] is to the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Role {
    /// The supply of the chip, or of a part of it, such as VCC or UVCC.
    Positive,
    /// The supply of the analog part, such as AVCC or VDDA.
    Analog,
    /// The supply that keeps a part of the chip running without the others,
    /// such as VBAT.
    Backup,
    /// The ground of any of these, such as GND or VSSA.
    Ground,
    /// A reference voltage, such as AREF, that may be left open.
    Reference,
    /// A pin for a capacitor of a regulator, such as VCAP or UCAP.
    Capacitor,
}

impl Role {
    /// Whether the chip needs this connected to run: all but a reference and
    /// a capacitor, which nothing models.
    pub fn required(self) -> bool {
        !matches!(self, Role::Reference | Role::Capacitor)
    }

    /// Whether this is a supply that is positive against the ground.
    pub fn positive(self) -> bool {
        matches!(self, Role::Positive | Role::Analog | Role::Backup)
    }

    /// What a pin with this role is to a chip that is built: a supply or a
    /// ground it needs, or a pin it runs without.
    pub fn kind(self) -> microsim_core::chip::Supply {
        use microsim_core::chip::Supply;
        match self {
            Role::Positive | Role::Analog | Role::Backup => Supply::Positive,
            Role::Ground => Supply::Ground,
            Role::Reference | Role::Capacitor => Supply::Optional,
        }
    }
}

/// A package: the pads and the supplies on its pins.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Package {
    /// Such as `"TSSOP20"`.
    pub name: String,
    /// Each pin by its name, with the pads it carries, in the order of the
    /// pins: those with a number by their number, such as `"1"`, and then
    /// the others, such as a grid array's `"A1"`, by their letters and then
    /// their number.
    pub pins: Vec<(String, Vec<String>)>,
    /// Each pin that carries supplies, with their names, in the order of
    /// the pins. A pin with several has them bonded together.
    pub supplies: Vec<(String, Vec<String>)>,
    /// The pins that the datasheet says are not connected.
    pub unconnected: Vec<String>,
    /// How many pins the package has. Every one of them is among its pins,
    /// its supplies or the unconnected.
    pub count: usize,
    pub checked: bool,
}

impl Package {
    /// The package's supply pins as a chip is built with them, where the
    /// chip's supplies are `supplies`. A pin with several supplies bonded
    /// together has their names joined, as `"VDD/VDDA"`, and is on a net of
    /// its own only if each of them may be. Its range is what lies in the
    /// ranges of them all, and its speed grade that of the first with one.
    pub fn supply_pins(&self, supplies: &[Supply]) -> Vec<SupplyPin> {
        let supply = |name: &String| {
            let supply = supplies.iter().find(|supply| &supply.name == name);
            supply.expect("a package's supplies are the chip's")
        };
        let pins = self.supplies.iter().map(|(pin, names)| {
            let bonded = names.iter().map(supply).find(|supply| !supply.apart);
            let kind = bonded.unwrap_or_else(|| supply(&names[0])).kind();
            let range = names.iter().filter_map(|name| supply(name).range).reduce(both);
            let speed = names.iter().find_map(|name| supply(name).speed.clone());
            // Bonded pins may be on the net only if all of them may.
            let from = match &names[..] {
                [name] => supply(name).from.clone(),
                _ => None,
            };
            SupplyPin { pin: pin.clone(), name: names.join("/"), kind, range, speed, from }
        });
        pins.collect()
    }

    /// The pads that the pin called `pin` carries, such as `"19"`, if the
    /// package has such a pin with a pad.
    pub fn pin(&self, pin: &str) -> Option<&[String]> {
        self.pins.iter().find(|(name, _)| name == pin).map(|(_, pads)| &pads[..])
    }
}

/// What lies in both ranges of a voltage.
fn both(one: Limits<Voltage>, other: Limits<Voltage>) -> Limits<Voltage> {
    let of = |choose: fn(Voltage, Voltage) -> Voltage, one: Option<_>, other: Option<_>| {
        one.into_iter().chain(other).reduce(choose)
    };
    Limits {
        minimum: of(Ord::max, one.minimum, other.minimum),
        typical: one.typical.or(other.typical),
        maximum: of(Ord::min, one.maximum, other.maximum),
    }
}

/// A fuse byte, or word: settings that the chip reads when it starts and that
/// a programmer, not the program, writes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Fuse {
    /// Such as `"LOW"`.
    pub name: String,
    /// Its address among the fuses, from 0.
    pub address: u32,
    /// In bits.
    pub size: u32,
    /// Its value as the chip is shipped.
    pub shipped: u32,
    /// The fuses in it, in the order of their bits, the lowest first. Bits
    /// in none are unused.
    pub fields: Vec<Field>,
    /// Sets of its fields that the datasheet forbids setting together, by
    /// name.
    pub forbidden: Vec<Vec<String>>,
    pub checked: bool,
}

/// A fuse, or a named part of a register: one bit, or several.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Field {
    /// Such as `"CKSEL"`.
    pub name: String,
    /// Its lowest bit.
    pub bit: u32,
    /// In bits.
    pub width: u32,
}

impl Field {
    /// The bits of its fuse byte or register that it takes.
    pub fn mask(&self) -> u32 {
        (((1u64 << self.width) - 1) << self.bit) as u32
    }
}

/// `bytes`, with the shipped values that `values` gives by name.
fn shipped_as(bytes: &[Fuse], values: &BTreeMap<String, u32>) -> Vec<Fuse> {
    let mut bytes = bytes.to_vec();
    for byte in &mut bytes {
        if let Some(&value) = values.get(&byte.name) {
            byte.shipped = value;
        }
    }
    bytes
}

/// Why a chip's files cannot be read, or do not fit together.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    /// Which file: `"the family file"`, `"kind file usart"` or `"the chip
    /// file"`.
    pub file: String,
    pub message: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.file, self.message)
    }
}

impl std::error::Error for Error {}

impl Chip {
    pub fn peripheral(&self, name: &str) -> Option<&Peripheral> {
        self.peripherals.iter().find(|peripheral| peripheral.name == name)
    }

    pub fn fuse(&self, name: &str) -> Option<&Fuse> {
        self.fuses.iter().find(|fuse| fuse.name == name)
    }

    pub fn part(&self, name: &str) -> Option<&Part> {
        self.parts.iter().find(|part| part.name == name)
    }

    /// The supply pins of `part`'s package, as a chip is built with them.
    pub fn supply_pins_of(&self, part: &Part) -> Vec<SupplyPin> {
        let package = self.packages.iter().find(|package| package.name == part.package);
        package.map_or_else(Vec::new, |package| package.supply_pins(&self.supplies_of(part)))
    }

    /// The fuse bytes as `part` is shipped: the chip's, but where the part
    /// gives its own values.
    pub fn fuses_of(&self, part: &Part) -> Vec<Fuse> {
        shipped_as(&self.fuses, &part.fuses)
    }

    /// The lock bit bytes as `part` is shipped, as for [`Chip::fuses_of`].
    pub fn locks_of(&self, part: &Part) -> Vec<Fuse> {
        shipped_as(&self.locks, &part.locks)
    }

    /// The supplies of `part`: the chip's, but with the part's own ranges and
    /// speed grades where it gives them.
    pub fn supplies_of(&self, part: &Part) -> Vec<Supply> {
        let mut supplies = self.supplies.clone();
        for supply in &mut supplies {
            if let Some(&range) = part.supplies.get(&supply.name) {
                supply.range = Some(range);
            }
            if let Some(speed) = part.speeds.get(&supply.name) {
                supply.speed = Some(speed.clone());
            }
        }
        supplies
    }

    pub fn pad(&self, name: &str) -> Option<&Pad> {
        self.pads.iter().find(|pad| pad.name == name)
    }

    /// Every pad: those with entries, then the bare ones.
    pub fn every_pad(&self) -> impl Iterator<Item = &Pad> {
        self.pads.iter().chain(&self.bare_pads)
    }

    /// The parameters that are checked, which are those a model may use.
    pub fn checked_parameters(&self) -> Vec<Parameter> {
        self.parameters.iter().filter(|parameter| parameter.checked).cloned().collect()
    }

    /// The parameters of `part` that are checked: the chip's, but where the
    /// part gives its own. Those that follow from the outputs are the chip's,
    /// the highest of any kind of output.
    pub fn checked_parameters_of(&self, part: &Part) -> Vec<Parameter> {
        let own = |symbol: &str| part.parameters.iter().find(|own| own.symbol == symbol);
        let parameters = self.parameters.iter();
        let parameters = parameters.map(|parameter| own(&parameter.symbol).unwrap_or(parameter));
        parameters.filter(|parameter| parameter.checked).cloned().collect()
    }

    /// The outputs of the pads, which must all be checked for a model to use
    /// them, as it cannot tell which it goes without.
    pub fn checked_outputs(&self) -> Result<Outputs, String> {
        let unchecked = self.outputs.kinds.iter().find(|(_, output)| {
            !output.checked || output.levels.iter().any(|levels| !levels.checked)
        });
        match unchecked {
            Some((kind, _)) => Err(format!("{}'s output {kind} is not checked", self.name)),
            None => Ok(self.outputs.clone()),
        }
    }

    /// The outputs of the pads of `part`, as for [`Chip::checked_outputs`].
    pub fn checked_outputs_of(&self, part: &Part) -> Result<Outputs, String> {
        let mut outputs = self.checked_outputs()?;
        if let Some(own) = part.output.as_ref().and_then(|kind| outputs.kinds.get(kind)) {
            outputs.kinds.insert(STANDARD.to_owned(), own.clone());
        }
        Ok(outputs)
    }

    /// The parameter with the datasheet's `symbol`, such as `"tRSTTEMPO"`.
    pub fn parameter(&self, symbol: &str) -> Option<&Parameter> {
        self.parameters.iter().find(|parameter| parameter.symbol == symbol)
    }

    /// What is not checked: one line for each entry, such as `"peripheral
    /// CRC"` or `"register USART2.ISR"`. A register is listed only where its
    /// peripheral is checked.
    pub fn unchecked(&self) -> Vec<String> {
        let mut unchecked = Vec::new();
        if !self.core.checked() {
            unchecked.push("core".to_owned());
        }
        if self.alternative_core.as_ref().is_some_and(|core| !core.checked()) {
            unchecked.push("alternative core".to_owned());
        }
        for memory in self.memories.iter().filter(|memory| !memory.checked) {
            unchecked.push(format!("memory {}", memory.name));
        }
        for part in self.parts.iter().filter(|part| !part.checked) {
            unchecked.push(format!("part {}", part.name));
        }
        for part in &self.parts {
            for own in part.parameters.iter().filter(|own| !own.checked) {
                unchecked.push(format!("parameter {} of part {}", own.symbol, part.name));
            }
        }
        for peripheral in &self.peripherals {
            if !peripheral.checked {
                unchecked.push(format!("peripheral {}", peripheral.name));
                continue;
            }
            for register in peripheral.registers.iter().filter(|register| !register.checked) {
                unchecked.push(format!("register {}.{}", peripheral.name, register.name));
            }
        }
        for shared in self.shared.iter().filter(|shared| !shared.register.checked) {
            unchecked.push(format!("shared register {}", shared.register.name));
        }
        for pad in self.pads.iter().filter(|pad| !pad.checked) {
            unchecked.push(format!("pad {}", pad.name));
        }
        for pad in &self.pads {
            for thresholds in pad.thresholds.iter().filter(|thresholds| !thresholds.checked) {
                unchecked.push(format!("thresholds of pad {} from {} V", pad.name, thresholds.vcc));
            }
        }
        for supply in self.supplies.iter().filter(|supply| !supply.checked) {
            unchecked.push(format!("supply {}", supply.name));
        }
        for package in self.packages.iter().filter(|package| !package.checked) {
            unchecked.push(format!("package {}", package.name));
        }
        for fuse in self.fuses.iter().filter(|fuse| !fuse.checked) {
            unchecked.push(format!("fuse {}", fuse.name));
        }
        for lock in self.locks.iter().filter(|lock| !lock.checked) {
            unchecked.push(format!("lock {}", lock.name));
        }
        for thresholds in self.thresholds.iter().filter(|thresholds| !thresholds.checked) {
            unchecked.push(format!("thresholds from {} V", thresholds.vcc));
        }
        for (signal, thresholds) in &self.signal_thresholds {
            for thresholds in thresholds.iter().filter(|thresholds| !thresholds.checked) {
                unchecked.push(format!("thresholds of {signal} from {} V", thresholds.vcc));
            }
        }
        for (register, thresholds) in &self.alternative_thresholds {
            for thresholds in thresholds.iter().filter(|thresholds| !thresholds.checked) {
                unchecked.push(format!("thresholds of {register} from {} V", thresholds.vcc));
            }
        }
        for (kind, output) in &self.outputs.kinds {
            if !output.checked {
                unchecked.push(format!("output {kind}"));
            }
            for levels in output.levels.iter().filter(|levels| !levels.checked) {
                unchecked.push(format!("output {kind} at {} V", levels.vcc));
            }
        }
        for parameter in self.parameters.iter().filter(|parameter| !parameter.checked) {
            unchecked.push(format!("parameter {}", parameter.symbol));
        }
        unchecked
    }
}

/// Read a chip from its family file, the kind files of its peripherals, each
/// with its name, and its chip file.
pub fn load(family: &str, kinds: &[(&str, &str)], chip: &str) -> Result<Chip, Error> {
    let family: file::Family = parse("the family file", family)?;
    let family = Family::check(family)?;
    let mut checked_kinds = BTreeMap::new();
    for &(name, text) in kinds {
        let file = format!("kind file {name}");
        let kind = family.kind_check(&file, parse(&file, text)?)?;
        if checked_kinds.insert(name, kind).is_some() {
            return Err(Error { file, message: "given twice".into() });
        }
    }
    let chip: file::Chip = parse("the chip file", chip)?;
    Loader { family: &family, kinds: &checked_kinds }.chip(&chip)
}

fn parse<T: serde::de::DeserializeOwned>(file: &str, text: &str) -> Result<T, Error> {
    toml::from_str(text)
        .map_err(|error| Error { file: file.into(), message: error.to_string().trim_end().into() })
}

fn invalid<T>(file: &str, message: impl Into<String>) -> Result<T, Error> {
    Err(Error { file: file.into(), message: message.into() })
}

const FAMILY: &str = "the family file";
const CHIP: &str = "the chip file";

/// The letter or the digit of the port and the bit of a pad named as an STM32's
/// PA2 or an MSP430's P1.3 is.
fn pad_of_port(pad: &str) -> Option<(&str, u32)> {
    let rest = pad.strip_prefix('P')?;
    let (letter, bit) = rest.split_at_checked(1)?;
    let bit = match letter.as_bytes()[0] {
        b'A'..=b'Z' => bit,
        b'0'..=b'9' => bit.strip_prefix('.')?,
        _ => return None,
    };
    Some((letter, bit.parse().ok().filter(|&bit| bit < 32)?))
}

/// What a family's `pad`, such as `"PIO{port}_{bit}"`, has before the port and
/// between the port and the bit. One such as `"GPIO{bit}"`, of a family with a
/// single port, has nothing between.
fn pad_split(names: &str) -> Option<(&str, Option<&str>)> {
    let names = names.strip_suffix("{bit}")?;
    let (before, between) = match names.split_once("{port}") {
        Some((before, between)) => (before, Some(between)),
        None => (names, None),
    };
    let is_plain = |text: &str| !text.contains(['{', '}']);
    let is_told_apart = !between.unwrap_or(before).is_empty();
    (is_told_apart && is_plain(before) && between.is_none_or(is_plain)).then_some((before, between))
}

/// The number of the port and the bit of `pad`, named as `names` says. A single
/// port has the number 0.
fn pad_of_names<'a>(names: &str, pad: &'a str) -> Option<(&'a str, u32)> {
    let (before, between) = pad_split(names)?;
    let rest = pad.strip_prefix(before)?;
    let (port, bit) = between.map_or(Some(("0", rest)), |between| rest.split_once(between))?;
    let is_number = |text: &str| {
        !text.is_empty()
            && text.bytes().all(|byte| byte.is_ascii_digit())
            && (text == "0" || !text.starts_with('0'))
    };
    let named = is_number(port) && is_number(bit);
    Some((port, bit.parse().ok().filter(|_| named)?))
}

/// A family file whose rules make sense.
struct Family {
    file: file::Family,
}

/// A kind file that fits its family.
struct Kind {
    file: file::Kind,
    widths: Vec<u32>,
}

impl Family {
    fn check(file: file::Family) -> Result<Family, Error> {
        if !file.spaces.contains(&file.registers_in) {
            return invalid(
                FAMILY,
                format!("registers_in names {}, not a space", file.registers_in),
            );
        }
        size_check(FAMILY, "register_size", file.register_size)?;
        widths_check(FAMILY, "widths", &file.widths, file.register_size)?;
        if let Some(port) = &file.port
            && !port.contains("{port}")
            && file.port_bits.is_none()
        {
            return invalid(FAMILY, format!("port {port:?} has no {{port}}, and no port_bits"));
        }
        if let Some(pad) = &file.pad
            && pad_split(pad).is_none()
        {
            return invalid(
                FAMILY,
                format!("pad {pad:?} is not {{port}}, then {{bit}} at its end"),
            );
        }
        if let (Some(pad), Some(port)) = (&file.pad, &file.port)
            && port.contains("{port}")
            && !pad.contains("{port}")
        {
            return invalid(FAMILY, format!("pad {pad:?} has no {{port}}, but port {port:?} has"));
        }
        if matches!(file.port_bits, Some(0) | Some(33..)) {
            return invalid(FAMILY, "a port has 1 to 32 port_bits");
        }
        if let Some((symbol, _)) = file.symbols.iter().find(|(_, text)| text.trim().is_empty()) {
            return invalid(FAMILY, format!("symbols has no description of {symbol}"));
        }
        for (id, file::Document { revision, title, url }) in &file.document {
            if [revision, title].iter().any(|text| text.trim().is_empty()) {
                return invalid(FAMILY, format!("document {id} has no revision or no title"));
            }
            if !url.starts_with("https://") && !url.starts_with("http://") {
                return invalid(FAMILY, format!("document {id} has {url:?}, which is no URL"));
            }
        }
        Ok(Family { file })
    }

    fn kind_check(&self, name: &str, file: file::Kind) -> Result<Kind, Error> {
        let widths = file.widths.clone().unwrap_or_else(|| self.file.widths.clone());
        widths_check(name, "widths", &widths, 32)?;
        if let file::Interrupts::ByVariant(names) = &file.interrupts
            && !names.keys().eq(file.variants.iter().collect::<BTreeSet<_>>())
        {
            return invalid(name, "the interrupts by variant are not those of its variants");
        }
        for (register, entry) in &file.register {
            let size = entry.size.unwrap_or(self.file.register_size);
            size_check(name, register, size)?;
            widths_check(name, register, entry.widths.as_ref().unwrap_or(&widths), size)?;
            reset(name, register, &entry.reset, size)?;
            bits(name, register, entry.bits, size)?;
            for variant in entry.variants.iter().flatten() {
                if !file.variants.contains(variant) {
                    return invalid(name, format!("{register} is in {variant}, not a variant"));
                }
            }
            if let Some(file::Offset::ByVariant(offsets)) = &entry.offset {
                if file.variants.is_empty() {
                    return invalid(
                        name,
                        format!("{register} has an offset by variant, but the kind has none"),
                    );
                }
                if let Some(variant) = offsets.keys().find(|v| !file.variants.contains(*v)) {
                    return invalid(
                        name,
                        format!("{register} has an offset in {variant}, not a variant"),
                    );
                }
                let in_variant = |variant: &String| {
                    entry.variants.as_ref().is_none_or(|vs| vs.contains(variant))
                };
                if let Some(variant) = offsets.keys().find(|variant| !in_variant(variant)) {
                    return invalid(
                        name,
                        format!("{register} has an offset in {variant}, which it is not in"),
                    );
                }
                let mut variants = file.variants.iter();
                if let Some(variant) =
                    variants.find(|variant| in_variant(variant) && !offsets.contains_key(*variant))
                {
                    return invalid(name, format!("{register} has no offset in {variant}"));
                }
            }
        }
        Ok(Kind { file, widths })
    }

    /// The byte names of a register, where the family names them.
    fn byte_names(&self, file: &str, name: &str, size: u32) -> Result<Vec<String>, Error> {
        let names = &self.file.byte_names;
        let bytes = (size / 8) as usize;
        if names.is_empty() || bytes == 1 {
            return Ok(Vec::new());
        }
        if bytes > names.len() {
            return invalid(file, format!("{name} has more bytes than the family names"));
        }
        Ok(names[..bytes].iter().map(|suffix| format!("{name}{suffix}")).collect())
    }
}

/// A register's size, which has to be a whole number of bytes, up to 32
/// bits.
fn size_check(file: &str, what: &str, size: u32) -> Result<(), Error> {
    match size {
        8 | 16 | 24 | 32 => Ok(()),
        _ => invalid(file, format!("{what} has {size} bits, not 8, 16, 24 or 32")),
    }
}

fn widths_check(file: &str, what: &str, widths: &[u32], size: u32) -> Result<(), Error> {
    if widths.is_empty() {
        return invalid(file, format!("{what} takes no access widths"));
    }
    match widths.iter().find(|&&width| !matches!(width, 8 | 16 | 32) || width > size) {
        Some(width) => invalid(file, format!("{what} cannot take {width}-bit accesses")),
        None => Ok(()),
    }
}

/// The address of the peripheral `name`'s `register`: `offset` from its base,
/// or where the chip file places it by name.
fn address(
    name: &str,
    peripheral: &file::Peripheral,
    register: &str,
    offset: Option<u32>,
) -> Result<u32, Error> {
    Ok(match offset {
        Some(offset) => {
            let Some(base) = peripheral.base else {
                return invalid(CHIP, format!("{name} has no base for {register}"));
            };
            if peripheral.at.contains_key(register) {
                return invalid(CHIP, format!("{name} places {register}, which has an offset"));
            }
            match base.checked_add(offset) {
                Some(address) => address,
                None => return invalid(CHIP, format!("{name}'s {register} is past 4 GB")),
            }
        }
        None => match peripheral.at.get(register) {
            Some(&address) => address,
            None => return invalid(CHIP, format!("{name} does not place {register}")),
        },
    })
}

/// The clock gate of the peripheral `name`, if it has one.
fn gate(name: &str, peripheral: &file::Peripheral) -> Result<Option<Gate>, Error> {
    Ok(match &peripheral.gate {
        None => None,
        Some(gate) => {
            let Some((owner, register)) = gate.register.split_once('.') else {
                return invalid(CHIP, format!("{name}'s gate {} is not P.R", gate.register));
            };
            let on_when_set = match gate.off_when {
                0 => true,
                1 => false,
                other => return invalid(CHIP, format!("{name}'s gate is off when {other}")),
            };
            Some(Gate {
                peripheral: owner.into(),
                register: register.into(),
                bit: gate.bit,
                on_when_set,
                on_at_reset: gate.reset,
            })
        }
    })
}

/// The bits a file says a register of `size` bits has, if it says.
fn bits(file: &str, register: &str, bits: Option<u64>, size: u32) -> Result<Option<u32>, Error> {
    match bits.map(|bits| (bits, u32::try_from(bits))) {
        None => Ok(None),
        Some((_, Ok(bits))) if bits & !all(size) == 0 => Ok(Some(bits)),
        Some((bits, _)) => {
            invalid(file, format!("{register}'s bits {bits:#x} are over {size} bits"))
        }
    }
}

/// Every bit of a register of `size` bits.
fn all(size: u32) -> u32 {
    if size == 32 { u32::MAX } else { (1 << size) - 1 }
}

/// A reset value as a file writes it, for a register of `size` bits.
fn reset(file: &str, register: &str, reset: &file::Reset, size: u32) -> Result<Reset, Error> {
    let all = all(size);
    match reset {
        file::Reset::Value(value) => match u32::try_from(*value) {
            Ok(value) if value & !all == 0 => Ok(Reset { value, defined: all }),
            _ => invalid(file, format!("{register}'s reset value {value:#x} has over {size} bits")),
        },
        file::Reset::Pattern(text) => {
            let (digits, radix) = if let Some(digits) = text.strip_prefix("0x") {
                (digits, 16)
            } else if let Some(digits) = text.strip_prefix("0b") {
                (digits, 2)
            } else {
                ("", 0)
            };
            let bits = if radix == 16 { 4 } else { 1 };
            let digits: Vec<char> = digits.chars().filter(|&c| c != '_').collect();
            let wrong = || {
                invalid(
                    file,
                    format!(
                        "{register}'s reset value {text:?} is not 0x and {} hexadecimal digits or \
                         X, or 0b and {size} binary digits or X",
                        size / 4
                    ),
                )
            };
            if radix == 0 || digits.len() as u32 * bits != size {
                return wrong();
            }
            let (mut value, mut defined) = (0, 0);
            for digit in digits {
                let (digit, mask) = match digit {
                    'X' => (0, 0),
                    digit => match digit.to_digit(radix) {
                        Some(digit) => (digit, (1 << bits) - 1),
                        None => return wrong(),
                    },
                };
                value = value << bits | digit;
                defined = defined << bits | mask;
            }
            Ok(Reset { value, defined })
        }
    }
}

/// Whether `name` is `pattern` with a number in the place of `{i}`.
/// The fields of `what`, a fuse byte, a lock byte or a register of `size` bits,
/// in the order of their bits, which none of them shares with another.
fn fields(
    what: &str,
    written: &BTreeMap<String, file::Bits>,
    size: u32,
) -> Result<Vec<Field>, Error> {
    let mut fields: Vec<Field> = Vec::new();
    let mut taken = 0;
    for (name, bits) in written {
        let field = field(what, name, bits, size)?;
        if taken & field.mask() != 0 {
            return invalid(CHIP, format!("{what}'s {name} overlaps another"));
        }
        taken |= field.mask();
        fields.push(field);
    }
    fields.sort_by_key(|field| field.bit);
    Ok(fields)
}

/// The fields of a register of `size` bits, which are among its `bits` where
/// the description gives those.
fn register_fields(
    register: &str,
    written: &BTreeMap<String, file::Bits>,
    bits: Option<u32>,
    size: u32,
) -> Result<Vec<Field>, Error> {
    let fields = fields(register, written, size)?;
    let outside = |field: &&Field| bits.is_some_and(|bits| field.mask() & !bits != 0);
    match fields.iter().find(outside) {
        Some(field) => invalid(CHIP, format!("{register}'s {} is not in its bits", field.name)),
        None => Ok(fields),
    }
}

/// A field of `what` from its bits: one bit's number, or `"high:low"`.
fn field(what: &str, name: &str, bits: &file::Bits, size: u32) -> Result<Field, Error> {
    let (high, low) = match bits {
        file::Bits::One(bit) => (*bit, *bit),
        file::Bits::Range(range) => {
            let parsed = range.split_once(':').and_then(|(high, low)| {
                Some((high.trim().parse::<u32>().ok()?, low.trim().parse::<u32>().ok()?))
            });
            match parsed {
                Some((high, low)) if high > low => (high, low),
                _ => {
                    return invalid(
                        CHIP,
                        format!("{what}'s {name} is {range:?}, not \"high:low\""),
                    );
                }
            }
        }
    };
    if high >= size {
        return invalid(CHIP, format!("{what}'s {name} has bit {high}, past its {size}"));
    }
    Ok(Field { name: name.to_owned(), bit: low, width: high - low + 1 })
}

fn matches(pattern: &str, name: &str) -> bool {
    match pattern.split_once("{i}") {
        None => pattern == name,
        Some((before, after)) => name
            .strip_prefix(before)
            .and_then(|rest| rest.strip_suffix(after))
            .is_some_and(|number| !number.is_empty() && number.chars().all(|c| c.is_ascii_digit())),
    }
}

struct Loader<'a> {
    family: &'a Family,
    kinds: &'a BTreeMap<&'a str, Kind>,
}

/// The AVR core that the file describes.
fn avr(core: &file::AvrCore) -> Core {
    Core::Avr(AvrCore {
        instruction_set: core.instruction_set.clone(),
        signature: core.signature.clone(),
        vector_words: core.vector_words.unwrap_or(2),
        boot_words: core.boot_words.clone(),
        page_words: core.page_words,
        nrww_words: core.nrww_words,
        spm_lock_bits: core.spm_lock_bits,
        spm_buffer_survives_eeprom_write: core.spm_buffer_survives_eeprom_write,
        spm_ignores_other_commands: core.spm_ignores_other_commands,
        spm_erase_pages: core.spm_erase_pages.unwrap_or(1),
        serial_number: core.serial_number.map(|[first, last]| (first, last)),
        clocks: core.clocks.as_ref().map(|clocks| AvrClocks {
            cksel: clocks.cksel.clone(),
            external_max_hz: clocks.external_max_hz,
            full_swing_crystal_hz: clocks.full_swing_crystal_hz.map(|[low, high]| (low, high)),
            low_frequency_crystal_ck: clocks.low_frequency_crystal_ck,
            reset_ck: clocks.reset_ck,
            rc_by_osccal: clocks.rc_by_osccal.clone(),
        }),
        checked: core.checked,
    })
}

/// An ARMv7-M core, as its chip file gives it.
fn armv7m(core: &file::Armv7mCore) -> Result<Core, Error> {
    if !(3..=8).contains(&core.priority_bits) {
        return invalid(
            CHIP,
            format!("an ARMv7-M core has 3 to 8 priority bits, not {}", core.priority_bits),
        );
    }
    if !(1..=240).contains(&core.interrupts) {
        return invalid(
            CHIP,
            format!("an ARMv7-M core has 1 to 240 interrupts, not {}", core.interrupts),
        );
    }
    Ok(Core::Armv7m(Armv7mCore {
        cpuid: core.cpuid,
        priority_bits: core.priority_bits,
        interrupts: core.interrupts,
        dsp: core.dsp,
        fpu: core.fpu,
        mpu: core.mpu,
        bit_band: core.bit_band,
        systick: core
            .systick
            .as_ref()
            .map(|systick| Systick { divider: systick.divider, calibration: systick.calibration }),
        reset_hz: core.reset_hz,
        checked: core.checked,
    }))
}

/// An ARMv8-M core, as its chip file gives it. The limits are those of the
/// Cortex-M33, 100230 0004-00 section A1.3.
fn armv8m(core: &file::Armv8mCore) -> Result<Core, Error> {
    if !(3..=8).contains(&core.priority_bits) {
        return invalid(
            CHIP,
            format!("an ARMv8-M core has 3 to 8 priority bits, not {}", core.priority_bits),
        );
    }
    if !(1..=480).contains(&core.interrupts) {
        return invalid(
            CHIP,
            format!("an ARMv8-M core has 1 to 480 interrupts, not {}", core.interrupts),
        );
    }
    let secure_mpu = core.security.iter().map(|security| security.mpu_regions);
    for regions in secure_mpu.chain([core.mpu_regions]) {
        if ![0, 4, 8, 12, 16].contains(&regions) {
            return invalid(
                CHIP,
                format!("an ARMv8-M core's MPU has 0, 4, 8, 12 or 16 regions, not {regions}"),
            );
        }
    }
    if let Some(security) = &core.security
        && ![0, 4, 8].contains(&security.sau_regions)
    {
        return invalid(
            CHIP,
            format!("an ARMv8-M core's SAU has 0, 4 or 8 regions, not {}", security.sau_regions),
        );
    }
    Ok(Core::Armv8m(Armv8mCore {
        cpuid: core.cpuid,
        priority_bits: core.priority_bits,
        interrupts: core.interrupts,
        dsp: core.dsp,
        fpu: core.fpu,
        mpu_regions: core.mpu_regions,
        security: core.security.as_ref().map(|security| Security {
            sau_regions: security.sau_regions,
            mpu_regions: security.mpu_regions,
        }),
        systick: core
            .systick
            .as_ref()
            .map(|systick| Systick { divider: systick.divider, calibration: systick.calibration }),
        reset_hz: core.reset_hz,
        checked: core.checked,
    }))
}

/// The addresses of an ARMv6-M core's I/O port.
fn io_port(core: &file::ArmCore) -> Result<Option<(u32, u32)>, Error> {
    let port = core.io_port.map(|[first, last]| (first, last));
    if let Some((first, last)) = port
        && first > last
    {
        return invalid(
            "the chip file",
            format!("the core's I/O port ends at {last:#010x}, before its start at {first:#010x}"),
        );
    }
    Ok(port)
}

/// A Hazard3, as its chip file gives it.
fn hazard3(core: &file::Hazard3Core) -> Result<Core, Error> {
    if !(1..=512).contains(&core.interrupts) {
        return invalid(
            CHIP,
            format!("a Hazard3 has 1 to 512 interrupts, not {}", core.interrupts),
        );
    }
    let &file::Hazard3Core { reset_vector, mtvec, interrupts, reset_hz, checked } = core;
    Ok(Core::Hazard3(Hazard3Core { reset_vector, mtvec, interrupts, reset_hz, checked }))
}

/// A core, as its chip file gives it.
fn core(core: &file::Core) -> Result<Core, Error> {
    Ok(match core {
        file::Core::Arm(core) => Core::Arm(ArmCore {
            cpuid: core.cpuid,
            priority_bits: core.priority_bits,
            interrupts: core.interrupts,
            vtor: core.vtor,
            multiply_cycles: core.multiply_cycles,
            io_port: io_port(core)?,
            systick: core.systick.as_ref().map(|systick| Systick {
                divider: systick.divider,
                calibration: systick.calibration,
            }),
            reset_hz: core.reset_hz,
            checked: core.checked,
        }),
        file::Core::Armv7m(core) => armv7m(core)?,
        file::Core::Armv8m(core) => armv8m(core)?,
        file::Core::Avr(core) => avr(core),
        file::Core::W65c02s(core) => Core::W65c02s(W65c02sCore { checked: core.checked }),
        file::Core::Stm8(core) => {
            Core::Stm8(Stm8Core { sp_reset: core.sp_reset, checked: core.checked })
        }
        file::Core::Msp430(core) => Core::Msp430(Msp430Core { checked: core.checked }),
        file::Core::Msp430x(core) => Core::Msp430x(Msp430Core { checked: core.checked }),
        file::Core::Hazard3(core) => hazard3(core)?,
        file::Core::QingkeV2a(core) => {
            Core::QingkeV2a(QingkeV2aCore { reset_hz: core.reset_hz, checked: core.checked })
        }
        file::Core::EspRv(core) => Core::EspRv(EspRvCore {
            reset_vector: core.reset_vector,
            reset_hz: core.reset_hz,
            checked: core.checked,
        }),
    })
}

impl Loader<'_> {
    fn chip(&self, chip: &file::Chip) -> Result<Chip, Error> {
        let core = core(&chip.core)?;
        let alternative_core = chip.alternative_core.as_ref().map(self::core).transpose()?;
        let memories = self.memories(chip)?;
        let cores: Vec<_> = iter::once(&core).chain(&alternative_core).collect();
        let peripherals = chip.peripheral.iter();
        let peripherals = peripherals.map(|(name, given)| self.peripheral(name, given, &cores));
        let peripherals = peripherals.collect::<Result<_, _>>()?;
        let shared = self.shared(chip)?;
        let pads = self.pads(chip)?;
        let supplies = supplies(chip)?;
        let packages = self.packages(chip)?;
        let bare_pads = self.bare_pads(chip, &packages)?;
        let fuses = self.fuses("fuse", &chip.fuse)?;
        let locks = self.fuses("lock", &chip.lock)?;
        let mut signal_thresholds = BTreeMap::new();
        for (signal, given) in &chip.signal_thresholds {
            if !self.reads(chip, signal) {
                return invalid(CHIP, format!("thresholds of {signal}, which is not a signal"));
            }
            let given = thresholds(&format!("thresholds of {signal}"), given)?;
            signal_thresholds.insert(signal.clone(), given);
        }
        let mut alternative_thresholds = BTreeMap::new();
        for (register, given) in &chip.alternative_thresholds {
            let given = thresholds(&format!("thresholds of {register}"), given)?;
            alternative_thresholds.insert(register.clone(), given);
        }
        let thresholds = thresholds("thresholds", &chip.thresholds)?;
        let outputs = output::outputs(chip)?;
        let resistances = resistances(&chip.parameter, &outputs)?;
        let mut parameters = parameters(&chip.parameter, &self.family.file.symbols)?;
        let parts = self.parts(chip, &memories, &fuses, &locks, &supplies, &parameters)?;
        parameters.extend(resistances);
        parameters.sort_by(|a, b| a.symbol.cmp(&b.symbol));
        let chip = Chip {
            name: chip.name.clone(),
            documents: documents(&chip.documents, &self.family.file)?,
            revisions: revisions(&chip.revisions)?,
            core,
            alternative_core,
            memories,
            parts,
            peripherals,
            shared,
            pads,
            bare_pads,
            supplies,
            packages,
            fuses,
            locks,
            thresholds,
            signal_thresholds,
            alternative_thresholds,
            outputs,
            parameters,
        };
        check_shares(&chip)?;
        check_overlaps(&chip)?;
        gates_check(&chip)?;
        Ok(chip)
    }

    fn memories(&self, chip: &file::Chip) -> Result<Vec<Memory>, Error> {
        let spaces = &self.family.file.spaces;
        let mut memories = Vec::new();
        for (name, memory) in &chip.memory {
            let space = match (&memory.space, &spaces[..]) {
                (Some(space), _) if spaces.contains(space) => space.clone(),
                (Some(space), _) => {
                    return invalid(CHIP, format!("memory {name} is in {space}, not a space"));
                }
                (None, [only]) => only.clone(),
                (None, _) => return invalid(CHIP, format!("memory {name} names no space")),
            };
            if memory.size.is_none() && chip.part.values().any(|p| !p.memory.contains_key(name)) {
                return invalid(CHIP, format!("memory {name} has no size, and not every part has"));
            }
            if memory.size.is_none() && chip.part.is_empty() {
                return invalid(CHIP, format!("memory {name} has no size, and there are no parts"));
            }
            memories.push(Memory {
                name: name.clone(),
                space,
                start: memory.start,
                size: memory.size,
                checked: memory.checked,
            });
        }
        Ok(memories)
    }

    fn parts(
        &self,
        chip: &file::Chip,
        memories: &[Memory],
        fuses: &[Fuse],
        locks: &[Fuse],
        supplies: &[Supply],
        parameters: &[Parameter],
    ) -> Result<Vec<Part>, Error> {
        let mut parts = Vec::new();
        for (name, part) in &chip.part {
            if !chip.package.contains_key(&part.package) {
                return invalid(
                    CHIP,
                    format!("part {name} comes in {}, not a package", part.package),
                );
            }
            for memory in part.memory.keys() {
                if !memories.iter().any(|m| &m.name == memory) {
                    return invalid(CHIP, format!("part {name} sizes {memory}, not a memory"));
                }
            }
            for (what, values, bytes) in
                [("fuse", &part.fuses, fuses), ("lock", &part.locks, locks)]
            {
                for (byte, &value) in values {
                    let Some(described) = bytes.iter().find(|described| &described.name == byte)
                    else {
                        return invalid(
                            CHIP,
                            format!("part {name} ships {what} {byte}, which the chip lacks"),
                        );
                    };
                    if u64::from(value) >> described.size != 0 {
                        return invalid(
                            CHIP,
                            format!(
                                "part {name} ships {what} {byte} as more than {} bits",
                                described.size
                            ),
                        );
                    }
                }
            }
            let ranges = part_supplies(name, part, supplies)?;
            parts.push(Part {
                name: name.clone(),
                package: part.package.clone(),
                memory: part.memory.clone(),
                fuses: part.fuses.clone(),
                locks: part.locks.clone(),
                speeds: part_speeds(name, part, supplies, &ranges)?,
                supplies: ranges,
                parameters: part_parameters(name, part, parameters, &self.family.file.symbols)?,
                output: part_output(name, part, chip)?,
                checked: part.checked,
            });
        }
        Ok(parts)
    }

    fn peripheral(
        &self,
        name: &str,
        peripheral: &file::Peripheral,
        cores: &[&Core],
    ) -> Result<Peripheral, Error> {
        let Some(kind) = self.kinds.get(&peripheral.kind[..]) else {
            return invalid(
                CHIP,
                format!("{name} is a {}, which has no kind file", peripheral.kind),
            );
        };
        match (&peripheral.variant, kind.file.variants.is_empty()) {
            (None, false) => return invalid(CHIP, format!("{name} names none of its variants")),
            (Some(variant), true) => {
                return invalid(
                    CHIP,
                    format!("{name} is a {variant}, but its kind has no variants"),
                );
            }
            (Some(variant), false) if !kind.file.variants.contains(variant) => {
                return invalid(CHIP, format!("{name} is a {variant}, not a variant of its kind"));
            }
            _ => {}
        }

        let n = match &peripheral.n {
            None => None,
            Some(file::N::Number(number)) => Some(number.to_string()),
            Some(file::N::Letter(letter))
                if letter.len() == 1 && letter.chars().all(|c| c.is_ascii_uppercase()) =>
            {
                Some(letter.clone())
            }
            Some(file::N::Letter(letter)) => {
                return invalid(CHIP, format!("{name}'s n {letter:?} is not a number or a letter"));
            }
        };
        let mut registers = self.registers(name, peripheral, kind, n.as_deref())?;
        match (peripheral.base, peripheral.size) {
            (None, Some(_)) => return invalid(CHIP, format!("{name} has a size but no base")),
            (Some(base), Some(size)) if u64::from(base) + u64::from(size) > 1 << 32 => {
                return invalid(CHIP, format!("{name}'s block is past 4 GB"));
            }
            _ => {}
        }
        if let Some(repeat) = peripheral.repeat {
            let (Some(base), Some(size)) = (peripheral.base, peripheral.size) else {
                return invalid(CHIP, format!("{name} repeats, but has no base and size"));
            };
            if repeat == 0 || size % repeat != 0 {
                return invalid(CHIP, format!("{name}'s size is not a multiple of {repeat:#x}"));
            }
            let end = u64::from(base) + u64::from(repeat);
            if let Some(register) = registers.iter().find(|register| {
                register.address < base
                    || u64::from(register.address) + u64::from(register.size / 8) > end
            }) {
                return invalid(
                    CHIP,
                    format!("{name}'s {} is past the first {repeat:#x} bytes", register.name),
                );
            }
        }
        if peripheral.clock == Some(0) {
            return invalid(CHIP, format!("{name}'s clock is 0 Hz"));
        }
        registers.sort_by_key(|register| register.address);

        let interrupts = self.interrupts(name, peripheral, kind, cores)?;

        let gate = gate(name, peripheral)?;

        Ok(Peripheral {
            name: name.into(),
            kind: peripheral.kind.clone(),
            variant: peripheral.variant.clone(),
            n,
            base: peripheral.base,
            size: peripheral.size,
            repeat: peripheral.repeat,
            shares: peripheral.shares.clone(),
            clock: peripheral.clock,
            interrupts,
            gate,
            registers,
            checked: peripheral.checked,
        })
    }

    /// The registers of the peripheral `name`, as its kind and its entry in
    /// the chip file place them, in the kind file's order.
    fn registers(
        &self,
        name: &str,
        peripheral: &file::Peripheral,
        kind: &Kind,
        n: Option<&str>,
    ) -> Result<Vec<Register>, Error> {
        let mut placed_by_name = BTreeSet::new();
        let mut uses_n = false;
        let mut registers = Vec::new();
        for (pattern, entry) in &kind.file.register {
            let in_variant = match (&entry.variants, &peripheral.variant) {
                (Some(variants), Some(variant)) => variants.contains(variant),
                _ => true,
            };
            if !in_variant {
                continue;
            }
            let register = if pattern.contains("{n}") {
                uses_n = true;
                let Some(n) = n else {
                    return invalid(CHIP, format!("{name} has no n for its register {pattern}"));
                };
                pattern.replace("{n}", n)
            } else {
                pattern.clone()
            };
            let offset = match (&entry.offset, &peripheral.variant) {
                (None, _) => None,
                (Some(file::Offset::All(offset)), _) => Some(*offset),
                // The kind file is checked to give an offset in every variant
                // of the register.
                (Some(file::Offset::ByVariant(offsets)), Some(variant)) => Some(offsets[variant]),
                (Some(file::Offset::ByVariant(_)), None) => {
                    unreachable!("a kind with offsets by variant has variants")
                }
            };
            let address = address(name, peripheral, &register, offset)?;
            if offset.is_none() {
                placed_by_name.insert(register.clone());
            }
            let size = entry.size.unwrap_or(self.family.file.register_size);
            let written = peripheral.reset.get(&register).unwrap_or(&entry.reset);
            let full_name = format!("{name}.{register}");
            let reset = reset(CHIP, &full_name, written, size)?;
            let written = peripheral.bits.get(&register).copied().or(entry.bits);
            let bits = bits(CHIP, &full_name, written, size)?;
            let numbered = |name: &String| name.replace("{n}", n.unwrap_or("{n}"));
            let written = entry.fields.iter().map(|(name, bits)| (numbered(name), bits.clone()));
            let fields = register_fields(&full_name, &written.collect(), bits, size)?;
            let end = u64::from(address) + u64::from(size / 8);
            if let (Some(base), Some(block)) = (peripheral.base, peripheral.size)
                && (address < base || end > u64::from(base) + u64::from(block))
            {
                return invalid(CHIP, format!("{name}'s {register} is outside its block"));
            }
            registers.push(Register {
                byte_names: self.family.byte_names(CHIP, &register, size)?,
                name: register,
                address,
                size,
                reset,
                bits,
                fields,
                widths: entry.widths.clone().unwrap_or_else(|| kind.widths.clone()),
                checked: entry.checked && peripheral.checked,
            });
        }
        if let Some(register) = peripheral.at.keys().find(|r| !placed_by_name.contains(*r)) {
            return invalid(
                CHIP,
                format!("{name} places {register}, which its kind does not have"),
            );
        }
        if let Some(register) =
            peripheral.reset.keys().find(|r| !registers.iter().any(|placed| &placed.name == *r))
        {
            return invalid(CHIP, format!("{name} resets {register}, which it does not have"));
        }
        if let Some(register) =
            peripheral.bits.keys().find(|r| !registers.iter().any(|placed| &placed.name == *r))
        {
            return invalid(CHIP, format!("{name} gives bits of {register}, which it lacks"));
        }
        if n.is_some() && !uses_n {
            return invalid(CHIP, format!("{name} has an n, but its kind's names have no {{n}}"));
        }
        Ok(registers)
    }

    /// The interrupts of the peripheral `name`, numbered from the family's
    /// first.
    fn interrupts(
        &self,
        name: &str,
        peripheral: &file::Peripheral,
        kind: &Kind,
        cores: &[&Core],
    ) -> Result<Vec<Interrupt>, Error> {
        let given: BTreeSet<_> = peripheral.interrupts.keys().collect();
        let names = kind.file.interrupts.of(peripheral.variant.as_deref());
        let named: BTreeSet<_> = names.iter().collect();
        if given != named {
            return invalid(
                CHIP,
                format!("{name} numbers the interrupts {given:?}, where its kind has {named:?}"),
            );
        }
        let mut interrupts = Vec::new();
        for interrupt in names {
            let entry = &peripheral.interrupts[interrupt];
            let written = entry.number();
            let Some(number) = written.checked_sub(self.family.file.interrupt_base) else {
                return invalid(CHIP, format!("{name}'s {interrupt} has number {written}"));
            };
            for core in cores {
                interrupt_check(name, interrupt, number, core)?;
            }
            let sleep_modes = &self.family.file.sleep_modes;
            if let Some(mode) = entry.wakeup().iter().find(|mode| !sleep_modes.contains(mode)) {
                return invalid(
                    CHIP,
                    format!("{name}'s {interrupt} wakes from {mode:?}, not a sleep mode"),
                );
            }
            let source = entry.source();
            if source > 31 {
                return invalid(
                    CHIP,
                    format!("{name}'s {interrupt} has its first source at bit {source}, past 31"),
                );
            }
            let wakeup = entry.wakeup().to_vec();
            interrupts.push(Interrupt { name: interrupt.clone(), number, wakeup, source });
        }
        Ok(interrupts)
    }

    fn shared(&self, chip: &file::Chip) -> Result<Vec<Shared>, Error> {
        let mut shared = Vec::new();
        for (name, entry) in &chip.shared {
            for user in &entry.by {
                if !chip.peripheral.contains_key(user) {
                    return invalid(CHIP, format!("{name} is used by {user}, not a peripheral"));
                }
            }
            if entry.by.len() < 2 {
                return invalid(CHIP, format!("{name} is shared, but by fewer than two"));
            }
            let size = entry.size.unwrap_or(self.family.file.register_size);
            size_check(CHIP, name, size)?;
            let widths = entry.widths.clone().unwrap_or_else(|| self.family.file.widths.clone());
            widths_check(CHIP, name, &widths, size)?;
            let bits = bits(CHIP, name, entry.bits, size)?;
            shared.push(Shared {
                register: Register {
                    name: name.clone(),
                    address: entry.at,
                    size,
                    reset: reset(CHIP, name, &entry.reset, size)?,
                    bits,
                    fields: register_fields(name, &entry.fields, bits, size)?,
                    widths,
                    byte_names: self.family.byte_names(CHIP, name, size)?,
                    checked: entry.checked,
                },
                by: entry.by.clone(),
            });
        }
        Ok(shared)
    }

    /// The fuse bytes, or the lock bit bytes, as `what` says.
    fn fuses(
        &self,
        what: &str,
        entries: &BTreeMap<String, file::Fuse>,
    ) -> Result<Vec<Fuse>, Error> {
        let mut fuses = Vec::new();
        let mut names = BTreeSet::new();
        for (name, fuse) in entries {
            let size = fuse.size.unwrap_or(self.family.file.register_size);
            size_check(CHIP, name, size)?;
            if u64::from(fuse.shipped) >> size != 0 {
                return invalid(CHIP, format!("{what} {name} is shipped as more than {size} bits"));
            }
            if fuses.iter().any(|other: &Fuse| other.address == fuse.at) {
                return invalid(CHIP, format!("two {what}s are at {:#x}", fuse.at));
            }
            let fields = fields(&format!("{what} {name}"), &fuse.fields, size)?;
            for field in &fields {
                if !names.insert(field.name.clone()) {
                    return invalid(CHIP, format!("there are two {what}s {}", field.name));
                }
            }
            for set in &fuse.forbidden {
                if let Some(unknown) =
                    set.iter().find(|field| !fields.iter().any(|known| known.name == **field))
                {
                    return invalid(
                        CHIP,
                        format!("{what} {name} forbids {unknown}, not its field"),
                    );
                }
            }
            fuses.push(Fuse {
                name: name.clone(),
                address: fuse.at,
                size,
                shipped: fuse.shipped,
                fields,
                forbidden: fuse.forbidden.clone(),
                checked: fuse.checked,
            });
        }
        fuses.sort_by_key(|fuse| fuse.address);
        Ok(fuses)
    }

    /// The port peripheral and bit of a pad, such as GPIOA and 2 for PA2,
    /// or, where ports are numbered, P1 and 3 for P1.3, or as the family's
    /// `pad` and `port_bits` have it.
    fn port(&self, chip: &file::Chip, pad: &str) -> Result<(String, u32), Error> {
        let family = &self.family.file;
        let (letter, bit) = match &family.pad {
            None => pad_of_port(pad).ok_or_else(|| {
                "P, a letter and a number, or P, a digit, . and a number".to_owned()
            }),
            Some(names) => {
                pad_of_names(names, pad).ok_or_else(|| format!("{names}, with a number for each"))
            }
        }
        .or_else(|names| invalid(CHIP, format!("{pad} is not {names}")))?;
        let Some(port) = &family.port else {
            return invalid(CHIP, format!("{pad} is a port's bit, but the family has no ports"));
        };
        let bits = family.port_bits.unwrap_or(32);
        if bit >= bits {
            return invalid(CHIP, format!("{pad} is beyond the {bits} bits of a port"));
        }
        // A peripheral of several ports has their bits one port after the
        // other.
        let first = match port.contains("{port}") {
            true => Some(0),
            false => letter.parse().ok().and_then(|number: u32| number.checked_mul(bits)),
        };
        let Some(first) = first else {
            return invalid(CHIP, format!("the port of {pad} has no number"));
        };
        let port = port.replace("{port}", letter);
        if !chip.peripheral.contains_key(&port) {
            return invalid(CHIP, format!("{pad} belongs to {port}, which the chip does not have"));
        }
        Ok((port, first + bit))
    }

    /// The pads that `packages` bond without an entry of their own, which
    /// are a port's bit each.
    fn bare_pads(&self, chip: &file::Chip, packages: &[Package]) -> Result<Vec<Pad>, Error> {
        let names = packages.iter().flat_map(|package| &package.pins).flat_map(|(_, pads)| pads);
        let bare: BTreeSet<&String> = names.filter(|pad| !chip.pad.contains_key(*pad)).collect();
        let mut pads = Vec::new();
        for name in bare {
            let (peripheral, bit) = self.port(chip, name)?;
            let port = Some(PortBit { peripheral, bit });
            let (functions, thresholds) = (Vec::new(), Vec::new());
            let name = name.clone();
            pads.push(Pad { name, port, functions, open_drain: false, thresholds, checked: true });
        }
        Ok(pads)
    }

    fn pads(&self, chip: &file::Chip) -> Result<Vec<Pad>, Error> {
        let mut pads = Vec::new();
        for (name, pad) in &chip.pad {
            let port = if pad.port {
                let (peripheral, bit) = self.port(chip, name)?;
                Some(PortBit { peripheral, bit })
            } else if self.port(chip, name).is_ok() {
                return invalid(CHIP, format!("pad {name} is a port's bit, but says it is not"));
            } else {
                None
            };
            // A pad of a family with alternate functions may carry signals
            // that no number selects too, such as a reset pin that the
            // option bytes select.
            if pad.af.is_none() && pad.functions.is_none() {
                return invalid(CHIP, format!("pad {name} has neither af nor functions"));
            }
            let selected = pad.af.iter().flatten().flat_map(|(&number, names)| {
                names.names().iter().map(move |name| (Some(number), name))
            });
            let other = pad.functions.iter().flatten().map(|name| (None, name));
            let written: Vec<(Option<u8>, &String)> = selected.chain(other).collect();
            let mut functions = Vec::new();
            for (af, function) in written {
                functions.push(self.function(chip, name, af, function)?);
            }
            let (open_drain, checked) = (pad.open_drain, pad.checked);
            let thresholds = thresholds(&format!("thresholds of pad {name}"), &pad.thresholds)?;
            let name = name.clone();
            pads.push(Pad { name, port, functions, open_drain, thresholds, checked });
        }
        Ok(pads)
    }

    /// Whether the chip reads a pin as `signal`: one of its own, or an input of
    /// a peripheral, with the peripheral's name before it.
    fn reads(&self, chip: &file::Chip, signal: &str) -> bool {
        let Some((peripheral, input)) = signal.split_once('.') else {
            return chip.signals.iter().any(|own| own == signal);
        };
        let Some(entry) = chip.peripheral.get(peripheral) else { return false };
        let mut signals = self.kinds[&entry.kind[..]].file.signals.iter();
        signals.any(|(pattern, direction)| {
            matches(pattern, input) && !matches!(direction, file::Direction::Out)
        })
    }

    fn function(
        &self,
        chip: &file::Chip,
        pad: &str,
        af: Option<u8>,
        function: &str,
    ) -> Result<Function, Error> {
        if let Some(number) = af
            && number > 15
        {
            return invalid(CHIP, format!("pad {pad} has alternate function {number}"));
        }
        let Some((peripheral, signal)) = function.split_once('.') else {
            if chip.signals.iter().any(|signal| signal == function) {
                return Ok(Function {
                    af,
                    peripheral: None,
                    signal: function.into(),
                    direction: None,
                });
            }
            return invalid(
                CHIP,
                format!("pad {pad} carries {function}, not a signal of the chip"),
            );
        };
        let Some(entry) = chip.peripheral.get(peripheral) else {
            return invalid(CHIP, format!("pad {pad} carries {function}, of no peripheral"));
        };
        let kind = &self.kinds[&entry.kind[..]];
        let direction = kind.file.signals.iter().find(|(pattern, _)| matches(pattern, signal));
        let Some((_, &direction)) = direction else {
            return invalid(
                CHIP,
                format!("pad {pad} carries {function}, not a signal of its kind"),
            );
        };
        Ok(Function {
            af,
            peripheral: Some(peripheral.into()),
            signal: signal.into(),
            direction: Some(match direction {
                file::Direction::In => Direction::In,
                file::Direction::Out => Direction::Out,
                file::Direction::Inout => Direction::InOut,
            }),
        })
    }

    fn packages(&self, chip: &file::Chip) -> Result<Vec<Package>, Error> {
        let mut packages = Vec::new();
        for (name, package) in &chip.package {
            let (mut pins, mut supplies) = (Vec::new(), Vec::new());
            for pin in package.pins.keys().chain(&package.unconnected) {
                if !pin_name(pin) {
                    let what = format!("package {name} has a pin {pin:?}");
                    return invalid(CHIP, format!("{what}: a pin is a number, or letters and one"));
                }
            }
            for (pin, names) in &package.pins {
                let names = names.names();
                let supplied = names.iter().filter(|name| chip.supply.contains_key(*name)).count();
                if supplied == names.len() {
                    let kind = |name: &String| chip.supply[name].role.kind();
                    if names.iter().any(|name| kind(name) != kind(&names[0])) {
                        let what = format!("pin {pin} of package {name}");
                        return invalid(CHIP, format!("{what} bonds supplies of different kinds"));
                    }
                    supplies.push((pin.clone(), names.to_vec()));
                    continue;
                }
                if supplied > 0 {
                    let what = format!("pin {pin} of package {name}");
                    return invalid(CHIP, format!("{what} carries both a pad and a supply"));
                }
                for pad in names {
                    if !chip.pad.contains_key(pad) {
                        self.port(chip, pad)?;
                    }
                }
                pins.push((pin.clone(), names.to_vec()));
            }
            pins.sort_by_cached_key(|(pin, _)| pin_order(pin));
            supplies.sort_by_cached_key(|(pin, _)| pin_order(pin));
            let mut unconnected = package.unconnected.clone();
            unconnected.sort_by_cached_key(|pin| pin_order(pin));
            if let Some(pin) = unconnected.iter().find(|pin| package.pins.contains_key(*pin)) {
                let what = format!("pin {pin} of package {name}");
                return invalid(CHIP, format!("{what} is unconnected, and carries something"));
            }
            if unconnected.windows(2).any(|pair| pair[0] == pair[1]) {
                return invalid(CHIP, format!("package {name} lists an unconnected pin twice"));
            }
            let listed = package.pins.len() + unconnected.len();
            let count = package.count;
            if count != listed {
                let what = format!("package {name} has {count} pins, and lists {listed}");
                return invalid(
                    CHIP,
                    format!("{what}: every pin carries a pad or a supply, or is unconnected"),
                );
            }
            let (name, checked) = (name.clone(), package.checked);
            packages.push(Package { name, pins, supplies, unconnected, count, checked });
        }
        Ok(packages)
    }
}

/// Refuse the `number` of the peripheral `name`'s `interrupt` if `core` has no
/// such interrupt.
fn interrupt_check(name: &str, interrupt: &str, number: u32, core: &Core) -> Result<(), Error> {
    // An MSP430's vectors are 0FFC0h to 0FFFEh, 32 of them, the last of which
    // is reset's, SLAU144K section 2.2.4. CPUX on the FR2xx has 64 from 0FF80h,
    // SLAU445I section 1.3.6.
    let vectors = match core {
        Core::Msp430(_) => Some(("an MSP430's", 31)),
        Core::Msp430x(_) => Some(("an MSP430X's", 63)),
        _ => None,
    };
    if let Some((whose, reset)) = vectors
        && number >= reset
    {
        return invalid(
            CHIP,
            format!("{name}'s {interrupt} is {number}, but {whose} are 0 to {}", reset - 1),
        );
    }
    let count = match core {
        Core::Arm(arm) => Some(arm.interrupts),
        Core::Armv7m(arm) => Some(arm.interrupts),
        Core::Armv8m(arm) => Some(arm.interrupts),
        Core::Hazard3(core) => Some(core.interrupts),
        _ => None,
    };
    if let Some(count) = count
        && number >= count
    {
        return invalid(
            CHIP,
            format!("{name}'s {interrupt} is {number}, but the core has {count}"),
        );
    }
    Ok(())
}

/// What the chip is supplied through. A supply is not a pad too.
fn supplies(chip: &file::Chip) -> Result<Vec<Supply>, Error> {
    let mut supplies = Vec::new();
    for (name, supply) in &chip.supply {
        if chip.pad.contains_key(name) {
            return invalid(CHIP, format!("{name} is both a supply and a pad"));
        }
        let &file::Supply { role, minimum, typical, maximum, ref speed, apart, ref from, checked } =
            supply;
        if apart && !role.positive() {
            return invalid(CHIP, format!("{name} is apart, but is no positive supply"));
        }
        if let Some(from) = from {
            if chip.supply.get(from).is_none_or(|supply| supply.role != Role::Capacitor) {
                let message = format!("{name} is from {from}, which is not a capacitor's pin");
                return invalid(CHIP, message);
            }
            if !apart {
                return invalid(CHIP, format!("{name} is from {from}, but is not apart"));
            }
        }
        let range = Limits { minimum, typical, maximum };
        let range = match (minimum, typical, maximum) {
            (None, None, None) => None,
            _ if role.positive() => Some(in_order(&format!("supply {name}"), range)?),
            _ => {
                return invalid(CHIP, format!("{name} has a voltage, but is no positive supply"));
            }
        };
        let speed = speed_grade(&format!("supply {name}"), speed, range)?;
        supplies.push(Supply {
            name: name.clone(),
            role,
            apart,
            from: from.clone(),
            range,
            speed,
            checked,
        });
    }
    Ok(supplies)
}

/// The speed grade of what errors name as `what`, from frequencies by
/// voltage, if there are any. It covers the supply's `range` from its
/// minimum.
fn speed_grade(
    what: &str,
    given: &BTreeMap<String, String>,
    range: Option<Limits<Voltage>>,
) -> Result<Option<SpeedGrade>, Error> {
    if given.is_empty() {
        return Ok(None);
    }
    let refused =
        |why: String| Error { file: CHIP.into(), message: format!("{what}'s speed: {why}") };
    let mut points = Vec::new();
    for (volts, clock) in given {
        let volts: Voltage = volts.parse().map_err(|why| refused(format!("{why}")))?;
        let clock: Frequency = clock.parse().map_err(|why| refused(format!("{why}")))?;
        points.push((volts, clock));
    }
    points.sort_unstable();
    let speed = SpeedGrade::new(points).map_err(refused)?;
    covers(&speed, range).map_err(refused)?;
    Ok(Some(speed))
}

/// Refuse a speed grade that says nothing of the lowest voltages in `range`.
fn covers(speed: &SpeedGrade, range: Option<Limits<Voltage>>) -> Result<(), String> {
    let Some(minimum) = range.and_then(|range| range.minimum) else {
        return Err("the supply has no minimum voltage".into());
    };
    let (from, _) = speed.points()[0];
    if from > minimum {
        return Err(format!("it is given from {from}, above the minimum, {minimum}"));
    }
    Ok(())
}

/// The speed grade of each supply for which `part`, called `name`, gives one.
/// `ranges` are those of [`part_supplies`].
fn part_speeds(
    name: &str,
    part: &file::Part,
    supplies: &[Supply],
    ranges: &BTreeMap<String, Limits<Voltage>>,
) -> Result<BTreeMap<String, SpeedGrade>, Error> {
    let mut speeds = BTreeMap::new();
    for (supply, &range) in ranges {
        let what = format!("part {name}'s supply {supply}");
        if let Some(own) = speed_grade(&what, &part.supply[supply].speed, Some(range))? {
            speeds.insert(supply.clone(), own);
            continue;
        }
        let chips = supplies.iter().find(|described| &described.name == supply);
        if let Some(speed) = chips.and_then(|chips| chips.speed.as_ref())
            && let Err(why) = covers(speed, Some(range))
        {
            return invalid(CHIP, format!("{what}'s speed: {why}"));
        }
    }
    Ok(speeds)
}

/// Whether `pin` names a pin as a package does: a number without leading
/// zeros, such as `"12"`, letters and such a number, such as a grid array's
/// `"A1"`, or letters alone, such as `"EP"` for an exposed pad. Each pin then
/// has one spelling.
fn pin_name(pin: &str) -> bool {
    let (letters, number) = pin_order(pin);
    let spelled = match number {
        0 => letters.clone(),
        number => format!("{letters}{number}"),
    };
    !pin.is_empty() && spelled == pin && letters.chars().all(|c| c.is_ascii_uppercase())
}

/// What the pins of a package are ordered by: the letters a pin's name starts
/// with, and then its number, so that 2 is before 10 and every numbered pin
/// before A1. A name without a number counts as 0.
fn pin_order(pin: &str) -> (String, u64) {
    let digits = pin.find(|c: char| c.is_ascii_digit()).unwrap_or(pin.len());
    let (letters, number) = pin.split_at(digits);
    (letters.to_owned(), number.parse().unwrap_or(0))
}

/// Refuse gates in registers the chip does not have.
/// The input thresholds that errors name as `what`, which must be in the
/// order of their supplies and lie between the rails, the low below the
/// high, at the lowest supply each is given for.
fn thresholds(what: &str, file: &[file::Thresholds]) -> Result<Vec<Thresholds>, Error> {
    let mut thresholds: Vec<Thresholds> = Vec::new();
    for given in file {
        let threshold = |t: &file::Threshold| Threshold { of_vcc: t.of_vcc, volts: t.volts };
        let (low, high) = (threshold(&given.low), threshold(&given.high));
        let vcc = given.vcc;
        // Written so that a supply or threshold that is not a number fails.
        let after = vcc > thresholds.last().map_or(0.0, |last| last.vcc);
        if !after {
            return invalid(CHIP, format!("{what} from {vcc} V are not after the last"));
        }
        let (low_at, high_at) = (low.at(vcc), high.at(vcc));
        let between = 0.0 <= low_at && low_at < high_at && high_at <= vcc;
        if !between {
            return invalid(
                CHIP,
                format!("{what} from {vcc} V do not lie between the rails, low below high"),
            );
        }
        thresholds.push(Thresholds { vcc, low, high, checked: given.checked });
    }
    Ok(thresholds)
}

/// The silicon revisions, in the order of their numbers, of which no two may
/// be the same.
fn revisions(file: &BTreeMap<String, u32>) -> Result<Vec<Revision>, Error> {
    let mut revisions: Vec<_> =
        file.iter().map(|(name, &number)| Revision { name: name.clone(), number }).collect();
    revisions.sort_by_key(|revision| revision.number);
    let same = revisions.windows(2).find(|pair| pair[0].number == pair[1].number);
    if let Some([one, other]) = same {
        return invalid(
            CHIP,
            format!("revisions {} and {} are both {:#x}", one.name, other.name, one.number),
        );
    }
    Ok(revisions)
}

/// The documents that the chip file names, each of which the family file has to
/// have.
fn documents(ids: &[String], family: &file::Family) -> Result<Vec<Document>, Error> {
    if ids.is_empty() {
        return invalid(CHIP, "documents names none");
    }
    let mut documents: Vec<Document> = Vec::new();
    for id in ids {
        let Some(file::Document { revision, title, url }) = family.document.get(id) else {
            return invalid(CHIP, format!("document {id} is not in the family file"));
        };
        if documents.iter().any(|document| document.id == *id) {
            return invalid(CHIP, format!("document {id} is given twice"));
        }
        documents.push(Document {
            id: id.clone().into(),
            revision: revision.clone().into(),
            title: title.clone().into(),
            url: url.clone().into(),
        });
    }
    Ok(documents)
}

/// The datasheet's parameters, with what `symbols` of the family file has them
/// stand for. Each needs a symbol in ASCII and at least one value, and none of
/// its values above the next.
fn parameters(
    file: &BTreeMap<String, file::Parameter>,
    symbols: &BTreeMap<String, String>,
) -> Result<Vec<Parameter>, Error> {
    let mut parameters = Vec::new();
    for (symbol, parameter) in file {
        if symbol.is_empty() || !symbol.chars().all(|c| c.is_ascii_graphic()) {
            return invalid(
                CHIP,
                format!("parameter {symbol:?} is not a symbol in ASCII, without spaces"),
            );
        }
        let Some(description) = symbols.get(symbol).cloned() else {
            let message = format!("parameter {symbol} has no description in the family's symbols");
            return invalid(CHIP, message);
        };
        let (values, conditions, checked) = match parameter {
            file::Parameter::Time(given) => {
                (Values::Time(limits(symbol, given)?), &given.conditions, given.checked)
            }
            file::Parameter::Frequency(given) => {
                (Values::Frequency(limits(symbol, given)?), &given.conditions, given.checked)
            }
            file::Parameter::Voltage(given) => {
                (Values::Voltage(limits(symbol, given)?), &given.conditions, given.checked)
            }
            file::Parameter::Resistance(given) => {
                let limits = limits(symbol, given)?;
                let values = [limits.minimum, limits.typical, limits.maximum];
                if values.contains(&Some(Resistance::ZERO)) {
                    return invalid(CHIP, format!("parameter {symbol} is a resistance of zero"));
                }
                (Values::Resistance(limits), &given.conditions, given.checked)
            }
            file::Parameter::Ratio(given) => {
                (Values::Ratio(limits(symbol, given)?), &given.conditions, given.checked)
            }
        };
        let (symbol, conditions) = (symbol.clone(), conditions.clone());
        parameters.push(Parameter { symbol, description, values, conditions, checked });
    }
    Ok(parameters)
}

/// The parameters that follow from `outputs`, which `file` may not have too.
fn resistances(
    file: &BTreeMap<String, file::Parameter>,
    outputs: &Outputs,
) -> Result<Vec<Parameter>, Error> {
    let resistances = output::resistances(outputs);
    match resistances.iter().find(|resistance| file.contains_key(&resistance.symbol)) {
        Some(Parameter { symbol, .. }) => {
            invalid(CHIP, format!("parameter {symbol} follows from the outputs"))
        }
        None => Ok(resistances),
    }
}

/// The parameters for which `part`, called `name`, gives its own values. They
/// have to be `parameters` of the chip, of the same quantity.
fn part_parameters(
    name: &str,
    part: &file::Part,
    parameters: &[Parameter],
    symbols: &BTreeMap<String, String>,
) -> Result<Vec<Parameter>, Error> {
    let chips = |symbol: &str| parameters.iter().find(|parameter| parameter.symbol == symbol);
    if let Some(symbol) = part.parameter.keys().find(|symbol| chips(symbol).is_none()) {
        let message = format!("part {name} has a parameter {symbol}, which the chip lacks");
        return invalid(CHIP, message);
    }
    let own = self::parameters(&part.parameter, symbols)?;
    for Parameter { symbol, values, .. } in &own {
        let Some(chips) = chips(symbol) else { continue };
        let (quantity, chips) = (values.quantity(), chips.values.quantity());
        if quantity != chips {
            let message =
                format!("part {name} has {symbol} as a {quantity}, the chip as a {chips}");
            return invalid(CHIP, message);
        }
    }
    Ok(own)
}

/// The kind of output that `part`, called `name`, has in place of the chip's
/// [`STANDARD`].
fn part_output(name: &str, part: &file::Part, chip: &file::Chip) -> Result<Option<String>, Error> {
    match &part.output {
        Some(kind) if !chip.output.contains_key(kind) => {
            invalid(CHIP, format!("part {name} has the output {kind}, which is not given"))
        }
        kind => Ok(kind.clone()),
    }
}

/// The range of each supply for which `part`, called `name`, gives values,
/// with the chip's where it gives none.
fn part_supplies(
    name: &str,
    part: &file::Part,
    supplies: &[Supply],
) -> Result<BTreeMap<String, Limits<Voltage>>, Error> {
    let mut ranges = BTreeMap::new();
    for (supply, given) in &part.supply {
        let Some(described) = supplies.iter().find(|described| &described.name == supply) else {
            return invalid(
                CHIP,
                format!("part {name} has a range for supply {supply}, which the chip lacks"),
            );
        };
        if !described.role.positive() {
            return invalid(CHIP, format!("{supply} has a voltage, but is no positive supply"));
        }
        let chips = described.range;
        let range = Limits {
            minimum: given.minimum.or(chips.and_then(|range| range.minimum)),
            typical: given.typical.or(chips.and_then(|range| range.typical)),
            maximum: given.maximum.or(chips.and_then(|range| range.maximum)),
        };
        ranges.insert(supply.clone(), in_order(&format!("part {name}'s supply {supply}"), range)?);
    }
    Ok(ranges)
}

/// The values of the parameter `symbol`: at least one, and none above the
/// next.
fn limits<T: Copy + PartialOrd + fmt::Display>(
    symbol: &str,
    given: &file::Limits<T>,
) -> Result<Limits<T>, Error> {
    let limits = Limits { minimum: given.minimum, typical: given.typical, maximum: given.maximum };
    in_order(&format!("parameter {symbol}"), limits)
}

/// The values of what errors name as `what`: at least one, and none above
/// the next.
fn in_order<T: Copy + PartialOrd + fmt::Display>(
    what: &str,
    limits: Limits<T>,
) -> Result<Limits<T>, Error> {
    let named =
        [("minimum", limits.minimum), ("typical", limits.typical), ("maximum", limits.maximum)];
    let present: Vec<(&str, T)> =
        named.iter().filter_map(|&(which, value)| Some((which, value?))).collect();
    if present.is_empty() {
        return invalid(CHIP, format!("{what} has no value: minimum, typical or maximum"));
    }
    for pair in present.windows(2) {
        let ((lower, below), (upper, above)) = (pair[0], pair[1]);
        if below > above {
            return invalid(
                CHIP,
                format!("{what}'s {lower}, {below}, is above its {upper}, {above}"),
            );
        }
    }
    Ok(limits)
}

fn gates_check(chip: &Chip) -> Result<(), Error> {
    for peripheral in &chip.peripherals {
        let Some(gate) = &peripheral.gate else { continue };
        let register = chip
            .peripheral(&gate.peripheral)
            .and_then(|owner| owner.registers.iter().find(|r| r.name == gate.register));
        match register {
            None => {
                return invalid(
                    CHIP,
                    format!(
                        "{}'s gate is in {}.{}, which the chip does not have",
                        peripheral.name, gate.peripheral, gate.register
                    ),
                );
            }
            Some(register) if gate.bit >= register.size => {
                return invalid(
                    CHIP,
                    format!("{}'s gate is bit {} of {}", peripheral.name, gate.bit, register.name),
                );
            }
            Some(_) => {}
        }
    }
    Ok(())
}

/// Refuse a peripheral that shares the addresses of one that is not at its
/// base address, or that shares another's itself.
fn check_shares(chip: &Chip) -> Result<(), Error> {
    for peripheral in &chip.peripherals {
        let (name, Some(shares)) = (&peripheral.name, &peripheral.shares) else { continue };
        let Some(other) = chip.peripheral(shares) else {
            return invalid(CHIP, format!("{name} shares {shares}, which the chip does not have"));
        };
        if other.shares.is_some() || shares == name {
            return invalid(
                CHIP,
                format!("{name} shares {shares}, which is not the first of those that share"),
            );
        }
        if peripheral.base.is_none() || peripheral.base != other.base {
            return invalid(CHIP, format!("{name} shares {shares}, which is at another base"));
        }
    }
    Ok(())
}

/// Refuse registers, and peripherals' blocks, that overlap, but for those of
/// peripherals that share their addresses.
fn check_overlaps(chip: &Chip) -> Result<(), Error> {
    let mut ranges = Vec::new();
    for peripheral in &chip.peripherals {
        if let (Some(base), Some(size)) = (peripheral.base, peripheral.size) {
            let range = Range::new(base, size, format!("{}'s block", peripheral.name));
            ranges.push(range.of(peripheral));
        }
    }
    check_disjoint(ranges)?;
    let mut ranges = Vec::new();
    for peripheral in &chip.peripherals {
        for register in &peripheral.registers {
            let name = format!("{}.{}", peripheral.name, register.name);
            ranges.push(Range::new(register.address, register.size / 8, name).of(peripheral));
        }
    }
    for shared in &chip.shared {
        let register = &shared.register;
        ranges.push(Range::new(register.address, register.size / 8, register.name.clone()));
    }
    check_disjoint(ranges)
}

/// Addresses from `start` up to `end`, for what `name` says.
#[derive(PartialEq, Eq, PartialOrd, Ord)]
struct Range<'a> {
    start: u64,
    end: u64,
    name: String,
    /// The peripheral it is of, and the first of those that share its
    /// addresses, if it is a peripheral's.
    owner: Option<(&'a str, &'a str)>,
}

impl<'a> Range<'a> {
    fn new(start: u32, size: u32, name: String) -> Range<'a> {
        let end = u64::from(start) + u64::from(size);
        Range { start: start.into(), end, name, owner: None }
    }

    /// The same range, of `peripheral`.
    fn of(self, peripheral: &'a Peripheral) -> Range<'a> {
        let name = &peripheral.name[..];
        let first = peripheral.shares.as_deref().unwrap_or(name);
        Range { owner: Some((name, first)), ..self }
    }

    /// Whether the range and `other` may overlap, as they are of two
    /// peripherals that share their addresses.
    fn may_overlap(&self, other: &Range) -> bool {
        match (self.owner, other.owner) {
            (Some((name, first)), Some((other, others_first))) => {
                name != other && first == others_first
            }
            _ => false,
        }
    }
}

fn check_disjoint(mut ranges: Vec<Range>) -> Result<(), Error> {
    ranges.sort();
    // The ranges so far that reach beyond the start of the next.
    let mut open: Vec<&Range> = Vec::new();
    for range in &ranges {
        open.retain(|before| range.start < before.end);
        if let Some(before) = open.iter().find(|before| !range.may_overlap(before)) {
            return invalid(CHIP, format!("{} and {} overlap", before.name, range.name));
        }
        open.push(range);
    }
    Ok(())
}

#[cfg(test)]
mod tests;
