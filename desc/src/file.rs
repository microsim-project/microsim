//! The files as they are written, before they are resolved into a [`Chip`].
//!
//! [`Chip`]: crate::Chip

use std::collections::BTreeMap;
use std::fmt;
use std::str::FromStr;

use microsim_core::sim::Time;
use microsim_core::units::{Current, Frequency, Ratio, Resistance, Voltage};
use serde::de::Error as _;
use serde::{Deserialize, Deserializer};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Family {
    pub spaces: Vec<String>,
    pub registers_in: String,
    pub register_size: u32,
    pub widths: Vec<u32>,
    pub interrupt_base: u32,
    pub port: Option<String>,
    pub pad: Option<String>,
    pub port_bits: Option<u32>,
    #[serde(default)]
    pub byte_names: Vec<String>,
    #[serde(default)]
    pub sleep_modes: Vec<String>,
    /// What the symbols of the chips' parameters stand for.
    #[serde(default)]
    pub symbols: BTreeMap<String, String>,
    /// The documents of the chips, by their numbers.
    #[serde(default)]
    pub document: BTreeMap<String, Document>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Document {
    pub revision: String,
    pub title: String,
    pub url: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Kind {
    #[serde(default)]
    pub variants: Vec<String>,
    pub widths: Option<Vec<u32>>,
    #[serde(default)]
    pub interrupts: Interrupts,
    #[serde(default)]
    pub signals: BTreeMap<String, Direction>,
    #[serde(default)]
    pub register: BTreeMap<String, Register>,
}

/// A kind's interrupts: one list for every variant, or one for each.
#[derive(Deserialize)]
#[serde(untagged)]
pub enum Interrupts {
    All(Vec<String>),
    ByVariant(BTreeMap<String, Vec<String>>),
}

impl Default for Interrupts {
    fn default() -> Self {
        Interrupts::All(Vec::new())
    }
}

impl Interrupts {
    /// Those of a peripheral that is `variant` of the kind, if the kind has
    /// any.
    pub fn of(&self, variant: Option<&str>) -> &[String] {
        match self {
            Interrupts::All(names) => names,
            Interrupts::ByVariant(names) => {
                variant.and_then(|variant| names.get(variant)).map_or(&[], Vec::as_slice)
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Direction {
    In,
    Out,
    Inout,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Register {
    pub offset: Option<Offset>,
    pub size: Option<u32>,
    pub reset: Reset,
    pub bits: Option<u64>,
    #[serde(default)]
    pub fields: BTreeMap<String, Bits>,
    pub widths: Option<Vec<u32>>,
    pub variants: Option<Vec<String>>,
    #[serde(default)]
    pub checked: bool,
}

/// A register's offset: one for every variant, or one for each.
#[derive(Clone, Deserialize)]
#[serde(untagged)]
pub enum Offset {
    All(u32),
    ByVariant(BTreeMap<String, u32>),
}

#[derive(Clone, Deserialize)]
#[serde(untagged)]
pub enum Reset {
    Value(u64),
    Pattern(String),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Chip {
    pub name: String,
    pub documents: Vec<String>,
    #[serde(default)]
    pub signals: Vec<String>,
    #[serde(default)]
    pub revisions: BTreeMap<String, u32>,
    pub core: Core,
    pub alternative_core: Option<Core>,
    pub memory: BTreeMap<String, Memory>,
    #[serde(default)]
    pub part: BTreeMap<String, Part>,
    #[serde(default)]
    pub peripheral: BTreeMap<String, Peripheral>,
    #[serde(default)]
    pub shared: BTreeMap<String, Shared>,
    #[serde(default)]
    pub pad: BTreeMap<String, Pad>,
    #[serde(default)]
    pub supply: BTreeMap<String, Supply>,
    #[serde(default)]
    pub package: BTreeMap<String, Package>,
    #[serde(default)]
    pub fuse: BTreeMap<String, Fuse>,
    #[serde(default)]
    pub lock: BTreeMap<String, Fuse>,
    #[serde(default)]
    pub thresholds: Vec<Thresholds>,
    #[serde(default)]
    pub signal_thresholds: BTreeMap<String, Vec<Thresholds>>,
    #[serde(default)]
    pub alternative_thresholds: BTreeMap<String, Vec<Thresholds>>,
    #[serde(default)]
    pub output: BTreeMap<String, Output>,
    #[serde(default)]
    pub parameter: BTreeMap<String, Parameter>,
}

/// A parameter, whose `type` says in which quantity its values are.
#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Parameter {
    Time(Limits<Time>),
    Frequency(Limits<Frequency>),
    Voltage(Limits<Voltage>),
    Resistance(Limits<Resistance>),
    Ratio(Limits<Ratio>),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields, bound(deserialize = "T: FromStr, T::Err: fmt::Display"))]
pub struct Limits<T> {
    #[serde(default, deserialize_with = "quantity")]
    pub minimum: Option<T>,
    #[serde(default, deserialize_with = "quantity")]
    pub typical: Option<T>,
    #[serde(default, deserialize_with = "quantity")]
    pub maximum: Option<T>,
    pub conditions: Option<String>,
    #[serde(default)]
    pub checked: bool,
}

/// A quantity from a string of a number and a unit, such as `"270 us"`.
fn quantity<'de, D, T>(deserializer: D) -> Result<Option<T>, D::Error>
where
    D: Deserializer<'de>,
    T: FromStr,
    T::Err: fmt::Display,
{
    let text = String::deserialize(deserializer)?;
    text.parse().map(Some).map_err(D::Error::custom)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Thresholds {
    pub vcc: f64,
    pub low: Threshold,
    pub high: Threshold,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Output {
    pub max_sink: Option<Amount<Current>>,
    pub max_source: Option<Amount<Current>>,
    pub levels: Vec<Levels>,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Levels {
    pub vcc: f64,
    pub low: Level,
    pub high: Option<Level>,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Level {
    #[serde(default)]
    pub of_vcc: f64,
    #[serde(default)]
    pub volts: f64,
    pub current: Amount<Current>,
}

/// A quantity given as a string of a number and a unit, such as `"20 mA"`.
#[derive(Deserialize)]
#[serde(try_from = "String", bound(deserialize = "T: FromStr, T::Err: fmt::Display"))]
pub struct Amount<T>(pub T);

impl<T: FromStr> TryFrom<String> for Amount<T> {
    type Error = T::Err;

    fn try_from(text: String) -> Result<Amount<T>, T::Err> {
        text.parse().map(Amount)
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Threshold {
    #[serde(default)]
    pub of_vcc: f64,
    #[serde(default)]
    pub volts: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields, rename_all = "lowercase")]
pub enum Core {
    Arm(ArmCore),
    Armv7m(Armv7mCore),
    Armv8m(Armv8mCore),
    Avr(AvrCore),
    W65c02s(W65c02sCore),
    Stm8(Stm8Core),
    Hazard3(Hazard3Core),
    Msp430(Msp430Core),
    Msp430x(Msp430Core),
    QingkeV2a(QingkeV2aCore),
    EspRv(EspRvCore),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ArmCore {
    pub cpuid: u32,
    pub priority_bits: u32,
    pub interrupts: u32,
    pub vtor: bool,
    pub multiply_cycles: u32,
    pub io_port: Option<[u32; 2]>,
    pub systick: Option<Systick>,
    pub reset_hz: u64,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Armv7mCore {
    pub cpuid: u32,
    pub priority_bits: u32,
    pub interrupts: u32,
    pub dsp: bool,
    pub fpu: bool,
    pub mpu: bool,
    pub bit_band: bool,
    pub systick: Option<Systick>,
    pub reset_hz: u64,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Armv8mCore {
    pub cpuid: u32,
    pub priority_bits: u32,
    pub interrupts: u32,
    pub dsp: bool,
    pub fpu: bool,
    pub mpu_regions: u32,
    pub security: Option<Security>,
    pub systick: Option<Systick>,
    pub reset_hz: u64,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Security {
    pub sau_regions: u32,
    pub mpu_regions: u32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Systick {
    pub divider: u32,
    pub calibration: u32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AvrCore {
    pub instruction_set: String,
    #[serde(default)]
    pub signature: Vec<u8>,
    pub vector_words: Option<u32>,
    #[serde(default)]
    pub boot_words: Vec<u32>,
    pub page_words: Option<u32>,
    pub nrww_words: Option<u32>,
    pub spm_lock_bits: Option<u8>,
    #[serde(default)]
    pub spm_buffer_survives_eeprom_write: bool,
    #[serde(default)]
    pub spm_ignores_other_commands: bool,
    pub spm_erase_pages: Option<u32>,
    pub serial_number: Option<[u32; 2]>,
    pub clocks: Option<AvrClocks>,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AvrClocks {
    pub cksel: Vec<String>,
    pub external_max_hz: u64,
    pub full_swing_crystal_hz: Option<[u64; 2]>,
    pub low_frequency_crystal_ck: Option<u64>,
    pub reset_ck: Option<u64>,
    #[serde(default)]
    pub rc_by_osccal: Vec<(u8, u64)>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct W65c02sCore {
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stm8Core {
    pub sp_reset: u16,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hazard3Core {
    pub reset_vector: u32,
    pub mtvec: u32,
    pub interrupts: u32,
    pub reset_hz: u64,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct QingkeV2aCore {
    pub reset_hz: u64,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EspRvCore {
    pub reset_vector: u32,
    pub reset_hz: u64,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Msp430Core {
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Memory {
    pub space: Option<String>,
    pub start: u32,
    pub size: Option<u32>,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Part {
    pub package: String,
    #[serde(default)]
    pub memory: BTreeMap<String, u32>,
    #[serde(default)]
    pub fuses: BTreeMap<String, u32>,
    #[serde(default)]
    pub locks: BTreeMap<String, u32>,
    #[serde(default)]
    pub supply: BTreeMap<String, SupplyRange>,
    #[serde(default)]
    pub parameter: BTreeMap<String, Parameter>,
    pub output: Option<String>,
    #[serde(default)]
    pub checked: bool,
}

/// The values of a supply that differ from the chip's.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SupplyRange {
    #[serde(default, deserialize_with = "quantity")]
    pub minimum: Option<Voltage>,
    #[serde(default, deserialize_with = "quantity")]
    pub typical: Option<Voltage>,
    #[serde(default, deserialize_with = "quantity")]
    pub maximum: Option<Voltage>,
    /// Frequencies by voltage, each a quantity.
    #[serde(default)]
    pub speed: BTreeMap<String, String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Peripheral {
    pub kind: String,
    pub variant: Option<String>,
    pub n: Option<N>,
    pub base: Option<u32>,
    pub size: Option<u32>,
    pub repeat: Option<u32>,
    pub shares: Option<String>,
    pub clock: Option<u64>,
    #[serde(default)]
    pub at: BTreeMap<String, u32>,
    #[serde(default)]
    pub interrupts: BTreeMap<String, Interrupt>,
    pub gate: Option<Gate>,
    #[serde(default)]
    pub reset: BTreeMap<String, Reset>,
    #[serde(default)]
    pub bits: BTreeMap<String, u64>,
    #[serde(default)]
    pub checked: bool,
}

/// An interrupt's number, alone or with the sleep modes it wakes the chip
/// from and the bit of its first source.
#[derive(Clone, Deserialize)]
#[serde(untagged)]
pub enum Interrupt {
    Number(u32),
    Detailed(Detailed),
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Detailed {
    pub number: u32,
    #[serde(default)]
    pub wakeup: Vec<String>,
    #[serde(default)]
    pub source: u32,
}

impl Interrupt {
    pub fn number(&self) -> u32 {
        match self {
            Interrupt::Number(number) => *number,
            Interrupt::Detailed(detailed) => detailed.number,
        }
    }

    pub fn wakeup(&self) -> &[String] {
        match self {
            Interrupt::Number(_) => &[],
            Interrupt::Detailed(detailed) => &detailed.wakeup,
        }
    }

    pub fn source(&self) -> u32 {
        match self {
            Interrupt::Number(_) => 0,
            Interrupt::Detailed(detailed) => detailed.source,
        }
    }
}

/// What takes the place of `{n}`: a number, or a letter.
#[derive(Deserialize)]
#[serde(untagged)]
pub enum N {
    Number(u32),
    Letter(String),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gate {
    pub register: String,
    pub bit: u32,
    #[serde(default)]
    pub off_when: u8,
    #[serde(default)]
    pub reset: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Shared {
    pub at: u32,
    pub size: Option<u32>,
    pub reset: Reset,
    pub bits: Option<u64>,
    #[serde(default)]
    pub fields: BTreeMap<String, Bits>,
    pub widths: Option<Vec<u32>>,
    pub by: Vec<String>,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pad {
    pub af: Option<BTreeMap<u8, OneOrMore>>,
    pub functions: Option<Vec<String>>,
    #[serde(default = "yes")]
    pub port: bool,
    #[serde(default)]
    pub open_drain: bool,
    pub output: Option<String>,
    #[serde(default)]
    pub thresholds: Vec<Thresholds>,
    #[serde(default)]
    pub checked: bool,
}

fn yes() -> bool {
    true
}

#[derive(Deserialize)]
#[serde(untagged)]
pub enum OneOrMore {
    One(String),
    Several(Vec<String>),
}

impl OneOrMore {
    pub fn names(&self) -> &[String] {
        match self {
            OneOrMore::One(name) => std::slice::from_ref(name),
            OneOrMore::Several(names) => names,
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Supply {
    pub role: crate::Role,
    #[serde(default, deserialize_with = "quantity")]
    pub minimum: Option<Voltage>,
    #[serde(default, deserialize_with = "quantity")]
    pub typical: Option<Voltage>,
    #[serde(default, deserialize_with = "quantity")]
    pub maximum: Option<Voltage>,
    /// Frequencies by voltage, each a quantity.
    #[serde(default)]
    pub speed: BTreeMap<String, String>,
    #[serde(default)]
    pub apart: bool,
    pub from: Option<String>,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Package {
    pub pins: BTreeMap<String, OneOrMore>,
    pub count: usize,
    #[serde(default)]
    pub unconnected: Vec<String>,
    #[serde(default)]
    pub checked: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fuse {
    pub at: u32,
    pub size: Option<u32>,
    pub shipped: u32,
    pub fields: BTreeMap<String, Bits>,
    #[serde(default)]
    pub forbidden: Vec<Vec<String>>,
    #[serde(default)]
    pub checked: bool,
}

/// One bit by its number, or several as `"5:4"`, the highest first.
#[derive(Clone, Deserialize)]
#[serde(untagged)]
pub enum Bits {
    One(u32),
    Range(String),
}
