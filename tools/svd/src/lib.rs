//! Reading CMSIS-SVD files: the XML descriptions of Arm Cortex-M devices that
//! vendors ship in their device family packs.
//!
//! An SVD describes a device's processor, its peripherals with their
//! interrupts, and the peripherals' registers. [`parse`] turns one into a
//! [`Device`], a plain description with nothing of a simulation in it.
//!
//! The parser follows the CMSIS-SVD specification
//! (<https://open-cmsis-pack.github.io/svd-spec/main/>), and resolves what
//! the file leaves to inheritance:
//!
//! - A register's size, reset value and reset mask come from the register, else
//!   its peripheral, else the device. "Elements not defined on a more general
//!   level, must be defined at `<register>` level at the latest." A value
//!   missing at every level is an error. Some vendors' files leave the reset
//!   mask out all the same, and [`parse_with`] reads those with a mask the
//!   caller gives.
//! - A peripheral with `derivedFrom` takes from its source every element it
//!   does not give itself, except its interrupts. The specification does not
//!   say whether interrupts are inherited. They are not, because a derived
//!   peripheral's interrupt is its own: in ST's STM32C091 SVD, USART4 is
//!   derived from USART1 and lists no interrupt, and RM0490 gives it interrupt
//!   29, shared with USART3, not USART1's 27.
//!
//! Numbers are read as decimal, hexadecimal after `0x` or binary after `#`.
//! A scale such as `4k` is refused, as the specification does not say whether
//! `k` is 1000 or 1024.
//!
//! Clusters and arrays (`<dim>`) of registers are flattened, so a peripheral
//! has a plain list of registers. A register's name has the clusters it is in,
//! outermost first, joined by underscores, and an array's index in the place
//! of `%s` or `[%s]`: register `EEP` of cluster `CH[%s]` becomes `CH0_EEP`,
//! `CH1_EEP` and so on. An array may list its indices in `<dimIndex>`, such as
//! `A,B`, or a range of numbers, such as `0-3`.
//!
//! Only what Microsim uses is read. Fields, enumerated values, access rights
//! and vendor extensions are skipped. Arrays of peripherals, and derived
//! registers and clusters are refused with [`Error::Unsupported`] rather than
//! skipped, so that no register goes missing unnoticed.

use std::collections::BTreeMap;
use std::fmt;

use roxmltree::{Document, Node};

/// One device, as its SVD describes it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Device {
    /// Such as `"STM32C031"`.
    pub name: String,
    /// The version of the description, such as `"1.4"`.
    pub version: Option<String>,
    pub description: Option<String>,
    /// The processor. Optional in the specification, which is why it is here.
    pub cpu: Option<Cpu>,
    /// The bits in one address, 8 for byte addressing.
    pub address_unit_bits: u32,
    /// The width of the data bus in bits.
    pub width: u32,
    /// In the order the file lists them.
    pub peripherals: Vec<Peripheral>,
}

/// The processor of a device.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Cpu {
    /// Such as `"CM0PLUS"`.
    pub name: String,
    /// Such as `"r0p0"`.
    pub revision: String,
    /// Such as `"little"`.
    pub endian: String,
    pub mpu_present: bool,
    pub fpu_present: bool,
    /// The bits of priority that the NVIC implements.
    pub nvic_prio_bits: u32,
    /// Whether the vendor's own SysTick configuration takes the place of the
    /// standard one.
    pub vendor_systick_config: bool,
}

/// One peripheral of the device, with what it inherits resolved.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Peripheral {
    /// Such as `"USART2"`.
    pub name: String,
    /// The peripheral it inherits from, such as `"USART1"`.
    pub derived_from: Option<String>,
    pub description: Option<String>,
    /// The kind of peripheral, such as `"USART"`.
    pub group_name: Option<String>,
    pub base_address: u32,
    pub address_blocks: Vec<AddressBlock>,
    /// Its own interrupts only, never its source's.
    pub interrupts: Vec<Interrupt>,
    /// In the order the file lists them.
    pub registers: Vec<Register>,
}

/// A range of a peripheral's addresses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AddressBlock {
    /// From the peripheral's base address.
    pub offset: u32,
    /// In address units.
    pub size: u32,
    /// Such as `"registers"`.
    pub usage: String,
}

/// An interrupt a peripheral raises.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Interrupt {
    pub name: String,
    /// Its number, counted from the first device-specific interrupt.
    pub value: u32,
}

/// One register of a peripheral, with what it inherits resolved.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Register {
    /// Such as `"USART_CR1"`, or `"PSEL_TXD"` for `TXD` in the cluster
    /// `PSEL`.
    pub name: String,
    pub description: Option<String>,
    /// From the peripheral's base address.
    pub offset: u32,
    /// In bits.
    pub size: u32,
    pub reset_value: u32,
    /// The bits that `reset_value` defines.
    pub reset_mask: u32,
    /// The bits that its fields cover, 0 without fields. None if one of them is
    /// an array or derived, or is not somewhere in the 32 bits.
    pub bits: Option<u32>,
    /// The group of registers this one belongs to, of several that share
    /// addresses.
    pub alternate_group: Option<String>,
    /// The register this one is another view of, at the same address.
    pub alternate_register: Option<String>,
}

/// Why an SVD file cannot be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    Xml(String),
    Missing {
        what: String,
        line: u32,
    },
    NotANumber {
        element: String,
        value: String,
        line: u32,
    },
    NotABoolean {
        element: String,
        value: String,
        line: u32,
    },
    /// A part of the specification that this parser does not read.
    Unsupported {
        what: String,
        line: u32,
    },
    /// Two peripherals of one name.
    Duplicate {
        peripheral: String,
    },
    /// `derivedFrom` names a peripheral the device does not have.
    UnknownSource {
        peripheral: String,
        source: String,
    },
    /// Peripherals that are derived from each other in a circle.
    Cycle {
        peripheral: String,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Xml(message) => write!(f, "not well-formed XML: {message}"),
            Error::Missing { what, line } => write!(f, "line {line}: missing {what}"),
            Error::NotANumber { element, value, line } => {
                write!(f, "line {line}: <{element}> is not a number: {value:?}")
            }
            Error::NotABoolean { element, value, line } => {
                write!(f, "line {line}: <{element}> is not a boolean: {value:?}")
            }
            Error::Unsupported { what, line } => write!(f, "line {line}: {what} is not supported"),
            Error::Duplicate { peripheral } => write!(f, "two peripherals are called {peripheral}"),
            Error::UnknownSource { peripheral, source } => write!(
                f,
                "peripheral {peripheral} is derived from {source}, which the device does not have"
            ),
            Error::Cycle { peripheral } => {
                write!(f, "peripheral {peripheral} is derived from itself")
            }
        }
    }
}

impl std::error::Error for Error {}

impl Device {
    pub fn peripheral(&self, name: &str) -> Option<&Peripheral> {
        self.peripherals.iter().find(|peripheral| peripheral.name == name)
    }
}

impl Peripheral {
    pub fn register(&self, name: &str) -> Option<&Register> {
        self.registers.iter().find(|register| register.name == name)
    }
}

/// What to read a file with that leaves a register property out at every
/// level, which the specification does not allow.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Defaults {
    /// The reset mask of a register that has none, such as `0xFFFF_FFFF`
    /// where the vendor's documents give every bit a reset value.
    pub reset_mask: Option<u32>,
}

/// Read an SVD file.
pub fn parse(xml: &str) -> Result<Device, Error> {
    parse_with(xml, Defaults::default())
}

/// Read an SVD file that leaves out what `defaults` gives. What the file
/// gives itself, at any level, counts first.
pub fn parse_with(xml: &str, defaults: Defaults) -> Result<Device, Error> {
    let document = Document::parse(xml).map_err(|error| Error::Xml(error.to_string()))?;
    let cx = Cx { document: &document };
    let device = document.root_element();
    if !device.has_tag_name("device") {
        return Err(Error::Missing { what: "<device>".into(), line: cx.line(device) });
    }

    let above = Properties { reset_mask: defaults.reset_mask, ..Properties::default() };
    let defaults = cx.properties(device, above)?;
    let nodes: Vec<_> = match cx.optional_child(device, "peripherals") {
        Some(peripherals) => elements(peripherals, "peripheral").collect(),
        None => Vec::new(),
    };
    let mut by_name = BTreeMap::new();
    for &node in &nodes {
        let name = cx.text(node, "name")?;
        if by_name.insert(name, node).is_some() {
            return Err(Error::Duplicate { peripheral: name.into() });
        }
    }
    let peripherals = nodes
        .iter()
        .map(|&node| cx.peripheral(node, &by_name, defaults))
        .collect::<Result<_, _>>()?;

    Ok(Device {
        name: cx.text(device, "name")?.into(),
        version: cx.optional_text(device, "version").map(String::from),
        description: cx.optional_text(device, "description").map(String::from),
        cpu: cx.optional_child(device, "cpu").map(|cpu| cx.cpu(cpu)).transpose()?,
        address_unit_bits: cx.number(device, "addressUnitBits")?,
        width: cx.number(device, "width")?,
        peripherals,
    })
}

/// The child elements of `node` called `name`.
fn elements<'a, 'input>(
    node: Node<'a, 'input>,
    name: &'static str,
) -> impl Iterator<Item = Node<'a, 'input>> {
    node.children().filter(move |child| child.has_tag_name(name))
}

/// The register properties that the device, a peripheral, a cluster and a
/// register can each give, a lower level taking the place of a higher one.
#[derive(Clone, Copy, Default)]
struct Properties {
    size: Option<u32>,
    reset_value: Option<u32>,
    reset_mask: Option<u32>,
}

/// Where a register or a cluster is: in the peripheral itself or in a cluster.
#[derive(Clone, Default)]
struct Place {
    /// What goes before its name, such as `"CH0_"`.
    prefix: String,
    /// What its offset counts from, from the peripheral's base address.
    offset: u32,
}

/// The document, for line numbers in errors.
#[derive(Clone, Copy)]
struct Cx<'a, 'input> {
    document: &'a Document<'input>,
}

impl<'a, 'input> Cx<'a, 'input> {
    fn line(self, node: Node) -> u32 {
        self.document.text_pos_at(node.range().start).row
    }

    fn optional_child(self, node: Node<'a, 'input>, name: &str) -> Option<Node<'a, 'input>> {
        node.children().find(|child| child.has_tag_name(name))
    }

    fn optional_text(self, node: Node<'a, 'input>, name: &str) -> Option<&'a str> {
        self.optional_child(node, name).map(|child| child.text().unwrap_or("").trim())
    }

    fn text(self, node: Node<'a, 'input>, name: &str) -> Result<&'a str, Error> {
        self.optional_text(node, name).ok_or_else(|| Error::Missing {
            what: format!("<{name}> in <{}>", node.tag_name().name()),
            line: self.line(node),
        })
    }

    fn optional_number(self, node: Node<'a, 'input>, name: &str) -> Result<Option<u32>, Error> {
        let Some(child) = self.optional_child(node, name) else {
            return Ok(None);
        };
        let value = child.text().unwrap_or("").trim();
        number(value).map(Some).ok_or_else(|| Error::NotANumber {
            element: name.into(),
            value: value.into(),
            line: self.line(child),
        })
    }

    fn number(self, node: Node<'a, 'input>, name: &str) -> Result<u32, Error> {
        self.optional_number(node, name)?.ok_or_else(|| Error::Missing {
            what: format!("<{name}> in <{}>", node.tag_name().name()),
            line: self.line(node),
        })
    }

    fn boolean(self, node: Node<'a, 'input>, name: &str) -> Result<bool, Error> {
        match self.text(node, name)? {
            "true" | "1" => Ok(true),
            "false" | "0" => Ok(false),
            value => Err(Error::NotABoolean {
                element: name.into(),
                value: value.into(),
                line: self.line(node),
            }),
        }
    }

    /// Refuse the parts of the specification that this parser does not read.
    fn refuse(self, node: Node<'a, 'input>, name: &str, what: &str) -> Result<(), Error> {
        match self.optional_child(node, name) {
            Some(child) => Err(Error::Unsupported { what: what.into(), line: self.line(child) }),
            None => Ok(()),
        }
    }

    /// The properties `node` gives, over those of the level above.
    fn properties(self, node: Node<'a, 'input>, above: Properties) -> Result<Properties, Error> {
        Ok(Properties {
            size: self.optional_number(node, "size")?.or(above.size),
            reset_value: self.optional_number(node, "resetValue")?.or(above.reset_value),
            reset_mask: self.optional_number(node, "resetMask")?.or(above.reset_mask),
        })
    }

    fn cpu(self, cpu: Node<'a, 'input>) -> Result<Cpu, Error> {
        Ok(Cpu {
            name: self.text(cpu, "name")?.into(),
            revision: self.text(cpu, "revision")?.into(),
            endian: self.text(cpu, "endian")?.into(),
            mpu_present: self.boolean(cpu, "mpuPresent")?,
            fpu_present: self.boolean(cpu, "fpuPresent")?,
            nvic_prio_bits: self.number(cpu, "nvicPrioBits")?,
            vendor_systick_config: self.boolean(cpu, "vendorSystickConfig")?,
        })
    }

    /// The peripheral `node` describes, followed by the peripherals it is
    /// derived from, nearest first.
    fn lineage(
        self,
        node: Node<'a, 'input>,
        by_name: &BTreeMap<&str, Node<'a, 'input>>,
    ) -> Result<Vec<Node<'a, 'input>>, Error> {
        let mut lineage = vec![node];
        let mut current = node;
        while let Some(source) = current.attribute("derivedFrom") {
            let name = self.text(current, "name")?;
            current = *by_name.get(source).ok_or_else(|| Error::UnknownSource {
                peripheral: name.into(),
                source: source.into(),
            })?;
            if lineage.contains(&current) {
                return Err(Error::Cycle { peripheral: self.text(node, "name")?.into() });
            }
            lineage.push(current);
        }
        Ok(lineage)
    }

    fn peripheral(
        self,
        node: Node<'a, 'input>,
        by_name: &BTreeMap<&str, Node<'a, 'input>>,
        defaults: Properties,
    ) -> Result<Peripheral, Error> {
        let lineage = self.lineage(node, by_name)?;
        for &peripheral in &lineage {
            self.refuse(peripheral, "dim", "an array of peripherals (<dim>)")?;
        }
        // An element of the peripheral, else of the nearest source that has it.
        let inherited = |name| lineage.iter().find_map(|&p| self.optional_text(p, name));
        let mut properties = defaults;
        for &peripheral in lineage.iter().rev() {
            properties = self.properties(peripheral, properties)?;
        }
        let blocks = lineage
            .iter()
            .find(|&&p| self.optional_child(p, "addressBlock").is_some())
            .map_or(Vec::new(), |&p| elements(p, "addressBlock").collect());
        let registers = match lineage.iter().find_map(|&p| self.optional_child(p, "registers")) {
            Some(registers) => self.registers(registers, properties, &Place::default())?,
            None => Vec::new(),
        };

        Ok(Peripheral {
            name: self.text(node, "name")?.into(),
            derived_from: node.attribute("derivedFrom").map(String::from),
            description: inherited("description").map(String::from),
            group_name: inherited("groupName").map(String::from),
            base_address: self.number(node, "baseAddress")?,
            address_blocks: blocks
                .into_iter()
                .map(|block| {
                    Ok(AddressBlock {
                        offset: self.number(block, "offset")?,
                        size: self.number(block, "size")?,
                        usage: self.text(block, "usage")?.into(),
                    })
                })
                .collect::<Result<_, Error>>()?,
            interrupts: elements(node, "interrupt")
                .map(|interrupt| {
                    Ok(Interrupt {
                        name: self.text(interrupt, "name")?.into(),
                        value: self.number(interrupt, "value")?,
                    })
                })
                .collect::<Result<_, Error>>()?,
            registers,
        })
    }

    /// The registers in `node`, a `<registers>` or a `<cluster>`, in the order
    /// the file lists them, with those of its clusters.
    fn registers(
        self,
        node: Node<'a, 'input>,
        above: Properties,
        place: &Place,
    ) -> Result<Vec<Register>, Error> {
        let mut registers = Vec::new();
        for child in node.children() {
            if child.has_tag_name("register") {
                for (name, offset) in self.elements_of_array(child, place)? {
                    registers.push(self.register(child, above, name, offset, place)?);
                }
            } else if child.has_tag_name("cluster") {
                self.refuse(child, "alternateCluster", "an alternate cluster")?;
                let properties = self.properties(child, above)?;
                for (name, offset) in self.elements_of_array(child, place)? {
                    let inner = Place { prefix: format!("{name}_"), offset };
                    registers.extend(self.registers(child, properties, &inner)?);
                }
            }
        }
        Ok(registers)
    }

    /// The full name and the offset of each element that `node` stands for, a
    /// register or a cluster: one, or as many as its `<dim>` says.
    fn elements_of_array(
        self,
        node: Node<'a, 'input>,
        place: &Place,
    ) -> Result<Vec<(String, u32)>, Error> {
        let kind = node.tag_name().name();
        let unsupported = |what: String| Error::Unsupported { what, line: self.line(node) };
        if node.attribute("derivedFrom").is_some() {
            return Err(unsupported(format!("a derived {kind}")));
        }
        let name = self.text(node, "name")?;
        let first = self.number(node, "addressOffset")?;
        let offset = |index: u32, increment: u32| {
            index
                .checked_mul(increment)
                .and_then(|offset| offset.checked_add(first))
                .and_then(|offset| offset.checked_add(place.offset))
                .ok_or_else(|| unsupported(format!("{kind} {name}, at an offset beyond 32 bits,")))
        };
        let Some(count) = self.optional_number(node, "dim")? else {
            return Ok(vec![(format!("{}{name}", place.prefix), offset(0, 0)?)]);
        };
        let increment = self.number(node, "dimIncrement")?;
        let placeholder = if name.contains("[%s]") { "[%s]" } else { "%s" };
        if !name.contains(placeholder) {
            return Err(unsupported(format!("{kind} {name}, an array without %s in its name,")));
        }
        let indices: Vec<String> = match self.optional_text(node, "dimIndex") {
            None => (0..count).map(|index| index.to_string()).collect(),
            Some(list) => dim_index(list),
        };
        if indices.len() != count as usize {
            return Err(unsupported(format!("{kind} {name}, whose <dimIndex> lists no {count},")));
        }
        (0..count)
            .zip(indices)
            .map(|(index, named)| {
                let name = name.replace(placeholder, &named);
                Ok((format!("{}{name}", place.prefix), offset(index, increment)?))
            })
            .collect()
    }

    /// The register `node` describes, or one of them if it is an array, with
    /// its full `name` and its `offset` from the peripheral's base address.
    fn register(
        self,
        node: Node<'a, 'input>,
        above: Properties,
        name: String,
        offset: u32,
        place: &Place,
    ) -> Result<Register, Error> {
        // Its name would be that of a register in the same cluster or array.
        if !place.prefix.is_empty() || self.optional_child(node, "dim").is_some() {
            self.refuse(
                node,
                "alternateRegister",
                "an alternate register in a cluster or an array",
            )?;
        }
        let properties = self.properties(node, above)?;
        let resolved = |value: Option<u32>, element: &str| {
            value.ok_or_else(|| Error::Missing {
                what: format!(
                    "<{element}> of register {name}, at the register, its peripheral or the device"
                ),
                line: self.line(node),
            })
        };
        Ok(Register {
            description: self.optional_text(node, "description").map(String::from),
            offset,
            size: resolved(properties.size, "size")?,
            reset_value: resolved(properties.reset_value, "resetValue")?,
            reset_mask: resolved(properties.reset_mask, "resetMask")?,
            bits: self.field_bits(node),
            alternate_group: self.optional_text(node, "alternateGroup").map(String::from),
            alternate_register: self.optional_text(node, "alternateRegister").map(String::from),
            name,
        })
    }

    /// The bits that the fields of `register` cover.
    fn field_bits(self, register: Node<'a, 'input>) -> Option<u32> {
        let Some(fields) = self.optional_child(register, "fields") else {
            return Some(0);
        };
        elements(fields, "field").try_fold(0, |bits, field| {
            let known = field.attribute("derivedFrom").is_none()
                && self.optional_child(field, "dim").is_none();
            let (high, low) = known.then(|| self.field_range(field)).flatten()?;
            let fits = low <= high && high < 32;
            fits.then(|| bits | u32::MAX >> (31 - (high - low)) << low)
        })
    }

    /// The highest and the lowest bit of `field`, in one of the three ways to
    /// give them.
    fn field_range(self, field: Node<'a, 'input>) -> Option<(u32, u32)> {
        let at = |name| self.optional_text(field, name).and_then(number);
        if let Some(range) = self.optional_text(field, "bitRange") {
            let (high, low) = range.strip_prefix('[')?.strip_suffix(']')?.split_once(':')?;
            return Some((number(high)?, number(low)?));
        }
        if let Some(low) = at("lsb") {
            return Some((at("msb")?, low));
        }
        let (low, width) = (at("bitOffset")?, at("bitWidth")?);
        Some((low.checked_add(width)?.checked_sub(1)?, low))
    }
}

/// The indices that a `<dimIndex>` lists, such as `A,7`, or the numbers of a
/// range, such as `0-3`.
fn dim_index(list: &str) -> Vec<String> {
    let range = list.split_once('-').and_then(|(first, last)| {
        let first: u32 = first.trim().parse().ok()?;
        Some(first..=last.trim().parse().ok()?)
    });
    match range {
        Some(range) => range.map(|index| index.to_string()).collect(),
        None => list.split(',').map(|index| index.trim().to_owned()).collect(),
    }
}

/// A number as SVD files write them, a `scaledNonNegativeInteger`: an
/// optional `+`, then decimal, hexadecimal after `0x` or `0X`, or binary after
/// `#`. None if it does not fit in 32 bits.
///
/// A scale after the digits, such as `k`, is refused: the specification does
/// not say whether `k` is 1000 or 1024.
fn number(text: &str) -> Option<u32> {
    let text = text.strip_prefix('+').unwrap_or(text);
    let (digits, radix) = if let Some(hex) = text.strip_prefix("0x").or(text.strip_prefix("0X")) {
        (hex, 16)
    } else if let Some(binary) = text.strip_prefix('#') {
        (binary, 2)
    } else {
        (text, 10)
    };
    if digits.is_empty() || !digits.chars().all(|digit| digit.is_digit(radix)) {
        return None;
    }
    u32::from_str_radix(digits, radix).ok()
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod st_tests;
