//! Reading Microchip's ATDF files: the XML descriptions of AVR devices that
//! Microchip ships in its device family packs.
//!
//! An ATDF describes a device's memories, its peripherals and their
//! registers, its interrupts, the pins its peripherals' signals can use, and
//! the parts that are sold and the pins of their packages. [`parse`] turns
//! one into a [`Device`], a plain description with nothing of a simulation
//! in it.
//!
//! Only what Microsim uses is read. Interfaces are skipped.

use std::fmt;

use roxmltree::{Document, Node};

/// One device, as its ATDF describes it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Device {
    /// Such as `"ATmega328P"`.
    pub name: String,
    /// Such as `"AVR8"`.
    pub architecture: String,
    /// Such as `"megaAVR"`.
    pub family: String,
    pub address_spaces: Vec<AddressSpace>,
    pub peripherals: Vec<Peripheral>,
    pub interrupts: Vec<Interrupt>,
    /// The kinds of peripheral, with their registers. A [`Peripheral`] is
    /// one instance of a module.
    pub modules: Vec<Module>,
    /// The parts that are sold, in files that list them.
    pub variants: Vec<Variant>,
    /// The pins of each package, in files that give them.
    pub pinouts: Vec<Pinout>,
    /// Named values that fit nowhere else, such as the signature bytes, by
    /// group.
    pub property_groups: Vec<PropertyGroup>,
}

/// Named values, such as the group `"SIGNATURES"`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PropertyGroup {
    pub name: String,
    /// Each property's name and value, as the file writes them.
    pub properties: Vec<(String, String)>,
}

/// A part that is sold.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Variant {
    /// Such as `"ATmega328P-AU"`.
    pub ordercode: String,
    /// Such as `"TQFP32"`.
    pub package: String,
    /// The [`Pinout`] of its package, in files that give it.
    pub pinout: Option<String>,
}

/// The pins of a package.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pinout {
    /// Such as `"TQFP32"`.
    pub name: String,
    /// Each pin's position and what it carries, such as `("1", "PD3")`,
    /// `("3", "GND")` or, on a ball grid array, `("A1", "PG5")`, in the file's
    /// order.
    pub pins: Vec<(String, String)>,
}

/// A range of addresses, such as program memory (`"prog"`) or data memory
/// (`"data"`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AddressSpace {
    pub id: String,
    pub start: u32,
    pub size: u32,
    pub segments: Vec<Segment>,
}

/// A part of an address space, such as RAM (`"IRAM"`) in data memory.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Segment {
    pub name: String,
    /// What the memory is, such as `"flash"`, `"ram"` or `"io"`.
    pub kind: String,
    pub start: u32,
    pub size: u32,
    /// The size in bytes of the pages it is programmed in, where the file
    /// gives it.
    pub page_size: Option<u32>,
}

/// One peripheral of the device: an instance of a [`Module`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Peripheral {
    /// Such as `"USART0"`.
    pub name: String,
    /// The name of its module, such as `"USART"`.
    pub module: String,
    /// Where its registers are.
    pub register_groups: Vec<GroupPlacement>,
    /// The signals it can put on pins.
    pub signals: Vec<Signal>,
}

/// Where one of a module's register groups is, for one peripheral.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GroupPlacement {
    pub name: String,
    /// The register group of the module that this places.
    pub name_in_module: String,
    /// Added to the offsets of the group's registers.
    pub offset: u32,
    /// The address space the registers are in, such as `"data"`.
    pub address_space: String,
}

/// A peripheral's signal and the pin it can use.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Signal {
    /// Such as `"TXD"`, or `"P"` for the pins of a port.
    pub group: String,
    /// The pin, such as `"PD1"`.
    pub pad: String,
    /// Which signal of the group, for groups of more than one.
    pub index: Option<u32>,
    /// Which alternative it is, when a signal can use more than one pin.
    pub function: Option<String>,
}

/// An interrupt vector.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Interrupt {
    /// The vector number.
    pub index: u32,
    /// Such as `"TIMER0_OVF"`.
    pub name: String,
    /// The peripheral it belongs to, in files that say.
    pub module_instance: Option<String>,
    pub caption: Option<String>,
}

/// A kind of peripheral, and its registers.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Module {
    pub name: String,
    pub register_groups: Vec<RegisterGroup>,
    /// The values a bitfield can take, by the group its `values` names.
    pub value_groups: Vec<ValueGroup>,
}

/// The values a bitfield can take, each with its meaning.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ValueGroup {
    pub name: String,
    pub values: Vec<Value>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Value {
    pub name: String,
    pub caption: Option<String>,
    pub value: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RegisterGroup {
    pub name: String,
    pub registers: Vec<Register>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Register {
    /// Such as `"UCSR0A"`.
    pub name: String,
    pub caption: Option<String>,
    /// From the start of the register group's placement.
    pub offset: u32,
    /// In bytes. A register of two bytes, such as `TCNT1`, is one register
    /// here, where the datasheet's register summary lists its bytes.
    pub size: u32,
    /// The bits that exist.
    pub mask: Option<u32>,
    /// The value after reset, in files that give it.
    pub initial: Option<u32>,
    pub bitfields: Vec<Bitfield>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Bitfield {
    pub name: String,
    pub caption: Option<String>,
    pub mask: u32,
    /// The value group of its values, if it has one.
    pub values: Option<String>,
}

/// A register at its address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlacedRegister<'a> {
    pub peripheral: &'a Peripheral,
    pub register: &'a Register,
    pub address: u32,
}

/// Why a file could not be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The file is not well-formed XML.
    Xml(String),
    /// An element or attribute that has to be there is not.
    Missing { what: String, line: u32 },
    /// An attribute that has to be a number is not one.
    NotANumber { attribute: String, value: String, line: u32 },
    /// A peripheral places a register group that its module does not have.
    UnknownGroup { peripheral: String, module: String, group: String },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Xml(message) => write!(f, "not well-formed XML: {message}"),
            Error::Missing { what, line } => write!(f, "line {line}: missing {what}"),
            Error::NotANumber { attribute, value, line } => {
                write!(f, "line {line}: {attribute} is not a number: {value:?}")
            }
            Error::UnknownGroup { peripheral, module, group } => write!(
                f,
                "peripheral {peripheral} places register group {group}, \
                 which module {module} does not have"
            ),
        }
    }
}

impl std::error::Error for Error {}

impl Device {
    pub fn address_space(&self, id: &str) -> Option<&AddressSpace> {
        self.address_spaces.iter().find(|space| space.id == id)
    }

    pub fn peripheral(&self, name: &str) -> Option<&Peripheral> {
        self.peripherals.iter().find(|peripheral| peripheral.name == name)
    }

    /// The value of the property `name` in the group `group`.
    pub fn property(&self, group: &str, name: &str) -> Option<&str> {
        let group = self.property_groups.iter().find(|g| g.name == group)?;
        group.properties.iter().find(|(n, _)| n == name).map(|(_, value)| &value[..])
    }

    pub fn module(&self, name: &str) -> Option<&Module> {
        self.modules.iter().find(|module| module.name == name)
    }

    pub fn interrupt(&self, name: &str) -> Option<&Interrupt> {
        self.interrupts.iter().find(|interrupt| interrupt.name == name)
    }

    /// Every register of every peripheral in `address_space`, at its
    /// address, in the order the file lists them.
    pub fn registers(&self, address_space: &str) -> Vec<PlacedRegister<'_>> {
        let mut placed = Vec::new();
        for peripheral in &self.peripherals {
            for placement in &peripheral.register_groups {
                if placement.address_space != address_space {
                    continue;
                }
                // `parse` checked that every placed group exists.
                let Some(group) = self.group(&peripheral.module, &placement.name_in_module) else {
                    continue;
                };
                for register in &group.registers {
                    let address = placement.offset + register.offset;
                    placed.push(PlacedRegister { peripheral, register, address });
                }
            }
        }
        placed
    }

    fn group(&self, module: &str, name: &str) -> Option<&RegisterGroup> {
        self.module(module)?.register_groups.iter().find(|group| group.name == name)
    }
}

impl AddressSpace {
    pub fn segment(&self, name: &str) -> Option<&Segment> {
        self.segments.iter().find(|segment| segment.name == name)
    }
}

/// Read an ATDF file that describes one device.
pub fn parse(xml: &str) -> Result<Device, Error> {
    let document = Document::parse(xml).map_err(|error| Error::Xml(error.to_string()))?;
    let cx = Cx { document: &document };
    let root = document.root_element();
    let devices: Vec<_> = elements(cx.child(root, "devices")?, "device").collect();
    let [device] = devices[..] else {
        return Err(Error::Missing { what: "exactly one <device>".into(), line: cx.line(root) });
    };

    let address_spaces = elements(cx.child(device, "address-spaces")?, "address-space")
        .map(|space| cx.address_space(space))
        .collect::<Result<_, _>>()?;
    let mut peripherals = Vec::new();
    for module in elements(cx.child(device, "peripherals")?, "module") {
        let module_name = cx.attribute(module, "name")?;
        for instance in elements(module, "instance") {
            peripherals.push(cx.peripheral(instance, module_name)?);
        }
    }
    let interrupts = elements(cx.child(device, "interrupts")?, "interrupt")
        .map(|interrupt| cx.interrupt(interrupt))
        .collect::<Result<_, _>>()?;
    let modules = elements(cx.child(root, "modules")?, "module")
        .map(|module| cx.module(module))
        .collect::<Result<_, _>>()?;
    let variants = optional_elements(root, "variants", "variant")
        .map(|variant| {
            Ok(Variant {
                ordercode: cx.attribute(variant, "ordercode")?.into(),
                package: cx.attribute(variant, "package")?.into(),
                pinout: cx.optional(variant, "pinout"),
            })
        })
        .collect::<Result<_, Error>>()?;
    let property_groups = optional_elements(device, "property-groups", "property-group")
        .map(|group| {
            let properties = elements(group, "property")
                .map(|property| {
                    let name = cx.attribute(property, "name")?.into();
                    Ok((name, cx.attribute(property, "value")?.into()))
                })
                .collect::<Result<_, Error>>()?;
            Ok(PropertyGroup { name: cx.attribute(group, "name")?.into(), properties })
        })
        .collect::<Result<_, Error>>()?;
    let pinouts = optional_elements(root, "pinouts", "pinout")
        .map(|pinout| {
            let pins = elements(pinout, "pin")
                .map(|pin| {
                    Ok((cx.attribute(pin, "position")?.into(), cx.attribute(pin, "pad")?.into()))
                })
                .collect::<Result<_, Error>>()?;
            Ok(Pinout { name: cx.attribute(pinout, "name")?.into(), pins })
        })
        .collect::<Result<_, Error>>()?;

    let device = Device {
        name: cx.attribute(device, "name")?.into(),
        architecture: cx.attribute(device, "architecture")?.into(),
        family: cx.attribute(device, "family")?.into(),
        address_spaces,
        peripherals,
        interrupts,
        modules,
        variants,
        pinouts,
        property_groups,
    };
    for peripheral in &device.peripherals {
        for placement in &peripheral.register_groups {
            if device.group(&peripheral.module, &placement.name_in_module).is_none() {
                return Err(Error::UnknownGroup {
                    peripheral: peripheral.name.clone(),
                    module: peripheral.module.clone(),
                    group: placement.name_in_module.clone(),
                });
            }
        }
    }
    Ok(device)
}

/// The child elements of `node` called `name`.
fn elements<'a, 'input>(
    node: Node<'a, 'input>,
    name: &'static str,
) -> impl Iterator<Item = Node<'a, 'input>> {
    node.children().filter(move |child| child.has_tag_name(name))
}

/// The elements called `name` in `node`'s child `list`, or none if it has
/// no such child.
fn optional_elements<'a, 'input>(
    node: Node<'a, 'input>,
    list: &'static str,
    name: &'static str,
) -> impl Iterator<Item = Node<'a, 'input>> {
    node.children()
        .filter(move |child| child.has_tag_name(list))
        .flat_map(move |list| elements(list, name))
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

    fn child(self, node: Node<'a, 'input>, name: &str) -> Result<Node<'a, 'input>, Error> {
        node.children().find(|child| child.has_tag_name(name)).ok_or_else(|| Error::Missing {
            what: format!("<{name}> in <{}>", node.tag_name().name()),
            line: self.line(node),
        })
    }

    fn attribute(self, node: Node<'a, 'input>, name: &str) -> Result<&'a str, Error> {
        node.attribute(name).ok_or_else(|| Error::Missing {
            what: format!("attribute {name} of <{}>", node.tag_name().name()),
            line: self.line(node),
        })
    }

    fn optional(self, node: Node<'a, 'input>, name: &str) -> Option<String> {
        node.attribute(name).map(String::from)
    }

    fn number(self, node: Node<'a, 'input>, name: &str) -> Result<u32, Error> {
        let value = self.attribute(node, name)?;
        number(value).ok_or_else(|| Error::NotANumber {
            attribute: name.into(),
            value: value.into(),
            line: self.line(node),
        })
    }

    fn optional_number(self, node: Node<'a, 'input>, name: &str) -> Result<Option<u32>, Error> {
        node.attribute(name).map(|_| self.number(node, name)).transpose()
    }

    fn address_space(self, space: Node<'a, 'input>) -> Result<AddressSpace, Error> {
        let segments = elements(space, "memory-segment")
            .map(|segment| {
                Ok(Segment {
                    name: self.attribute(segment, "name")?.into(),
                    kind: self.attribute(segment, "type")?.into(),
                    start: self.number(segment, "start")?,
                    size: self.number(segment, "size")?,
                    page_size: self.optional_number(segment, "pagesize")?,
                })
            })
            .collect::<Result<_, Error>>()?;
        Ok(AddressSpace {
            id: self.attribute(space, "id")?.into(),
            start: self.number(space, "start")?,
            size: self.number(space, "size")?,
            segments,
        })
    }

    fn peripheral(self, instance: Node<'a, 'input>, module: &str) -> Result<Peripheral, Error> {
        let register_groups = elements(instance, "register-group")
            .map(|group| {
                Ok(GroupPlacement {
                    name: self.attribute(group, "name")?.into(),
                    name_in_module: self.attribute(group, "name-in-module")?.into(),
                    offset: self.number(group, "offset")?,
                    address_space: self.attribute(group, "address-space")?.into(),
                })
            })
            .collect::<Result<_, Error>>()?;
        let signals = match instance.children().find(|child| child.has_tag_name("signals")) {
            None => Vec::new(),
            Some(signals) => elements(signals, "signal")
                .map(|signal| {
                    Ok(Signal {
                        group: self.attribute(signal, "group")?.into(),
                        pad: self.attribute(signal, "pad")?.into(),
                        index: self.optional_number(signal, "index")?,
                        function: self.optional(signal, "function"),
                    })
                })
                .collect::<Result<_, Error>>()?,
        };
        Ok(Peripheral {
            name: self.attribute(instance, "name")?.into(),
            module: module.into(),
            register_groups,
            signals,
        })
    }

    fn interrupt(self, interrupt: Node<'a, 'input>) -> Result<Interrupt, Error> {
        Ok(Interrupt {
            index: self.number(interrupt, "index")?,
            name: self.attribute(interrupt, "name")?.into(),
            module_instance: self.optional(interrupt, "module-instance"),
            caption: self.optional(interrupt, "caption"),
        })
    }

    fn module(self, module: Node<'a, 'input>) -> Result<Module, Error> {
        let register_groups = elements(module, "register-group")
            .map(|group| {
                let registers = elements(group, "register")
                    .map(|register| self.register(register))
                    .collect::<Result<_, _>>()?;
                Ok(RegisterGroup { name: self.attribute(group, "name")?.into(), registers })
            })
            .collect::<Result<_, Error>>()?;
        let value_groups = elements(module, "value-group")
            .map(|group| {
                let values = elements(group, "value")
                    .map(|value| {
                        Ok(Value {
                            name: self.attribute(value, "name")?.into(),
                            caption: self.optional(value, "caption"),
                            value: self.number(value, "value")?,
                        })
                    })
                    .collect::<Result<_, Error>>()?;
                Ok(ValueGroup { name: self.attribute(group, "name")?.into(), values })
            })
            .collect::<Result<_, Error>>()?;
        Ok(Module { name: self.attribute(module, "name")?.into(), register_groups, value_groups })
    }

    fn register(self, register: Node<'a, 'input>) -> Result<Register, Error> {
        let bitfields = elements(register, "bitfield")
            .map(|bitfield| {
                Ok(Bitfield {
                    name: self.attribute(bitfield, "name")?.into(),
                    caption: self.optional(bitfield, "caption"),
                    mask: self.number(bitfield, "mask")?,
                    values: self.optional(bitfield, "values"),
                })
            })
            .collect::<Result<_, Error>>()?;
        Ok(Register {
            name: self.attribute(register, "name")?.into(),
            caption: self.optional(register, "caption"),
            offset: self.number(register, "offset")?,
            size: self.number(register, "size")?,
            mask: self.optional_number(register, "mask")?,
            initial: self.optional_number(register, "initval")?,
            bitfields,
        })
    }
}

/// A number as ATDF files write them: hexadecimal with `0x`, or decimal.
fn number(text: &str) -> Option<u32> {
    match text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")) {
        Some(hex) => u32::from_str_radix(hex, 16).ok(),
        None => text.parse().ok(),
    }
}

#[cfg(test)]
mod tests;
