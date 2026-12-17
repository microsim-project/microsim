//! Netlists: the components of a board and the nets that connect their
//! pins, as plain data.
//!
//! A board is built from its netlist. This crate only reads netlists. It
//! knows nothing of what the components do.
//!
//! # KiCad
//!
//! [`read_kicad`] reads the netlist that KiCad's schematic editor, Eeschema,
//! exports for its board editor. It is written from the Eeschema 5.0
//! reference manual, revision 5.0.2, section 15.5, "Intermediate Netlist
//! structure", which describes the netlist's XML form. The netlist read here
//! is the same tree written as S-expressions instead: KiCad's source
//! documents its writer, `NETLIST_EXPORTER_KICAD`, as "basically the XML
//! netlist just formatted slightly different". Element `<comp ref="U1">` is
//! `(comp (ref U1) …)`, and an attribute is a list of its own.
//!
//! Of the manual's five sections, the components, the library parts and
//! the nets are read. The header and the libraries are comments for the
//! board: section 15.5.2 says that the header "can be considered a comment
//! section". Elements the reader does not use, such as time stamps, are
//! skipped.
//!
//! The manual describes version D. KiCad 10 exports version E. The KiCad 10.0
//! Schematic Editor reference manual, revision 10.0.8, still describes D, in
//! "Intermediate Netlist File" on pages 269 to 271. It shows E only by
//! example, in "Netlist examples" on page 151, a listing that stops in its
//! fourth component. There and in a netlist that Eeschema 10.0.8 exported,
//! version E has the elements that D has, and the reader reads them the same.
//! What E adds is skipped: the `fields` and `property` of a component, the
//! `units` of a symbol, and the `pinfunction` and `pintype` of a node. Every
//! value is quoted in E, which the S-expressions take either way.
//!
//! What the reader cannot be sure of is an error, never a guess:
//!
//! - A netlist of a version other than D or E.
//! - A quoted string with a backslash. The manual does not say how strings are
//!   escaped, and the netlists this was written against have none.
//! - A component without a reference or value, or two with one reference.
//! - A node of a component that is not in the netlist, or a pin on two nets. A
//!   pin listed twice on one net is one connection: KiCad lists a pin that the
//!   units of a symbol share, such as each gate's supply pin, once for each
//!   unit.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

mod sexpr;

use sexpr::Item;

/// A board's components and the nets that connect them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Netlist {
    /// In the order of the netlist.
    pub components: Vec<Component>,
    /// The symbols the components were drawn with, with their pins, in the
    /// order of the netlist.
    pub parts: Vec<LibPart>,
    /// In the order of the netlist.
    pub nets: Vec<Net>,
}

/// A component on the board.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Component {
    /// Its reference designator, such as `"U1"`.
    pub reference: String,
    /// What it is, such as `"74LS00"` or `"10K"`.
    pub value: String,
    /// Its footprint, such as `"Package_DIP:DIP-14_W7.62mm"`, if it has one.
    pub footprint: Option<String>,
    /// The symbol it was drawn with, if the netlist says.
    pub symbol: Option<Symbol>,
}

/// A symbol in a library.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Symbol {
    /// The library, such as `"74xx"`.
    pub library: String,
    /// The symbol's name in it, such as `"74LS00"`.
    pub part: String,
}

/// A symbol and its pins, as the library defines them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LibPart {
    pub symbol: Symbol,
    /// In the order of the netlist.
    pub pins: Vec<LibPin>,
}

/// A pin of a symbol.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LibPin {
    /// Its number, such as `"1"`, which is the pin of the package.
    pub number: String,
    /// Its name in the library, such as `"~CLR"`.
    pub name: String,
    /// Its electrical type, such as `"input"` or `"power_in"`.
    pub kind: String,
}

/// A net: pins that are connected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Net {
    /// A number for the net, unique in the netlist.
    pub code: u32,
    /// Its name, such as `"/Clock/HLT"`, or one the editor made up, such as
    /// `"Net-(U1-Pad3)"`. It may be empty.
    pub name: String,
    /// In the order of the netlist.
    pub nodes: Vec<Node>,
}

/// A pin of a component on a net.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Node {
    /// The component's reference designator.
    pub reference: String,
    /// The pin's number.
    pub pin: String,
}

impl Netlist {
    /// The component with `reference`, if there is one.
    pub fn component(&self, reference: &str) -> Option<&Component> {
        self.components.iter().find(|component| component.reference == reference)
    }

    /// The net that pin `pin` of component `reference` is on, if any. A
    /// pin on no net is not connected.
    pub fn net_of(&self, reference: &str, pin: &str) -> Option<&Net> {
        self.nets
            .iter()
            .find(|net| net.nodes.iter().any(|node| node.reference == reference && node.pin == pin))
    }

    /// The library part of a symbol, if the netlist has it.
    pub fn part(&self, symbol: &Symbol) -> Option<&LibPart> {
        self.parts.iter().find(|part| &part.symbol == symbol)
    }
}

/// Why a netlist could not be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    /// The line it was found on, counted from 1.
    pub line: usize,
    pub message: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "line {}: {}", self.line, self.message)
    }
}

impl std::error::Error for Error {}

fn error<T>(line: usize, message: impl Into<String>) -> Result<T, Error> {
    Err(Error { line, message: message.into() })
}

/// Read a netlist that KiCad's Eeschema exported, in its S-expression form.
/// See the [crate] documentation for what it reads.
pub fn read_kicad(text: &str) -> Result<Netlist, Error> {
    let root = sexpr::parse(text)?;
    let Some("export") = root.key() else {
        return error(root.line(), "a KiCad netlist starts with (export");
    };
    match root.only("version")?.map(|version| version.value()).transpose()? {
        Some("D" | "E") => {}
        Some(version) => {
            return error(root.line(), format!("netlist version {version} is neither D nor E"));
        }
        None => return error(root.line(), "the netlist has no version"),
    }

    let mut components = Vec::new();
    let mut references = BTreeSet::new();
    if let Some(section) = root.only("components")? {
        for comp in section.children("comp") {
            let component = read_component(comp)?;
            if !references.insert(component.reference.clone()) {
                let message = format!("two components are {}", component.reference);
                return error(comp.line(), message);
            }
            components.push(component);
        }
    }

    let mut parts = Vec::new();
    if let Some(section) = root.only("libparts")? {
        for libpart in section.children("libpart") {
            parts.push(read_libpart(libpart)?);
        }
    }

    let mut nets = Vec::new();
    let mut codes = BTreeSet::new();
    let mut pins: BTreeMap<Node, u32> = BTreeMap::new();
    if let Some(section) = root.only("nets")? {
        for item in section.children("net") {
            let mut net = read_net(item)?;
            if !codes.insert(net.code) {
                return error(item.line(), format!("two nets have code {}", net.code));
            }
            // A symbol drawn in units, such as one per gate, lists a pin
            // they share once for each unit. It is one connection.
            let mut seen = BTreeSet::new();
            net.nodes.retain(|node| seen.insert(node.clone()));
            for node in &net.nodes {
                if !references.contains(&node.reference) {
                    let message = format!("net {} names no component {}", net.name, node.reference);
                    return error(item.line(), message);
                }
                if let Some(other) = pins.insert(node.clone(), net.code) {
                    let message = format!(
                        "pin {} of {} is on nets {other} and {}",
                        node.pin, node.reference, net.code
                    );
                    return error(item.line(), message);
                }
            }
            nets.push(net);
        }
    }
    Ok(Netlist { components, parts, nets })
}

fn read_component(comp: &Item) -> Result<Component, Error> {
    let required = |key: &str| match comp.only(key)? {
        Some(item) => Ok(item.value()?.to_owned()),
        None => error(comp.line(), format!("a component has no {key}")),
    };
    let reference = required("ref")?;
    let value = required("value")?;
    let footprint = comp.only("footprint")?.map(|item| item.value().map(str::to_owned));
    let symbol = comp.only("libsource")?.map(read_symbol).transpose()?;
    Ok(Component { reference, value, footprint: footprint.transpose()?, symbol })
}

fn read_symbol(item: &Item) -> Result<Symbol, Error> {
    let required = |key: &str| match item.only(key)? {
        Some(field) => Ok(field.value()?.to_owned()),
        None => error(item.line(), format!("a symbol has no {key}")),
    };
    Ok(Symbol { library: required("lib")?, part: required("part")? })
}

fn read_libpart(libpart: &Item) -> Result<LibPart, Error> {
    let symbol = read_symbol(libpart)?;
    let mut pins = Vec::new();
    if let Some(list) = libpart.only("pins")? {
        for pin in list.children("pin") {
            let required = |key: &str| match pin.only(key)? {
                Some(field) => Ok(field.value()?.to_owned()),
                None => error(pin.line(), format!("a pin of {} has no {key}", symbol.part)),
            };
            pins.push(LibPin {
                number: required("num")?,
                name: required("name")?,
                kind: required("type")?,
            });
        }
    }
    Ok(LibPart { symbol, pins })
}

fn read_net(item: &Item) -> Result<Net, Error> {
    let code = match item.only("code")? {
        Some(code) => match code.value()?.parse() {
            Ok(code) => code,
            Err(_) => return error(code.line(), "a net's code is not a number"),
        },
        None => return error(item.line(), "a net has no code"),
    };
    let name = match item.only("name")? {
        Some(name) => name.value()?.to_owned(),
        None => return error(item.line(), "a net has no name"),
    };
    let mut nodes = Vec::new();
    for node in item.children("node") {
        let required = |key: &str| match node.only(key)? {
            Some(field) => Ok(field.value()?.to_owned()),
            None => error(node.line(), format!("a node of net {name} has no {key}")),
        };
        nodes.push(Node { reference: required("ref")?, pin: required("pin")? });
    }
    Ok(Net { code, name, nodes })
}

#[cfg(test)]
mod tests;
