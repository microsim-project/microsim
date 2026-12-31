//! Building a board from its file.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::param::Parameters;
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Crystal, Drive, NetId, Rails, SourceId};
use microsim_core::{FindingKind, Part as Placed};
use microsim_loader::{LoadError, Segment, elf_parse, ihex_parse};
use microsim_parts::discrete::ssm3j372r;
use microsim_parts::passive::resistor::Resistor;
use microsim_parts::passive::{capacitor, crystal, resistor};
use microsim_registry::registry::Source as Described;
use microsim_registry::{PartBuilder, PartError};

use super::join::{Joined, Point};
use super::tree::{Firmware, Placement, Read, Reader, Tree, in_scope, within};
use super::{Component, Error, File, Kind, On, Part, Transistor, Value, invalid};
use crate::ELECTRICAL;

/// Builds a board from its file. Made with [`load`](crate::load).
///
/// What it is given is checked as the board is built.
pub struct Loader<'a> {
    file: File,
    text: String,
    read: Option<Box<Read<'a>>>,
    firmware: Option<Vec<u8>>,
    /// What memories hold, by the component and the memory's name.
    memories: BTreeMap<(String, String), Vec<u8>>,
    /// The supplies that are disabled, by their names, or all.
    disabled: Disabled,
}

#[derive(Debug)]
enum Disabled {
    Some(Vec<String>),
    All,
}

impl fmt::Debug for Loader<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let loader = &mut f.debug_struct("Loader");
        loader.field("file", &self.file).field("disabled", &self.disabled).finish_non_exhaustive()
    }
}

/// Read the board file `text`, to build the board that it describes.
///
/// ```
/// use microsim_core::sim::{Sim, Time};
/// use microsim_core::sim::net::Level;
///
/// let mut sim = Sim::new();
/// let board = microsim_board::load(
///     r#"
///     name = "inverter"
///
///     [power.5V]
///     voltage = "5 V"
///     reference = "GND"
///
///     [pin]
///     Y = "U1.1Y"
///
///     [component.U1]
///     part = "SN74HC04N"
///     pin = { VCC = "5V", GND = "GND", 1A = "GND", 2A = "GND", 3A = "GND", 4A = "GND", 5A = "GND", 6A = "GND" }
///     "#,
/// )?
/// .build(&mut sim)?;
/// sim.run_until(Time::from_us(1))?;
/// let y = board.net("Y").expect("the board has the pin");
/// assert_eq!(sim.nets().level(y), Level::High);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn load<'a>(text: &str) -> Result<Loader<'a>, Error> {
    Ok(Loader {
        file: File::parse(text)?,
        text: text.to_owned(),
        read: None,
        firmware: None,
        memories: BTreeMap::new(),
        disabled: Disabled::Some(Vec::new()),
    })
}

impl<'a> Loader<'a> {
    /// The board's file, as it was read.
    pub fn file(&self) -> &File {
        &self.file
    }

    /// Read the files that the board file names with `read`, such as the
    /// firmware of its chips and the boards inside it. It gives the file's
    /// contents, or why it cannot be read.
    ///
    /// A path starts from the folder of the board file that was loaded, also
    /// for a file that a board inside it names.
    #[must_use]
    pub fn files(mut self, read: impl Fn(&str) -> Result<Vec<u8>, String> + 'a) -> Self {
        self.read = Some(Box::new(read));
        self
    }

    /// Give the board `firmware`, an ELF file or Intel HEX. It goes where the
    /// board file's `[firmware]` says, in place of what the file has there.
    #[must_use]
    pub fn firmware(mut self, firmware: impl Into<Vec<u8>>) -> Self {
        self.firmware = Some(firmware.into());
        self
    }

    /// Have the memory `name` of the chip `component` hold `data` from its
    /// start, in place of what the board file has for it: such as the memory
    /// `"rom"` of `"U1"`, or of `"PICO.U1"`, which is on a board inside this
    /// one.
    ///
    /// An RP2040 needs its boot ROM's image so, which is not part of Microsim.
    #[must_use]
    pub fn memory(
        mut self,
        component: impl Into<String>,
        name: impl Into<String>,
        data: impl Into<Vec<u8>>,
    ) -> Self {
        self.memories.insert((component.into(), name.into()), data.into());
        self
    }

    /// Leave out the supply `name`, such as `"5V"`, or `"UNO.5V"` for one of a
    /// board inside this one. Its nets stay, and something else has to hold
    /// them, such as a [source](Sim::source_add). An input that is tied to them
    /// needs a driver there too, as a source gives a net no level.
    #[must_use]
    pub fn power_disable(mut self, name: impl Into<String>) -> Self {
        if let Disabled::Some(names) = &mut self.disabled {
            names.push(name.into());
        }
        self
    }

    /// Leave out every supply, also those of the boards inside this one.
    #[must_use]
    pub fn power_disable_all(mut self) -> Self {
        self.disabled = Disabled::All;
        self
    }

    /// Build the board in `sim`.
    ///
    /// If that fails, `sim` may have a part of it.
    pub fn build(self, sim: &mut Sim) -> Result<Board, Error> {
        let reader = Reader { read: self.read.as_deref() };
        let mut tree = reader.tree(self.file, &self.text, self.firmware)?;
        for ((component, memory), data) in self.memories {
            let Some(placement) = tree.part_mut(&component) else {
                let key = format!("component.{component}.memory.{memory}");
                return invalid(key, format!("the board has no part {component}"));
            };
            placement.memories.insert(memory, data);
        }
        let joined = Joined::of(&tree)?;
        let supplies = supplies(&tree, &joined, &self.disabled)?;
        let mut build = Build { nets: BTreeMap::new(), joined, board: Board::default(), sim };
        build.nets_add();
        build.supplies_add(supplies);
        for board in tree.all() {
            build.components(board).map_err(|error| in_scope(&board.scope, error))?;
            build.allow(board).map_err(|error| in_scope(&board.scope, error))?;
        }
        Ok(build.board)
    }
}

/// A board that was built from its file.
///
/// Everything on it is named as in the board file, with what is on a board
/// inside it named through that board: the component `UNO.U1`, its pin
/// `UNO.U1.PD7` and the net `UNO.SCK`.
#[derive(Clone, Debug, Default)]
pub struct Board {
    nets: BTreeMap<String, NetId>,
    parts: BTreeMap<String, Placed>,
    supplies: BTreeMap<String, SourceId>,
}

impl Board {
    /// The net called `name`, or the one that the pin called `name` is on: a
    /// pin of the board, such as `"D7"`, or of a component, such as
    /// `"U1.PD7"`, by its pad, its supply or its number.
    pub fn net(&self, name: &str) -> Option<NetId> {
        self.nets.get(name).copied()
    }

    /// The part that is the component `reference`. Resistors, capacitors,
    /// crystals, resonators and transistors are none.
    pub fn part(&self, reference: &str) -> Option<&Placed> {
        self.parts.get(reference)
    }

    /// The source of the supply `name`, such as `"5V"`, with which
    /// [`Sim::source_set`] changes its voltage. There is none for a supply that
    /// was left out.
    pub fn supply(&self, name: &str) -> Option<SourceId> {
        self.supplies.get(name).copied()
    }
}

/// A supply to add between two groups of points.
struct Supply {
    name: String,
    ends: [usize; 2],
    volts: f64,
}

/// The supplies of `tree` that are not disabled, if none closes a loop.
fn supplies(tree: &Tree, joined: &Joined, disabled: &Disabled) -> Result<Vec<Supply>, Error> {
    let mut supplies = Vec::new();
    let mut names = Vec::new();
    let mut towards: BTreeMap<usize, usize> = BTreeMap::new();
    for board in tree.all() {
        for (net, supply) in &board.file.supplies {
            let name = within(&board.scope, net);
            names.push(name.clone());
            let off = match disabled {
                Disabled::All => true,
                Disabled::Some(names) => names.contains(&name),
            };
            if off {
                continue;
            }
            let ends = [net, &supply.reference].map(|net| {
                let net = joined.find(&Point::net(&board.scope, net));
                net.expect("the nets of the supplies are joined")
            });
            let [one, other] = ends.map(|mut group| {
                while let Some(&next) = towards.get(&group) {
                    group = next;
                }
                group
            });
            if one == other {
                let error = invalid(format!("power.{net}"), "the supply is in a loop of supplies");
                return error.map_err(|error| in_scope(&board.scope, error));
            }
            towards.insert(one, other);
            supplies.push(Supply { name, ends, volts: supply.voltage.as_volts() });
        }
    }
    match disabled {
        Disabled::Some(disabled) => match disabled.iter().find(|name| !names.contains(name)) {
            Some(name) => invalid(format!("power.{name}"), "there is no such supply to disable"),
            None => Ok(supplies),
        },
        Disabled::All => Ok(supplies),
    }
}

/// A board that is being built.
struct Build<'s> {
    sim: &'s mut Sim,
    joined: Joined,
    /// The net of each group of points.
    nets: BTreeMap<usize, NetId>,
    board: Board,
}

impl Build<'_> {
    /// Add a net for each group of points, named after the first: a net of the
    /// outermost board, if one is among them.
    fn nets_add(&mut self) {
        for (point, group) in self.joined.points() {
            let name = match point {
                Point::Net { name, .. } | Point::Own { name, .. } => name.clone(),
                Point::Pin { reference, pin, .. } => within(reference, pin),
            };
            let sim = &mut *self.sim;
            let net = *self.nets.entry(group).or_insert_with(|| sim.net_add(&name[..]));
            self.board.nets.insert(name, net);
        }
    }

    /// Add a source for each supply. As a source gives its nets a voltage and
    /// no level, drivers hold them high and low too, for the inputs that are
    /// tied to them. A net that one supply holds and another is above is high.
    /// One that several supplies are above has one driver.
    fn supplies_add(&mut self, supplies: Vec<Supply>) {
        let mut held: BTreeSet<NetId> =
            supplies.iter().map(|supply| self.nets[&supply.ends[0]]).collect();
        for Supply { name, ends, volts } in supplies {
            let [vcc, gnd] = ends.map(|group| self.nets[&group]);
            let source = self.sim.source_add(vcc, gnd, volts);
            let component = self.sim.component_add(&name[..], Some("supply"));
            self.sim.rails_set(component, Rails { vcc, gnd });
            let mut sim = self.sim.build(component);
            for (net, drive, by) in [(vcc, Drive::High, "positive"), (gnd, Drive::Low, "negative")]
            {
                if drive == Drive::High || held.insert(net) {
                    let driver = sim.driver_add(net, ELECTRICAL);
                    sim.push_pull(driver, by);
                    sim.drive(driver, drive);
                }
            }
            self.board.supplies.insert(name, source);
        }
    }

    /// Let the findings pass that the file of `board` allows.
    fn allow(&mut self, board: &Tree) -> Result<(), Error> {
        for on in &board.file.allowed.floating_inputs {
            let refused = |message| Error { key: "allow.floating-inputs".into(), message };
            for point in board.on(on).map_err(refused)? {
                let Some(group) = self.joined.find(&point) else {
                    let (On::Net(name) | On::Pin { pin: name, .. }) = on;
                    return Err(refused(format!("{name} is on nothing")));
                };
                self.sim.allow_on(FindingKind::FloatingInput, self.nets[&group]);
            }
        }
        Ok(())
    }

    /// Place the components of `board`, but not those of the boards inside it.
    fn components(&mut self, board: &Tree) -> Result<(), Error> {
        for (reference, Component { kind, .. }) in &board.file.components {
            let name = within(&board.scope, reference);
            match kind {
                Kind::Part(part) => {
                    let placement = &board.parts[reference];
                    self.part(&format!("component.{reference}"), &name, part, placement)?;
                }
                Kind::Resistor { resistance, tolerance } => {
                    let ends = self.ends(&name, ["1", "2"]);
                    let mut of = Resistor::new(*resistance);
                    if let Some(tolerance) = tolerance {
                        of = of.tolerance(tolerance.as_fraction() * 100.0);
                    }
                    let parameters = Parameters::new(vec![of.parameter()]);
                    let value = resistance.to_string();
                    let mut sim = self.sim.component_build(name, Some(&value));
                    let resistance = parameters.resistance("R", &sim);
                    resistor::add(&mut sim, ends, resistance);
                }
                Kind::Capacitor(capacitance) => {
                    let ends = self.ends(&name, ["1", "2"]);
                    let value = capacitance.to_string();
                    let mut sim = self.sim.component_build(name, Some(&value));
                    capacitor::add(&mut sim, ends, *capacitance);
                }
                Kind::Crystal(frequency) => {
                    let ends = self.ends(&name, ["1", "2"]);
                    let value = frequency.to_string();
                    let mut sim = self.sim.component_build(name, Some(&value));
                    crystal::add(&mut sim, ends, Crystal::new(*frequency));
                }
                Kind::Resonator { frequency, capacitors } => {
                    let [input, ground, output] = self.ends(&name, ["1", "2", "3"]);
                    let value = frequency.to_string();
                    let mut sim = self.sim.component_build(name, Some(&value));
                    let pins = Pins { input, output, ground };
                    crystal_add(&mut sim, pins, Crystal::new(*frequency), *capacitors);
                }
                Kind::Transistor(Transistor::Ssm3j372r) => {
                    let [gate, source, drain] = self.ends(&name, ["1", "2", "3"]);
                    let mut sim = self.sim.component_build(name, Some("SSM3J372R"));
                    let pins = ssm3j372r::Pins { gate, source, drain };
                    ssm3j372r::add(&mut sim, pins, &Parameters::new(ssm3j372r::PARAMETERS));
                }
                // Its components are placed as those of a board of their own.
                Kind::Board { .. } => {}
            }
        }
        Ok(())
    }

    /// The nets of `pins` of the component `reference`. One that is unconnected
    /// gets a net of its own.
    fn ends<const N: usize>(&mut self, reference: &str, pins: [&str; N]) -> [NetId; N] {
        pins.map(|pin| {
            let name = within(reference, pin);
            let sim = &mut *self.sim;
            *self.board.nets.entry(name).or_insert_with_key(|name| sim.net_add(&name[..]))
        })
    }

    /// Place the part of the component at `key` as `reference`.
    fn part(
        &mut self,
        key: &str,
        reference: &str,
        part: &Part,
        placement: &Placement,
    ) -> Result<(), Error> {
        let at = |of: &str| {
            let key = if of.is_empty() { key.to_owned() } else { format!("{key}.{of}") };
            move |error: PartError| Error { key, message: error.to_string() }
        };
        let pinout = placement.listing.pinout;
        let mut builder = microsim_registry::part(&part.name).map_err(at("part"))?;
        let numbers = pinout.pins.iter().chain(&pinout.supplies).map(|(number, _)| number);
        for number in numbers {
            if let Some(&net) = self.board.nets.get(&within(reference, number)) {
                builder = builder.pin(number, net).map_err(at("pin"))?;
            }
        }
        for (fuse, &value) in &part.fuses {
            builder = builder.fuse(fuse, value).map_err(at(&format!("fuse.{fuse}")))?;
        }
        if let Some(revision) = &part.revision {
            builder = builder.revision(revision).map_err(at("revision"))?;
        }
        for (symbol, value) in &part.params {
            let set = match value {
                Value::Preset(preset) => builder.param(symbol, *preset),
                Value::Own(text) => builder.param(symbol, &text[..]),
            };
            builder = set.map_err(at(&format!("param.{symbol}")))?;
        }
        for (memory, data) in &placement.memories {
            builder = builder.memory(memory, data).map_err(at(&format!("memory.{memory}")))?;
        }
        builder = program(key, builder, placement)?;
        let placed = builder.build(reference, self.sim).map_err(at(""))?;
        self.name_pins(reference, placement, &placed);
        self.board.parts.insert(reference.to_owned(), placed);
        Ok(())
    }

    /// Have the board find the pins of the part `placed` by their pads and
    /// supplies too, and those that the file leaves unconnected. A supply whose
    /// pins are on different nets has no net by its name.
    fn name_pins(&mut self, reference: &str, placement: &Placement, placed: &Placed) {
        let pinout = placement.listing.pinout;
        for (number, pads) in &pinout.pins {
            let own = pads.iter().find_map(|pad| placed.pad(pad).ok());
            let number = within(reference, number);
            let Some(net) = self.board.nets.get(&number).copied().or(own) else { continue };
            self.board.nets.insert(number, net);
            for pad in pads {
                self.board.nets.insert(within(reference, pad), net);
            }
        }
        let mut supplies: BTreeMap<&str, Vec<NetId>> = BTreeMap::new();
        for (number, names) in &pinout.supplies {
            let net = self.board.nets.get(&within(reference, number)).copied();
            for name in names {
                supplies.entry(name).or_default().extend(net);
            }
        }
        for (name, nets) in supplies {
            if let Some((&net, others)) = nets.split_first()
                && others.iter().all(|&other| other == net)
            {
                self.board.nets.insert(within(reference, name), net);
            }
        }
    }
}

/// Give the part of `builder`, the component at `key`, its contents and its
/// firmware.
fn program(key: &str, builder: PartBuilder, placement: &Placement) -> Result<PartBuilder, Error> {
    let refused = |of: &str, message: String| Error { key: format!("{key}.{of}"), message };
    let Some(Firmware { file, address }) = &placement.firmware else {
        return match &placement.contents {
            Some(contents) => {
                builder.contents(contents).map_err(|error| refused("contents", error.to_string()))
            }
            None => Ok(builder),
        };
    };
    let Some(address) = *address else {
        return match is_elf(file) {
            true => builder.firmware(file).map_err(|error| refused("firmware", error.to_string())),
            false => {
                let segments = hex(file).map_err(|error| refused("firmware", error.to_string()))?;
                Ok(builder.segments(&segments))
            }
        };
    };
    let image = image(file, address, placement).map_err(|why| refused("firmware", why))?;
    builder.contents(&image).map_err(|error| refused("firmware", error.to_string()))
}

/// What the memory of `placement` holds once the firmware `file` is written to
/// it, where a chip sees the memory at `address`. What the firmware leaves is
/// what the memory held before, or else erased.
fn image(file: &[u8], address: u32, placement: &Placement) -> Result<Vec<u8>, String> {
    let name = placement.listing.name();
    let holds = match placement.listing.source {
        Described::Part(description) => description.contents,
        _ => None,
    };
    let Some(holds) = holds else {
        return Err(format!("the {name} is no memory, so it has no address for firmware"));
    };
    let mut image = match &placement.contents {
        Some(contents) => {
            holds.check(contents).map_err(|error| error.to_string())?;
            contents.clone()
        }
        None => vec![0xFF; holds.bytes],
    };
    let segments = match is_elf(file) {
        // For whichever chip it is: the memory does not know who reads it.
        true => machine(file).and_then(|machine| elf_parse(file, machine)),
        false => hex(file),
    };
    for Segment { addr, data } in segments.map_err(|error| error.to_string())? {
        let start = addr.checked_sub(address).and_then(|start| usize::try_from(start).ok());
        let range = start.and_then(|start| image.get_mut(start..start.checked_add(data.len())?));
        let Some(range) = range else {
            return Err(format!(
                "{} bytes at 0x{addr:08X} are outside the {name}, which is at 0x{address:08X}",
                data.len()
            ));
        };
        range.copy_from_slice(&data);
    }
    Ok(image)
}

fn is_elf(file: &[u8]) -> bool {
    file.starts_with(b"\x7FELF")
}

/// The machine that an ELF file says it is for, its `e_machine`.
fn machine(elf: &[u8]) -> Result<u16, LoadError> {
    match elf.get(18..20) {
        Some(&[low, high]) => Ok(u16::from_le_bytes([low, high])),
        _ => Err(LoadError::Elf("the header is cut short")),
    }
}

fn hex(file: &[u8]) -> Result<Vec<Segment>, LoadError> {
    let text = str::from_utf8(file)
        .map_err(|_| LoadError::Refused("it is neither an ELF file nor Intel HEX".into()))?;
    ihex_parse(text)
}
