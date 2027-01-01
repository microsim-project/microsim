//! Boards built from board files or from their netlists, with no code of their
//! own.
//!
//! [`load`] reads a board file, a TOML file that describes a board by its
//! components and what connects them: see [`mod@file`]. The rest of this page
//! is about netlists. [`boards`] has the board files that come with Microsim.
//!
//! A [`Builder`] takes a board's [`Netlist`] and a [`Catalogue`], which says
//! how to put a part of each value, such as `74LS00`, on a board: how many
//! pins it has and the model to add, given the net on each pin. It makes a
//! net in the simulation for each of the netlist's nets, under the same
//! name, and adds each component's model on them. The [`Board`] it gives
//! back finds the nets by name or by pin.
//!
//! Each placed component is a component of the simulation too, with its
//! reference and value, such as IC7, a 74HCT574. The findings of its model
//! name it: see [`Sim::build`].
//!
//! [`catalogue::standard`] has every part in `microsim-parts` that has a
//! package. A component can also be placed with a part of its own, such as
//! a memory with contents, or left out, such as an LED or a resistor that
//! the test reads or drives around.
//!
//! The parameters of a part's datasheet, such as its delays, are set by the
//! component's reference and the datasheet's symbol, with
//! [`Builder::param`]. What is not set follows from the simulation's seed,
//! unless [`Builder::params`] or [`Sim::params_set`] chooses otherwise.
//!
//! A part that has a [`Description`] has its supply checked while the
//! simulation runs, as a chip has. It is dead while it has no power. The other
//! parts take their supply for granted.
//!
//! What the builder cannot be sure of is an [`Error`], never a guess:
//!
//! - A component whose value the catalogue does not know, unless it is placed
//!   or left out. Leaving it out takes a reason, which the board keeps.
//! - A resistor whose value cannot be read, if the catalogue [reads
//!   them](Catalogue::resistors_read).
//! - A pin the netlist puts a placed component's pin on that its package does
//!   not have.
//! - A part with a [`Description`] whose VCC or GND pins are not on the supply
//!   nets of those names.
//! - A name in the builder that the netlist does not have, such as a component
//!   to leave out that is not on the board.
//! - A parameter that a component does not have, or a value outside its limits,
//!   unless [`Builder::param_force`] sets it.
//! - Two nets of one name, as the board finds nets by their names.
//!
//! The supply nets are driven high and low from the start, so an input tied
//! to VCC reads high. They are the rails of every component placed: an
//! output that drives high is at the voltage of VCC, and one that drives
//! low at that of GND. The board does not say how far VCC is above GND. A
//! source between the two does, see [`Sim::source_add`].
//!
//! A pin the netlist leaves unconnected is on a net of its own that nothing
//! drives, so it floats, and the part's model reports
//! it where its datasheet needs a level.
//!
//! ```
//! use microsim_board::{Builder, catalogue, netlist};
//! use microsim_core::sim::Sim;
//!
//! // A 74LS00 with an LED on its first gate's output.
//! let netlist = netlist::kicad_read(
//!     "(export (version D)
//!        (components (comp (ref U1) (value 74LS00)) (comp (ref D1) (value RED)))
//!        (nets
//!          (net (code 1) (name VCC) (node (ref U1) (pin 14)))
//!          (net (code 2) (name GND) (node (ref U1) (pin 7)) (node (ref D1) (pin 1)))
//!          (net (code 3) (name /Y) (node (ref U1) (pin 3)) (node (ref D1) (pin 2)))))",
//! )?;
//! let catalogue = catalogue::standard();
//! let mut sim = Sim::new();
//! let board = Builder::new(&netlist, &catalogue, "VCC", "GND")
//!     .leave_out("D1", "an LED: the test reads its net")
//!     .build(&mut sim)?;
//! assert_eq!(board.net("/Y"), board.pin("D1", "2"));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::fmt;
use std::rc::Rc;

use microsim_core::ComponentId;
use microsim_core::chip::BuildError;
use microsim_core::param::{Param, Parameter, Parameters, Row};
use microsim_core::part::{Item, SetupError};
use microsim_core::sim::net::{Drive, Electrical, NetId, Rails};
use microsim_core::sim::{self, Sim};
use microsim_core::units::{Resistance, Voltage};
use microsim_netlist::Netlist;
use microsim_parts::description::{Description, Supply};
use microsim_parts::passive::resistor::Resistor;

pub mod boards;
pub mod catalogue;
pub mod file;

pub use file::load;
pub use microsim_netlist as netlist;

/// The electrical characteristics of the bench's drivers, which are no real
/// part's.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// Adds a part's model to a simulation, given the net on each of its pins and
/// its parameters.
type Add = dyn Fn(&mut sim::Builder, &dyn Fn(u8) -> NetId, &Parameters);

/// How to put one kind of part on a board.
#[derive(Clone)]
pub struct Part {
    /// How many pins it has.
    pins: u8,
    model: Model,
}

/// Where a part's model comes from.
#[derive(Clone)]
enum Model {
    /// With its parameters, which the board can set.
    Add(Cow<'static, [Row]>, Rc<Add>),
    /// From the part's description, which has its supply checked too, and
    /// parameters for each supply, and the contents that the board gives it.
    Described(&'static Description, Option<Rc<[u8]>>),
}

impl Part {
    /// The part that `description` describes, with the parameters it has at
    /// the board's voltage.
    ///
    /// Its supply is checked, so the board needs a voltage: see
    /// [`Builder::volts`].
    pub fn described(description: &'static Description) -> Part {
        Part::of(description, None)
    }

    /// The part that `description` describes, as [`Part::described`] has it,
    /// holding `contents`, such as an EEPROM that was programmed before it
    /// went on the board. The board does not build if the part holds another
    /// number of bytes.
    pub fn with_contents(description: &'static Description, contents: impl Into<Rc<[u8]>>) -> Part {
        Part::of(description, Some(contents.into()))
    }

    fn of(description: &'static Description, contents: Option<Rc<[u8]>>) -> Part {
        let pins = description.pins.len().try_into().expect("a part has fewer than 256 pins");
        Part { pins, model: Model::Described(description, contents) }
    }

    /// A part of `pins` pins, added by `add` from the net on each of them, by
    /// number from 1.
    ///
    /// The board does not know which of its pins are supplies, and so does not
    /// check that they are on the supply nets.
    pub fn new(pins: u8, add: impl Fn(&mut sim::Builder, &dyn Fn(u8) -> NetId) + 'static) -> Part {
        Part::with_parameters(pins, &[], move |sim, pin, _| add(sim, pin))
    }

    /// A part of `pins` pins with the parameters `rows`, such as those of a
    /// [`Table`](microsim_core::param::Table), added by `add` from
    /// the net on each of its pins and from what the board chose for its
    /// parameters. As with [`Part::new`], its supply pins are not checked.
    pub fn with_parameters(
        pins: u8,
        rows: impl Into<Cow<'static, [Row]>>,
        add: impl Fn(&mut sim::Builder, &dyn Fn(u8) -> NetId, &Parameters) + 'static,
    ) -> Part {
        Part { pins, model: Model::Add(rows.into(), Rc::new(add)) }
    }

    /// How many pins it has. They are numbered from 1.
    pub fn pins(&self) -> u8 {
        self.pins
    }

    /// The parameters it has as the component `reference`, with the net of
    /// each pin, from pin 1 on.
    fn rows(
        &self,
        sim: &Sim,
        reference: &str,
        nets: &[NetId],
    ) -> Result<Cow<'static, [Row]>, Error> {
        match &self.model {
            Model::Add(rows, _) => Ok(rows.clone()),
            Model::Described(description, _) => {
                let wiring = description.wiring(|pin| nets[usize::from(pin) - 1]);
                let column = description.column(reference, &wiring, sim);
                Ok(description.parameters(column.map_err(Error::Place)?).into())
            }
        }
    }

    /// Place `component` with it, on `rails` and on the net of each pin, from
    /// pin 1 on.
    fn place(
        &self,
        sim: &mut Sim,
        component: &netlist::Component,
        rails: Rails,
        nets: &[NetId],
        parameters: &Parameters,
    ) -> Result<Placed, Error> {
        let net = |pin: u8| nets[usize::from(pin) - 1];
        let (reference, value) = (&component.reference, &component.value);
        match &self.model {
            Model::Add(_, add) => {
                let id = sim.component_add(reference, Some(value));
                sim.rails_set(id, rails);
                add(&mut sim.build(id), &net, parameters);
                Ok(Placed { component: id, part: None })
            }
            Model::Described(description, contents) => {
                let wiring = description.wiring(net);
                let contents = contents.as_deref();
                let part = description
                    .place(sim, reference, value, &wiring, parameters, contents)
                    .map_err(Error::Place)?;
                Ok(Placed { component: part.component(), part: Some(part) })
            }
        }
    }
}

/// A component that is on the board.
#[derive(Clone, Debug)]
struct Placed {
    component: ComponentId,
    /// The outside of the part, if it has a description.
    part: Option<microsim_core::part::Part>,
}

impl fmt::Debug for Part {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Part").field("pins", &self.pins).finish_non_exhaustive()
    }
}

/// The parts that components are placed with, by their value.
#[derive(Clone, Debug, Default)]
pub struct Catalogue {
    parts: BTreeMap<String, Part>,
    /// Whether resistors are read from the netlist, and with which tolerance.
    resistors: Option<ReadResistors>,
}

/// How resistors are made of a netlist's values.
#[derive(Clone, Copy, Debug)]
struct ReadResistors {
    /// In percent, or none for exact ones.
    tolerance: Option<f64>,
}

/// The symbols in KiCad's library `Device` that are a single resistor.
const RESISTORS: [&str; 4] = ["R", "R_Small", "R_US", "R_Small_US"];

impl Catalogue {
    /// A catalogue with no parts.
    pub fn new() -> Catalogue {
        Catalogue::default()
    }

    /// Place components of value `value` with `part`, instead of whatever the
    /// catalogue had for it.
    pub fn insert(&mut self, value: impl Into<String>, part: Part) {
        self.parts.insert(value.into(), part);
    }

    /// Place components of value `value` as those of value `part` are, such
    /// as `74189` as `74F189`. It panics if the catalogue has no `part`.
    pub fn alias(&mut self, value: impl Into<String>, part: &str) {
        let part = self.parts.get(part).unwrap_or_else(|| panic!("no part {part}")).clone();
        self.parts.insert(value.into(), part);
    }

    /// Place each component that is drawn as a resistor with one of the
    /// resistance that its value says, such as `10K`, `4k7` or `330R`, within
    /// `tolerance`, in percent. Without a tolerance they are exact.
    ///
    /// It goes by KiCad's symbols for a resistor, `Device:R` and its smaller
    /// and American forms, and not by the value alone, as a `10K` may also be a
    /// potentiometer. A value that the catalogue has a part for is that part.
    ///
    /// A value that is no [`Resistance`], such as `10K 1%` or `330`, is an
    /// error, and so is one of zero, which joins two nets.
    ///
    /// ```
    /// # use microsim_board::{Builder, catalogue, netlist};
    /// # use microsim_core::sim::Sim;
    /// # let netlist = netlist::kicad_read(
    /// #     "(export (version D)
    /// #        (components (comp (ref R1) (value 4k7) (libsource (lib Device) (part R))))
    /// #        (nets
    /// #          (net (code 1) (name VCC) (node (ref R1) (pin 1)))
    /// #          (net (code 2) (name GND))
    /// #          (net (code 3) (name /SDA) (node (ref R1) (pin 2)))))",
    /// # )?;
    /// let mut catalogue = catalogue::standard();
    /// catalogue.resistors_read(Some(5.0));
    /// let board = Builder::new(&netlist, &catalogue, "VCC", "GND")
    ///     .param("R1", "R", "4.6 kohm")
    ///     .build(&mut Sim::new())?;
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// # Panics
    ///
    /// Unless `tolerance` is from 0 to below 100.
    pub fn resistors_read(&mut self, tolerance: Option<f64>) {
        if let Some(percent) = tolerance {
            assert!((0.0..100.0).contains(&percent), "a tolerance of {percent} %");
        }
        self.resistors = Some(ReadResistors { tolerance });
    }

    /// The part for `component`: that of its value, or else a resistor if it is
    /// drawn as one.
    fn part(&self, component: &netlist::Component) -> Result<Part, Error> {
        let netlist::Component { reference, value, symbol, .. } = component;
        if let Some(part) = self.parts.get(value) {
            return Ok(part.clone());
        }
        let drawn = symbol.as_ref().is_some_and(|symbol| {
            symbol.library == "Device" && RESISTORS.contains(&&symbol.part[..])
        });
        let Some(ReadResistors { tolerance }) = self.resistors.filter(|_| drawn) else {
            return Err(Error::Unknown { reference: reference.clone(), value: value.clone() });
        };
        let refused = |why| Error::Value { reference: reference.clone(), why };
        let resistance: Resistance = value.parse().map_err(|why| refused(format!("{why}")))?;
        if resistance == Resistance::ZERO {
            return Err(refused(
                "a resistor of zero, which joins two nets, is not modelled".into(),
            ));
        }
        let resistor = Resistor::new(resistance);
        Ok(catalogue::resistor(match tolerance {
            Some(percent) => resistor.tolerance(percent),
            None => resistor,
        }))
    }

    /// The part for components of value `value`.
    pub fn get(&self, value: &str) -> Option<&Part> {
        self.parts.get(value)
    }

    /// The values it has parts for, in order.
    pub fn values(&self) -> impl Iterator<Item = &str> {
        self.parts.keys().map(String::as_str)
    }
}

/// Puts a board together from its netlist. See the [crate] documentation.
#[derive(Debug)]
pub struct Builder<'a> {
    netlist: &'a Netlist,
    catalogue: &'a Catalogue,
    vcc: String,
    gnd: String,
    volts: Option<Voltage>,
    placed: BTreeMap<String, Part>,
    left_out: BTreeMap<String, String>,
    left_out_values: BTreeMap<String, String>,
    /// What is chosen for the parameters of whole components.
    params: BTreeMap<String, Param>,
    /// The parameters set by themselves, in the order they were set.
    set: Vec<Set<'a>>,
}

/// A parameter of a component that the board sets.
#[derive(Debug)]
struct Set<'a> {
    reference: String,
    symbol: String,
    value: Box<dyn Parameter + 'a>,
    /// Whether it may be outside its limits.
    force: bool,
}

impl<'a> Builder<'a> {
    /// A builder for the board of `netlist`, with parts from `catalogue`, and
    /// with the supply on the nets named `vcc` and `gnd`.
    pub fn new(
        netlist: &'a Netlist,
        catalogue: &'a Catalogue,
        vcc: impl Into<String>,
        gnd: impl Into<String>,
    ) -> Builder<'a> {
        Builder {
            netlist,
            catalogue,
            vcc: vcc.into(),
            gnd: gnd.into(),
            volts: None,
            placed: BTreeMap::new(),
            left_out: BTreeMap::new(),
            left_out_values: BTreeMap::new(),
            params: BTreeMap::new(),
            set: Vec::new(),
        }
    }

    /// Hold `volts` between the supply nets. A board needs this if it has a
    /// chip or a part that is [described](Part::described), as these check
    /// their supplies. The other parts run without.
    pub fn volts(mut self, volts: impl Into<Voltage>) -> Self {
        self.volts = Some(volts.into());
        self
    }

    /// Place the component `reference` with `part`, whatever its value.
    pub fn place(mut self, reference: impl Into<String>, part: Part) -> Self {
        self.placed.insert(reference.into(), part);
        self
    }

    /// Leave the component `reference` off the board, for `reason`. Its pins'
    /// nets are still on the board.
    pub fn leave_out(mut self, reference: impl Into<String>, reason: impl Into<String>) -> Self {
        self.left_out.insert(reference.into(), reason.into());
        self
    }

    /// Leave every component of value `value` off the board, for `reason`,
    /// unless it is placed.
    pub fn leave_out_value(mut self, value: impl Into<String>, reason: impl Into<String>) -> Self {
        self.left_out_values.insert(value.into(), reason.into());
        self
    }

    /// Set the parameter `symbol` of the component `reference`, such as
    /// `"tpd(RCLK-Q)"` of `"U3"`, to one of its datasheet's values, as a
    /// [`Param`], or to a value of its own, such as `"30 ns"`. The board does
    /// not build if the component has no such parameter, or if the value is
    /// outside the datasheet's limits.
    ///
    /// What is not set, [`Builder::params`] chooses, or else the simulation.
    pub fn param(
        self,
        reference: impl Into<String>,
        symbol: impl Into<String>,
        value: impl Parameter + 'a,
    ) -> Self {
        self.set(reference.into(), symbol.into(), Box::new(value), false)
    }

    /// Set a parameter as [`Builder::param`] does, but to a value outside the
    /// datasheet's limits too, as of a part out of its specification.
    pub fn param_force(
        self,
        reference: impl Into<String>,
        symbol: impl Into<String>,
        value: impl Parameter + 'a,
    ) -> Self {
        self.set(reference.into(), symbol.into(), Box::new(value), true)
    }

    /// Choose which of its datasheet's values each parameter of the component
    /// `reference` takes that is not set by itself, in place of the
    /// simulation's choice. For the whole board, that is
    /// [`Sim::params_set`].
    pub fn params(mut self, reference: impl Into<String>, param: Param) -> Self {
        self.params.insert(reference.into(), param);
        self
    }

    fn set(
        mut self,
        reference: String,
        symbol: String,
        value: Box<dyn Parameter + 'a>,
        force: bool,
    ) -> Self {
        self.set.push(Set { reference, symbol, value, force });
        self
    }

    /// The parameters `rows` for the component `reference`, as the board
    /// chooses them.
    fn parameters(&self, reference: &str, rows: Cow<'static, [Row]>) -> Result<Parameters, Error> {
        let mut parameters = Parameters::new(rows);
        if let Some(&param) = self.params.get(reference) {
            parameters = parameters.params(param);
        }
        for Set { symbol, value, force, .. } in
            self.set.iter().filter(|set| set.reference == reference)
        {
            let set = match force {
                false => parameters.param(symbol, &**value),
                true => parameters.param_force(symbol, &**value),
            };
            parameters =
                set.map_err(|error| Error::Parameter { reference: reference.to_owned(), error })?;
        }
        Ok(parameters)
    }

    /// The components that a parameter is chosen for.
    fn with_parameters(&self) -> impl Iterator<Item = &String> {
        self.params.keys().chain(self.set.iter().map(|set| &set.reference))
    }

    /// Check that the netlist has what the builder names.
    fn names_check(&self) -> Result<(), Error> {
        let named = self.placed.keys().chain(self.left_out.keys()).chain(self.with_parameters());
        for reference in named {
            if self.netlist.component(reference).is_none() {
                return Err(Error::NotInNetlist { reference: reference.clone() });
            }
            if self.placed.contains_key(reference) && self.left_out.contains_key(reference) {
                return Err(Error::PlacedAndLeftOut { reference: reference.clone() });
            }
        }
        for value in self.left_out_values.keys() {
            if !self.netlist.components.iter().any(|component| &component.value == value) {
                return Err(Error::NoSuchValue { value: value.clone() });
            }
        }
        Ok(())
    }

    /// Put the board on `sim`.
    pub fn build(self, sim: &mut Sim) -> Result<Board, Error> {
        let netlist = self.netlist;
        self.names_check()?;

        let mut board = Board::default();
        let mut codes = BTreeMap::new();
        for net in &netlist.nets {
            let name = match net.name.as_str() {
                "" => format!("net {}", net.code),
                name => name.to_owned(),
            };
            let id = sim.net_add(name);
            codes.insert(net.code, id);
            if !net.name.is_empty() && board.nets.insert(net.name.clone(), id).is_some() {
                return Err(Error::TwoNets { name: net.name.clone() });
            }
            for node in &net.nodes {
                board.pins.insert((node.reference.clone(), node.pin.clone()), id);
            }
        }
        let supply_net = |name: &String| {
            board.nets.get(name).copied().ok_or_else(|| Error::NoSupply { name: name.clone() })
        };
        let rails = Rails { vcc: supply_net(&self.vcc)?, gnd: supply_net(&self.gnd)? };
        board.rails = Some(rails);
        if let Some(volts) = self.volts {
            sim.source_add(rails.vcc, rails.gnd, volts);
        }
        // The supply that drives VCC and GND is a component of its own.
        let bench = sim.component_add("supply", None);
        sim.rails_set(bench, rails);
        let mut bench = sim.build(bench);
        for (net, drive, by) in [(rails.vcc, Drive::High, "VCC"), (rails.gnd, Drive::Low, "GND")] {
            let driver = bench.driver_add(net, ELECTRICAL);
            bench.push_pull(driver, by);
            bench.drive(driver, drive);
        }

        for component in &netlist.components {
            let reference = &component.reference;
            let part = match self.placed.get(reference) {
                Some(part) => part.clone(),
                None => {
                    let reason = self
                        .left_out
                        .get(reference)
                        .or_else(|| self.left_out_values.get(&component.value));
                    if let Some(reason) = reason {
                        if self.with_parameters().any(|other| other == reference) {
                            let why = "it is left out, so it has no parameters";
                            let error = SetupError::unsupported(Item::Parameter, why);
                            return Err(Error::Parameter { reference: reference.clone(), error });
                        }
                        board.left_out.push((reference.clone(), reason.clone()));
                        continue;
                    }
                    self.catalogue.part(component)?
                }
            };
            let nets = self.pins(sim, &mut board, reference, &part)?;
            let rows = part.rows(sim, reference, &nets)?;
            let parameters = self.parameters(reference, rows)?;
            let placed = part.place(sim, component, rails, &nets, &parameters)?;
            board.components.insert(reference.clone(), placed);
            board.parameters.insert(reference.clone(), parameters);
        }
        Ok(board)
    }

    /// The nets of a placed component's pins, by number from 1, with a net
    /// of its own for each unconnected pin.
    fn pins(
        &self,
        sim: &mut Sim,
        board: &mut Board,
        reference: &str,
        part: &Part,
    ) -> Result<Vec<NetId>, Error> {
        for (on, pin) in board.pins.keys() {
            let in_package = pin.parse::<u8>().is_ok_and(|pin| (1..=part.pins).contains(&pin));
            if on == reference && !in_package {
                return Err(Error::NoSuchPin { reference: reference.to_owned(), pin: pin.clone() });
            }
        }
        let mut nets = Vec::with_capacity(part.pins.into());
        for pin in 1..=part.pins {
            let key = (reference.to_owned(), pin.to_string());
            let net = match board.pins.get(&key) {
                Some(&net) => net,
                None => {
                    let net = sim.net_add(format!("{reference} pin {pin}"));
                    board.pins.insert(key, net);
                    net
                }
            };
            nets.push(net);
        }
        let Model::Described(description, _) = part.model else { return Ok(nets) };
        let Some(Supply { vcc, gnd, .. }) = description.supply else { return Ok(nets) };
        let supplies = (description.numbers(vcc).map(|pin| (pin, &self.vcc)))
            .chain(description.numbers(gnd).map(|pin| (pin, &self.gnd)));
        for (pin, supply) in supplies {
            let net = nets[usize::from(pin) - 1];
            if Some(&net) != board.nets.get(supply) {
                let pin = pin.to_string();
                let on = self.netlist.net_of(reference, &pin).map(|net| net.name.clone());
                return Err(Error::Supply {
                    reference: reference.to_owned(),
                    pin,
                    supply: supply.clone(),
                    net: on,
                });
            }
        }
        Ok(nets)
    }
}

/// A board on a simulation: its nets, by name and by pin.
#[derive(Clone, Debug, Default)]
pub struct Board {
    nets: BTreeMap<String, NetId>,
    pins: BTreeMap<(String, String), NetId>,
    components: BTreeMap<String, Placed>,
    parameters: BTreeMap<String, Parameters>,
    left_out: Vec<(String, String)>,
    rails: Option<Rails>,
}

impl Board {
    /// The board's supply nets, which are the rails of every component
    /// placed. An empty board has none.
    pub fn rails(&self) -> Option<Rails> {
        self.rails
    }

    /// The net of the netlist named `name`, such as `"/Clock/HLT"`.
    pub fn net(&self, name: &str) -> Option<NetId> {
        self.nets.get(name).copied()
    }

    /// The net that pin `pin` of component `reference` is on. That of a
    /// placed component's unconnected pin is its own.
    pub fn pin(&self, reference: &str, pin: &str) -> Option<NetId> {
        self.pins.get(&(reference.to_owned(), pin.to_owned())).copied()
    }

    /// The component of the simulation that the placed component
    /// `reference` is, which its findings name.
    pub fn component(&self, reference: &str) -> Option<ComponentId> {
        self.components.get(reference).map(|placed| placed.component)
    }

    /// The part that the placed component `reference` is, if it was placed
    /// from a [description](Part::described). Its
    /// [handle](microsim_core::part::Part::handle) reaches what a memory
    /// holds, for example.
    pub fn part(&self, reference: &str) -> Option<&microsim_core::part::Part> {
        self.components.get(reference)?.part.as_ref()
    }

    /// The parameters of the placed component `reference`, with their limits
    /// and what the board chose for them.
    pub fn parameters(&self, reference: &str) -> Option<&Parameters> {
        self.parameters.get(reference)
    }

    /// The components left off the board and why, in the netlist's order.
    pub fn left_out(&self) -> &[(String, String)] {
        &self.left_out
    }
}

/// Why a board could not be built.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// The catalogue has no part of the component's value, and it is neither
    /// placed nor left out.
    Unknown { reference: String, value: String },
    /// The component is drawn as a resistor, but its value is not one that can
    /// be placed.
    Value { reference: String, why: String },
    /// The netlist puts a pin of the component on a net that its package
    /// does not have.
    NoSuchPin { reference: String, pin: String },
    /// A supply pin of the component is not on the supply net: it is on
    /// `net`, or on none.
    Supply { reference: String, pin: String, supply: String, net: Option<String> },
    /// The netlist has no supply net of this name.
    NoSupply { name: String },
    /// The builder names a component that the netlist does not have.
    NotInNetlist { reference: String },
    /// The builder leaves out a value that no component has.
    NoSuchValue { value: String },
    /// The builder both places the component and leaves it out.
    PlacedAndLeftOut { reference: String },
    /// The netlist has two nets of this name.
    TwoNets { name: String },
    /// The builder sets a parameter that the component does not have, or to a
    /// value it cannot have.
    Parameter { reference: String, error: SetupError },
    /// The part cannot be placed as the board wires it.
    Place(BuildError),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Unknown { reference, value } => {
                write!(f, "{reference} is a {value}, which the catalogue does not have")
            }
            Error::NoSuchPin { reference, pin } => {
                write!(f, "{reference} has no pin {pin} in its package")
            }
            Error::Supply { reference, pin, supply, net: Some(net) } => {
                write!(f, "pin {pin} of {reference} is on {net}, not on {supply}")
            }
            Error::Supply { reference, pin, supply, net: None } => {
                write!(f, "pin {pin} of {reference} is not connected, not on {supply}")
            }
            Error::NoSupply { name } => write!(f, "the netlist has no net {name}"),
            Error::NotInNetlist { reference } => write!(f, "the netlist has no {reference}"),
            Error::NoSuchValue { value } => write!(f, "no component is a {value}"),
            Error::PlacedAndLeftOut { reference } => {
                write!(f, "{reference} is both placed and left out")
            }
            Error::TwoNets { name } => write!(f, "two nets are named {name}"),
            Error::Value { reference, why } => write!(f, "{reference}: {why}"),
            Error::Parameter { reference, error } => write!(f, "{reference}: {error}"),
            Error::Place(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Error::Parameter { error, .. } => Some(error),
            Error::Place(error) => Some(error),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests;
