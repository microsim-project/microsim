//! What a board needs to know of a part: its names, its pins, its supply, its
//! contents and its parameters.

use std::borrow::Cow;
use std::collections::BTreeMap;

use microsim_core::ComponentFault;
use microsim_core::chip::{
    BuildError, NoSuchPad, Power, Supplied, Supply as Kind, SupplyPin, Wiring, backed_up_watch,
    power, supplies_watch,
};
use microsim_core::param::{Limits, Parameters, Row, Table};
use microsim_core::part::{Document, Handle, Item, Part, SetupError};
use microsim_core::sim::net::{Level, NetId, Rails};
use microsim_core::sim::{Builder, Sim};
use microsim_core::units::Voltage;

use crate::output::{self, Output};

/// A part as its datasheet describes it, with its model.
#[derive(Debug)]
pub struct Description {
    /// The ordering codes it is sold as, without a packing, each with its
    /// package. All packages have the same pins.
    pub names: &'static [(&'static str, &'static str)],
    /// The name of each pin, from pin 1 on, in ASCII. A bar over a name is
    /// left out, unless another pin has the name without it: next to 1Q, 1Q̄ is
    /// `1Q_BAR`. A name that is a number, which would be taken for that of a
    /// pin, gets the letter Q. A pin without a connection inside is
    /// [`UNCONNECTED`].
    pub pins: &'static [&'static str],
    /// How it is supplied. A part without a supply, such as a transistor, has
    /// none, and then a single column. Its model sets the rails that it drives
    /// to.
    pub supply: Option<Supply>,
    /// The kinds of output it has. Its model drives through the same.
    pub outputs: &'static [&'static Output],
    /// What it holds before the board has power for the first time, if it is a
    /// memory that keeps it.
    pub contents: Option<Contents>,
    /// Its datasheet, and then what else its model follows.
    pub documents: &'static [Document],
    /// What the symbols of the parameters of its columns stand for, each once.
    pub symbols: &'static [(&'static str, &'static str)],
    /// What its datasheet gives for each supply voltage, from the lowest on.
    /// A supply that it runs on, but which is below the first, stops the run.
    pub columns: &'static [Column],
}

/// A part's timing at one supply voltage, as a column of its datasheet's
/// tables gives it.
#[derive(Debug)]
pub struct Column {
    /// The lowest supply it is used for, which is the voltage it is given for,
    /// or the part's lowest if the datasheet has a single timing. It is used up
    /// to that of the next column:
    /// a higher supply only makes a part faster, so the model is at worst
    /// slower than the part. It is zero for a part without a supply.
    pub from: Voltage,
    pub parameters: Table,
    /// Adds the model with this timing. Everything it starts has to stop
    /// without power: see [`Builder::powered_spawn`].
    pub add: Add,
}

/// Adds a part's model, given the net on each pin by name, supplies included,
/// its parameters and its contents.
///
/// The contents are empty if the part has none. Returns what a test reaches the
/// part by, if there is more to it than its pins show.
pub type Add = fn(&mut Builder, &dyn Fn(&str) -> NetId, &Parameters, &[u8]) -> Option<Handle>;

/// What a memory holds that was programmed before it went on the board.
#[derive(Clone, Copy, Debug)]
pub struct Contents {
    /// How many bytes it holds.
    pub bytes: usize,
    /// What every byte is when the part is new, if its datasheet says.
    pub new: Option<u8>,
}

impl Contents {
    /// Refuse contents of another size.
    pub fn check(&self, contents: &[u8]) -> Result<(), SetupError> {
        let (bytes, given) = (self.bytes, contents.len());
        match given == bytes {
            true => Ok(()),
            false => Err(SetupError::Bytes { part: None, item: Item::Contents, bytes, given }),
        }
    }
}

/// How a part is supplied.
#[derive(Clone, Copy, Debug)]
pub struct Supply {
    /// The name of its supply pins.
    pub vcc: &'static str,
    /// The name of its ground pins.
    pub gnd: &'static str,
    /// The voltages between them that the datasheet recommends.
    pub range: Limits<Voltage>,
    /// The supply that its other pins are at the levels of, if that is not
    /// VCC. It is on the supply that the board gives VCC, unless its pin is
    /// wired to another.
    pub io: Option<Second>,
    /// The supply that the part runs on when VCC is off, such as a battery. It
    /// may be off, and is if its pin is not wired: it is on GND then.
    pub backup: Option<Second>,
}

/// A supply that a part has next to its VCC, above the same ground.
#[derive(Clone, Copy, Debug)]
pub struct Second {
    /// The name of its pins.
    pub name: &'static str,
    /// The voltages that the datasheet recommends.
    pub range: Limits<Voltage>,
}

/// The name of a pin that is connected to nothing in the part. A part can have
/// several.
pub const UNCONNECTED: &str = "NC";

/// The smallest voltage that is one.
const ON: Voltage = Voltage::from_uv(1);

impl Description {
    /// The numbers of the pins called `name`, from 1.
    pub fn numbers(&self, name: &str) -> impl Iterator<Item = u8> {
        let numbers = (1..).zip(self.pins);
        numbers.filter(move |(_, pin)| **pin == name).map(|(number, _)| number)
    }

    /// Whether `name` is of a pin that is connected, and is no supply.
    fn is_signal(&self, name: &str) -> bool {
        let is_supply = self.supply.is_some_and(|supply| supply.names().any(|pin| pin == name));
        self.pins.contains(&name) && name != UNCONNECTED && !is_supply
    }

    /// Its pins that are connected, and are no supply, by name.
    pub fn signals(&self) -> impl Iterator<Item = &'static str> {
        self.pins.iter().copied().filter(|name| self.is_signal(name))
    }

    /// How it is wired with each pin on the net that `net` gives for its
    /// number.
    pub fn wiring(&self, net: impl Fn(u8) -> NetId) -> Wiring {
        let mut wiring = Wiring::default();
        for (number, &name) in (1..).zip(self.pins) {
            if self.is_signal(name) {
                wiring.pads.insert(name.to_owned(), net(number));
            } else if name != UNCONNECTED {
                wiring.supplies.insert(number.to_string(), net(number));
            }
        }
        wiring
    }

    /// Its supply pins, as a chip has them.
    fn supply_pins(&self) -> Vec<SupplyPin> {
        let Some(Supply { vcc, gnd, range, io, backup }) = self.supply else { return Vec::new() };
        let pin = |name: &str, kind, range| {
            let name = name.to_owned();
            move |number: u8| SupplyPin {
                pin: number.to_string(),
                name: name.clone(),
                kind,
                range,
                speed: None,
                from: None,
            }
        };
        let positive = self.numbers(vcc).map(pin(vcc, Kind::Positive, Some(range)));
        let ground = self.numbers(gnd).map(pin(gnd, Kind::Ground, None));
        let second = |second: Option<Second>, kind| {
            second.into_iter().flat_map(move |Second { name, range }| {
                self.numbers(name).map(pin(name, kind, Some(range)))
            })
        };
        let seconds = second(io, Kind::Separate).chain(second(backup, Kind::Optional));
        positive.chain(ground).chain(seconds).collect()
    }

    /// What supplies a part wired as `wiring` says, unless it has no supply.
    fn power(
        &self,
        reference: &str,
        wiring: &Wiring,
    ) -> Result<Option<(Supply, Power)>, BuildError> {
        let Some(supply) = self.supply else {
            return match wiring.supplies.keys().next() {
                Some(pin) => {
                    let why = format!("it has no supply pin {pin}");
                    Err(BuildError::Power { reference: reference.to_owned(), why })
                }
                None => Ok(None),
            };
        };
        Ok(Some((supply, power(reference, &self.supply_pins(), wiring)?)))
    }

    /// The column for a part wired as `wiring` says, by the supply it has now.
    ///
    /// That is the last one whose voltage the supply reaches. A part whose
    /// supply is off, or not known, gets the one for its typical supply, or the
    /// first if the datasheet has none. `reference` names the part in the error
    /// if its supply pins are not wired.
    pub fn column(
        &self,
        reference: &str,
        wiring: &Wiring,
        sim: &Sim,
    ) -> Result<&'static Column, BuildError> {
        let Some((supply, Power { rails: Rails { vcc, gnd }, .. })) =
            self.power(reference, wiring)?
        else {
            return Ok(&self.columns[0]);
        };
        let reaches = |volts: Voltage| sim.nets().crossing(vcc, gnd, volts) == Level::High;
        let typical = supply.range.typical;
        let on = reaches(ON);
        let in_use = |column: &&Column| match (on, typical) {
            (true, _) => reaches(column.from),
            (false, Some(typical)) => column.from <= typical,
            (false, None) => false,
        };
        let column = self.columns.iter().rfind(in_use).or(self.columns.first());
        Ok(column.expect("a part has a column"))
    }

    /// The parameters of a part with `column`: those of the column, and the
    /// resistances of its outputs.
    pub fn parameters(&self, column: &Column) -> Vec<Row> {
        let mut rows = column.parameters.rows.to_vec();
        rows.extend(output::parameters(self.outputs));
        rows
    }

    /// What the parameter `symbol` stands for, such as "Delay from A to Y", if
    /// the part has it.
    pub fn meaning(&self, symbol: &str) -> Option<&'static str> {
        let own = self.symbols.iter().find(|(own, _)| *own == symbol);
        own.map(|&(_, meaning)| meaning).or_else(|| output::meaning(self.outputs, symbol))
    }

    /// Place the part called `name` in `sim` as the component `reference`,
    /// such as "U1", wired as `wiring` says, with `parameters`, which are
    /// the [`Description::parameters`] of its [`Description::column`]. A pin
    /// that is on no net gets one of its own. The part holds `contents`, or
    /// without them what it holds when it is new. It is an error if the
    /// datasheet does not say what that is.
    ///
    /// While the simulation runs, the supply is checked as a chip's is: see
    /// [`supplies_watch`]. Without power, the part does nothing and forgets
    /// what it held: see [`Builder::power_from`]. None of that is done for a
    /// part without a supply.
    pub fn place(
        &self,
        sim: &mut Sim,
        reference: &str,
        name: &str,
        wiring: &Wiring,
        parameters: &Parameters,
        contents: Option<&[u8]>,
    ) -> Result<Part, BuildError> {
        if let Some(pin) = wiring.pads.keys().find(|pin| !self.is_signal(pin)) {
            let pins = self.signals().map(str::to_owned).collect();
            return Err(NoSuchPad { chip: name.to_owned(), pad: pin.clone(), pads: pins }.into());
        }
        let column = self.column(reference, wiring, sim)?;
        assert_eq!(parameters.rows(), self.parameters(column), "{reference} has another column's");
        let refused = |why| BuildError::Config { chip: name.to_owned(), why };
        let contents = self.contents(contents).map_err(refused)?;
        let power = self.power(reference, wiring)?;
        let pins: BTreeMap<String, NetId> = self
            .signals()
            .map(|pin| {
                let net = wiring.pads.get(pin).copied();
                (pin.to_owned(), net.unwrap_or_else(|| sim.net_add(format!("{reference} {pin}"))))
            })
            .collect();
        let component = sim.component_add(reference, Some(name));
        let mut part = sim.build(component).choosing(parameters);
        let supplies = match power {
            Some((supply, power)) => self.supply_connect(supply, power, column.from, &mut part),
            None => BTreeMap::new(),
        };
        let net = |pin: &str| match pins.get(pin).or_else(|| supplies.get(pin)) {
            Some(&net) => net,
            None => panic!("the {name} has no pin {pin}"),
        };
        let handle = (column.add)(&mut part, &net, parameters, &contents);
        Ok(Part::new(component, name, pins, None).with_handle(handle))
    }

    /// Supply `part` with `power`, and check that while the simulation runs.
    /// `from` is the voltage of its column. Returns the nets of its supplies,
    /// by name.
    fn supply_connect(
        &self,
        supply: Supply,
        power: Power,
        from: Voltage,
        part: &mut Builder,
    ) -> BTreeMap<&'static str, NetId> {
        let Rails { vcc, gnd } = power.rails;
        // A supply that is on no net is a backup that the part does without.
        let net = |name| {
            let number = self.numbers(name).next();
            let net = number.and_then(|number| power.pins.get(&number.to_string()));
            (name, net.copied().unwrap_or(gnd))
        };
        let nets: BTreeMap<_, _> = supply.names().map(net).collect();
        let io = supply.io.map_or(vcc, |io| nets[io.name]);
        let component = part.component();
        part.rails_set(component, Rails { vcc: io, gnd });
        if let Some(Second { name, range }) = supply.backup {
            let net = nets[name];
            let backup = Supplied {
                name: name.to_owned(),
                net,
                range: Some(range),
                speed: None,
                own: false,
                backup: true,
            };
            part.power_from_any(&[vcc, net], gnd);
            backed_up_watch(part, power.supplies, backup, gnd);
        } else {
            part.power_from(vcc, gnd);
            supplies_watch(part, power.supplies, gnd);
        }
        supply.timing_watch(from, part, power.rails);
        nets
    }

    /// What the part holds when it is given `contents`, or is new.
    fn contents<'a>(&self, contents: Option<&'a [u8]>) -> Result<Cow<'a, [u8]>, String> {
        match (self.contents, contents) {
            (None, None) => Ok(Cow::default()),
            (None, Some(_)) => Err("it has no contents".to_owned()),
            (Some(holds), Some(contents)) => {
                holds.check(contents).map_err(|error| error.to_string())?;
                Ok(contents.into())
            }
            (Some(Contents { bytes, new: Some(byte) }), None) => Ok(vec![byte; bytes].into()),
            (Some(_), None) => {
                let why = "it needs contents: its datasheet does not say what a new one holds";
                Err(why.to_owned())
            }
        }
    }
}

impl Supply {
    /// A supply between VCC and GND, in millivolts.
    pub const fn vcc_to_gnd(minimum: i64, typical: i64, maximum: i64) -> Supply {
        let range = Limits {
            minimum: Some(Voltage::from_mv(minimum)),
            typical: Some(Voltage::from_mv(typical)),
            maximum: Some(Voltage::from_mv(maximum)),
        };
        Supply { vcc: "VCC", gnd: "GND", range, io: None, backup: None }
    }

    /// A supply between VCC and GND, in millivolts, whose datasheet names no
    /// typical voltage.
    pub const fn vcc_to_gnd_between(minimum: i64, maximum: i64) -> Supply {
        let supply = Supply::vcc_to_gnd(minimum, minimum, maximum);
        Supply { range: Limits { typical: None, ..supply.range }, ..supply }
    }

    /// The names of its pins.
    fn names(self) -> impl Iterator<Item = &'static str> {
        let seconds = self.io.into_iter().chain(self.backup).map(|second| second.name);
        [self.vcc, self.gnd].into_iter().chain(seconds)
    }

    /// Stop the run when the supply is within its range, but below `from`, the
    /// voltage of the column that the part was built with. The part is slower
    /// then than its model, by how much the datasheet may not say.
    fn timing_watch(self, from: Voltage, sim: &mut Builder, Rails { vcc, gnd }: Rails) {
        let least = self.range.minimum.unwrap_or(ON);
        if from <= least {
            return;
        }
        let now = sim.now();
        let [in_range, in_time] =
            [least, from].map(|volts| sim.nets_mut().crossing_add(vcc, gnd, volts, now));
        sim.spawn(move |cx| async move {
            loop {
                let slow = cx.nets(|nets| {
                    nets.reading(in_range) == Level::High && nets.reading(in_time) == Level::Low
                });
                if slow {
                    let what = "a supply lower than the part's timing is for";
                    cx.fault(ComponentFault::Unmodelled { what });
                }
                cx.changed(vcc).await;
            }
        });
    }
}

#[cfg(test)]
pub(crate) mod testing;
#[cfg(all(test, feature = "logic"))]
mod tests;
