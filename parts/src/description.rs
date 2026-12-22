//! What a board needs to know of a part: its names, its pins, its supply and
//! its parameters.

use std::collections::BTreeMap;

use microsim_core::ComponentFault;
use microsim_core::chip::{
    BuildError, NoSuchPin, Supply as Kind, SupplyPin, Wiring, power, watch_supplies,
};
use microsim_core::param::{Limits, Parameters, Table};
use microsim_core::part::Part;
use microsim_core::sim::net::{Level, NetId, Rails};
use microsim_core::sim::{Builder, Sim};
use microsim_core::units::Voltage;
use microsim_logic::package::Package;

/// A part as its datasheet describes it, with its model.
#[derive(Debug)]
pub struct Description {
    /// The ordering codes it is sold as, without a packing, each with its
    /// package. All packages have the same pins.
    pub names: &'static [(&'static str, &'static str)],
    /// The name of each pin, from pin 1 on, in ASCII. A bar over a name is
    /// left out.
    pub pins: &'static [&'static str],
    pub supply: Supply,
    pub parameters: Table,
    /// Adds the model. Everything it starts has to stop without power: see
    /// [`Builder::spawn_powered`].
    pub add: Add,
}

/// Adds a part's model, given the net on each pin by name, and its parameters.
pub type Add = fn(&mut Builder, &dyn Fn(&str) -> NetId, &Parameters);

/// How a part is supplied.
#[derive(Clone, Copy, Debug)]
pub struct Supply {
    /// The name of its supply pins.
    pub vcc: &'static str,
    /// The name of its ground pins.
    pub gnd: &'static str,
    /// The voltages between them that the datasheet recommends.
    pub range: Limits<Voltage>,
    /// The lowest supply that the part's timing holds for. A run with less
    /// stops, as nothing models the slower part it is then.
    pub timing_from: Voltage,
}

impl Description {
    /// The numbers of the pins called `name`, from 1.
    fn numbers(&self, name: &str) -> impl Iterator<Item = u8> {
        let numbers = (1..).zip(self.pins);
        numbers.filter(move |(_, pin)| **pin == name).map(|(number, _)| number)
    }

    /// How many pins it has, and which supply it.
    pub fn package(&self) -> Package {
        let (mut vcc, mut gnd) = (self.numbers(self.supply.vcc), self.numbers(self.supply.gnd));
        let pins = self.pins.len().try_into().expect("a part has fewer than 256 pins");
        Package {
            pins,
            vcc: vcc.next(),
            gnd: gnd.next(),
            second_vcc: vcc.next(),
            second_gnd: gnd.next(),
        }
    }

    /// Whether `name` is of a pin that is no supply.
    fn is_signal(&self, name: &str) -> bool {
        self.pins.contains(&name) && name != self.supply.vcc && name != self.supply.gnd
    }

    /// Its pins that are no supply, by name.
    pub fn signals(&self) -> impl Iterator<Item = &'static str> {
        self.pins.iter().copied().filter(|name| self.is_signal(name))
    }

    /// How it is wired with each pin on the net that `net` gives for its
    /// number.
    pub fn wiring(&self, net: impl Fn(u8) -> NetId) -> Wiring {
        let mut wiring = Wiring::default();
        for (number, &name) in (1..).zip(self.pins) {
            match self.is_signal(name) {
                true => wiring.pins.insert(name.to_owned(), net(number)),
                false => wiring.supplies.insert(number.to_string(), net(number)),
            };
        }
        wiring
    }

    /// Its supply pins, as a chip has them.
    fn supply_pins(&self) -> Vec<SupplyPin> {
        let Supply { vcc, gnd, range, .. } = self.supply;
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
        positive.chain(self.numbers(gnd).map(pin(gnd, Kind::Ground, None))).collect()
    }

    /// Place the part called `name` in `sim` as the component `reference`,
    /// such as "U1", wired as `wiring` says, with `parameters`. A pin that is
    /// on no net gets one of its own.
    ///
    /// While the simulation runs, the supply is checked as a chip's is: see
    /// [`watch_supplies`]. Without power, the part does nothing and forgets
    /// what it held: see [`Builder::power_from`].
    pub fn place(
        &self,
        sim: &mut Sim,
        reference: &str,
        name: &str,
        wiring: &Wiring,
        parameters: &Parameters,
    ) -> Result<Part, BuildError> {
        if let Some(pin) = wiring.pins.keys().find(|pin| !self.is_signal(pin)) {
            let pins = self.signals().map(str::to_owned).collect();
            return Err(NoSuchPin { chip: name.to_owned(), pin: pin.clone(), pins }.into());
        }
        let power = power(reference, &self.supply_pins(), wiring)?;
        let pins: BTreeMap<String, NetId> = self
            .signals()
            .map(|pin| {
                let net = wiring.pins.get(pin).copied();
                (pin.to_owned(), net.unwrap_or_else(|| sim.add_net(format!("{reference} {pin}"))))
            })
            .collect();
        let component = sim.add_component(reference, Some(name));
        let mut part = sim.build(component).on(power.rails);
        let Rails { vcc, gnd } = power.rails;
        part.power_from(vcc, gnd);
        watch_supplies(&mut part, power.supplies, gnd);
        self.supply.watch_timing(&mut part, power.rails);
        (self.add)(&mut part, &|pin| pins[pin], parameters);
        Ok(Part::new(component, name, pins, None))
    }
}

impl Supply {
    /// Stop the run when the supply is within its range, but below the
    /// voltage that the part's timing holds for.
    fn watch_timing(self, sim: &mut Builder, Rails { vcc, gnd }: Rails) {
        let now = sim.now();
        let least = self.range.minimum.unwrap_or(Voltage::from_uv(1));
        let [in_range, in_time] = [least, self.timing_from]
            .map(|volts| sim.nets_mut().add_crossing(vcc, gnd, volts.as_volts(), now));
        sim.spawn(move |cx| async move {
            loop {
                let slow = cx.nets(|nets| {
                    nets.reading(in_range) == Level::High && nets.reading(in_time) == Level::Low
                });
                if slow {
                    let what = "a supply below the voltage that the part's timing is given for";
                    cx.fault(ComponentFault::Unmodelled { what });
                }
                cx.changed(vcc).await;
            }
        });
    }
}

#[cfg(all(test, feature = "logic"))]
mod tests;
