//! What a chip runs its clock from on its board: the circuit between the two
//! pins of a crystal oscillator, or a clock that something drives into one.
//!
//! [`external_clock`] finds the clock that a pin reads.
//!
//! A crystal oscillator is an amplifier in a chip, whose input and output pin
//! have a crystal between them on the board. The chip looks at the circuit
//! with [`crystal_circuit`] when it starts the oscillator, and works out the
//! clock from what the crystal says of itself, so that nothing has to happen
//! on the nets at each edge.
//!
//! The circuit is that of DS6120 rev 15 figure 18, with an optional resistor
//! in series with the output, the "damping resistor" of RP2040 datasheet
//! section 2.16.1.1:
//!
//! ```text
//!                   feedback resistor
//!              ┌───────────[ ]───────────┐
//!              │                         │
//!  input ──────┼────── crystal ──────┬───┴─[ ]── output
//!              │                     │   series resistor
//!            ──┴── capacitor       ──┴── capacitor
//!            ──┬──                 ──┬──
//!              └───────── ground ────┘
//! ```
//!
//! Only the crystal has to be there. An oscillator whose datasheet asks for the
//! capacitors reports those that are not, with
//! [`CrystalCircuit::missing_capacitors`]. The feedback resistor may be on
//! either side of the series resistor. Whatever else is on the circuit's nets
//! may only listen to them.

use std::fmt;

use crate::finding::Finding;
use crate::sim::net::{Crystal, Element, ElementId, InputId, Level, NetId, Nets, Square, Wave};
use crate::sim::{Builder, Time};
use crate::units::{Capacitance, Resistance};
use crate::{ComponentId, PeripheralFault};

/// The nets of a crystal oscillator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pins {
    /// The amplifier's input, such as OSCIN or XTAL1.
    pub input: NetId,
    /// The amplifier's output, such as OSCOUT or XTAL2.
    pub output: NetId,
    /// The chip's ground, which the capacitors go to.
    pub ground: NetId,
}

/// A crystal between the pins of an oscillator, and what is around it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CrystalCircuit {
    pub crystal: Crystal,
    /// The component that the crystal is.
    pub component: ComponentId,
    /// The capacitance from the crystal's end at the input to ground, if
    /// there is any on the board. Several capacitors add up.
    pub input_capacitance: Option<Capacitance>,
    /// The same at its other end.
    pub output_capacitance: Option<Capacitance>,
    /// The resistor between the output and the crystal, if there is one.
    pub series_resistance: Option<Resistance>,
    /// The resistor across the crystal or the amplifier, if there is one.
    pub feedback_resistance: Option<Resistance>,
}

impl CrystalCircuit {
    /// A finding for each end of the crystal without a capacitor to ground, for
    /// an oscillator on `pins`, called `by`, that needs both and starts at
    /// `time`. Each is on the pin at that end.
    ///
    /// How large the capacitors are is not checked.
    pub fn missing_capacitors(
        &self,
        pins: Pins,
        time: Time,
        by: &'static str,
    ) -> impl Iterator<Item = Finding<()>> + use<> {
        [(self.input_capacitance, pins.input), (self.output_capacitance, pins.output)]
            .into_iter()
            .filter(|(capacitance, _)| capacitance.is_none())
            .map(move |(_, pin)| Finding::load_capacitor(pin, time, by))
    }
}

/// Put `crystal` between `pins`, with a capacitor of `capacitance` from either
/// end of it to ground.
///
/// The three are one component, like a resonator with integrated capacitors.
/// Capacitors that are parts of their own are placed as an [`Element`] each.
pub fn add_crystal(sim: &mut Builder, pins: Pins, crystal: Crystal, capacitance: Capacitance) {
    let Pins { input, output, ground } = pins;
    sim.add_element(Element::Crystal { ends: [input, output], crystal });
    for end in [input, output] {
        sim.add_element(Element::Capacitor { ends: [end, ground], capacitance });
    }
}

/// Why the circuit between two pins is not one of a crystal: the part that
/// does not belong, and what is wrong with it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unrecognised {
    pub component: ComponentId,
    pub why: Why,
}

/// What is wrong with a part of a crystal circuit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Why {
    /// A crystal that is on one of the pins, but does not join them.
    CrystalElsewhere,
    /// A crystal beside another.
    SecondCrystal,
    /// A part that such a circuit does not have where it is.
    Element,
    /// A part that drives or pulls one of the circuit's nets.
    Driven,
}

impl Why {
    /// What the part is, in words.
    pub fn what(self) -> &'static str {
        match self {
            Why::CrystalElsewhere => "a crystal that does not join the oscillator's pins",
            Why::SecondCrystal => "a second crystal on the oscillator's pins",
            Why::Element => "a part that a crystal's circuit does not have there",
            Why::Driven => "a driver on a net of a crystal's circuit",
        }
    }
}

impl fmt::Display for Why {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.what())
    }
}

/// The fault of an oscillator that is started with such a circuit.
impl From<Unrecognised> for PeripheralFault {
    fn from(Unrecognised { component, why }: Unrecognised) -> PeripheralFault {
        PeripheralFault::Circuit { part: component, what: why.what() }
    }
}

/// The crystal circuit between `pins`, as the board is now. `None` if neither
/// pin has a crystal, whatever else is on them.
///
/// The oscillator's own pads must not drive or pull its pins. They are not
/// told apart from other drivers, so its chip checks them before.
pub fn crystal_circuit(nets: &Nets, pins: Pins) -> Result<Option<CrystalCircuit>, Unrecognised> {
    let Pins { input, output, ground } = pins;
    let mut crystals = on(nets, &[input]).filter_map(|id| as_crystal(nets, id));
    let Some((id, ends, crystal)) = crystals.next() else {
        let stray = on(nets, &[output]).find(|&id| as_crystal(nets, id).is_some());
        return stray.map_or(Ok(None), |id| Err(unrecognised(nets, id, Why::CrystalElsewhere)));
    };
    if let Some((second, ..)) = crystals.next() {
        return Err(unrecognised(nets, second, Why::SecondCrystal));
    }

    // The crystal's far end is on the output, or on a net of its own with a
    // resistor to the output.
    let far = if ends[0] == input { ends[1] } else { ends[0] };
    let series = on(nets, &[output]).find(|&id| resistor(nets, id, [output, far]).is_some());
    let apart = [input, output, far].iter().any(|&net| net == ground || nets.is_held(net));
    if apart || far == input || input == output || (far != output && series.is_none()) {
        return Err(unrecognised(nets, id, Why::CrystalElsewhere));
    }

    let mut circuit = CrystalCircuit {
        crystal,
        component: nets.component_of_element(id),
        input_capacitance: None,
        output_capacitance: None,
        series_resistance: series.and_then(|id| resistor(nets, id, [output, far])),
        feedback_resistance: None,
    };
    for other in on(nets, &[input, output, far]) {
        if other == id || Some(other) == series {
            continue;
        }
        let feedback =
            resistor(nets, other, [input, output]).or_else(|| resistor(nets, other, [input, far]));
        if let Some(capacitance) = capacitor(nets, other, [input, ground]) {
            add(&mut circuit.input_capacitance, capacitance);
        } else if let Some(capacitance) = capacitor(nets, other, [far, ground]) {
            add(&mut circuit.output_capacitance, capacitance);
        } else if feedback.is_some() && circuit.feedback_resistance.is_none() {
            circuit.feedback_resistance = feedback;
        } else {
            let second = as_crystal(nets, other).is_some();
            let why = if second { Why::SecondCrystal } else { Why::Element };
            return Err(unrecognised(nets, other, why));
        }
    }
    let driver = [input, output, far].iter().find_map(|&net| nets.driving(net).first().copied());
    match driver {
        Some(component) => Err(Unrecognised { component, why: Why::Driven }),
        None => Ok(Some(circuit)),
    }
}

/// A clock that the board drives into a pin of a chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExternalClock {
    pub clock: Square,
    /// What the pin reads in one half of the period, if that is not the clock's
    /// own level, as where its swing is too small for the pin's thresholds.
    unclear: Option<Level>,
}

impl ExternalClock {
    /// A finding on `net`, the net of the pin called `by`, if the pin is not
    /// sure to see the clock, which a chip starts to use at `time`.
    pub fn check_levels(&self, net: NetId, time: Time, by: &'static str) -> Option<Finding<()>> {
        self.unclear.and_then(|level| Finding::unclear_input(level, net, time, by))
    }
}

/// The clock that `input` reads now, if it reads one.
pub fn external_clock(nets: &Nets, input: InputId) -> Option<ExternalClock> {
    let Wave::Clock { clock, high, low } = nets.reading_wave(input) else { return None };
    let unclear = [(high, Level::High), (low, Level::Low)].into_iter();
    let unclear = unclear.filter(|(read, driven)| read != driven).map(|(read, _)| read).next();
    Some(ExternalClock { clock, unclear })
}

/// The elements on any of `on`, each once, in the order they were added.
fn on(nets: &Nets, on: &[NetId]) -> impl Iterator<Item = ElementId> + use<> {
    let mut elements: Vec<ElementId> = on.iter().flat_map(|&net| nets.elements_on(net)).collect();
    elements.sort_unstable();
    elements.dedup();
    elements.into_iter()
}

fn unrecognised(nets: &Nets, element: ElementId, why: Why) -> Unrecognised {
    Unrecognised { component: nets.component_of_element(element), why }
}

fn as_crystal(nets: &Nets, id: ElementId) -> Option<(ElementId, [NetId; 2], Crystal)> {
    match nets.element(id) {
        Element::Crystal { ends, crystal } => Some((id, ends, crystal)),
        Element::Resistor { .. } | Element::Capacitor { .. } => None,
    }
}

/// The resistance of the element `id`, if it is a resistor between `between`.
fn resistor(nets: &Nets, id: ElementId, between: [NetId; 2]) -> Option<Resistance> {
    match nets.element(id) {
        Element::Resistor { ends, resistance } if joins(ends, between) => Some(resistance),
        _ => None,
    }
}

/// The capacitance of the element `id`, if it is a capacitor between `between`.
fn capacitor(nets: &Nets, id: ElementId, between: [NetId; 2]) -> Option<Capacitance> {
    match nets.element(id) {
        Element::Capacitor { ends, capacitance } if joins(ends, between) => Some(capacitance),
        _ => None,
    }
}

/// Whether a part with `ends` joins the two nets of `between`, either way
/// round.
fn joins(ends: [NetId; 2], [a, b]: [NetId; 2]) -> bool {
    a != b && (ends == [a, b] || ends == [b, a])
}

/// Add a capacitor beside those of `total`.
fn add(total: &mut Option<Capacitance>, capacitance: Capacitance) {
    let before = total.map_or(0, Capacitance::as_af);
    *total = Some(Capacitance::from_af(before.saturating_add(capacitance.as_af())));
}

#[cfg(test)]
mod tests;
