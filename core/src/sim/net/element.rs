//! Elements: the analog parts of a board, as data.
//!
//! A digital part does something by itself, so it is a task. An analog part
//! does not: what a resistor does follows from the whole network it is in.
//! So an [`Element`] only says what it is and which nets it is on. The nets
//! solve those they can, and whoever else understands a circuit, such as a
//! chip's oscillator, finds it with [`Nets::elements_on`]. See
//! [`crystal_circuit`](crate::chip::oscillator::crystal_circuit).

use super::{ComponentId, Drive, Electrical, NetId, Nets, Rails, Time};
use crate::units::{Capacitance, Frequency, Resistance};

/// An analog part between nets.
///
/// The kinds are a closed list, so that whoever reads a circuit has to say
/// what it does with each of them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Element {
    /// A resistance between two nets.
    Resistor { ends: [NetId; 2], resistance: Resistance },
    /// A capacitance between two nets. For a polarised one, the first is the
    /// positive.
    Capacitor { ends: [NetId; 2], capacitance: Capacitance },
    /// A crystal or a ceramic resonator between two nets, either way round.
    Crystal { ends: [NetId; 2], crystal: Crystal },
}

/// What a crystal's or a ceramic resonator's datasheet gives of it.
///
/// It is passive: it oscillates only with an amplifier, such as a chip's
/// oscillator, which takes what it needs of these. Only the frequency is
/// always there. What needs another value that is not given has to do without.
///
/// ```
/// # use microsim_core::sim::net::Crystal;
/// # use microsim_core::units::{Capacitance, Frequency, Resistance};
/// let crystal = Crystal {
///     load: Some(Capacitance::from_pf(10)),
///     series_resistance: Some(Resistance::from_ohms(50)),
///     ..Crystal::new(Frequency::from_mhz(12))
/// };
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crystal {
    /// The nominal frequency, at the load capacitance.
    pub frequency: Frequency,
    /// CL, the capacitance across the crystal at which it has its nominal
    /// frequency.
    pub load: Option<Capacitance>,
    /// ESR, the equivalent series resistance. Datasheets give its maximum.
    pub series_resistance: Option<Resistance>,
    /// C0, the shunt capacitance of its electrodes and its case.
    pub shunt: Option<Capacitance>,
    /// C1 or Cm, the motional capacitance, which many datasheets leave out.
    pub motional: Option<Capacitance>,
    /// How long it takes to oscillate steadily, where that is known. It
    /// depends on the amplifier too, so it is measured rather than given.
    pub start_up: Option<Time>,
}

impl Crystal {
    /// A crystal of `frequency`, of which nothing else is known.
    pub const fn new(frequency: Frequency) -> Crystal {
        Crystal {
            frequency,
            load: None,
            series_resistance: None,
            shunt: None,
            motional: None,
            start_up: None,
        }
    }
}

impl Element {
    /// The net on each of its terminals. One that is on several is given as
    /// often.
    pub fn nets(&self) -> impl Iterator<Item = NetId> + use<> {
        match *self {
            Element::Resistor { ends, .. }
            | Element::Capacitor { ends, .. }
            | Element::Crystal { ends, .. } => ends.into_iter(),
        }
    }
}

/// An element that [`Nets::add_element`] added.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ElementId(pub(super) u32);

/// An element on the nets.
pub(super) struct Placed {
    pub(super) element: Element,
    /// The component it is, or is a part of.
    component: ComponentId,
    part: Part,
}

/// What an element does to the nets it is on.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Part {
    /// Nothing, or what the driver that stands for it does.
    Settled,
    /// It is a resistor of a network, which the nets solve: see
    /// [`Group`](super::Group).
    Network,
    /// Something that is not modelled.
    Unsolved,
}

impl Nets {
    /// Put `element` on its nets, as `component` or a part of it, from `time`
    /// on.
    ///
    /// Any element can be placed. What it does is modelled where:
    ///
    /// - it is between its component's [rails](Nets::set_rails), or has every
    ///   terminal on one net: it does nothing to a voltage that a supply holds;
    /// - it is a resistor from one of its component's rails to another net: it
    ///   pulls that net to the rail, as a driver that pulls does;
    /// - it is any other resistor: the leaves that such resistors connect are
    ///   solved together, with their drivers and the held nets they reach.
    ///
    /// Any other is unsolved, and so is each leaf it is on, a net that is no
    /// source's and no driver's or component's rail. That net is at
    /// [`Level::Unknown`](super::Level::Unknown) and has no voltage, whatever
    /// drives it, until something models the element: see [`Nets::unsolved`].
    /// So are the leaves that resistors connect to it. The other nets are taken
    /// to be held, so an unsolved element changes nothing on them. One between
    /// two supplies that nothing else connects leaves them unconnected.
    ///
    /// # Panics
    ///
    /// If its resistance, capacitance or frequency is zero.
    pub fn add_element(
        &mut self,
        component: ComponentId,
        element: Element,
        time: Time,
    ) -> ElementId {
        match element {
            Element::Resistor { resistance, .. } => {
                assert!(resistance.as_uohms() > 0, "a resistor of {resistance}");
            }
            Element::Capacitor { capacitance, .. } => {
                assert!(capacitance.as_af() > 0, "a capacitor of {capacitance}");
            }
            Element::Crystal { crystal: Crystal { frequency, .. }, .. } => {
                assert!(frequency.as_hz() > 0, "a crystal of {frequency}");
            }
        }
        self.advance(time);
        let id = ElementId(self.elements.len() as u32);
        let rails = self.rails(component);
        let mut nets: Vec<NetId> = element.nets().collect();
        nets.sort_unstable();
        nets.dedup();
        for net in &nets {
            self.nets[net.index()].elements.push(id);
        }

        let is_rail = |net: &NetId| rails.is_some_and(|rails| [rails.vcc, rails.gnd].contains(net));
        let without_effect = nets.len() == 1 || nets.iter().all(is_rail);
        let pull = rails.and_then(|rails| pull(element, rails)).filter(|_| !without_effect);
        let part = match element {
            _ if without_effect || pull.is_some() => Part::Settled,
            Element::Resistor { .. } => Part::Network,
            Element::Capacitor { .. } | Element::Crystal { .. } => Part::Unsolved,
        };
        self.elements.push(Placed { element, component, part });

        if let Some((net, drive, electrical)) = pull {
            let driver = self.add_driver(net, component, electrical);
            self.drive(driver, drive, time);
        }
        match part {
            Part::Settled => return id,
            Part::Network => {
                for net in &nets {
                    self.nets[net.index()].resistors += 1;
                }
                nets.retain(|&net| !self.is_held(net));
                if nets.is_empty() {
                    return id;
                }
            }
            Part::Unsolved => {
                nets.retain(|net| !is_rail(net));
                for net in &nets {
                    self.nets[net.index()].unsolved += 1;
                }
            }
        }
        self.regroup(&nets, Some(time));
        self.reread(time);
        id
    }

    /// Whether `element` is a resistor of a network.
    pub(super) fn is_networked(&self, element: ElementId) -> bool {
        self.elements[element.0 as usize].part == Part::Network
    }

    /// The elements on `net`, each once, in the order they were added.
    pub fn elements_on(&self, net: NetId) -> impl Iterator<Item = ElementId> {
        self.nets[net.index()].elements.iter().copied()
    }

    /// What an element is.
    pub fn element(&self, element: ElementId) -> Element {
        self.elements[element.0 as usize].element
    }

    /// The component that an element is, or is a part of.
    pub fn component_of_element(&self, element: ElementId) -> ComponentId {
        self.elements[element.0 as usize].component
    }

    /// The components whose elements or clocks decide the voltage of `net` in a
    /// way that is not modelled, each once, in the order they were added. None
    /// if the net's voltage does not depend on any.
    pub fn unsolved(&self, net: NetId) -> Vec<ComponentId> {
        let state = &self.nets[net.index()];
        if !state.is_unsolved() {
            return Vec::new();
        }
        let group = state.group.map(|group| &self.groups[group as usize].nets[..]);
        let nets = group.unwrap_or(std::slice::from_ref(&net)).iter();
        let mut elements: Vec<ElementId> = nets.flat_map(|&net| self.elements_on(net)).collect();
        elements.sort_unstable();
        let mut components = Vec::new();
        for element in elements {
            let placed = &self.elements[element.0 as usize];
            if placed.part == Part::Unsolved && !components.contains(&placed.component) {
                components.push(placed.component);
            }
        }
        if state.is_mixed() {
            for &net in group.unwrap_or(std::slice::from_ref(&net)) {
                for component in
                    self.components_driving(net, |drive| matches!(drive, Drive::Clock(_)))
                {
                    if !components.contains(&component) {
                        components.push(component);
                    }
                }
            }
        }
        components
    }
}

/// The net that `element` pulls to one of `rails`, and the driver that does
/// the same, if it is a resistor from a rail to another net.
fn pull(element: Element, rails: Rails) -> Option<(NetId, Drive, Electrical)> {
    let Element::Resistor { ends: [a, b], resistance } = element else { return None };
    let (net, drive) = match (a, b) {
        (rail, net) | (net, rail) if rail == rails.vcc => (net, Drive::PullUp),
        (rail, net) | (net, rail) if rail == rails.gnd => (net, Drive::PullDown),
        _ => return None,
    };
    let ohms = resistance.as_ohms();
    // The current a resistor may carry follows from its power rating, which
    // an element does not have.
    let electrical = Electrical {
        low: ohms,
        high: ohms,
        pull_down: ohms,
        pull_up: ohms,
        max_sink: f64::INFINITY,
        max_source: f64::INFINITY,
    };
    Some((net, drive, electrical))
}

#[cfg(test)]
mod tests {
    use super::super::{Level, Threshold, Thresholds};
    use super::*;

    const BENCH: ComponentId = ComponentId(0);
    const R1: ComponentId = ComponentId(1);
    const C1: ComponentId = ComponentId(2);

    /// Nets with rails 5 V apart, which every component is on, and a net.
    fn bench() -> (Nets, Rails, NetId) {
        let mut nets = Nets::new();
        let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
        nets.add_source(rails.vcc, rails.gnd, 5.0);
        for component in [BENCH, R1, C1] {
            nets.set_rails(component, rails);
        }
        let net = nets.add("NET");
        (nets, rails, net)
    }

    fn capacitor(ends: [NetId; 2]) -> Element {
        Element::Capacitor { ends, capacitance: Capacitance::from_nf(100) }
    }

    fn resistor(ends: [NetId; 2]) -> Element {
        Element::Resistor { ends, resistance: Resistance::from_ohms(1_000) }
    }

    #[test]
    fn an_element_is_found_on_each_of_its_nets_once() {
        let (mut nets, rails, net) = bench();
        let c1 = nets.add_element(C1, capacitor([net, rails.gnd]), Time::ZERO);
        let r1 = nets.add_element(R1, resistor([net, net]), Time::ZERO);
        assert_eq!(nets.elements_on(net).collect::<Vec<_>>(), [c1, r1]);
        assert_eq!(nets.elements_on(rails.gnd).collect::<Vec<_>>(), [c1]);
        assert_eq!(nets.elements_on(rails.vcc).count(), 0);
        assert_eq!(nets.element(c1), capacitor([net, rails.gnd]));
        assert_eq!(nets.component_of_element(c1), C1);
    }

    #[test]
    fn a_net_with_an_unsolved_element_is_unknown_whatever_drives_it() {
        let (mut nets, rails, net) = bench();
        let thresholds =
            Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) };
        let driver = nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::High, Time::ZERO);
        let input = nets.add_input(net, rails, thresholds.always().to_vec(), Time::ZERO);
        let crossing = nets.add_crossing(net, rails.gnd, 2.5, Time::ZERO);
        assert_eq!((nets.reading(input), nets.reading(crossing)), (Level::High, Level::High));

        let later = Time::from_ns(5);
        nets.add_element(C1, capacitor([net, rails.gnd]), later);
        assert_eq!(nets.level(net), Level::Unknown);
        assert_eq!(nets.level_at(net, Time::from_ns(4)), Level::High);
        assert_eq!((nets.reading(input), nets.reading(crossing)), (Level::Unknown, Level::Unknown));
        assert_eq!(nets.voltage(net, rails.gnd), None);
        assert_eq!(nets.unsolved(net), [C1]);
        nets.drive(driver, Drive::Low, Time::from_ns(6));
        assert_eq!((nets.level(net), nets.reading(input)), (Level::Unknown, Level::Unknown));
    }

    #[test]
    fn a_short_on_a_net_with_an_unsolved_element_is_still_a_short() {
        let (mut nets, rails, net) = bench();
        nets.add_element(C1, capacitor([net, rails.gnd]), Time::ZERO);
        for drive in [Drive::Low, Drive::High] {
            let driver = nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
            nets.drive(driver, drive, Time::ZERO);
        }
        nets.settle();
        assert_eq!(nets.take_short(), Some((net, Time::ZERO)));
    }

    #[test]
    fn a_capacitor_between_supplies_changes_nothing() {
        let (mut nets, rails, _) = bench();
        let other = nets.add("3V3");
        nets.add_source(other, rails.gnd, 3.3);
        nets.add_element(C1, capacitor([rails.vcc, rails.gnd]), Time::ZERO);
        nets.add_element(C1, capacitor([other, rails.gnd]), Time::ZERO);
        assert_eq!(nets.voltage(rails.vcc, rails.gnd), Some(5.0));
        assert_eq!(nets.voltage(other, rails.gnd), Some(3.3));
        assert_eq!((nets.unsolved(rails.vcc), nets.unsolved(other)), (vec![], vec![]));
    }

    /// A board may place a decoupling capacitor before the supply it is on.
    #[test]
    fn a_net_that_becomes_a_supply_no_longer_depends_on_its_elements() {
        let (mut nets, rails, net) = bench();
        nets.add_element(C1, capacitor([net, rails.gnd]), Time::ZERO);
        assert_eq!(nets.unsolved(net), [C1]);
        nets.add_source(net, rails.gnd, 3.3);
        assert_eq!(nets.unsolved(net), []);
        assert_eq!(nets.level(net), Level::Floating, "as any net with only a source");
        assert_eq!(nets.voltage(net, rails.gnd), Some(3.3));
    }

    /// The pull of R1 would be solved by itself, but not with C1 on the net.
    #[test]
    fn a_resistor_to_a_rail_is_solved_unless_the_net_has_an_unsolved_element() {
        let (mut nets, rails, net) = bench();
        nets.add_element(R1, resistor([rails.vcc, net]), Time::ZERO);
        assert_eq!(nets.voltage(net, rails.gnd), Some(5.0));
        assert_eq!(nets.unsolved(net), []);
        nets.add_element(C1, capacitor([net, rails.gnd]), Time::ZERO);
        assert_eq!(nets.voltage(net, rails.gnd), None);
        assert_eq!(nets.unsolved(net), [C1], "R1 is solved");
    }

    #[test]
    fn an_element_with_every_terminal_on_one_net_changes_nothing() {
        let (mut nets, rails, net) = bench();
        let driver = nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::High, Time::ZERO);
        nets.add_element(C1, capacitor([net, net]), Time::from_ns(5));
        assert_eq!((nets.level(net), nets.voltage(net, rails.gnd)), (Level::High, Some(5.0)));
        assert_eq!(nets.unsolved(net), []);
    }

    /// R1 pulls one net up and another down, as drivers of its own do, and a
    /// resistor of no component's between the two divides the supply. The
    /// pulls are not resistors of the network as well.
    #[test]
    fn a_resistor_from_a_rail_pulls_its_other_net_as_a_driver_of_its_component() {
        let (mut nets, rails, up) = bench();
        let down = nets.add("DOWN");
        nets.add_element(R1, resistor([rails.vcc, up]), Time::ZERO);
        nets.add_element(R1, resistor([down, rails.gnd]), Time::ZERO);
        assert_eq!((nets.driving(up), nets.driving(down)), (vec![R1], vec![R1]));
        assert_eq!((nets.level(up), nets.level(down)), (Level::High, Level::Low));
        // On no rails, so that it is no pull.
        let link = ComponentId(3);
        nets.add_element(link, resistor([up, down]), Time::ZERO);
        let [up, down] = [up, down].map(|net| nets.voltage(net, rails.gnd).expect("a voltage"));
        assert!((up - 5.0 * 2.0 / 3.0).abs() < 1e-9, "{up} V");
        assert!((down - 5.0 / 3.0).abs() < 1e-9, "{down} V");
    }

    #[test]
    #[should_panic(expected = "a capacitor of 0 F")]
    fn a_capacitor_without_capacitance_is_refused() {
        let (mut nets, rails, net) = bench();
        let element =
            Element::Capacitor { ends: [net, rails.gnd], capacitance: Capacitance::from_pf(0) };
        nets.add_element(C1, element, Time::ZERO);
    }
}
