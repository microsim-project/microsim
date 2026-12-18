//! Voltages between nets, from the sources and the drivers that tie nets
//! together.
//!
//! A voltage is between two nets: no net is 0 V by itself. The nets that
//! sources and drivers connect form a domain, and only within a domain is
//! there a voltage between two nets. A net that nothing connects is a
//! domain of its own.

use super::{Drive, Net, NetId, Nets};

/// Voltages that differ by less than this agree.
///
/// Two ways around a loop add up different sources, and each sum is
/// rounded.
const AGREE: f64 = 1e-9;

impl Net {
    /// Call `tie` with each net this net is tied to: the nets it is at one
    /// voltage with, because its drivers connect it to them.
    ///
    /// A driver that forces the net ties it to one of its rails, if it
    /// has one. Pulls
    /// tie it only where nothing forces it and all pull to one net: no
    /// current flows then, so the net is at that net's voltage whatever
    /// their resistance. Opposing pulls form a divider, which needs their
    /// resistances, and a driver driving [`Drive::Unknown`] ties the net to
    /// a net nobody knows: neither ties it here.
    fn ties(&self, mut tie: impl FnMut(NetId)) {
        let has = |drive| self.counts.has(drive);
        if has(Drive::Unknown) {
            return;
        }
        if has(Drive::Low) || has(Drive::High) {
            for driver in &self.drivers {
                match (driver.drive, driver.rails) {
                    (Drive::Low, Some(rails)) => tie(rails.gnd),
                    (Drive::High, Some(rails)) => tie(rails.vcc),
                    _ => {}
                }
            }
            return;
        }
        if !has(Drive::PullDown) && !has(Drive::PullUp) {
            return;
        }
        let mut pulled_to = None;
        for driver in &self.drivers {
            let to = match (driver.drive, driver.rails) {
                (Drive::PullDown, Some(rails)) => rails.gnd,
                (Drive::PullUp, Some(rails)) => rails.vcc,
                _ => continue,
            };
            if pulled_to.is_some_and(|first| first != to) {
                return;
            }
            pulled_to = Some(to);
        }
        pulled_to.into_iter().for_each(tie);
    }
}

/// The voltage of every net against one net of its domain.
pub(super) struct Potentials {
    /// For each net, by index: the net its domain's voltages are kept
    /// against, which is the domain's first, and its voltage above that
    /// net.
    above: Vec<(u32, f64)>,
    /// For each net that a domain is kept against, by index: whether its
    /// sources and ties disagree around a loop, so that it has no
    /// voltages.
    shorted: Vec<bool>,
}

impl Potentials {
    /// The voltages that the sources and drivers of `nets` give now.
    pub(super) fn of(nets: &Nets) -> Potentials {
        let count = nets.nets.len() as u32;
        let mut above: Vec<(u32, f64)> = (0..count).map(|net| (net, 0.0)).collect();
        let mut disagree = Vec::new();
        // `upper` is `volts` above `lower`.
        let mut join = |upper: NetId, lower: NetId, volts: f64| {
            let (upper_base, upper_above) = base(&mut above, upper.0);
            let (lower_base, lower_above) = base(&mut above, lower.0);
            if upper_base == lower_base {
                if (upper_above - (lower_above + volts)).abs() > AGREE {
                    disagree.push(upper_base);
                }
            } else if upper_base > lower_base {
                above[upper_base as usize] = (lower_base, lower_above + volts - upper_above);
            } else {
                above[lower_base as usize] = (upper_base, upper_above - volts - lower_above);
            }
        };
        for source in &nets.sources {
            join(source.positive, source.negative, source.volts);
        }
        for (index, net) in nets.nets.iter().enumerate() {
            net.ties(|to| join(NetId(index as u32), to, 0.0));
        }
        for net in 0..count {
            base(&mut above, net);
        }
        let mut shorted = vec![false; count as usize];
        for net in disagree {
            shorted[above[net as usize].0 as usize] = true;
        }
        Potentials { above, shorted }
    }

    /// The voltage of `net` above `against`, if they are in one domain
    /// whose sources and ties agree.
    pub(super) fn between(&self, net: NetId, against: NetId) -> Option<f64> {
        let (base, volts) = self.above[net.0 as usize];
        let (against_base, against_volts) = self.above[against.0 as usize];
        (base == against_base && !self.shorted[base as usize]).then_some(volts - against_volts)
    }
}

/// The net that the domain of `net` is kept against so far, and the voltage
/// of `net` above it. Every net on the way is left pointing at that net.
fn base(above: &mut [(u32, f64)], net: u32) -> (u32, f64) {
    let (mut base, mut volts) = (net, 0.0);
    while above[base as usize].0 != base {
        volts += above[base as usize].1;
        base = above[base as usize].0;
    }
    let (mut at, mut rest) = (net, volts);
    while at != base {
        let (next, step) = above[at as usize];
        above[at as usize] = (base, rest);
        rest -= step;
        at = next;
    }
    (base, volts)
}

#[cfg(test)]
mod tests {
    use super::super::{Drive, NetId, Nets, Rails, Unpowered};
    use crate::finding::ComponentId;
    use crate::sim::Time;

    /// The component every driver of these tests belongs to.
    const BENCH: ComponentId = ComponentId(0);

    /// Rails of their own, with nothing between them yet.
    fn rails(nets: &mut Nets, name: &str) -> Rails {
        Rails { vcc: nets.add(format!("{name} VCC")), gnd: nets.add(format!("{name} GND")) }
    }

    /// A net with a driver on `rails` that drives `drive`.
    fn driven(nets: &mut Nets, rails: Rails, drive: Drive) -> NetId {
        let net = nets.add("NET");
        let driver = nets.add_driver_on(net, BENCH, rails);
        nets.drive(driver, drive, Time::ZERO);
        net
    }

    #[test]
    fn a_source_holds_its_positive_net_above_its_negative_net() {
        let mut nets = Nets::new();
        let Rails { vcc, gnd } = rails(&mut nets, "board");
        nets.add_source(vcc, gnd, 5.0);
        assert_eq!(nets.voltage(vcc, gnd), Some(5.0));
        assert_eq!(nets.voltage(gnd, vcc), Some(-5.0));
        assert_eq!(nets.voltage(vcc, vcc), Some(0.0));
    }

    #[test]
    fn sources_in_a_row_add_up() {
        let mut nets = Nets::new();
        let [gnd, middle, top] = ["GND", "MIDDLE", "TOP"].map(|name| nets.add(name));
        nets.add_source(top, middle, 1.5);
        nets.add_source(middle, gnd, 3.0);
        assert_eq!(nets.voltage(top, gnd), Some(4.5));
        assert_eq!(nets.voltage(middle, top), Some(-1.5));
    }

    #[test]
    fn a_net_driven_high_is_at_its_drivers_vcc_rail_and_one_driven_low_at_its_gnd_rail() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 3.3);
        let high = driven(&mut nets, board, Drive::High);
        let low = driven(&mut nets, board, Drive::Low);
        assert_eq!(nets.voltage(high, board.gnd), Some(3.3));
        assert_eq!(nets.voltage(high, board.vcc), Some(0.0));
        assert_eq!(nets.voltage(low, board.gnd), Some(0.0));
        assert_eq!(nets.voltage(high, low), Some(3.3));
    }

    /// A driver connects its net to one of its rails. Without rails
    /// there is nothing to connect it to, as for a part on a board whose
    /// supply pins are left open.
    #[test]
    fn a_driver_without_rails_that_drives_is_reported_and_gives_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        let driver = nets.add_driver(net, BENCH);
        assert_eq!(nets.take_unpowered(), None, "not driving yet");
        nets.drive(driver, Drive::High, Time::from_ns(5));
        let unpowered = Unpowered { net, time: Time::from_ns(5), component: BENCH };
        assert_eq!(nets.take_unpowered(), Some(unpowered));
        assert_eq!(nets.take_unpowered(), None);
        assert_eq!(nets.voltage(net, board.gnd), None);
        nets.drive(driver, Drive::Low, Time::from_ns(6));
        assert_eq!(nets.take_unpowered(), None, "still driving: reported once");
    }

    #[test]
    fn a_driver_with_rails_that_drives_is_not_reported() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        driven(&mut nets, board, Drive::High);
        driven(&mut nets, board, Drive::PullUp);
        assert_eq!(nets.take_unpowered(), None);
    }

    /// A component's drivers are on the rails it has when they are added,
    /// unless they are given others.
    #[test]
    fn a_driver_is_on_the_rails_of_its_component() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.add_source(board.vcc, board.gnd, 5.0);
        nets.add_source(other.vcc, other.gnd, 3.3);
        assert_eq!(nets.rails(BENCH), None);
        nets.set_rails(BENCH, board);
        assert_eq!(nets.rails(BENCH), Some(board));
        let [own, given] = ["own", "given"].map(|name| nets.add(name));
        let drivers = [nets.add_driver(own, BENCH), nets.add_driver_on(given, BENCH, other)];
        for driver in drivers {
            nets.drive(driver, Drive::High, Time::ZERO);
        }
        assert_eq!(nets.take_unpowered(), None);
        assert_eq!(nets.voltage(own, board.gnd), Some(5.0));
        assert_eq!(nets.voltage(given, other.gnd), Some(3.3));
    }

    /// Rails are two nets. Nothing says how far one is above the other
    /// until a source does.
    #[test]
    fn rails_have_no_voltage_between_them_until_a_source_holds_one() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let high = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.voltage(high, board.vcc), Some(0.0));
        assert_eq!(nets.voltage(high, board.gnd), None);
        nets.add_source(board.vcc, board.gnd, 5.0);
        assert_eq!(nets.voltage(high, board.gnd), Some(5.0));
    }

    #[test]
    fn a_net_that_nothing_drives_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let floating = driven(&mut nets, board, Drive::HighZ);
        assert_eq!(nets.voltage(floating, board.gnd), None);
        assert_eq!(nets.voltage(floating, floating), Some(0.0), "but none against itself");
    }

    /// Two circuits that nothing connects are isolated: each has its
    /// voltages, and there is none from one to the other.
    #[test]
    fn nets_of_circuits_that_nothing_connects_have_no_voltage_against_each_other() {
        let mut nets = Nets::new();
        let (mains, battery) = (rails(&mut nets, "mains"), rails(&mut nets, "battery"));
        nets.add_source(mains.vcc, mains.gnd, 5.0);
        nets.add_source(battery.vcc, battery.gnd, 3.0);
        let net = driven(&mut nets, battery, Drive::High);
        assert_eq!(nets.voltage(net, battery.gnd), Some(3.0));
        assert_eq!(nets.voltage(net, mains.gnd), None);
        assert_eq!(nets.voltage(battery.gnd, mains.gnd), None);
    }

    /// One connection between two circuits carries no current: it is no
    /// short, and it gives them voltages against each other.
    #[test]
    fn a_net_driven_from_two_circuits_that_nothing_else_connects_joins_them() {
        let mut nets = Nets::new();
        let (mains, battery) = (rails(&mut nets, "mains"), rails(&mut nets, "battery"));
        nets.add_source(mains.vcc, mains.gnd, 5.0);
        nets.add_source(battery.vcc, battery.gnd, 3.0);
        let net = driven(&mut nets, mains, Drive::High);
        let driver = nets.add_driver_on(net, BENCH, battery);
        nets.drive(driver, Drive::Low, Time::ZERO);
        assert_eq!(nets.voltage(battery.gnd, mains.gnd), Some(5.0));
        assert_eq!(nets.voltage(battery.vcc, mains.gnd), Some(8.0));
    }

    #[test]
    fn a_pull_puts_its_net_at_its_rails_voltage_until_a_driver_forces_the_net() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::PullUp);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
        let driver = nets.add_driver_on(net, BENCH, board);
        nets.drive(driver, Drive::Low, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(0.0));
        nets.drive(driver, Drive::HighZ, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
    }

    /// A pull-up and a pull-down form a divider. Its voltage follows from
    /// their resistances, which a pull does not have.
    #[test]
    fn a_net_with_opposing_pulls_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::PullUp);
        let second = nets.add_driver_on(net, BENCH, board);
        nets.drive(second, Drive::PullUp, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0), "two pulls to one net agree");
        nets.drive(second, Drive::PullDown, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), None);
    }

    #[test]
    fn a_net_with_a_driver_driving_unknown_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::High);
        let driver = nets.add_driver_on(net, BENCH, board);
        nets.drive(driver, Drive::Unknown, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), None);
    }

    /// A net driven high and low from one pair of rails closes a loop around
    /// their source that does not add up: a short. Nothing in it has a
    /// voltage any more.
    #[test]
    fn nets_whose_sources_and_drivers_disagree_have_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::High);
        let driver = nets.add_driver_on(net, BENCH, board);
        nets.drive(driver, Drive::Low, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), None);
        assert_eq!(nets.voltage(board.vcc, board.gnd), None);
        nets.drive(driver, Drive::HighZ, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0), "and have one again without it");
    }

    #[test]
    fn a_net_driven_high_from_two_supplies_at_different_voltages_has_no_voltage() {
        let mut nets = Nets::new();
        let (five, three) = (rails(&mut nets, "5 V"), rails(&mut nets, "3.3 V"));
        let gnd = five.gnd;
        nets.add_source(five.vcc, gnd, 5.0);
        nets.add_source(three.vcc, gnd, 3.3);
        let three = Rails { gnd, ..three };
        let net = driven(&mut nets, five, Drive::High);
        let driver = nets.add_driver_on(net, BENCH, three);
        assert_eq!(nets.voltage(net, gnd), Some(5.0));
        nets.drive(driver, Drive::High, Time::ZERO);
        assert_eq!(nets.voltage(net, gnd), None);
    }

    /// Two ways around a loop add up different sources, and each sum is
    /// rounded: 1.1 + 2.2 is not 3.3 in binary.
    #[test]
    fn sums_of_sources_that_differ_only_by_rounding_agree() {
        let mut nets = Nets::new();
        let [gnd, middle, top] = ["GND", "MIDDLE", "TOP"].map(|name| nets.add(name));
        nets.add_source(middle, gnd, 1.1);
        nets.add_source(top, middle, 2.2);
        nets.add_source(top, gnd, 3.3);
        assert!(nets.voltage(top, gnd).is_some());
    }

    #[test]
    fn a_source_that_is_changed_changes_the_voltages_it_holds() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let source = nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
        nets.set_source(source, 3.3);
        assert_eq!(nets.voltage(net, board.gnd), Some(3.3));
    }
}
