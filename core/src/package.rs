//! Packages: how many pins a part has, and which supply it.
//!
//! A part's module gives its pinout as a function from the net on each pin,
//! by number, to the nets of its `Pins`, with a [`Package`] for the pins it
//! does not use that way. A board built from a netlist uses both.

/// A package's pins, numbered from 1 as its datasheet numbers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Package {
    /// How many pins it has.
    pub pins: u8,
    /// The pin that VCC goes to, for a package that has one.
    pub vcc: Option<u8>,
    /// The pin that GND goes to, for a package that has one.
    pub gnd: Option<u8>,
    /// A second pin that VCC goes to, for a package that has one.
    pub second_vcc: Option<u8>,
    /// A second pin that GND goes to, for a package that has one.
    pub second_gnd: Option<u8>,
}

impl Package {
    /// A dual in-line package of `pins` pins, with VCC on the last and GND
    /// on the last of the first row, as 74-series logic has it.
    pub const fn dip(pins: u8) -> Package {
        Package { pins, vcc: Some(pins), gnd: Some(pins / 2), second_vcc: None, second_gnd: None }
    }

    /// A package of `pins` pins without supply pins, as a resistor's.
    pub const fn passive(pins: u8) -> Package {
        Package { pins, vcc: None, gnd: None, second_vcc: None, second_gnd: None }
    }

    /// The pins that VCC goes to.
    pub fn vcc_pins(self) -> impl Iterator<Item = u8> {
        self.vcc.into_iter().chain(self.second_vcc)
    }

    /// The pins that GND goes to.
    pub fn gnd_pins(self) -> impl Iterator<Item = u8> {
        self.gnd.into_iter().chain(self.second_gnd)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dip_puts_vcc_on_the_last_pin_and_gnd_on_the_last_of_the_first_row() {
        let package = Package::dip(14);
        assert_eq!(package.vcc_pins().collect::<Vec<_>>(), [14]);
        assert_eq!(package.gnd_pins().collect::<Vec<_>>(), [7]);
    }

    #[test]
    fn a_passive_package_has_no_supply_pins() {
        let package = Package::passive(2);
        assert_eq!(package.vcc_pins().count(), 0);
        assert_eq!(package.gnd_pins().count(), 0);
    }

    #[test]
    fn supply_pins_include_the_second_ones() {
        let package = Package {
            pins: 20,
            vcc: Some(20),
            gnd: Some(10),
            second_vcc: Some(5),
            second_gnd: Some(15),
        };
        assert_eq!(package.vcc_pins().collect::<Vec<_>>(), [20, 5]);
        assert_eq!(package.gnd_pins().collect::<Vec<_>>(), [10, 15]);
    }
}
