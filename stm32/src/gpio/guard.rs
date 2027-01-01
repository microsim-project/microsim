//! What TrustZone does to the pins of a port of the STM32U5: RM0456 rev 7
//! sections 3.5.5 and 13.3.18.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::NetId;

use super::Setup;
use crate::gtzc::{self, Source, tzsc};
use crate::u5::Line;
use crate::{Context, Description, Shared};

/// The gate between the peripherals and the pins of a port.
#[derive(Clone)]
pub struct Guard {
    /// The port's letter.
    letter: char,
    /// A pin and a function of it, with the peripheral that the function is of,
    /// if a TZSC makes that secure.
    functions: Vec<(usize, u32, Source)>,
    /// The nets that change as a TZSC makes peripherals secure or not.
    changes: [NetId; 2],
}

impl Guard {
    /// That of the port `letter` of `chip`, if TrustZone is on.
    pub fn new(chip: &Description, letter: char, cx: &mut Context) -> Option<Guard> {
        if !cx.trustzone {
            return None;
        }
        let is_revision_x = cx.is_revision_of(Line::U585, &["X"]);
        let functions = chip.routes.iter().filter_map(|route| {
            let pin = route.pin.strip_prefix('P')?.strip_prefix(letter)?.parse().ok()?;
            let (peripheral, signal) = route.signal.split_once('_')?;
            // ES0499 rev 12 section 2.3.1, on revision X only: the inputs of
            // LPTIM3 are "protected by LPTIM1SEC instead of LPTIM3SEC".
            let is_misled = is_revision_x && peripheral == "LPTIM3" && signal.starts_with("IN");
            let peripheral = if is_misled { "LPTIM1" } else { peripheral };
            Some((pin, route.af.into(), gtzc::securable(peripheral)?))
        });
        let functions = functions.collect();
        let changes = tzsc::CHANGES.map(|name| cx.signal(name));
        Some(Guard { letter, functions, changes })
    }

    pub fn nets(&self) -> [NetId; 2] {
        self.changes
    }

    /// The pins of a port set up as `setup` that are not secure, but have the
    /// function of a peripheral that is. Table 12: both directions are then
    /// "Zero".
    pub fn blocked(&self, setup: Setup, cx: &BusCx) -> u16 {
        let state = &cx.shared::<Shared>().u5;
        let secure = state.aware.secure_pins(self.letter);
        let blocked = self.functions.iter().filter(|&&(pin, af, source)| {
            secure >> pin & 1 == 0 && setup.has_function(pin, af) && state.gtzc.is_secure(source)
        });
        blocked.fold(0, |pins, (pin, ..)| pins | 1 << pin)
    }

    /// The pins that the access being made may not reach: table 128.
    pub fn hidden(&self, cx: &BusCx) -> u16 {
        match cx.rights().secure {
            true => 0,
            false => cx.shared::<Shared>().u5.aware.secure_pins(self.letter),
        }
    }
}
