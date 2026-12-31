//! GINT0 and GINT1, an interrupt of a group of pins: UM11126 rev 2.8 chapter
//! 20.
//!
//! INT is set as the enabled pins come to be active, any or all of them, or
//! with TRIG for as long as they are. It requests the interrupt, from the next
//! clock edge on, until firmware clears it. With no pin enabled nothing is
//! active, also where all of them have to be.
//!
//! A pin is active at the level that PORT_POL gives, as table 411 has it. By
//! section 20.5 "the level on each pin is exclusive-ORed with its polarity
//! bit", which is the opposite.
//!
//! The pins are looked at whenever one changes, but those that change and
//! change back within a clock cycle can be missed. A change of what is active
//! while the clock of GINT is off is a fault.
// TODO: measure on hardware whether INT stays set with TRIG once the pins are
// no longer active, and whether AND with no pin enabled is active.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Reset, WaitFor};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused, Requests};
use crate::pads::{Doubts, PORT};
use crate::syscon::Gate;

const CTRL: u32 = 0x00;
const PORT_POL0: u32 = 0x20;
const PORT_POL1: u32 = 0x24;
const PORT_ENA0: u32 = 0x40;
const PORT_ENA1: u32 = 0x44;

/// Table 409.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(0) },
    Modelled { name: "PORT_POL0", offset: PORT_POL0, reset: Some(!0) },
    Modelled { name: "PORT_POL1", offset: PORT_POL1, reset: Some(!0) },
    Modelled { name: "PORT_ENA0", offset: PORT_ENA0, reset: Some(0) },
    Modelled { name: "PORT_ENA1", offset: PORT_ENA1, reset: Some(0) },
];

/// CTRL (table 410).
const INT: u32 = 1 << 0;
const COMB: u32 = 1 << 1;
const TRIG: u32 = 1 << 2;

/// The bit of both GINTs in AHBCLKCTRL0 and PRESETCTRL0.
const GATE: Gate = Gate::new(0, 19);

const BY: &str = "GINT";

pub(crate) struct Gint {
    irq: u32,
    /// COMB and TRIG.
    control: u32,
    /// Whether each pin is active high, and whether it is enabled, of both
    /// ports.
    polarity: u64,
    enabled: u64,
    /// The enabled pins are active, as their function says.
    active: bool,
    int: bool,
    requests: Requests,
    doubts: Doubts,
}

/// The half `port` of `pins`, with `value` in its place.
fn half_set(pins: &mut u64, port: usize, value: u32) {
    let at = PORT * port;
    *pins = *pins & !(u64::from(u32::MAX) << at) | u64::from(value) << at;
}

impl Gint {
    /// A GINT that requests the interrupt `irq`.
    pub fn new(irq: u32) -> Gint {
        Gint {
            irq,
            control: 0,
            polarity: u64::MAX,
            enabled: 0,
            active: false,
            int: false,
            requests: Requests::default(),
            doubts: Doubts::default(),
        }
    }

    /// The numbers of the enabled pins.
    fn pins(&self) -> impl Iterator<Item = usize> + use<> {
        let enabled = self.enabled;
        (0..2 * PORT).filter(move |pin| enabled >> pin & 1 != 0)
    }

    /// Take in the pins as they are. Returns whether that did not count, as
    /// GINT has no clock.
    fn sync(&mut self, cx: &BusCx) -> bool {
        let shared = cx.shared::<Shared>();
        let polarity = self.polarity;
        let mut pins = self
            .pins()
            .map(|n| shared.pads.pin(n).level_at(cx.moment(), cx) == (polarity >> n & 1 != 0));
        let active = match self.control & COMB {
            0 => pins.any(|pin| pin),
            _ => self.enabled != 0 && pins.all(|pin| pin),
        };
        let came = active && !self.active;
        let changed = std::mem::replace(&mut self.active, active) != active;
        if GATE.check(&shared.gates).is_err() || GATE.is_held(&shared.gates) {
            return changed;
        }
        self.int |= came || active && self.control & TRIG != 0;
        self.requests.set(cx.cycle, self.int.into());
        false
    }
}

impl Block for Gint {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.sync(cx);
        Ok(match offset {
            CTRL => self.control | u32::from(self.int),
            PORT_POL0 => self.polarity as u32,
            PORT_POL1 => (self.polarity >> PORT) as u32,
            PORT_ENA0 => self.enabled as u32,
            PORT_ENA1 => (self.enabled >> PORT) as u32,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.sync(cx);
        match offset {
            CTRL if value & !(INT | COMB | TRIG) != 0 => {
                return Err(Refused::Unmodelled("setting a reserved bit"));
            }
            CTRL => {
                self.control = value & (COMB | TRIG);
                self.int &= value & INT == 0;
            }
            PORT_POL0 | PORT_POL1 => {
                half_set(&mut self.polarity, usize::from(offset == PORT_POL1), value);
            }
            PORT_ENA0 | PORT_ENA1 => {
                let port = usize::from(offset == PORT_ENA1);
                let pins = cx.shared::<Shared>().pads.port(port).iter().enumerate();
                if pins.into_iter().any(|(n, pin)| value >> n & 1 != 0 && !pin.is_bonded()) {
                    return Err(Refused::Unmodelled("a pin that the package does not have"));
                }
                half_set(&mut self.enabled, port, value);
            }
            _ => return Err(Refused::NoModel),
        }
        self.sync(cx);
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        if self.sync(cx) {
            let what = "a group interrupt while the clock of GINT is off or it is held in reset";
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        self.doubts.report(&self.pins().collect::<Vec<_>>(), BY, cx);
    }

    fn waits(&self, cx: &BusCx) -> Vec<WaitFor> {
        let pads = &cx.shared::<Shared>().pads;
        self.pins().filter_map(|n| pads.pin(n).input()).map(|(net, _)| WaitFor::Net(net)).collect()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle)) << self.irq
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Gint::new(self.irq);
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        *self = Gint::new(self.irq);
        Ok(())
    }
}
