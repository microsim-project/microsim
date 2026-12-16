//! A GPIO port. RM0016 rev 14, chapter 11.
//!
//! Each pad that the package bonds to a pin has a net, named like `PD5`,
//! and a driver on it. DDR makes a pin an input or an output, and CR1 picks
//! a pull-up for an input, push-pull or open drain for an output (table
//! 21). A true open-drain pad has neither the P-buffer nor the pull-up, so
//! it can only pull its pin low. An `async` function drives the pins from
//! the registers after each write: a write to ODR reaches the pin at the
//! edge that ends it.
//!
//! A pad that the package leaves unbonded has no net: its bits can be
//! written to no effect, and IDR reads them as 0 (section 11.5).
//!
//! The SWIM pin is the port's only once CFG_GCR.SWD is set: until then
//! SWIM has it, and making it an output faults (section 1.3.3).
//!
//! Not modelled: the external interrupts that CR2 enables on an input,
//! which fault, and the output speed that CR2 sets for an output, which
//! has no effect.
// TODO: check on hardware how old the level is that a read of IDR
// returns. The model reads the level at the start of the reading cycle,
// without the input's synchroniser.

use std::collections::BTreeMap;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::{Fault, Finding};

use crate::description::{ModelledRegister, PadDescription, PeripheralDescription};
use crate::shared::Shared;

const ODR: u32 = 0x00;
const IDR: u32 = 0x01;
const DDR: u32 = 0x02;
const CR1: u32 = 0x03;
const CR2: u32 = 0x04;

/// The registers of a port. RM0016 rev 14, table 24. CR1 resets to the
/// description's value, as PD_CR1 resets to 0x02, and IDR reads the pins.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ODR", offset: ODR, reset: Some(0x00) },
    ModelledRegister { name: "IDR", offset: IDR, reset: None },
    ModelledRegister { name: "DDR", offset: DDR, reset: Some(0x00) },
    ModelledRegister { name: "CR1", offset: CR1, reset: None },
    ModelledRegister { name: "CR2", offset: CR2, reset: Some(0x00) },
];

/// The pad that SWIM uses, as its description names its function.
const SWIM: &str = "SWIM.SWIM";

/// A port's registers, and what its pads are.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    odr: u8,
    ddr: u8,
    cr1: u8,
    cr2: u8,
    /// The net of each pad that the package bonds to a pin.
    nets: [Option<NetId>; 8],
    /// The true open-drain pads, one bit each.
    open_drain: u8,
    /// The pads with an external interrupt, one bit each.
    interrupts: u8,
    /// The SWIM pad, one bit, if the port has it.
    swim: u8,
}

/// A port's drivers on its pins.
#[derive(Clone)]
struct Pins {
    drivers: [Option<DriverId>; 8],
    /// What each driver was last asked to do.
    driven: [Drive; 8],
}

pub type Port = Async<Regs>;

/// The port `description`, with a net for each of `pads` that is one of
/// its bits, added to `pins`. `interrupts` says whether EXTI has an
/// interrupt for the port. Refused if the description does not define
/// CR1's reset value.
pub fn new(
    description: &PeripheralDescription,
    pads: &[PadDescription],
    interrupts: bool,
    sim: &mut Sim,
    pins: &mut BTreeMap<String, NetId>,
) -> Result<Port, String> {
    let name = &description.name;
    let cr1 = description.register("CR1").map(|register| register.reset);
    let Some(cr1) = cr1.filter(|reset| reset.defined & 0xFF == 0xFF) else {
        return Err(format!("{name}.CR1 has no reset value"));
    };
    let mut regs = Regs {
        base: description.base,
        odr: 0,
        ddr: 0,
        cr1: cr1.value as u8,
        cr2: 0,
        nets: [None; 8],
        open_drain: 0,
        interrupts: 0,
        swim: 0,
    };
    let mut drivers = [None; 8];
    for pad in pads.iter().filter(|pad| pad.port == *name) {
        let bit = 1 << pad.bit;
        let net = sim.add_net(&pad.name);
        pins.insert(pad.name.clone(), net);
        regs.nets[pad.bit as usize] = Some(net);
        drivers[pad.bit as usize] = Some(sim.add_driver(net));
        if pad.open_drain {
            regs.open_drain |= bit;
        }
        if interrupts {
            regs.interrupts |= bit;
        }
        if pad.functions.iter().any(|function| function == SWIM) {
            regs.swim |= bit;
        }
    }
    // The pull-ups are there from reset.
    let driven = std::array::from_fn(|pin| regs.drive_of(pin));
    let now = sim.now();
    for (driver, drive) in drivers.iter().zip(driven) {
        if let Some(driver) = *driver
            && drive != Drive::HighZ
        {
            sim.nets_mut().drive(driver, drive, now);
        }
    }
    let pins = Pins { drivers, driven };
    Ok(Async::new(regs, move |cx| behaviour(cx, pins.clone())))
}

/// Drive the pins as the registers say, again after each write.
async fn behaviour(cx: Cx<Regs>, mut pins: Pins) {
    loop {
        let drives: [Drive; 8] = cx.regs(|regs| std::array::from_fn(|pin| regs.drive_of(pin)));
        for (pin, drive) in drives.into_iter().enumerate() {
            let Some(driver) = pins.drivers[pin] else { continue };
            if drive != pins.driven[pin] {
                pins.driven[pin] = drive;
                cx.drive(driver, drive);
            }
        }
        cx.written().await;
    }
}

impl Regs {
    /// What pin `pin` is driven with. RM0016 rev 14, table 21.
    fn drive_of(&self, pin: usize) -> Drive {
        let bit = 1 << pin;
        // The pull-up and the P-buffer, which a true open-drain pad lacks.
        let p_buffer = self.cr1 & bit != 0 && self.open_drain & bit == 0;
        match (self.ddr & bit != 0, self.odr & bit != 0) {
            (true, false) => Drive::Low,
            (true, true) if p_buffer => Drive::High,
            (false, _) if p_buffer => Drive::PullUp,
            // A released open-drain output, or a floating input.
            _ => Drive::HighZ,
        }
    }

    /// The pins' levels at the start of the cycle. A pad that is not bonded
    /// reads as 0. So does a floating pin, but on hardware it would be
    /// noise: if something on the board is connected to it, that is a
    /// finding. A pin nothing is connected to is usually one the firmware
    /// does not look at, although it reads the whole register. A pin
    /// driven to a level nobody knows reads as 0 and is always a finding.
    fn idr(&self, cx: &mut BusCx) -> u8 {
        let time = cx.time();
        let mut value = 0;
        for (pin, net) in self.nets.iter().enumerate() {
            let Some(net) = *net else { continue };
            match cx.nets.level_at(net, time) {
                Level::High => value |= 1 << pin,
                Level::Floating if cx.nets.driver_count(net) > 1 => {
                    cx.report(Finding::floating_input(net, time, "a GPIO input register"));
                }
                Level::Unknown | Level::Conflict => {
                    cx.report(Finding::unknown_input(net, time, "a GPIO input register"));
                }
                _ => {}
            }
        }
        value
    }

    /// Check what the registers set up, before it takes effect.
    fn check(&self, cx: &BusCx) -> Result<(), Fault> {
        let inputs = !self.ddr;
        if inputs & self.cr2 & self.interrupts != 0 {
            return Err(Fault::Unmodelled {
                what: "an external interrupt on a GPIO pin (Px_CR2 on an input)",
            });
        }
        if self.ddr & self.swim != 0 && !cx.shared::<Shared>().swim_disabled {
            return Err(Fault::Unmodelled {
                what: "an output on the SWIM pin while SWIM has it (CFG_GCR.SWD = 0)",
            });
        }
        Ok(())
    }
}

/// An access wider than a byte.
const WIDE: Fault = Fault::Unmodelled { what: "an access to a GPIO port wider than a byte" };

impl Registers for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        if size != Size::Byte {
            return Err(WIDE);
        }
        let value = match addr - self.base {
            ODR => self.odr,
            IDR => self.idr(cx),
            DDR => self.ddr,
            CR1 => self.cr1,
            CR2 => self.cr2,
            _ => return Err(Fault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    /// A write that sets up what is not modelled faults, and changes
    /// nothing.
    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        if size != Size::Byte {
            return Err(WIDE);
        }
        let value = value as u8;
        let mut new = self.clone();
        match addr - self.base {
            ODR => new.odr = value,
            // Read-only. RM0016 rev 14, section 11.9.2.
            IDR => return Ok(()),
            DDR => new.ddr = value,
            CR1 => new.cr1 = value,
            CR2 => new.cr2 = value,
            _ => return Err(Fault::BadDataAddress { addr }),
        }
        new.check(cx)?;
        *self = new;
        Ok(())
    }
}
