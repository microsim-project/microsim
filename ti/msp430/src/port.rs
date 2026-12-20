//! A digital I/O port, P1, P2 or P3. SLAU144K chapter 8.
//!
//! Each pad that the part's package bonds to a pin has a net, named like
//! `P1.3`, and a driver on it. PxDIR makes a pin an input or an output,
//! and PxOUT is what an output drives. PxREN enables the pin's pull
//! resistor, which PxOUT makes a pullup or a pulldown (sections 8.2.2 and
//! 8.2.4). An `async` function drives the pins from the registers after
//! each write. PxIN reads the pins. A floating pin that something on the
//! board is connected to is a finding, as is one at a level nobody knows,
//! and a pin that the package does not bond floats inside the chip, so
//! reading it as an input without its pull resistor is a finding too.
//!
//! The ports with interrupts, P1 and P2, set PxIFG on the edge PxIES
//! selects at a pin, and PxIFG with PxIE set requests the port's interrupt
//! (section 8.2.7). A pin with its interrupt enabled that floats, or is at a
//! level nobody knows, is a finding, as noise on it would interrupt. Only
//! software clears PxIFG. A write to PxIES that SLAU144K table 8-2's note says
//! "may" set PxIFG is undefined, and faults.
//!
//! PxOUT and PxIES are unchanged by a reset (table 8-2), so they hold no
//! defined value after power-on: reading bits of them that nothing has
//! written is a finding, and an output whose PxOUT bit nothing has written
//! drives a level nobody knows, as does a pull that it selects. An edge at a
//! pin whose PxIES nothing has written sets a flag that reading PxIFG finds
//! to be undefined, and faults with the pin's interrupt enabled.
//!
//! PxSEL and PxSEL2 give a pin to a peripheral's function (section 8.2.5,
//! SLAS735J tables 16 to 23). After a PUC, P2SEL gives P2.6 and P2.7 to
//! XIN and XOUT, the crystal's, and the port leaves them alone: see
//! [`crate::bcs`]. Selecting any other function faults, as the port connects
//! no peripheral to its pins, and so does giving only one of P2.6 and P2.7
//! to the crystal. A pin with a function selected sets no PxIFG.
//!
//! Not modelled, and a fault: an output with its pull resistor enabled,
//! which SLAU144K section 8.2.2 does not settle, and the pin oscillator.

// TODO: measure on an MSP430G2553 how long after an edge at a pin PxIFG is
// set, and how old the level is that a read of PxIN returns. The model has
// both at the instant of the edge, without the input's synchroniser. Check
// too what P2IN reads of P2.6 and P2.7 while they are XIN and XOUT: the
// model reads their nets.

use std::collections::BTreeMap;
use std::iter;

use microsim_chipdesc::{Chip, Peripheral as Description};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::Builder;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::sfr::Shared;

/// The pins' drivers: 0.3 V from the rail at 6 mA, VOH and VOL, and a
/// pull resistor of typically 35 kΩ, SLAS735J "Outputs, Ports Px" and
/// "Schmitt-Trigger Inputs, Ports Px". SLAS735J gives no absolute maximum
/// current for a pin, only ±48 mA for all outputs together to hold VOH and
/// VOL, so there is no limit.
const ELECTRICAL: Electrical = Electrical {
    low: 0.3 / 0.006,
    high: 0.3 / 0.006,
    pull_down: 35_000.0,
    pull_up: 35_000.0,
    max_current: f64::INFINITY,
};

/// The functions of the pads that the crystal has after a PUC.
const XIN_XOUT: [&str; 2] = ["XIN", "XOUT"];

/// A port's register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    In,
    Out,
    Dir,
    Ifg,
    Ies,
    Ie,
    Sel,
    Sel2,
    Ren,
}

impl Register {
    /// The register that the description names `name`, of port `port`,
    /// such as P1IFG of P1.
    fn named(port: &str, name: &str) -> Option<Register> {
        Some(match name.strip_prefix(port)? {
            "IN" => Register::In,
            "OUT" => Register::Out,
            "DIR" => Register::Dir,
            "IFG" => Register::Ifg,
            "IES" => Register::Ies,
            "IE" => Register::Ie,
            "SEL" => Register::Sel,
            "SEL2" => Register::Sel2,
            "REN" => Register::Ren,
            _ => return None,
        })
    }
}

/// A port's registers, and what its pads are.
#[derive(Clone, Debug)]
pub struct Regs {
    /// Each register's address.
    registers: Vec<(u32, Register)>,
    out: u8,
    dir: u8,
    ifg: u8,
    ies: u8,
    ie: u8,
    sel: u8,
    sel2: u8,
    ren: u8,
    /// The bits of PxOUT and PxIES that hold a defined value: those written
    /// since power-on.
    out_known: u8,
    ies_known: u8,
    /// The bits of PxIFG that an edge set while PxIES held no defined value.
    ifg_unknown: u8,
    /// P2SEL's value after a PUC.
    sel_reset: u8,
    /// The net of each pad that the package bonds to a pin.
    nets: [Option<NetId>; 8],
    /// The interrupt's vector, if the port has one.
    vector: Option<u32>,
    /// The pads of XIN and XOUT, one bit each, if the port has them.
    xin: u8,
    /// Each pin's level as the function last saw it, to find edges.
    levels: [Option<bool>; 8],
}

pub type Port = Async<Regs>;

/// The port `description` of `device`, with a net for each pad of it that
/// `package` bonds, added to `pins`.
pub fn new(
    device: &Chip,
    description: &Description,
    package: &[(u32, Vec<String>)],
    sim: &mut Builder,
    pins: &mut BTreeMap<String, NetId>,
) -> Result<Port, String> {
    let name = &description.name;
    let mut registers = Vec::new();
    for register in &description.registers {
        let Some(which) = Register::named(name, &register.name) else {
            return Err(format!("{name} has a register {} that a port has not", register.name));
        };
        registers.push((register.address, which));
    }
    let reset = |which| {
        let register =
            description.registers.iter().find(|r| Register::named(name, &r.name) == Some(which));
        register.map_or(0, |register| register.reset.value as u8)
    };
    let vector = description.interrupts.iter().find(|i| i.name == "global").map(|i| i.number);
    let mut regs = Regs {
        registers,
        out: 0,
        dir: 0,
        ifg: 0,
        ies: 0,
        ie: 0,
        sel: reset(Register::Sel),
        sel2: 0,
        ren: 0,
        out_known: 0,
        ies_known: 0,
        ifg_unknown: 0,
        sel_reset: reset(Register::Sel),
        nets: [None; 8],
        vector,
        xin: 0,
        levels: [None; 8],
    };
    let mut drivers = [None; 8];
    for pad in &device.pads {
        let Some(bit) = pad.port.as_ref().filter(|bit| bit.peripheral == *name).map(|b| b.bit)
        else {
            continue;
        };
        let bit = bit as usize;
        let crystal = pad.functions.iter().any(|function| {
            function.peripheral.as_deref() == Some("BCS")
                && XIN_XOUT.contains(&&function.signal[..])
        });
        if crystal {
            regs.xin |= 1 << bit;
        }
        if !package.iter().any(|(_, pads)| pads.contains(&pad.name)) {
            continue;
        }
        let net = sim.add_net(&pad.name);
        pins.insert(pad.name.clone(), net);
        regs.nets[bit] = Some(net);
        drivers[bit] = Some(sim.add_driver(net, ELECTRICAL));
    }
    if regs.xin != 0 && regs.sel_reset != regs.xin {
        return Err(format!("{name}SEL does not give XIN and XOUT their pads after a PUC"));
    }
    Ok(Async::new(regs, move |cx| behaviour(cx, drivers)))
}

/// Drive the pins as the registers say, and set PxIFG on the edges at them:
/// again after each write, and when a pin changes.
async fn behaviour(cx: Cx<Regs>, drivers: [Option<DriverId>; 8]) {
    let mut driven = [Drive::HighZ; 8];
    cx.access(|regs, bus| regs.levels = regs.sample(bus));
    loop {
        let drives: [Drive; 8] = cx.regs(|regs| std::array::from_fn(|pin| regs.drive_of(pin)));
        for (pin, drive) in drives.into_iter().enumerate() {
            let Some(driver) = drivers[pin] else { continue };
            if drive != driven[pin] {
                driven[pin] = drive;
                cx.drive(driver, drive);
            }
        }
        cx.access(Regs::edges);
        let nets: Vec<NetId> = cx.regs(|regs| regs.nets.iter().flatten().copied().collect());
        first(iter::once(cx.written()).chain(nets.into_iter().map(|net| cx.changed(net)))).await;
    }
}

impl Regs {
    /// The pins that have a peripheral's function, one bit each.
    fn function(&self) -> u8 {
        self.sel | self.sel2
    }

    /// What pin `pin` is driven with. SLAU144K sections 8.2.2 to 8.2.4.
    fn drive_of(&self, pin: usize) -> Drive {
        let bit = 1 << pin;
        if self.function() & bit != 0 {
            return Drive::HighZ;
        }
        let out = self.out & bit != 0;
        let known = self.out_known & bit != 0;
        match (self.dir & bit != 0, self.ren & bit != 0) {
            (false, false) => Drive::HighZ,
            (_, _) if !known => Drive::Unknown,
            (true, _) if out => Drive::High,
            (true, _) => Drive::Low,
            (false, true) if out => Drive::PullUp,
            (false, true) => Drive::PullDown,
        }
    }

    /// Each pin's level at `cx`'s cycle, where it has a plain one.
    fn sample(&self, cx: &BusCx) -> [Option<bool>; 8] {
        let time = cx.time();
        self.nets.map(|net| match cx.nets.level_at(net?, time) {
            Level::High => Some(true),
            Level::Low => Some(false),
            _ => None,
        })
    }

    /// Set PxIFG for each edge at a pin since the last look, as PxIES
    /// selects. SLAU144K section 8.2.7.
    fn edges(&mut self, cx: &mut BusCx) {
        let levels = self.sample(cx);
        let before = std::mem::replace(&mut self.levels, levels);
        if self.vector.is_none() {
            return;
        }
        let time = cx.time();
        for pin in 0..8 {
            let bit = 1 << pin;
            let Some(net) = self.nets[pin] else { continue };
            if self.function() & bit != 0 {
                continue;
            }
            match (before[pin], levels[pin]) {
                (Some(was), Some(is)) if was != is => {
                    if self.ies_known & bit == 0 {
                        if self.ie & bit != 0 {
                            cx.fault(PeripheralFault::Undefined {
                                what: "an edge at a pin with its interrupt enabled whose PxIES \
                                       nothing has written",
                            });
                        }
                        self.ifg_unknown |= bit;
                    } else if is == (self.ies & bit == 0) {
                        self.ifg |= bit;
                        self.ifg_unknown &= !bit;
                    }
                }
                (_, None) if self.ie & bit != 0 => {
                    let by = "a port's interrupt edge select";
                    match cx.nets.level_at(net, time) {
                        Level::Floating => cx.report(Finding::floating_input(net, time, by)),
                        _ => cx.report(Finding::unknown_input(net, time, by)),
                    }
                }
                _ => {}
            }
        }
    }

    /// PxIN: the pins' levels. A floating pin that something on the board
    /// is connected to, or one at a level nobody knows, is a finding, and
    /// reads as 0. So is an input that the package does not bond, unless
    /// its pull resistor holds it.
    fn input(&self, cx: &mut BusCx) -> u8 {
        let time = cx.time();
        let by = "a port's input register";
        let mut value = 0;
        for pin in 0..8 {
            let bit = 1 << pin;
            let Some(net) = self.nets[pin] else {
                if self.dir & bit != 0 || self.ren & bit != 0 {
                    value |= self.out & bit;
                } else if self.function() & bit == 0 {
                    let kind = FindingKind::FloatingInput;
                    cx.report(Finding { kind, net: None, time, by, component: () });
                }
                continue;
            };
            match cx.nets.level_at(net, time) {
                Level::High => value |= bit,
                // A pin nothing is connected to is one the firmware does
                // not look at, although it reads the whole register.
                Level::Floating if cx.nets.driver_count(net) > 1 => {
                    cx.report(Finding::floating_input(net, time, by));
                }
                Level::Low | Level::Floating => {}
                Level::Unknown | Level::Conflict => {
                    cx.report(Finding::unknown_input(net, time, by));
                }
            }
        }
        value
    }

    /// Check what the registers set up, before it takes effect.
    fn check(&self) -> Result<(), PeripheralFault> {
        let crystal = self.sel & self.xin;
        if self.sel2 != 0 || self.sel & !self.xin != 0 || (crystal != 0 && crystal != self.xin) {
            return Err(PeripheralFault::Unmodelled {
                what: "a function that PxSEL and PxSEL2 select for a pin, of a peripheral that \
                       the port does not connect to it",
            });
        }
        if self.dir & self.ren & !self.function() != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "an output with its pull resistor enabled (PxDIR and PxREN set)",
            });
        }
        Ok(())
    }

    /// A write of `value` to PxIES, which "can result in setting the
    /// corresponding interrupt flags": undefined where SLAU144K section
    /// 8.2.7.2's table says PxIFG "may be set", for a pin whose flag is
    /// clear.
    fn check_ies(&self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        let levels = self.sample(cx);
        let changed = (value ^ self.ies) & self.ies_known & !self.ifg & !self.function();
        for (pin, level) in levels.into_iter().enumerate() {
            let bit = 1 << pin;
            if changed & bit == 0 || self.nets[pin].is_none() {
                continue;
            }
            // 0→1 with PxIN = 0, or 1→0 with PxIN = 1.
            if level.is_none_or(|high| high == (self.ies & bit != 0)) {
                return Err(PeripheralFault::Undefined {
                    what: "a write to PxIES that SLAU144K section 8.2.7.2 says may set PxIFG",
                });
            }
        }
        Ok(())
    }

    /// The register at `addr`, if the access may be made.
    fn register(&self, addr: u32, size: Size) -> Result<Register, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Undefined {
                what: "a word access to a port's byte registers",
            });
        }
        let found = self.registers.iter().find(|&&(at, _)| at == addr);
        found.map(|&(_, register)| register).ok_or(PeripheralFault::BadDataAddress { addr })
    }

    /// Report a read of `known`'s complement in `bits` as undefined.
    fn defined(bits: u8, known: u8, cx: &mut BusCx) {
        if bits & !known != 0 {
            cx.report(Finding::undefined_register(cx.time(), "a port's PxOUT or PxIES"));
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match self.register(addr, size)? {
            Register::In => self.input(cx),
            Register::Out => {
                Regs::defined(0xFF, self.out_known, cx);
                self.out
            }
            Register::Dir => self.dir,
            Register::Ifg => {
                Regs::defined(self.ifg_unknown, 0, cx);
                self.ifg
            }
            Register::Ies => {
                Regs::defined(0xFF, self.ies_known, cx);
                self.ies
            }
            Register::Ie => self.ie,
            Register::Sel => self.sel,
            Register::Sel2 => self.sel2,
            Register::Ren => self.ren,
        };
        Ok(value.into())
    }

    /// A write that sets up what is not modelled faults, and changes
    /// nothing.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        let mut new = self.clone();
        match self.register(addr, size)? {
            // "Writing to these read-only registers results in increased
            // current consumption while the write attempt is active."
            // SLAU144K section 8.2.1.
            Register::In => return Ok(()),
            Register::Out => {
                new.out = value;
                new.out_known = 0xFF;
            }
            Register::Dir => new.dir = value,
            Register::Ifg => {
                new.ifg = value;
                new.ifg_unknown = 0;
            }
            Register::Ies => {
                self.check_ies(value, cx)?;
                new.ies = value;
                new.ies_known = 0xFF;
            }
            Register::Ie => {
                if value & self.ifg_unknown != 0 {
                    return Err(PeripheralFault::Undefined {
                        what: "enabling the interrupt of a pin whose PxIFG an edge set while \
                               its PxIES held no defined value",
                    });
                }
                new.ie = value;
            }
            Register::Sel => new.sel = value,
            Register::Sel2 => new.sel2 = value,
            Register::Ren => new.ren = value,
        }
        new.check()?;
        if new.xin != 0 {
            let xin = new.sel & new.xin == new.xin;
            if cx.shared::<Shared>().xin != xin {
                cx.shared_mut::<Shared>().xin = xin;
            }
        }
        *self = new;
        Ok(())
    }
}

impl Registers for Regs {
    /// PxIFG with PxIE set requests the port's interrupt, which only
    /// software clears. SLAU144K section 8.2.7.1.
    fn interrupts(&self, _: u64) -> u64 {
        match self.vector {
            Some(vector) if self.ifg & self.ie != 0 => 1 << vector,
            _ => 0,
        }
    }

    /// "PxDIR: 00h with PUC", and so are PxIFG, PxIE, PxSEL, PxSEL2 and
    /// PxREN, but P2SEL is C0h, and PxOUT and PxIES are "Unchanged".
    /// SLAU144K table 8-2.
    fn reset(&mut self, initial: &Self, cause: Reset) {
        let (out, ies) = (self.out, self.ies);
        let (out_known, ies_known) = (self.out_known, self.ies_known);
        self.clone_from(initial);
        if cause != Reset::PowerOn {
            (self.out, self.ies) = (out, ies);
            (self.out_known, self.ies_known) = (out_known, ies_known);
        }
    }
}

#[cfg(test)]
mod tests;
