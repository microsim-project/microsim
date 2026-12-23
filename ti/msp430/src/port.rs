//! A digital I/O port, such as P1: SLAU144K chapter 8 for the MSP430G2xx,
//! and SLAU445I chapter 8 for the MSP430FR2xx, whose differences follow
//! below.
//!
//! Each pad that the part's package bonds to a pin has a net, named like
//! `P1.3`, and a driver on it. PxDIR makes a pin an input or an output,
//! and PxOUT is what an output drives. PxREN enables the pin's pull
//! resistor, which PxOUT makes a pullup or a pulldown (sections 8.2.2 and
//! 8.2.4). An `async` function drives the pins from the registers after
//! each write. PxIN reads the pins, by their voltage against the
//! thresholds of the ports' Schmitt triggers, which the description gives
//! as the chip's (see [`Pin`]), as do the peripherals that a pin is given
//! to. A floating pin that something on the board is connected to is a
//! finding, as is one at a level nobody knows or between the thresholds,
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
//! PxSEL and PxSEL2 give a pin to a peripheral's function (section 8.2.5),
//! which the description numbers by the two bits: 1 for PxSEL alone and 3
//! for both. Of an input and an output at one number, PxDIR selects one.
//! USCI's functions take their direction "from USCI" instead: PxDIR does
//! not matter, and the pin has all of them at its number, which USCI
//! chooses among. SLAS735J tables 16 to 23. A peripheral's output, such as
//! Timer0_A3's `TA0.OUT1`, is a net of its own, which the port drives the
//! pin from, and leaves the pin floating while the peripheral does not
//! drive the net. Of several, such as USCI_A0's `USCI_A0.TXD` and
//! `USCI_A0.SIMO`, the port drives the pin from the one that is driven, and
//! to a level nobody knows while more are. A pin given to a peripheral's
//! input is left to it: the port names the inputs it gives, those that are
//! not outputs only, in what the peripherals share, see
//! [`Shared::inputs`], and the peripheral reads the pin. Selecting a
//! function that no model has faults, as does a setting that the tables
//! give no function, but for PxSEL alone with PxDIR clear: that leaves the
//! pin an input that nothing takes. A pin with a function selected sets no
//! PxIFG.
//!
//! After a PUC, P2SEL gives P2.6 and P2.7 to XIN and XOUT, the crystal's,
//! and the port leaves them alone: see [`crate::bcs`]. That takes P2SEL.6
//! and P2SEL.7 both. With P2SEL.6 alone, P2.6 has the function its number
//! gives, Timer0_A3's TA1, and with P2SEL.7 alone, P2.7 is the port's, as
//! XOUT has no function of its own. SLAS735J tables 21 and 22. The pins of a
//! crystal on the board have no logic level, and P2IN reads them as 0. Where
//! the port has driven them, or after a reset, LFXT1 gets them a cycle of MCLK
//! after P2SEL gives it them, once the port has let go.
//!
//! An analog function, such as the ADC10's A3, is selected by its
//! peripheral rather than by PxSEL: the peripheral drives a net of its own
//! for it, named like `ADC10.A3.AE`, high while the pin is analog, as
//! ADC10AE0 makes it (see [`crate::adc10`]). A pin may have several, such
//! as P1.0, which Comparator_A+'s CAPD makes analog too (see
//! [`crate::comp_a`]). Any of them disables the
//! pin's buffers, whatever PxSEL, PxSEL2 and PxDIR say (SLAS735J tables 16
//! to 20): the port leaves the pin floating, sets no PxIFG for it, and its
//! PxIN bit reads as 0.
//!
//! Not modelled, and a fault: an output with its pull resistor enabled,
//! which SLAU144K section 8.2.2 does not settle, a pull resistor on a pin
//! that a peripheral has or that is analog, and the pin oscillator, which
//! PxSEL2 selects without PxSEL.
//!
//! # MSP430FR2xx
//!
//! A port whose description has PxSEL0 and PxSEL1 is the MSP430FR2xx's.
//! They select a pin's function as PxSEL and PxSEL2 do, but each alone
//! selects one, and PxSELC complements both at once, SLAU445I section 8.2.5.
//! PxIV gives the highest pending interrupt that is enabled, and an access
//! to its lower byte clears that flag, section 8.2.6. PxOUT and PxIES are
//! undefined after every reset, not only after power-on.
//!
//! After a BOR, LOCKLPM5 holds the pins "high-impedance with Schmitt
//! triggers and their module functions disabled" until firmware clears it,
//! section 8.3.1. The PMM drives a net that is high while it does, which the
//! port follows: see [`crate::fr2xx::pmm`]. The registers then do not reach
//! the pins, an edge sets no PxIFG, and reading PxIN faults.

// TODO: measure on an MSP430G2553 how long after an edge at a pin PxIFG is
// set, and how old the level is that a read of PxIN returns. The model has
// both at the instant of the edge, without the input's synchroniser. Check
// too what P2IN reads of P2.6 and P2.7 with a crystal on them, which the model
// reads as 0, and of a pin that a peripheral has: the model reads its net.
// Check what PxIN reads of a pin that is analog: the model reads 0. Measure
// how long after a peripheral's output changes its pin follows: the model has
// it a cycle of MCLK later. Check what P2.7 is with P2SEL.6 set and P2SEL.7
// clear, which SLAS735J table 22 does not list: the model has it the port's.
// Check on an MSP430FR2433 what PxIN reads while LOCKLPM5 holds the pins, and
// whether PxOUT keeps its value through a PUC, which SLAU445I calls undefined.

use std::any::Any;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Debug;
use std::iter;
use std::marker::PhantomData;
use std::sync::Arc;

use microsim_core::chip::oscillator::{self, crystal_circuit};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::sim::{Builder, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_desc::{Chip, Direction, PadDrivers, Peripheral as Description};

use crate::fr2xx::sys;
use crate::sfr;

/// What a port needs of what the peripherals of its chip share.
pub trait Shared: Any + Send + Clone + Debug {
    /// The inputs of peripherals that the ports give pins to, named like
    /// `TA0.CCI1A`.
    fn inputs(&self) -> &BTreeSet<String>;
    fn inputs_mut(&mut self) -> &mut BTreeSet<String>;
    /// Whether the port has let go of XIN and XOUT, which it gives the
    /// crystal: see [`crate::bcs`]. A chip whose ports have no XIN has no
    /// such state.
    fn xin(&self) -> bool {
        false
    }
    fn set_xin(&mut self, _: bool) {}
    /// The nets of XIN and XOUT, if the package has both.
    fn oscillator(&self) -> Option<oscillator::Pins> {
        None
    }
}

impl Shared for sfr::Shared {
    fn inputs(&self) -> &BTreeSet<String> {
        &self.inputs
    }

    fn inputs_mut(&mut self) -> &mut BTreeSet<String> {
        &mut self.inputs
    }

    fn xin(&self) -> bool {
        self.xin
    }

    fn set_xin(&mut self, xin: bool) {
        self.xin = xin;
    }

    fn oscillator(&self) -> Option<oscillator::Pins> {
        self.oscillator
    }
}

impl Shared for sys::Shared {
    fn inputs(&self) -> &BTreeSet<String> {
        &self.inputs
    }

    fn inputs_mut(&mut self) -> &mut BTreeSet<String> {
        &mut self.inputs
    }
}

/// A pin of the chip: its net, and the input that reads it by the ports'
/// thresholds.
///
/// The pins of the ports all read by the thresholds of their Schmitt
/// triggers, which the description gives as the chip's. A peripheral that a
/// pin is given to reads it by the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub net: NetId,
    pub input: InputId,
}

/// The pins of a chip, by the names of their pads, such as `P1.3`.
pub type Pins = BTreeMap<String, Pin>;

/// The peripheral functions that models have.
#[derive(Clone, Debug, Default)]
pub struct Functions {
    /// The net of each output, by name, such as `TA0.OUT1`.
    pub outputs: BTreeMap<String, NetId>,
    /// The inputs, such as `TA0.CCI1A`.
    pub inputs: BTreeSet<String>,
    /// The net that makes a pin analog, high while it does, of each analog
    /// function by name, such as `ADC10.A3`.
    pub analog: BTreeMap<String, NetId>,
}

/// A function that PxSEL2 and PxSEL select for a pin.
#[derive(Debug)]
struct Function {
    /// PxSEL2 and PxSEL as a number, with PxSEL as bit 0.
    af: u8,
    /// Its name, like `TA0.OUT1`.
    name: String,
    direction: Direction,
    /// Whether a model has it.
    modelled: bool,
    /// Whether its peripheral sets its direction, as USCI does, rather than
    /// PxDIR.
    by_peripheral: bool,
    /// The net of an output that a model has.
    net: Option<NetId>,
}

impl Function {
    /// Whether PxDIR selects it: an input with 0 and an output with 1, and
    /// one whose peripheral sets its direction with either.
    fn selected_by(&self, output: bool) -> bool {
        if self.by_peripheral {
            return true;
        }
        match self.direction {
            Direction::In => !output,
            Direction::Out => output,
            Direction::InOut => true,
        }
    }
}

/// A port's register. `Sel` is PxSEL or PxSEL0, the lower bit of a pin's
/// function, and `Sel2` PxSEL2 or PxSEL1, the upper.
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
    /// PxSELC, which complements PxSEL0 and PxSEL1 together.
    SelC,
    Ren,
    /// PxIV, and its upper byte.
    Iv,
    IvHigh,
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
            "SEL" | "SEL0" => Register::Sel,
            "SEL2" | "SEL1" => Register::Sel2,
            "SELC" => Register::SelC,
            "REN" => Register::Ren,
            "IV" => Register::Iv,
            _ => return None,
        })
    }
}

/// Which registers select a pin's function, which tells the port's family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Select {
    /// PxSEL and PxSEL2, as on the MSP430G2xx. PxSEL2 alone selects the pin
    /// oscillator, and PxSEL alone with PxDIR clear leaves a pin that it
    /// gives no function an input. A reset keeps PxOUT and PxIES, SLAU144K
    /// table 8-2.
    Sel2,
    /// PxSEL0 and PxSEL1, as on the MSP430FR2xx, of which each alone
    /// selects a function, SLAU445I table 8-3. PxOUT and PxIES are
    /// undefined after every reset, tables 8-10 and 8-16.
    Sel1,
}

/// A port's registers, and what its pads are, on a chip whose peripherals
/// share `S`.
#[derive(Clone, Debug)]
pub struct Regs<S> {
    /// Each register's address.
    registers: Vec<(u32, Register)>,
    select: Select,
    /// The net that is low while LOCKLPM5 lets the pins go, if the chip has
    /// it: see [`crate::fr2xx::pmm`].
    lock: Option<NetId>,
    /// Whether LOCKLPM5 holds the pins, as the port last saw its net.
    locked: bool,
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
    /// Each pad that the package bonds to a pin.
    pins: [Option<Pin>; 8],
    /// The nets that make each pad analog, one for each of its analog
    /// functions that a model has.
    analog: Arc<[Vec<NetId>; 8]>,
    /// The interrupt's vector, if the port has one.
    vector: Option<u32>,
    /// The pads of XIN and XOUT, one bit each, if the port has them.
    xin: u8,
    /// The pad of XOUT, if the port has it.
    xout: u8,
    /// The functions that PxSEL2 and PxSEL select for each pin, but XIN
    /// and XOUT.
    functions: Arc<[Vec<Function>; 8]>,
    /// Each pin's level as the function last saw it, to find edges.
    levels: [Option<bool>; 8],
    shared: PhantomData<fn() -> S>,
}

pub type Port<S> = Async<Regs<S>>;

/// The port `description` of `device`, which drives the nets of its pads in
/// `pins`, those that the package bonds.
///
/// It connects them to the `functions` that models have. They pull through
/// `pad_drivers`. LOCKLPM5 holds the pins while `lock`, if the chip has it,
/// is not low.
pub fn new<S: Shared>(
    device: &Chip,
    description: &Description,
    (pins, lock): (&Pins, Option<NetId>),
    functions: &Functions,
    pad_drivers: &PadDrivers,
    sim: &mut Builder,
) -> Result<Port<S>, String> {
    let name = &description.name;
    let mut registers = Vec::new();
    for register in &description.registers {
        let Some(which) = Register::named(name, &register.name) else {
            return Err(format!("{name} has a register {} that a port has not", register.name));
        };
        registers.push((register.address, which));
        if which == Register::Iv {
            registers.push((register.address + 1, Register::IvHigh));
        }
    }
    let sel1 = description.registers.iter().any(|r| r.name.ends_with("SEL1"));
    let select = if sel1 { Select::Sel1 } else { Select::Sel2 };
    let reset = |which| {
        let register =
            description.registers.iter().find(|r| Register::named(name, &r.name) == Some(which));
        register.map_or(0, |register| register.reset.value as u8)
    };
    let vector = description.interrupts.iter().find(|i| i.name == "global").map(|i| i.number);
    let mut regs = Regs {
        registers,
        select,
        lock,
        locked: lock.is_some(),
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
        pins: [None; 8],
        analog: Arc::default(),
        vector,
        xin: 0,
        xout: 0,
        functions: Arc::default(),
        levels: [None; 8],
        shared: PhantomData,
    };
    let drivers = regs.connect((device, name), (pins, functions, pad_drivers), sim);
    if regs.xin != 0 && regs.sel_reset != regs.xin {
        return Err(format!("{name}SEL does not give XIN and XOUT their pads after a PUC"));
    }
    Ok(Async::new(regs, move |cx| behaviour::<S>(cx, drivers)).between_edges())
}

impl<S> Regs<S> {
    /// Take the pads of `device` that are bits of the port `port`: those in
    /// `pins`, with the drivers of `pad_drivers` that the port drives them
    /// with, and the `functions` that models have.
    fn connect(
        &mut self,
        (device, port): (&Chip, &str),
        (pins, functions, pad_drivers): (&Pins, &Functions, &PadDrivers),
        sim: &mut Builder,
    ) -> [Option<DriverId>; 8] {
        let mut drivers = [None; 8];
        let (mut selected, mut analog): ([Vec<Function>; 8], [Vec<NetId>; 8]) = Default::default();
        for pad in device.every_pad() {
            let bit = pad.port.as_ref().filter(|bit| bit.peripheral == port).map(|b| b.bit);
            let Some(bit) = bit else { continue };
            let bit = bit as usize;
            for function in &pad.functions {
                if let (None, Some(peripheral)) = (function.af, &function.peripheral) {
                    let name = format!("{peripheral}.{}", function.signal);
                    if let Some(&net) = functions.analog.get(&name) {
                        analog[bit].push(net);
                    }
                }
                let (Some(af), Some(peripheral), Some(direction)) =
                    (function.af, &function.peripheral, function.direction)
                else {
                    continue;
                };
                match (&peripheral[..], &function.signal[..]) {
                    ("BCS", "XIN") => self.xin |= 1 << bit,
                    ("BCS", "XOUT") => (self.xin, self.xout) = (self.xin | 1 << bit, 1 << bit),
                    _ => {
                        let name = format!("{peripheral}.{}", function.signal);
                        let net = functions.outputs.get(&name).copied();
                        let modelled = net.is_some() || functions.inputs.contains(&name);
                        let kind = device.peripherals.iter().find(|p| p.name == *peripheral);
                        let by_peripheral = kind.is_some_and(|p| p.kind.contains("usci"));
                        let function =
                            Function { af, name, direction, modelled, by_peripheral, net };
                        selected[bit].push(function);
                    }
                }
            }
            let Some(&pin) = pins.get(&pad.name) else { continue };
            self.pins[bit] = Some(pin);
            drivers[bit] = Some(sim.add_driver(pin.net, pad_drivers.of(&pad.name)));
        }
        (self.functions, self.analog) = (Arc::new(selected), Arc::new(analog));
        drivers
    }
}

/// Drive the pins as the registers and the peripherals' outputs say, and
/// set PxIFG on the edges at them: again after each write, and when a pin,
/// an output or LOCKLPM5 changes.
async fn behaviour<S: Shared>(cx: Cx<Regs<S>>, drivers: [Option<DriverId>; 8]) {
    let mut driven = [Drive::HighZ; 8];
    // Whether the pins of XIN and XOUT may have been let go of at this cycle,
    // as a reset does, so that their nets do not show it yet.
    let mut let_go = cx.last_reset().is_some();
    cx.access(|regs, bus| {
        regs.levels = regs.sample(bus);
        // After a reset, which gives the pins back to the port.
        regs.publish(bus);
    });
    let mut outputs: Vec<NetId> =
        cx.regs(|regs| regs.functions.iter().flatten().filter_map(|f| f.net).collect());
    outputs.extend(cx.regs(|regs| regs.analog.iter().flatten().copied().collect::<Vec<_>>()));
    outputs.extend(cx.regs(|regs| regs.lock));
    loop {
        cx.access(|regs, bus| {
            let locked = regs.lock.is_some_and(|net| bus.nets.level(net) != Level::Low);
            if locked != regs.locked {
                regs.locked = locked;
                regs.publish(bus);
            }
        });
        let analog = cx.regs(|regs| regs.analog_pins(|net| cx.level(net)));
        if cx.regs(|regs| regs.ren & analog != 0) {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a pull resistor on a pin that is analog (PxREN and an analog \
                       enable set)",
            });
        }
        let drives: [Drive; 8] = cx.regs(|regs| {
            std::array::from_fn(|pin| {
                if analog & 1 << pin != 0 {
                    return Drive::HighZ;
                }
                let outputs: Vec<Level> = regs.outputs(pin).map(|net| cx.level(net)).collect();
                regs.drive_of(pin, &outputs)
            })
        });
        for (pin, drive) in drives.into_iter().enumerate() {
            let Some(driver) = drivers[pin] else { continue };
            if drive != driven[pin] {
                driven[pin] = drive;
                // The port's logic has no clock: an output of a peripheral
                // in a domain of its own reaches the pin when it changes.
                cx.pass_on(driver, drive);
                let_go |= cx.regs(|regs| regs.xin & 1 << pin != 0);
            }
        }
        cx.access(Regs::<S>::edges);
        if cx.access(|regs, bus| regs.crystal() && !bus.shared::<S>().xin()) {
            if std::mem::take(&mut let_go) {
                cx.clocks(1).await;
                continue;
            }
            cx.access(|_, bus| bus.shared_mut::<S>().set_xin(true));
        }
        let mut nets: Vec<NetId> =
            cx.regs(|regs| regs.pins.iter().flatten().map(|pin| pin.net).collect());
        nets.extend(&outputs);
        first(iter::once(cx.written()).chain(nets.into_iter().map(|net| cx.changed(net)))).await;
    }
}

impl<S: Shared> Regs<S> {
    /// The pins that are analog, one bit each, where `level` is a net's.
    fn analog_pins(&self, level: impl Fn(NetId) -> Level) -> u8 {
        let analog = |pin: usize| self.analog[pin].iter().any(|&net| level(net) == Level::High);
        (0..8).filter(|&pin| analog(pin)).fold(0, |bits, pin| bits | 1 << pin)
    }

    /// Whether P2SEL gives P2.6 and P2.7 to XIN and XOUT.
    fn crystal(&self) -> bool {
        self.xin != 0 && self.sel & self.xin == self.xin && self.sel2 & self.xin == 0
    }

    /// The pins that have a peripheral's function, one bit each.
    fn function(&self) -> u8 {
        let selected = self.sel | self.sel2;
        match self.crystal() {
            true => selected,
            false => selected & !(self.xout & self.sel & !self.sel2),
        }
    }

    /// The functions that PxSEL2, PxSEL and PxDIR select for pin `pin`, but
    /// XIN and XOUT: one, or those of USCI at that number, or none.
    fn selected(&self, pin: usize) -> impl Iterator<Item = &Function> {
        let bit = 1 << pin;
        let none = self.function() & bit == 0 || self.crystal() && self.xin & bit != 0;
        let af = (self.sel2 & bit != 0) as u8 * 2 + (self.sel & bit != 0) as u8;
        let output = self.dir & bit != 0;
        let functions = self.functions[pin].iter();
        functions.filter(move |f| !none && f.af == af && f.selected_by(output))
    }

    /// The nets of the peripherals' outputs that pin `pin` carries.
    fn outputs(&self, pin: usize) -> impl Iterator<Item = NetId> {
        self.selected(pin).filter_map(|function| function.net)
    }

    /// Tell the peripherals, in what they share, that the port has taken the
    /// crystal's pins, and which of their inputs the pins are given to.
    fn publish(&self, cx: &mut BusCx) {
        if self.xin != 0 && !self.crystal() && cx.shared::<S>().xin() {
            cx.shared_mut::<S>().set_xin(false);
        }
        // LOCKLPM5 holds the functions too.
        let pins = if self.locked { 0..0 } else { 0..8 };
        let selected = pins.flat_map(|pin| self.selected(pin));
        let input = |f: &&Function| f.direction != Direction::Out;
        let given: BTreeSet<&String> = selected.filter(input).map(|f| &f.name).collect();
        let all = self.functions.iter().flatten().filter(input);
        let (mut taken, mut named) = (Vec::new(), Vec::new());
        let inputs = cx.shared::<S>().inputs();
        for function in all {
            match (given.contains(&function.name), inputs.contains(&function.name)) {
                (true, false) => named.push(function.name.clone()),
                (false, true) => taken.push(&function.name),
                _ => {}
            }
        }
        if taken.is_empty() && named.is_empty() {
            return;
        }
        let inputs = cx.shared_mut::<S>().inputs_mut();
        for name in taken {
            inputs.remove(name);
        }
        inputs.extend(named);
    }

    /// What pin `pin` is driven with, where `outputs` are the levels of the
    /// peripherals' outputs that it carries: the one that is driven, and a
    /// level nobody knows if more are. SLAU144K sections 8.2.2 to 8.2.4.
    /// While LOCKLPM5 holds the pins after a BOR they are "in their
    /// high-impedance state", SLAU445I section 8.3.1.
    fn drive_of(&self, pin: usize, outputs: &[Level]) -> Drive {
        let bit = 1 << pin;
        if self.locked {
            return Drive::HighZ;
        }
        if self.function() & bit != 0 {
            let mut driven = outputs.iter().filter(|&&level| level != Level::Floating);
            return match (driven.next(), driven.next()) {
                (None, _) => Drive::HighZ,
                (Some(Level::High), None) => Drive::High,
                (Some(Level::Low), None) => Drive::Low,
                _ => Drive::Unknown,
            };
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
        self.pins.map(|pin| match cx.nets.reading_at(pin?.input, time) {
            Level::High => Some(true),
            Level::Low => Some(false),
            _ => None,
        })
    }

    /// Set PxIFG for each edge at a pin since the last look, as PxIES
    /// selects. SLAU144K section 8.2.7.
    /// While LOCKLPM5 holds the pins their Schmitt triggers are disabled,
    /// SLAU445I section 8.3.1, so they have no edges.
    fn edges(&mut self, cx: &mut BusCx) {
        if self.locked {
            self.levels = [None; 8];
            return;
        }
        let levels = self.sample(cx);
        let before = std::mem::replace(&mut self.levels, levels);
        if self.vector.is_none() {
            return;
        }
        let time = cx.time();
        let analog = self.analog_pins(|net| cx.nets.level(net));
        for pin in 0..8 {
            let bit = 1 << pin;
            let Some(Pin { net, input }) = self.pins[pin] else { continue };
            if (self.function() | analog) & bit != 0 {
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
                    match cx.nets.reading_at(input, time) {
                        Level::Floating => cx.report(Finding::floating_input(net, time, by)),
                        _ => cx.report(Finding::unknown_input(net, time, by)),
                    }
                }
                _ => {}
            }
        }
    }

    /// Whether pad `pin` is XIN or XOUT, with a crystal between them and
    /// nothing that drives them.
    fn on_crystal(&self, pin: usize, cx: &BusCx) -> bool {
        let pins = cx.shared::<S>().oscillator();
        self.xin & 1 << pin != 0
            && pins.is_some_and(|pins| matches!(crystal_circuit(cx.nets, pins), Ok(Some(_))))
    }

    /// PxIN: the pins' levels. A floating pin that something on the board
    /// is connected to, or one at a level nobody knows, is a finding, and
    /// reads as 0. So is an input that the package does not bond, unless
    /// its pull resistor holds it. An analog pin, whose input buffer is
    /// disabled, reads as 0.
    fn input(&self, cx: &mut BusCx) -> u8 {
        let time = cx.time();
        let by = "a port's input register";
        let analog = self.analog_pins(|net| cx.nets.level(net));
        let mut value = 0;
        for pin in 0..8 {
            let bit = 1 << pin;
            if analog & bit != 0 {
                continue;
            }
            let Some(Pin { net, input }) = self.pins[pin] else {
                if self.dir & bit != 0 || self.ren & bit != 0 {
                    value |= self.out & bit;
                } else if self.function() & bit == 0 {
                    let kind = FindingKind::FloatingInput;
                    cx.report(Finding { kind, net: None, time, by, component: () });
                }
                continue;
            };
            match cx.nets.reading_at(input, time) {
                Level::High => value |= bit,
                // A pin nothing is connected to is one the firmware does
                // not look at, although it reads the whole register.
                Level::Floating if cx.nets.component_count(net) > 1 => {
                    cx.report(Finding::floating_input(net, time, by));
                }
                Level::Low | Level::Floating => {}
                Level::Unknown if self.on_crystal(pin, cx) => {}
                Level::Unknown | Level::Conflict => {
                    cx.report(Finding::unknown_input(net, time, by));
                }
            }
        }
        value
    }

    /// Check what the registers set up, before it takes effect.
    fn check(&self) -> Result<(), PeripheralFault> {
        for pin in 0..8 {
            let bit = 1 << pin;
            if self.function() & bit == 0 || self.crystal() && self.xin & bit != 0 {
                continue;
            }
            let legacy = self.select == Select::Sel2;
            if legacy && self.sel & bit == 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "the pin oscillator, which PxSEL2 selects without PxSEL",
                });
            }
            let mut selected = self.selected(pin).peekable();
            // PxSEL without PxSEL2 gives some pins no function with PxDIR
            // clear, such as P1.5 to P1.7, which firmware passes through as
            // it sets PxSEL before PxSEL2. The functions at PxSEL alone need
            // PxDIR set or clear, so PxDIR gives the direction there: the
            // pin is an input that nothing takes. SLAS735J tables 16 to 23.
            // PxSELC sets PxSEL0 and PxSEL1 together, so the MSP430FR2xx
            // needs no such pass.
            if legacy && selected.peek().is_none() && (self.dir | self.sel2) & bit == 0 {
                continue;
            }
            if selected.peek().is_none() {
                return Err(PeripheralFault::Undefined {
                    what: "a setting of a pin's function select bits and PxDIR that the \
                           datasheet's tables give no function",
                });
            }
            if !selected.any(|function| function.modelled) {
                return Err(PeripheralFault::Unmodelled {
                    what: "a function that PxSEL and PxSEL2 select for a pin, of a peripheral \
                           that the port does not connect to it",
                });
            }
        }
        if self.ren & self.function() != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "a pull resistor on a pin that a peripheral has (PxSEL and PxREN set)",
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
        // LOCKLPM5 holds the interrupt configuration as well.
        if self.locked {
            return Ok(());
        }
        let levels = self.sample(cx);
        let changed = (value ^ self.ies) & self.ies_known & !self.ifg & !self.function();
        for (pin, level) in levels.into_iter().enumerate() {
            let bit = 1 << pin;
            if changed & bit == 0 || self.pins[pin].is_none() {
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

    /// The register at `addr`, if the access may be made: a byte, or a
    /// word of PxIV, "word or byte access", SLAU445I section 8.2.6.
    fn register(&self, addr: u32, size: Size) -> Result<Register, PeripheralFault> {
        let found = self.registers.iter().find(|&&(at, _)| at == addr);
        let register =
            found.map(|&(_, register)| register).ok_or(PeripheralFault::BadDataAddress { addr })?;
        if size != Size::Byte && register != Register::Iv {
            return Err(PeripheralFault::Undefined {
                what: "a word access to a port's byte registers",
            });
        }
        Ok(register)
    }

    /// PxIV: twice one more than the pin of the highest pending interrupt
    /// that is enabled, PxIFG.0 highest, or 0 if none. An access to its
    /// lower byte clears that flag. SLAU445I section 8.2.6 and table 8-5.
    fn vector_word(&mut self) -> u8 {
        let pending = self.ifg & self.ie;
        if pending == 0 {
            return 0;
        }
        let pin = pending.trailing_zeros() as u8;
        self.ifg &= !(1 << pin);
        2 * (pin + 1)
    }

    /// Report a read of `known`'s complement in `bits` as undefined.
    fn defined(bits: u8, known: u8, cx: &mut BusCx) {
        if bits & !known != 0 {
            cx.report(Finding::undefined_register(cx.time(), "a port's PxOUT or PxIES"));
        }
    }
}

impl<S: Shared> MemoryMapped for Regs<S> {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match self.register(addr, size)? {
            Register::In if self.locked => {
                return Err(PeripheralFault::Undefined {
                    what: "a read of PxIN while LOCKLPM5 holds the pins, with their Schmitt \
                           triggers disabled",
                });
            }
            Register::In => self.input(cx),
            Register::Out => {
                Self::defined(0xFF, self.out_known, cx);
                self.out
            }
            Register::Dir => self.dir,
            Register::Ifg => {
                Self::defined(self.ifg_unknown, 0, cx);
                self.ifg
            }
            Register::Ies => {
                Self::defined(0xFF, self.ies_known, cx);
                self.ies
            }
            Register::Ie => self.ie,
            Register::Sel => self.sel,
            Register::Sel2 => self.sel2,
            // "Always reads as 0", SLAU445I table 8-15.
            Register::SelC | Register::IvHigh => 0,
            Register::Ren => self.ren,
            Register::Iv => self.vector_word(),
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
            // SLAU144K section 8.2.1. PxIV's upper byte is r0.
            Register::In | Register::IvHigh => return Ok(()),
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
            Register::SelC => (new.sel, new.sel2) = (new.sel ^ value, new.sel2 ^ value),
            Register::Ren => new.ren = value,
            // PxIV is read only, but a write to its lower byte is an access
            // too, which clears the flag it gives.
            Register::Iv => {
                new.vector_word();
            }
        }
        new.check()?;
        new.publish(cx);
        *self = new;
        Ok(())
    }
}

impl<S: Shared> Registers for Regs<S> {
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
    /// SLAU144K table 8-2. On the MSP430FR2xx, the registers reset as their
    /// descriptions say, and PxOUT and PxIES are "Undefined", SLAU445I tables
    /// 8-10 and 8-16. LOCKLPM5's net tells whether it holds the pins.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        let (out, ies) = (self.out, self.ies);
        let (out_known, ies_known) = (self.out_known, self.ies_known);
        let locked = self.locked;
        self.clone_from(initial);
        self.locked = locked;
        if cause != Reset::PowerOn && self.select == Select::Sel2 {
            (self.out, self.ies) = (out, ies);
            (self.out_known, self.ies_known) = (out_known, ies_known);
        }
    }
}

#[cfg(test)]
mod tests;
