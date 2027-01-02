//! General-purpose I/O ports, as on the STM32C0, G0, F3 and others: RM0490 rev
//! 6 section 8.
//!
//! Each pin has a net and a driver. Output mode drives it push-pull or
//! open-drain; input mode leaves only the pull resistor; analog mode
//! disconnects the pin entirely.
//!
//! The registers are [`Regs`]. An `async` function drives the pins from them:
//! it runs after a write, and when a net changes that a pin is connected to
//! through an alternate function.
//!
//! In alternate-function mode the port connects the pin to the peripheral
//! signal that AFRL/AFRH select, from [`Description::routes`]: an output
//! signal's level drives the pin, push-pull or open-drain as OTYPER says,
//! and falls back to the pull while the peripheral leaves its signal
//! undriven; an input signal follows the pin. A signal that goes both ways,
//! such as I²C's SDA, does both: the peripheral's signal drives the pin, and
//! a second signal (see [`crate::input_signal`]) follows it, as the output
//! buffer and the alternate function input of figure 19 do (section
//! 8.3.11). A clock that a peripheral puts out, such as MCO, reaches the pin as
//! a clock (see [`crate::mco`]). A signal at a level nobody knows drives the
//! pin to one. So does a function that drives the pin but has no model, such as
//! IR_OUT (see [`Direction::Unmodelled`]). Any other function that is not in
//! the routes leaves only the pull. Either its peripheral has no model, or the
//! model does not use the signal, so setting up the peripheral to use it is a
//! fault anyway, or it is the debug port on PA13 and PA14.
//!
//! SYSCFG can put a GPIO on the pin of another (see [`crate::syscfg`]). The
//! port then drives that pin from the GPIO and reads it into IDR, leaves the
//! GPIO's own pad undriven, and gives the GPIO whose pin it took a net of its
//! own. It follows [`PortInputs::pins`], which SYSCFG changes.
//!
//! The port reads its pins by their voltage against the thresholds that the
//! description gives, VIL and VIH, into IDR and for the input signals. A
//! voltage between them reads as 0 in IDR, which is a finding, and gives an
//! input signal a level nobody knows.
//!
//! The pulls have the resistances of the parameters RPU and RPD: see
//! [`microsim_desc::PadDrivers`].
//!
//! PWR can pull the pads too, with drivers of its own (see `crate::pwr`).
//!
//! While TAMP has a pad as a tamper input, or the RTC as its timestamp input,
//! the port drives nothing on it, but IDR still reads it (see `crate::tamp`
//! and `crate::rtc`). While the RTC drives a pad as an output, the port
//! drives nothing on it either, and the pad's input buffer is off, as in
//! analog mode: IDR reads 0 for it, and EXTI nothing (see
//! `crate::rtc::output`).
//!
//! In Standby and Shutdown, the pins are in analog mode (table 39), and the
//! port drives nothing until the chip leaves it. So are those of the STM32U5 in
//! Stop 3 mode, while PWR has [`PINS_OFF`] high. PG2 to PG15 of a package with
//! a pin for VDDIO2 are isolated, and drive nothing, until PWR_SVMCR's IO2SV is
//! set. Reading one of them that is set up as something else than an analog pin
//! is a fault until then.
//!
//! The STM32F4's ports have no BRR, which its descriptions leave out. The
//! STM32U5's have two registers more. HSLVR, the high-speed low-voltage mode,
//! is a fault to set. What stands in front of this model has SECCFGR, and hides
//! the bits of secure pins from Non-secure accesses: see
//! `crate::trustzone::aware`. While a peripheral is secure and its pin is not,
//! the peripheral reads the pin as 0, and drives it low where it drives it at
//! all (RM0456 rev 7 section 3.5.5, table 12). MCO, IR_OUT and the debug port,
//! which no TZSC makes secure, are always connected.
//!
//! Not modelled: output speed, and as faults, a clock on an open-drain pin and
//! locking the configuration (LCKR).
// TODO: check on hardware when a write to ODR reaches the pin, and how
// old the level is that a read of IDR returns. The model changes the pin
// at the edge that ends the write, and reads the level at the start of
// the reading cycle.
// TODO: likewise for alternate functions: the model passes a signal
// through at the first clock edge at or after it changes, without the
// synchroniser delay real inputs have.

#[cfg(feature = "stm32u5")]
mod guard;
/// Only the STM32U5 has one.
#[cfg(not(feature = "stm32u5"))]
mod guard {
    use microsim_core::peripheral::BusCx;
    use microsim_core::sim::net::NetId;

    use super::Setup;
    use crate::{Context, Description};

    #[derive(Clone)]
    pub enum Guard {}

    impl Guard {
        pub fn new(_: &Description, _: char, _: &mut Context) -> Option<Guard> {
            None
        }

        pub fn nets(&self) -> [NetId; 2] {
            match *self {}
        }

        pub fn blocked(&self, _: Setup, _: &BusCx) -> u16 {
            match *self {}
        }

        pub fn hidden(&self, _: &BusCx) -> u16 {
            match *self {}
        }
    }
}

use std::future::{Future, poll_fn};
use std::pin::pin;
use std::task::Poll;

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets, Wave};
use microsim_core::{Finding, PeripheralFault};

use self::guard::Guard;
use crate::gate::Gate;
#[cfg(feature = "stm32u5")]
use crate::pwr::u5::usb::pads_check;
use crate::strength::{self, Strong};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Pin,
    PortInputs, Route, Shared, Taken, input_signal, rtc, syscfg, tamp,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

mod reg {
    pub const MODER: u32 = 0x00;
    pub const OTYPER: u32 = 0x04;
    pub const OSPEEDR: u32 = 0x08;
    pub const PUPDR: u32 = 0x0C;
    pub const IDR: u32 = 0x10;
    pub const ODR: u32 = 0x14;
    pub const BSRR: u32 = 0x18;
    pub const LCKR: u32 = 0x1C;
    pub const AFRL: u32 = 0x20;
    pub const AFRH: u32 = 0x24;
    pub const BRR: u32 = 0x28;
    pub const HSLVR: u32 = 0x2C;
    pub const SECCFGR: u32 = 0x30;
}

/// The registers of a port. MODER, OSPEEDR and PUPDR reset to the description's
/// values, and IDR reads the pins.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "MODER", offset: reg::MODER, reset: None },
    ModelledRegister { name: "OTYPER", offset: reg::OTYPER, reset: Some(0) },
    ModelledRegister { name: "OSPEEDR", offset: reg::OSPEEDR, reset: None },
    ModelledRegister { name: "PUPDR", offset: reg::PUPDR, reset: None },
    ModelledRegister { name: "IDR", offset: reg::IDR, reset: None },
    ModelledRegister { name: "ODR", offset: reg::ODR, reset: Some(0) },
    ModelledRegister { name: "BSRR", offset: reg::BSRR, reset: Some(0) },
    ModelledRegister { name: "LCKR", offset: reg::LCKR, reset: Some(0) },
    ModelledRegister { name: "AFRL", offset: reg::AFRL, reset: Some(0) },
    ModelledRegister { name: "AFRH", offset: reg::AFRH, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
];

/// The signal that is high while IO2SV of the STM32U5's PWR_SVMCR is set.
pub(crate) const IO2SV_SET: &str = "PWR_IO2SV";

/// The pins of port G that VDDIO2 supplies, PG2 to PG15, on a package with a
/// pin for it.
pub(crate) const ON_VDDIO2: u16 = 0xFFFC;

/// The registers that a port of the STM32U5 has besides (RM0456 rev 7 sections
/// 13.4.12 and 13.4.13). SECCFGR's reset value is that with TrustZone on.
pub const U5_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "HSLVR", offset: reg::HSLVR, reset: Some(0) },
    ModelledRegister { name: "SECCFGR", offset: reg::SECCFGR, reset: None },
];

/// The registers of a port of the STM32F4, which has no BRR.
pub const F4_REGISTERS: &[ModelledRegister] = REGISTERS.split_at(REGISTERS.len() - 1).0;

/// A clock that a pin would only pull low.
const OPEN_DRAIN_CLOCK: PeripheralFault =
    PeripheralFault::Unmodelled { what: "a clock output on an open-drain pin (GPIO OTYPER)" };

/// Pin modes, two bits each in MODER.
const INPUT: u32 = 0;
const OUTPUT: u32 = 1;
const ALTERNATE: u32 = 2;
const ANALOG: u32 = 3;

/// A peripheral signal that a pin of this port can carry.
#[derive(Clone)]
struct PinRoute {
    pin: usize,
    af: u32,
    /// The signal that drives the pin, for an output.
    output: Option<NetId>,
    /// The pin is driven to an unknown level, as what drives it has no
    /// model (see [`Direction::Unmodelled`]).
    unknown: bool,
    /// For an input, the port's driver on the signal that follows the pin.
    input: Option<DriverId>,
    /// What that driver was last asked to do.
    driven: Drive,
}

/// The registers that decide what the pins do.
#[derive(Clone, Copy)]
struct Setup {
    moder: u32,
    otyper: u32,
    pupdr: u32,
    odr: u32,
    afr: [u32; 2],
    /// Which does nothing but where a [`strength::Strength`] has it select an
    /// output.
    ospeedr: u32,
    /// The pins that are not secure, but have the function of a peripheral that
    /// is, one bit each.
    blocked: u16,
}

/// What decides how the port drives its pins, besides what they carry.
#[derive(Clone, Copy)]
struct State {
    setup: Setup,
    /// The GPIOs that LSCO has, one bit each.
    lsco: u16,
    /// The pads that TAMP or the RTC has, as an input or an output.
    taken: u16,
}

/// A way that a net's changes reach through the port.
#[derive(Clone, Copy)]
enum Path {
    /// From a signal that selects how strongly pads drive.
    Strength,
    /// From a peripheral's output to this pad.
    Output(usize),
    /// From a pin to the input signal of this route.
    Input(usize),
}

/// A port's registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    /// The port's letter, such as `'A'`.
    letter: char,
    gate: Gate,
    /// Whether the port has BRR.
    brr: bool,
    /// Whether the port has HSLVR and SECCFGR.
    is_u5: bool,
    setup: Setup,
    /// What takes pins off their registers, and the pins that are off now.
    switches: Vec<Switch>,
    off: u16,
    /// What TrustZone does to the pins, while it is on.
    guard: Option<Guard>,
    /// PA11 and PA12, where they are pads of the OTG_HS's PHY: RM0456 rev 7
    /// section 13.3.16.
    #[cfg(feature = "stm32u5")]
    usb_pins: u16,
}

/// A port's side of its pins and of the signals it can connect them to.
#[derive(Clone)]
struct Pins {
    /// Each GPIO's own pad, with its driver.
    pads: [Pin; 16],
    drivers: [DriverId; 16],
    /// The outputs that a pad can have instead.
    strong: Vec<Strong>,
    /// The driver that each pad last drove with, and what it was last asked
    /// to do.
    driving: [DriverId; 16],
    driven: [Drive; 16],
    /// The nets that GPIOs a remap leaves without a pin are on then.
    loose: Vec<Loose>,
    /// The pin each GPIO is on, as in [`PortInputs::pins`].
    on: [Pin; 16],
    /// The GPIO on each pad, if any.
    pad_gpio: [Option<usize>; 16],
    /// The nets of SYSCFG's remaps, which change [`Pins::on`], that of
    /// [`mco::LSCO_PIN`], if the part has LSCO, and those of
    /// [`tamp::TAKEN`] for the tamper inputs on the port, that of
    /// [`rtc::TS_TAKEN`] for the timestamp input and those of
    /// [`rtc::output::TAKEN`] for the RTC's outputs.
    remaps: Vec<NetId>,
    routes: Vec<PinRoute>,
}

/// The signal that is high while PWR has all pins in analog mode, in Stop 3
/// mode of the STM32U5.
pub const PINS_OFF: &str = "PWR_PINS_OFF";

/// The nets of the signals by which another peripheral takes a pin of port
/// `letter`: [`mco::LSCO_PIN`], for LSCO's pad or a GPIO that the package bonds
/// to it, [`tamp::TAKEN`] and [`rtc::TS_TAKEN`] for their inputs' pads, and
/// [`rtc::output::TAKEN`] for the pads of the RTC's outputs.
fn taken(chip: &Description, letter: char, cx: &mut Context) -> Vec<NetId> {
    let on_port =
        |pad: &str| pad.strip_prefix('P').and_then(|pad| pad.chars().next()) == Some(letter);
    let mut nets = Vec::new();
    if chip.lsco.iter().flat_map(|pad| chip.bonded(pad)).any(on_port) {
        nets.push(cx.signal(crate::mco::LSCO_PIN));
    }
    let inputs = chip.tamper_inputs.iter().zip(tamp::TAKEN);
    let outputs = chip.rtc_outputs.iter().zip(rtc::output::TAKEN);
    let timestamp = [(&chip.timestamp_input, rtc::TS_TAKEN)];
    for (pad, signal) in inputs.chain(timestamp).chain(outputs) {
        if pad.as_deref().is_some_and(on_port) {
            nets.push(cx.signal(signal));
        }
    }
    nets
}

/// The net of a GPIO that a remap leaves without a pin.
#[derive(Clone)]
struct Loose {
    gpio: usize,
    pin: Pin,
    driver: DriverId,
    driven: Drive,
}

/// A signal that has some of a port's pins in analog mode, whatever the
/// registers say.
#[derive(Clone, Copy)]
struct Switch {
    net: NetId,
    /// Whether it does that while it is high, or while it is not.
    is_off_when_high: bool,
    pins: u16,
}

/// Those of port `letter` of an STM32U5.
fn switches(chip: &Description, letter: char, cx: &mut Context) -> Vec<Switch> {
    let net = cx.signal(PINS_OFF);
    let mut switches = vec![Switch { net, is_off_when_high: true, pins: u16::MAX }];
    if letter == 'G' && chip.supplies.iter().any(|pin| pin.name == "VDDIO2") {
        let net = cx.signal(IO2SV_SET);
        switches.push(Switch { net, is_off_when_high: false, pins: ON_VDDIO2 });
    }
    switches
}

/// The pins that `switches` have off, one bit each.
fn off(switches: &[Switch], nets: &Nets) -> u16 {
    let is_off =
        |switch: &&Switch| (nets.level(switch.net) == Level::High) == switch.is_off_when_high;
    switches.iter().filter(is_off).fold(0, |off, switch| off | switch.pins)
}

pub type Port = Async<Regs>;

/// Add a port, with a net per pin named like `PA5`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let remaps = syscfg::remaps(chip);
    let (regs, pins) = parts(description, &chip.routes, chip, remaps, cx);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, port(regs, pins));
}

fn port(regs: Regs, pins: Pins) -> Port {
    // The paths through the port have no clock.
    Async::new(regs, move |cx| behaviour(cx, pins.clone())).between_edges()
}

/// The registers and pins of a port as after reset, with the reset pulls
/// on its nets.
fn parts(
    description: &PeripheralDescription,
    routes: &[Route],
    chip: &Description,
    remaps: &[syscfg::Remap],
    cx: &mut Context,
) -> (Regs, Pins) {
    let letter = description.name.chars().last().expect("a port name ends in its letter");
    // Port A's differ on the C0, as the debug port's PA13 and PA14 are in
    // alternate-function mode with pulls.
    let moder = reset(description, "MODER");
    let ospeedr = reset(description, "OSPEEDR");
    let pupdr = reset(description, "PUPDR");
    // A pad that the package bonds to a pin is on the board's net, if it
    // gives one. The others keep their nets inside.
    let pads: [Pin; 16] = std::array::from_fn(|pin| {
        let name = format!("P{letter}{pin}");
        let thresholds = chip.inputs.of_pad(&name);
        if !chip.pins.contains(&name) {
            let net = cx.sim.net_add(name);
            return cx.input(net, thresholds);
        }
        let net = cx.pin(&name);
        cx.builder.pad(name, net);
        cx.input(net, thresholds)
    });
    let drivers = std::array::from_fn(|pin| {
        cx.sim.driver_add(pads[pin].net, cx.pad_drivers.of(&format!("P{letter}{pin}")))
    });
    let strong = strength::of_port(chip, letter, pads.map(|pad| pad.net), cx);
    let remaps: Vec<_> = remaps.iter().filter(|remap| remap.port == letter).collect();
    let loose: Vec<_> = remaps
        .iter()
        .map(|remap| {
            let net = cx.sim.net_add(format!("P{letter}{} without its pin", remap.pin));
            let driver = cx.sim.driver_add(net, INTERNAL);
            let pin = cx.input(net, chip.inputs.of_pad(&format!("P{letter}{}", remap.pin)));
            Loose { gpio: remap.pin, pin, driver, driven: Drive::HighZ }
        })
        .collect();
    let mut loose_pins = [None; 16];
    for loose in &loose {
        loose_pins[loose.gpio] = Some(loose.pin);
    }
    let mut remaps: Vec<_> = remaps.iter().map(|remap| cx.signal(&remap.signal())).collect();
    remaps.extend(taken(chip, letter, cx));
    let routes = pin_routes(routes, letter, cx);
    let setup = Setup { moder, otyper: 0, pupdr, odr: 0, afr: [0; 2], ospeedr, blocked: 0 };
    let pad_gpio = std::array::from_fn(Some);
    let driven = [Drive::HighZ; 16];
    let mut pins = Pins {
        pads,
        drivers,
        strong,
        driving: drivers,
        driven,
        loose,
        on: pads,
        pad_gpio,
        remaps,
        routes,
    };
    pins.pulls_start(setup, cx);
    cx.shared.inputs.insert(letter, inputs_reset(pads, loose_pins, moder));
    let is_u5 = description.register("SECCFGR").is_some();
    let switches = if is_u5 { switches(chip, letter, cx) } else { Vec::new() };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        letter,
        gate: cx.gate(&description.name),
        brr: description.register("BRR").is_some(),
        is_u5,
        setup,
        off: off(&switches, cx.sim.nets()),
        switches,
        guard: Guard::new(chip, letter, cx),
        #[cfg(feature = "stm32u5")]
        usb_pins: match chip.peripheral("OTG_HS") {
            Some(_) if letter == 'A' => 0b11 << 11,
            _ => 0,
        },
    };
    (regs, pins)
}

/// The inputs of a port after a reset, which has its pins in `moder`.
fn inputs_reset(pads: [Pin; 16], loose: [Option<Pin>; 16], moder: u32) -> PortInputs {
    let (analog, reserved) = (in_mode(ANALOG, moder), [None; 16]);
    PortInputs {
        pins: pads,
        pads,
        loose,
        analog,
        reserved,
        tamper: 0,
        timestamp: 0,
        rtc_output: 0,
        rtc_needs_input: 0,
        input_mode: in_mode(INPUT, moder),
        alternate: in_mode(ALTERNATE, moder),
        afr: [0; 2],
    }
}

/// The routes of the port with letter `letter`, with their signals' nets
/// and the port's drivers on the input signals.
fn pin_routes(routes: &[Route], letter: char, cx: &mut Context) -> Vec<PinRoute> {
    let prefix = format!("P{letter}");
    routes
        .iter()
        .filter_map(|route| {
            let pin: usize = route.pin.strip_prefix(prefix.as_str())?.parse().ok()?;
            assert!(pin < 16 && route.af < 16, "bad route {route:?}");
            let (output, input) = match route.direction {
                Direction::Out => (Some(cx.signal(&route.signal)), None),
                Direction::In => (None, Some(cx.signal(&route.signal))),
                Direction::Both => {
                    (Some(cx.signal(&route.signal)), Some(cx.signal(&input_signal(&route.signal))))
                }
                Direction::Unmodelled => (None, None),
            };
            let input = input.map(|signal| cx.sim.driver_add(signal, INTERNAL));
            let unknown = route.direction == Direction::Unmodelled;
            let af = u32::from(route.af);
            Some(PinRoute { pin, af, output, unknown, input, driven: Drive::HighZ })
        })
        .collect()
}

/// Put `remap`'s GPIO on the pin of the GPIO it remaps, or both back on
/// their own, in a port's inputs.
pub(crate) fn remap(inputs: &mut PortInputs, remap: &syscfg::Remap, on: bool) {
    let (pin, gpio) = (remap.pin, remap.gpio);
    if on {
        inputs.pins[gpio] = inputs.pads[pin];
        inputs.pins[pin] = inputs.loose[pin].expect("a GPIO that a remap moves has a loose net");
    } else {
        inputs.pins[gpio] = inputs.pads[gpio];
        inputs.pins[pin] = inputs.pads[pin];
    }
}

/// The pins that `moder` has in `mode`, one bit each.
fn in_mode(mode: u32, moder: u32) -> u16 {
    (0..16).filter(|&pin| Setup::field(moder, pin) == mode).fold(0, |bits, pin| bits | 1 << pin)
}

/// The value of a register of the port's after reset, which the
/// description has to define in full.
fn reset(description: &PeripheralDescription, name: &str) -> u32 {
    let port = &description.name;
    let Some(register) = description.register(name) else {
        panic!("{port} has no {name}");
    };
    assert_eq!(register.reset.defined, u32::MAX, "{port}.{name}'s reset value is not defined");
    register.reset.value
}

/// Drive the pins as the registers say, and again whenever that can have
/// changed: after a write, and when a net changes that a pin follows or
/// passes on. A signal that passes through the port only works on its own pin.
///
/// In Standby and Shutdown, the pins are in analog mode: RM0490 rev 6 table 39.
async fn behaviour(cx: Cx<Regs>, mut pins: Pins) {
    if let Some((Reset::Standby | Reset::Shutdown, _)) = cx.last_reset()
        && cx.running_since().is_none()
    {
        pins.let_go(&cx);
        cx.running().await;
    }
    // Those for the paths come after these, so that a change of the state is
    // seen before one that passes through. Which paths there are seldom
    // changes, so their waits are kept until it does.
    let mut waits = vec![cx.written()];
    waits.extend(pins.remaps.iter().map(|&net| cx.changed(net)));
    let switches = cx.regs(|regs| regs.switches.clone());
    waits.extend(switches.iter().map(|switch| cx.changed(switch.net)));
    let guard = cx.regs(|regs| regs.guard.clone());
    waits.extend(guard.iter().flat_map(Guard::nets).map(|net| cx.changed(net)));
    let always = waits.len();
    let (mut paths, mut paths_of) = (Vec::new(), None);
    loop {
        let (state, on) = cx.access(|regs, bus| {
            let off = off(&regs.switches, bus.nets);
            if off != regs.off {
                regs.off = off;
                regs.modes_publish(bus);
            }
            let inputs = regs.inputs(bus);
            let lsco = (0..16).filter(|&pin| inputs.reserved[pin] == Some(Taken::Lsco));
            let lsco = lsco.fold(0u16, |bits, pin| bits | 1 << pin);
            let taken = inputs.tamper | inputs.timestamp | inputs.rtc_output;
            let mut setup = regs.connected();
            setup.blocked = guard.as_ref().map_or(0, |guard| guard.blocked(setup, bus));
            (State { setup, lsco, taken }, inputs.pins)
        });
        pins.rewire(on);
        pins.drive(state, &cx);
        let of = Some((state.setup.moder, state.setup.afr, on));
        if of != paths_of {
            let nets;
            (paths, nets) = pins.paths(state.setup).unzip::<_, _, Vec<_>, Vec<_>>();
            waits.truncate(always);
            waits.extend(paths.iter().zip(nets).map(|(path, net)| match path {
                // An output's clock is passed on whole.
                Path::Output(_) => cx.wave_changed(net),
                Path::Strength | Path::Input(_) => cx.changed(net),
            }));
            paths_of = of;
        }
        waits.iter_mut().for_each(Wait::renew);
        // Each wake looks at every wait once, however many of them are over, as
        // all 16 pins of a port may change at once, at tens of MHz.
        poll_fn(|context| {
            for (index, wait) in waits.iter_mut().enumerate() {
                while pin!(&mut *wait).poll(context).is_ready() {
                    match index.checked_sub(always).map(|path| paths[path]) {
                        None | Some(Path::Strength) => return Poll::Ready(()),
                        Some(Path::Output(pad)) => {
                            cx.nets(|nets, _| pins.pad_drive(pad, state, nets, &cx));
                        }
                        Some(Path::Input(route)) => {
                            cx.nets(|nets, _| pins.input_drive(route, state.setup, nets, &cx));
                        }
                    }
                    wait.renew();
                }
            }
            Poll::Pending
        })
        .await;
    }
}

/// Replace the bits of `old` under `mask` with those of `new`.
fn merge(old: u32, new: u32, mask: u32) -> u32 {
    (old & !mask) | (new & mask)
}

fn size_mask(size: Size) -> u32 {
    match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    }
}

impl Setup {
    fn field(value: u32, pin: usize) -> u32 {
        value >> (2 * pin) & 3
    }

    /// Whether `route` is the one its pin is connected through: the pin is
    /// in alternate-function mode, with the route's function selected in
    /// AFRL/AFRH.
    fn selects(&self, route: &PinRoute) -> bool {
        self.has_function(route.pin, route.af)
    }

    /// Whether `pin` is in alternate-function mode with the function `af`.
    fn has_function(&self, pin: usize, af: u32) -> bool {
        let selected = self.afr[pin / 8] >> (4 * (pin % 8)) & 0xF;
        Self::field(self.moder, pin) == ALTERNATE && af == selected
    }
}

/// Have the driver `to` drive `new` where `from` drove, with no clock. If they
/// differ, `from` lets go after that, so that something drives the pin
/// throughout.
fn hand_over(cx: &Cx<Regs>, [from, to]: [DriverId; 2], new: Drive) {
    cx.pass_on(to, new);
    if from != to {
        cx.pass_on(from, Drive::HighZ);
    }
}

impl Pins {
    /// Drive the pulls that are there from reset.
    fn pulls_start(&mut self, setup: Setup, cx: &mut Context) {
        for pin in 0..16 {
            let drive = self.drive_of(pin, setup, cx.sim.nets());
            if drive != Drive::HighZ {
                self.driven[pin] = drive;
                let now = cx.sim.now();
                cx.sim.nets_mut().drive(self.drivers[pin], drive, now);
            }
        }
    }

    /// Put each GPIO on the pin `on` gives it.
    fn rewire(&mut self, on: [Pin; 16]) {
        if on == self.on {
            return;
        }
        self.on = on;
        self.pad_gpio = [None; 16];
        for (gpio, pin) in on.iter().enumerate() {
            if let Some(pad) = self.pads.iter().position(|pad| pad == pin) {
                self.pad_gpio[pad] = Some(gpio);
            }
        }
    }

    /// Leave every pad undriven.
    fn let_go(&mut self, cx: &Cx<Regs>) {
        for (driven, &driver) in self.driven.iter_mut().zip(&self.driving) {
            if std::mem::replace(driven, Drive::HighZ) != Drive::HighZ {
                cx.drive(driver, Drive::HighZ);
            }
        }
    }

    /// The route `pin` is connected through, if any. Of two peripherals with
    /// one alternate function, such as the DCMI and the PSSI of the STM32U5, it
    /// is the one that has an output.
    fn route(&self, pin: usize, setup: Setup) -> Option<&PinRoute> {
        let mut routes =
            self.routes.iter().filter(|route| route.pin == pin && setup.selects(route));
        let first = routes.next()?;
        if first.output.is_some() || first.unknown {
            return Some(first);
        }
        Some(routes.find(|route| route.output.is_some()).unwrap_or(first))
    }

    /// What pin `pin` should be driven with.
    fn drive_of(&self, pin: usize, setup: Setup, nets: &Nets) -> Drive {
        let pull = match Setup::field(setup.pupdr, pin) {
            1 => Drive::PullUp,
            2 => Drive::PullDown,
            _ => Drive::HighZ,
        };
        let high = setup.odr >> pin & 1 != 0;
        let open_drain = setup.otyper >> pin & 1 != 0;
        match Setup::field(setup.moder, pin) {
            OUTPUT if !open_drain => {
                if high {
                    Drive::High
                } else {
                    Drive::Low
                }
            }
            OUTPUT if !high => Drive::Low,
            ANALOG => Drive::HighZ,
            ALTERNATE => match self.route(pin, setup) {
                Some(PinRoute { unknown: true, .. }) => Drive::Unknown,
                Some(PinRoute { output: Some(signal), .. }) => match nets.wave(*signal) {
                    Wave::Steady(Level::Floating) => pull,
                    _ if setup.blocked >> pin & 1 != 0 => Drive::Low,
                    Wave::Clock { clock, .. } => Drive::Clock(clock),
                    Wave::Steady(Level::High) if !open_drain => Drive::High,
                    Wave::Steady(Level::Low) => Drive::Low,
                    Wave::Steady(Level::Unknown) => Drive::Unknown,
                    // Released, open-drain high, or nothing to pass on.
                    _ => pull,
                },
                _ => pull,
            },
            // Input, or an open-drain output that is released: only the
            // pull.
            _ => pull,
        }
    }

    /// The driver that each pad drives with.
    fn selected(&self, setup: Setup, nets: &Nets) -> [DriverId; 16] {
        let mut drivers = self.drivers;
        for strong in &self.strong {
            let pad = strong.pad;
            if strong.af.is_none_or(|af| setup.has_function(pad, af))
                && let Some(driver) = strong.selected(Setup::field(setup.ospeedr, pad), nets)
            {
                drivers[pad] = driver;
            }
        }
        drivers
    }

    /// Ask for every pad, loose net and input signal whose drive has
    /// changed to be driven anew, at the cycle being processed.
    fn drive(&mut self, state: State, cx: &Cx<Regs>) {
        cx.nets(|nets, _| {
            let drivers = self.selected(state.setup, nets);
            for (pad, driver) in drivers.into_iter().enumerate() {
                self.pad_drive_with(driver, pad, state, nets, cx);
            }
            for index in 0..self.loose.len() {
                // A GPIO without its pin reads 0, and its output and pulls
                // go nowhere (see crate::syscfg).
                let Loose { gpio, pin, .. } = self.loose[index];
                let drive = if self.on[gpio] == pin { Drive::Low } else { Drive::HighZ };
                let loose = &mut self.loose[index];
                if drive != loose.driven {
                    loose.driven = drive;
                    cx.pass_on(loose.driver, drive);
                }
            }
            for route in 0..self.routes.len() {
                self.input_drive(route, state.setup, nets, cx);
            }
        });
    }

    /// Drive `pad` anew, if what it is to carry has changed, with the driver it
    /// has.
    fn pad_drive(&mut self, pad: usize, state: State, nets: &Nets, cx: &Cx<Regs>) {
        self.pad_drive_with(self.driving[pad], pad, state, nets, cx);
    }

    /// Drive `pad` anew with `driver`, if that or what it is to carry has
    /// changed. A pad without a GPIO is left undriven, and so are the GPIOs
    /// that LSCO has and the pads that are taken.
    fn pad_drive_with(
        &mut self,
        driver: DriverId,
        pad: usize,
        State { setup, lsco, taken }: State,
        nets: &Nets,
        cx: &Cx<Regs>,
    ) {
        let drive = match self.pad_gpio[pad] {
            Some(gpio) if lsco >> gpio & 1 == 0 && taken >> pad & 1 == 0 => {
                self.drive_of(gpio, setup, nets)
            }
            _ => Drive::HighZ,
        };
        if let (Drive::Clock(_), Some(gpio)) = (drive, self.pad_gpio[pad])
            && setup.otyper >> gpio & 1 != 0
        {
            cx.fault(OPEN_DRAIN_CLOCK);
        }
        let (old_driver, old) = (self.driving[pad], self.driven[pad]);
        if (driver, drive) != (old_driver, old) {
            (self.driving[pad], self.driven[pad]) = (driver, drive);
            hand_over(cx, [old_driver, driver], drive);
        }
    }

    /// Drive the input signal of the route at `index` anew, if it has one and
    /// what its pin reads has changed.
    fn input_drive(&mut self, index: usize, setup: Setup, nets: &Nets, cx: &Cx<Regs>) {
        let route = &mut self.routes[index];
        let Some(driver) = route.input else { return };
        let drive = match nets.reading(self.on[route.pin].input) {
            _ if !setup.selects(route) => Drive::HighZ,
            _ if setup.blocked >> route.pin & 1 != 0 => Drive::Low,
            Level::High => Drive::High,
            Level::Low => Drive::Low,
            Level::Floating => Drive::HighZ,
            Level::Unknown | Level::Conflict => Drive::Unknown,
        };
        if drive != route.driven {
            route.driven = drive;
            cx.pass_on(driver, drive);
        }
    }

    /// The paths through the port as it is set up, with the net each follows:
    /// the signal of each output route a pin is connected through, and the pin
    /// of each such input route. The signals of the stronger outputs that a pad
    /// which is not in analog mode can have come first, as they decide which
    /// driver passes an output on.
    ///
    /// These only depend on MODER, on AFRL and AFRH, and on the pin that each
    /// GPIO is on.
    fn paths(&self, setup: Setup) -> impl Iterator<Item = (Path, NetId)> {
        let strong = self.strong.iter().filter(move |strong| {
            let pad = strong.pad;
            let used = Setup::field(setup.moder, pad) != ANALOG;
            strong.af.map_or(used, |af| setup.has_function(pad, af))
        });
        let routes = self.routes.iter().enumerate();
        let routes = routes.filter(move |(_, route)| setup.selects(route));
        let routes = routes.flat_map(|(index, route)| {
            // A GPIO without a pin puts its output nowhere.
            let pad = self.pad_gpio.iter().position(|&gpio| gpio == Some(route.pin));
            let output = pad.zip(route.output).map(|(pad, signal)| (Path::Output(pad), signal));
            let input = route.input.map(|_| (Path::Input(index), self.on[route.pin].net));
            output.into_iter().chain(input)
        });
        strong.map(|strong| (Path::Strength, strong.signal())).chain(routes)
    }
}

impl Regs {
    /// The port's inputs, in what the chip's peripherals share.
    fn inputs<'a>(&self, cx: &'a BusCx) -> &'a PortInputs {
        let inputs = cx.shared::<Shared>().inputs.get(&self.letter);
        inputs.expect("the port is in the shared state")
    }

    fn clock_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.gate.is_on(cx) {
            Ok(())
        } else {
            Err(PeripheralFault::Unmodelled { what: "a GPIO port with its clock disabled in RCC" })
        }
    }

    /// The input data register. Pins in analog mode read as 0, and so do the
    /// one that LSCO is on, unless LSCO has it over the port, and those on a
    /// pad that the RTC drives as an output. A floating pin
    /// reads as 0 too, but on hardware it would be noise: if something on the
    /// board is connected to it, that is a finding. A pin nothing is connected
    /// to is usually one the firmware does not look at, although it reads the
    /// whole register. A pin at a level nobody knows, or at a voltage between
    /// VIL and VIH, reads as 0 and is always a finding. So that a pin which the
    /// access may not reach is none, it is left out.
    fn idr(&self, cx: &mut BusCx) -> u32 {
        let time = cx.time();
        let inputs = *self.inputs(cx);
        let PortInputs { pins, reserved, .. } = inputs;
        // RM0444 rev 6 section 5.2.15 on the G0's pin of LSCO: "its input
        // buffer is disabled by hardware". A revision B STM32G071 on a
        // NUCLEO-G071RB reads the clock on PA2 in input mode, so the G0 reads
        // the pin.
        // TODO: measure on a C0, whose RM0490 does not say.
        let over_port = cx.shared::<Shared>().lsco.as_ref().is_some_and(|lsco| lsco.over_port);
        // A revision B STM32G071 on a NUCLEO-G071RB reads 0 for PC13 and PA4
        // while the RTC drives them as RTC_OUT1 and RTC_OUT2, in input mode,
        // whatever the pin's level.
        let hidden = self.guard.as_ref().map_or(0, |guard| guard.hidden(cx));
        let is_on = |pin: &usize| {
            hidden >> pin & 1 == 0
                && Setup::field(self.setup.moder, *pin) != ANALOG
                && (over_port || reserved[*pin] != Some(Taken::Lsco))
                && !inputs.reads_nothing(*pin)
        };
        let mut value = 0;
        for pin in (0..16).filter(is_on) {
            let Pin { net, input } = pins[pin];
            match cx.nets.reading_at(input, time) {
                Level::High => value |= 1 << pin,
                Level::Floating if cx.nets.component_count(net) > 1 => {
                    cx.report(Finding::floating_input(net, time, "a GPIO input data register"));
                }
                Level::Unknown | Level::Conflict => {
                    cx.report(Finding::unknown_input(net, time, "a GPIO input data register"));
                }
                _ => {}
            }
        }
        value
    }

    fn register(&self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let setup = &self.setup;
        Ok(match offset {
            reg::MODER => setup.moder,
            reg::OTYPER => setup.otyper,
            reg::OSPEEDR => self.setup.ospeedr,
            reg::PUPDR => setup.pupdr,
            reg::IDR if self.isolated() & !in_mode(ANALOG, setup.moder) != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "a read of the pins PG2 to PG15 with VDDIO2 isolated (IO2SV in \
                           PWR_SVMCR clear)",
                });
            }
            reg::IDR => self.idr(cx),
            reg::ODR => setup.odr,
            reg::BSRR | reg::LCKR => 0,
            reg::BRR if self.brr => 0,
            reg::HSLVR | reg::SECCFGR if self.is_u5 => 0,
            reg::AFRL => setup.afr[0],
            reg::AFRH => setup.afr[1],
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// Write the bits under `mask` of a register.
    fn register_set(&mut self, offset: u32, value: u32, mask: u32) -> Result<(), PeripheralFault> {
        let setup = &mut self.setup;
        match offset {
            reg::MODER => setup.moder = merge(setup.moder, value, mask),
            reg::OTYPER => setup.otyper = merge(setup.otyper, value, mask & 0xFFFF),
            reg::OSPEEDR => setup.ospeedr = merge(setup.ospeedr, value, mask),
            reg::PUPDR => {
                let pupdr = merge(setup.pupdr, value, mask);
                if (0..16).any(|pin| Setup::field(pupdr, pin) == 3) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the reserved pull setting 0b11 in GPIO PUPDR",
                    });
                }
                setup.pupdr = pupdr;
            }
            reg::IDR => {}
            reg::ODR => setup.odr = merge(setup.odr, value, mask & 0xFFFF),
            reg::BSRR => {
                // Set wins over reset for the same pin.
                let value = value & mask;
                setup.odr = (setup.odr & !(value >> 16)) | (value & 0xFFFF);
            }
            reg::BRR if self.brr => setup.odr &= !(value & mask & 0xFFFF),
            reg::LCKR => {
                return Err(PeripheralFault::Unmodelled {
                    what: "locking the GPIO configuration (LCKR)",
                });
            }
            reg::HSLVR if self.is_u5 && value & mask != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the high-speed low-voltage mode of a pin (GPIO HSLVR)",
                });
            }
            reg::HSLVR | reg::SECCFGR if self.is_u5 => {}
            reg::AFRL => setup.afr[0] = merge(setup.afr[0], value, mask),
            reg::AFRH => setup.afr[1] = merge(setup.afr[1], value, mask),
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

/// Byte, halfword and word accesses all work, on any register. A write
/// only changes the registers: the `async` function sees to the pins.
impl Regs {
    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.clock_check(cx)?;
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        Ok(self.register(offset & !3, cx)? >> shift & size_mask(size))
    }

    fn register_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.clock_check(cx)?;
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        let setup = self.setup;
        self.register_set(offset & !3, value << shift, size_mask(size) << shift)?;
        let over_port = cx.shared::<Shared>().lsco.as_ref().is_some_and(|lsco| lsco.over_port);
        let mut reserved = self.inputs(cx).reserved;
        if over_port {
            reserved = reserved.map(|taken| taken.filter(|&taken| taken != Taken::Lsco));
        }
        if let Some(taken) = self.changes_reserved(setup, &reserved) {
            self.setup = setup;
            return Err(PeripheralFault::Unmodelled { what: taken.gpio() });
        }
        if self.inputs(cx).rtc_needs_input & !in_mode(INPUT, self.setup.moder) != 0 {
            self.setup = setup;
            return Err(PeripheralFault::Unmodelled {
                what: "a mode other than input for the pin of the RTC_ALARM output in open-drain \
                       mode, which the manual rules out",
            });
        }
        if (self.setup.moder, self.setup.afr) != (setup.moder, setup.afr) {
            self.modes_publish(cx);
        }
        #[cfg(feature = "stm32u5")]
        let left = in_mode(ANALOG, setup.moder) & !in_mode(ANALOG, self.setup.moder);
        #[cfg(feature = "stm32u5")]
        if left & self.usb_pins != 0 {
            pads_check(cx);
        }
        Ok(())
    }

    /// The pins whose supply is isolated, one bit each.
    fn isolated(&self) -> u16 {
        let mut switches = self.switches.iter();
        self.off & switches.find(|switch| !switch.is_off_when_high).map_or(0, |switch| switch.pins)
    }

    /// What the pins follow: the registers, or analog mode while PWR has them
    /// off.
    fn connected(&self) -> Setup {
        let off = (0..16).filter(|pin| self.off >> pin & 1 != 0);
        let moder = off.fold(self.setup.moder, |moder, pin| moder | ANALOG << (2 * pin));
        Setup { moder, ..self.setup }
    }

    /// Tell the others which mode the pins are in, and their functions.
    fn modes_publish(&self, cx: &mut BusCx) {
        let inputs = cx.shared_mut::<Shared>().inputs.get_mut(&self.letter);
        let inputs = inputs.expect("the port is in the shared state");
        let Setup { moder, afr, .. } = self.connected();
        (inputs.analog, inputs.input_mode) = (in_mode(ANALOG, moder), in_mode(INPUT, moder));
        (inputs.alternate, inputs.afr) = (in_mode(ALTERNATE, moder), afr);
    }

    /// What takes the first pin of `reserved` that the registers set up
    /// otherwise than `setup` did, if they do.
    ///
    /// RM0490 rev 6 section 6.1.2: as the reset pin, "The GPIO functionality
    /// (PF2) is not available." Section 8.3.13: while the LSE runs, "the
    /// oscillator takes control of its associated pins and the GPIO
    /// configuration of these pins has no effect".
    fn changes_reserved(&self, setup: Setup, reserved: &[Option<Taken>; 16]) -> Option<Taken> {
        let new = &self.setup;
        let af = |afr: [u32; 2], pin: usize| afr[pin / 8] >> (4 * (pin % 8)) & 0xF;
        let changed = |pin: usize| {
            let two = |a, b| Setup::field(a, pin) != Setup::field(b, pin);
            let one = |a: u32, b: u32| (a ^ b) >> pin & 1 != 0;
            two(new.moder, setup.moder)
                || two(new.pupdr, setup.pupdr)
                || two(new.ospeedr, setup.ospeedr)
                || one(new.otyper, setup.otyper)
                || one(new.odr, setup.odr)
                || af(new.afr, pin) != af(setup.afr, pin)
        };
        (0..16).find_map(|pin| reserved[pin].filter(|_| changed(pin)))
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.register_read(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.register_write(addr, size, value, cx)
    }
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        self.modes_publish(cx);
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests {
    use std::collections::HashMap;

    use microsim_arm::Config;
    use microsim_arm::mcu::Builder;
    use microsim_core::ComponentId;
    use microsim_core::peripheral::{MemoryMapped, Waits};
    use microsim_core::sim::{Clock, Effect, Sim, Time};

    use super::*;
    use crate::stm32c031::device;
    use crate::{Family, GateDescription, Shared};

    const BASE: u32 = 0x5000_0000;

    /// Four made-up routes on port B, all on AF5, and one on port A.
    fn routes() -> Vec<Route> {
        let route = |pin: &str, signal: &str, direction| Route {
            pin: pin.into(),
            af: 5,
            signal: signal.into(),
            direction,
        };
        vec![
            route("PB1", "TEST_OUT", Direction::Out),
            route("PB2", "TEST_IN", Direction::In),
            route("PB3", "TEST_BUS", Direction::Both),
            route("PB4", "TEST_UNMODELLED", Direction::Unmodelled),
            route("PA1", "OTHER_PORT", Direction::Out),
        ]
    }

    struct Bench {
        sim: Sim,
        /// The test bench, which drives the pins from outside.
        bench: ComponentId,
        port: Port,
        nets: [NetId; 16],
        drivers: [DriverId; 16],
        /// How many of [`routes`] the port took.
        routes: usize,
        /// What the port last asked each of its drivers to do.
        driven: HashMap<DriverId, Drive>,
        clock: Clock,
        shared: Shared,
        gate: Gate,
        cycle: u64,
        /// What the port waits for.
        waits: Waits,
    }

    fn bench(letter: char) -> Bench {
        let name = if letter == 'A' { "GPIOA" } else { "GPIOB" };
        // The C031's port, moved to BASE so that the tests address either
        // alike.
        let mut description = device().peripheral(name).unwrap().clone();
        description.base = BASE;
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
        let gates =
            [GateDescription { register: 0x34, bit: 0, peripheral: name.into(), reset: true }];
        let mut chip = sim.component_build("U1", None).on(rails);
        let mut cx = Context::new(
            &mut chip,
            &mut builder,
            Family::C0,
            &gates,
            (crate::hsi::TEST, crate::lsi::TEST),
        );
        let gate = cx.gate(name);
        let (regs, pins) = parts(&description, &routes(), device(), &[], &mut cx);
        let shared = cx.shared;
        let driven = pins.drivers.into_iter().zip(pins.driven).collect();
        let bench = sim.component_add("bench", None);
        sim.rails_set(bench, rails);
        Bench {
            sim,
            bench,
            nets: pins.pads.map(|pad| pad.net),
            drivers: pins.drivers,
            routes: pins.routes.len(),
            driven,
            port: port(regs, pins),
            clock: Clock::new(1_000_000),
            shared,
            gate,
            cycle: 1,
            waits: Waits::default(),
        }
    }

    impl Bench {
        /// Write a register and poll the port in the same cycle, as the
        /// chip does after every access.
        fn write(&mut self, offset: u32, size: Size, value: u32) -> Result<(), PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            let result = self.port.write(BASE + offset, size, value, &mut cx);
            self.waits.poll(&mut self.port, &mut cx);
            self.apply(effects);
            self.cycle += 1;
            result
        }

        fn read(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.port.read(BASE + offset, size, &mut cx)
        }

        /// Make the changes the port asked for, as the simulation would.
        fn apply(&mut self, effects: Vec<Effect>) {
            let drives = effects.into_iter().map(|effect| match effect {
                Effect::Drive { driver, drive, time } => (driver, drive, time),
                Effect::Finding(finding) => panic!("the port reported {finding:?}"),
                Effect::MoveCrossing { .. }
                | Effect::AimCrossing { .. }
                | Effect::EnableInput { .. }
                | Effect::SwitchInput { .. }
                | Effect::Air { .. } => {
                    unreachable!(
                        "a port has no comparator, no gated or switched input and no radio"
                    )
                }
            });
            let drives: Vec<_> = drives.collect();
            self.driven.extend(drives.iter().map(|&(driver, drive, _)| (driver, drive)));
            self.sim.nets_mut().drive_together(drives);
        }

        /// What the port last asked the driver of pin `pin` to do.
        fn driven(&self, pin: usize) -> Drive {
            self.driven[&self.drivers[pin]]
        }

        fn word(&mut self, offset: u32) -> u32 {
            self.read(offset, Size::Word).unwrap()
        }

        /// Poll the port, as the chip does when a watched net changes.
        fn poll(&mut self) {
            let mut effects = vec![];
            let mut cx = BusCx::new(self.cycle, self.sim.nets(), &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.waits.poll(&mut self.port, &mut cx);
            self.apply(effects);
            self.cycle += 1;
        }

        fn net(&self, name: &str) -> NetId {
            self.sim.nets().find(name).unwrap()
        }

        /// Put pin `pin` in alternate-function mode with function `af`.
        fn alternate(&mut self, pin: u32, af: u32) {
            let afr = if pin < 8 { reg::AFRL } else { reg::AFRH };
            let shift = 4 * (pin % 8);
            let value = self.word(afr);
            self.write(afr, Size::Word, (value & !(0xF << shift)) | af << shift).unwrap();
            let moder = self.word(reg::MODER);
            self.write(reg::MODER, Size::Word, (moder & !(3 << (2 * pin))) | 2 << (2 * pin))
                .unwrap();
        }

        fn level(&self, pin: usize) -> Level {
            self.sim.nets().level(self.nets[pin])
        }

        fn output(&mut self, pin: u32) {
            let moder = self.word(reg::MODER);
            self.write(reg::MODER, Size::Word, (moder & !(3 << (2 * pin))) | 1 << (2 * pin))
                .unwrap();
        }
    }

    /// RM0490 rev 6 section 9.1.1: I2C1_FMP "enables I2C Fm+ driving capability
    /// on I/O ports configured as I2C1 through GPIOx_AFR registers". PB6 is
    /// I2C1's SCL as its function 6: DS13867 rev 4 table 15. It is pulled up,
    /// as no I2C drives it here.
    #[test]
    fn an_i2c_in_fast_mode_plus_has_its_pins_drive_with_their_stronger_output() {
        let mut b = bench('B');
        let signal = b.net("SYSCFG_I2C1_FMP");
        let syscfg = b.sim.build(b.bench).driver_add(signal, Electrical::PLACEHOLDER);
        b.write(reg::PUPDR, Size::Word, 1 << 12).unwrap();
        let stronger = |b: &Bench| {
            let pulls = b.driven.iter().filter(|&(_, &drive)| drive == Drive::PullUp);
            let pulls: Vec<_> = pulls.map(|(&driver, _)| driver).collect();
            assert_eq!(pulls.len(), 1, "one of the drivers drives");
            pulls != [b.drivers[6]]
        };
        for (af, high, expected) in [(6, false, false), (6, true, true), (5, true, false)] {
            b.alternate(6, af);
            b.sim.drive(syscfg, if high { Drive::High } else { Drive::Low });
            b.poll();
            assert_eq!(stronger(&b), expected, "AF{af}, {high}");
        }
    }

    /// Port A and the other ports start with their own reset values.
    ///
    /// RM0490 rev 6 sections 8.5.1, 8.5.3 and 8.5.4: MODER resets to 0xEBFF
    /// FFFF on port A and 0xFFFF FFFF on the others, OSPEEDR to 0x0C00 0000 and
    /// PUPDR to 0x2400 0000 on port A and 0 on the others.
    #[test]
    fn ports_start_with_their_reset_values() {
        let mut a = bench('A');
        assert_eq!(
            (a.word(reg::MODER), a.word(reg::OSPEEDR), a.word(reg::PUPDR)),
            (0xEBFF_FFFF, 0x0C00_0000, 0x2400_0000)
        );
        // PA13 pulled up, PA14 pulled down; everything else undriven.
        assert_eq!(
            (a.level(13), a.level(14), a.level(0)),
            (Level::High, Level::Low, Level::Floating)
        );
        let mut b = bench('B');
        assert_eq!((b.word(reg::MODER), b.word(reg::PUPDR)), (0xFFFF_FFFF, 0));
    }

    /// BSRR sets ODR bits with its low half and resets them with its high half,
    /// and set wins when a pin has both. BRR resets.
    ///
    /// RM0490 rev 6 section 8.3.5: "If there is an attempt to both set and
    /// reset a bit in GPIOx_BSRR, the set action takes priority." Section
    /// 8.5.11 has BRR.
    #[test]
    fn bsrr_and_brr_change_single_outputs() {
        let mut b = bench('B');
        b.output(3);
        b.write(reg::BSRR, Size::Word, 1 << 3).unwrap();
        assert_eq!((b.word(reg::ODR), b.level(3)), (1 << 3, Level::High));
        b.write(reg::BSRR, Size::Word, 1 << 19).unwrap();
        assert_eq!((b.word(reg::ODR), b.level(3)), (0, Level::Low));
        b.write(reg::BSRR, Size::Word, 1 << 19 | 1 << 3).unwrap();
        assert_eq!(b.word(reg::ODR), 1 << 3, "set wins");
        b.write(reg::BRR, Size::Word, 1 << 3).unwrap();
        assert_eq!(b.word(reg::ODR), 0);
        assert_eq!(b.word(reg::BSRR), 0, "BSRR reads as zero");
    }

    /// A byte write changes only its byte, and a halfword write to the upper
    /// half of BSRR only resets.
    ///
    /// RM0490 rev 6 section 8.5: "The peripheral registers can be written in
    /// word, half word or byte mode."
    #[test]
    fn byte_and_halfword_accesses_touch_only_their_bytes() {
        let mut b = bench('B');
        b.write(reg::ODR, Size::Word, 0x00FF).unwrap();
        b.write(reg::ODR + 1, Size::Byte, 0xA5).unwrap();
        assert_eq!(b.word(reg::ODR), 0xA5FF);
        assert_eq!(b.read(reg::ODR + 1, Size::Byte), Ok(0xA5));
        assert_eq!(b.read(reg::MODER + 2, Size::Half), Ok(0xFFFF));
        b.write(reg::BSRR + 2, Size::Half, 0x0001).unwrap();
        assert_eq!(b.word(reg::ODR), 0xA5FE);
    }

    /// Open-drain outputs drive low or let go, leaving the pull.
    ///
    /// RM0490 rev 6 section 8.3.10: in open drain mode a 1 "leaves the port in
    /// Hi-Z (the P-MOS is never activated)", and the pulls follow PUPDR.
    #[test]
    fn open_drain_outputs_only_pull_low() {
        let mut b = bench('B');
        b.output(2);
        b.write(reg::OTYPER, Size::Word, 1 << 2).unwrap();
        b.write(reg::PUPDR, Size::Word, 1 << 4).unwrap(); // pull-up
        assert_eq!(b.level(2), Level::Low);
        b.write(reg::BSRR, Size::Word, 1 << 2).unwrap();
        assert_eq!(b.level(2), Level::High, "released, pulled up");
        b.write(reg::PUPDR, Size::Word, 0).unwrap();
        assert_eq!(b.level(2), Level::Floating);
    }

    /// IDR reads the pins in every mode but analog, where it reads 0.
    ///
    /// RM0490 rev 6 sections 8.3.9 to 8.3.11: a read of the input data register
    /// gets the I/O state. Section 8.3.12: in analog mode "Read access to the
    /// input data register gets the value “0”".
    #[test]
    fn idr_reads_the_pins_except_in_analog_mode() {
        let mut b = bench('B');
        let outside = b.sim.build(b.bench).driver_add(b.nets[7], Electrical::PLACEHOLDER);
        b.sim.nets_mut().drive(outside, Drive::High, Time::ZERO);
        assert_eq!(b.word(reg::IDR), 0, "analog after reset");
        let moder = b.word(reg::MODER);
        b.write(reg::MODER, Size::Word, moder & !(3 << 14)).unwrap();
        assert_eq!(b.word(reg::IDR), 1 << 7);
        b.output(1);
        b.write(reg::BSRR, Size::Word, 1 << 1).unwrap();
        assert_eq!(b.word(reg::IDR), 1 << 7 | 1 << 1, "an output reads back");
    }

    /// A floating input that something on the board is connected to reads
    /// as noise on hardware: a finding. Floating pins with nothing
    /// connected are not, since reading IDR reads every pin. An input
    /// driven to a level nobody knows is always a finding.
    #[test]
    fn reading_a_connected_floating_input_is_a_finding() {
        let mut b = bench('B');
        b.sim.build(b.bench).driver_add(b.nets[3], Electrical::PLACEHOLDER); // a button, released
        let moder = b.word(reg::MODER);
        b.write(reg::MODER, Size::Word, moder & !(3 << 6) & !(3 << 8)).unwrap(); // PB3, PB4 in
        let read_idr = |b: &mut Bench| {
            let mut effects = vec![];
            let mut cx = BusCx::new(b.cycle, b.sim.nets(), &b.clock, &mut effects)
                .with_shared(&mut b.shared);
            b.port.read(BASE + reg::IDR, Size::Word, &mut cx).unwrap();
            effects
        };
        let time = b.clock.time_of_edge(b.cycle);
        let finding = Finding::floating_input(b.nets[3], time, "a GPIO input data register");
        assert_eq!(read_idr(&mut b), [Effect::Finding(finding)], "PB4 floats unconnected");
        b.write(reg::PUPDR, Size::Word, 1 << 6).unwrap(); // pull PB3 up
        assert_eq!(read_idr(&mut b), []);

        // Driven by something whose level nobody knows, such as a shift
        // register's output before it is loaded, PB3 reads as 0: a finding
        // whatever the pull.
        let register = b.sim.build(b.bench).driver_add(b.nets[3], Electrical::PLACEHOLDER);
        let time = b.clock.time_of_edge(b.cycle);
        b.sim.nets_mut().drive(register, Drive::Unknown, time);
        let finding = Finding::unknown_input(b.nets[3], time, "a GPIO input data register");
        assert_eq!(read_idr(&mut b), [Effect::Finding(finding)]);
    }

    /// An output signal drives its pin in alternate-function mode, push-pull or
    /// open-drain, and the pull takes over while it is undriven or another
    /// function is selected. A signal at a level nobody knows drives the pin
    /// to one.
    ///
    /// RM0490 rev 6 section 8.3.11: the output buffer "is driven by the signals
    /// coming from the peripheral", and the pulls follow PUPDR.
    #[test]
    fn an_alternate_function_output_drives_its_pin() {
        let mut b = bench('B');
        let signal = b.net("TEST_OUT");
        let peripheral = b.sim.build(b.bench).driver_add(signal, Electrical::PLACEHOLDER);
        let set = |b: &mut Bench, drive: Drive| {
            let time = b.clock.time_of_edge(b.cycle);
            b.sim.nets_mut().drive(peripheral, drive, time);
            b.poll();
        };
        b.write(reg::PUPDR, Size::Word, 1 << 2).unwrap(); // PB1 pulled up
        b.alternate(1, 5);
        set(&mut b, Drive::Low);
        assert_eq!(b.level(1), Level::Low);
        set(&mut b, Drive::High);
        assert_eq!(b.level(1), Level::High);
        set(&mut b, Drive::HighZ);
        assert_eq!(b.driven(1), Drive::PullUp, "released: the pull");
        set(&mut b, Drive::Unknown);
        assert_eq!(b.driven(1), Drive::Unknown);
        set(&mut b, Drive::High);
        b.write(reg::OTYPER, Size::Word, 1 << 1).unwrap();
        assert_eq!(b.driven(1), Drive::PullUp, "open-drain high: the pull");
        set(&mut b, Drive::Low);
        assert_eq!(b.driven(1), Drive::Low);
        b.alternate(1, 4);
        assert_eq!(b.driven(1), Drive::PullUp, "another function: only the pull");
    }

    /// A function that drives the pin but has no model, such as IR_OUT, drives
    /// it to a level nobody knows while it is selected, and leaves the pull
    /// otherwise.
    ///
    /// RM0490 rev 6 section 8.3.2: the multiplexer selects "one of up to 16
    /// alternate functions at a time".
    #[test]
    fn a_function_without_a_model_drives_its_pin_to_an_unknown_level() {
        let mut b = bench('B');
        b.write(reg::PUPDR, Size::Word, 2 << 8).unwrap(); // PB4 pulled down
        b.alternate(4, 5);
        assert_eq!(b.driven(4), Drive::Unknown);
        assert_eq!(b.level(4), Level::Unknown);
        b.alternate(4, 6);
        assert_eq!(b.driven(4), Drive::PullDown, "another function: only the pull");
    }

    /// An input signal follows its pin while the pin is in alternate-function
    /// mode with that function, and is undriven otherwise.
    ///
    /// RM0490 rev 6 section 8.3.2: the multiplexer selects "one of up to 16
    /// alternate functions at a time".
    #[test]
    fn an_alternate_function_input_follows_its_pin() {
        let mut b = bench('B');
        let signal = b.net("TEST_IN");
        let outside = b.sim.build(b.bench).driver_add(b.nets[2], Electrical::PLACEHOLDER);
        let set = |b: &mut Bench, drive: Drive| {
            let time = b.clock.time_of_edge(b.cycle);
            b.sim.nets_mut().drive(outside, drive, time);
            b.poll();
        };
        set(&mut b, Drive::Low);
        assert_eq!(b.sim.nets().level(signal), Level::Floating, "analog: not connected");
        b.alternate(2, 5);
        assert_eq!(b.sim.nets().level(signal), Level::Low);
        set(&mut b, Drive::High);
        assert_eq!(b.sim.nets().level(signal), Level::High);
        b.output(2);
        assert_eq!(b.sim.nets().level(signal), Level::Floating, "output mode: not connected");
    }

    /// Signals that change before the same poll each reach their own pin or
    /// input, and again the next time, before and after a write.
    ///
    /// RM0490 rev 6 section 8.3.2: each pin has a multiplexer of its own.
    #[test]
    fn signals_that_change_together_all_pass_through_the_port() {
        let mut b = bench('B');
        let (out, bus) = (b.net("TEST_OUT"), b.net("TEST_BUS"));
        let nets = [out, bus, b.nets[2]];
        let drivers = nets.map(|net| b.sim.build(b.bench).driver_add(net, Electrical::PLACEHOLDER));
        let input = b.net("TEST_IN");
        for pin in [1, 2, 3] {
            b.alternate(pin, 5);
        }
        for (drive, level) in [
            (Drive::High, Level::High),
            (Drive::Low, Level::Low),
            (Drive::High, Level::High),
            (Drive::Low, Level::Low),
        ] {
            let time = b.clock.time_of_edge(b.cycle);
            for driver in drivers {
                b.sim.nets_mut().drive(driver, drive, time);
            }
            b.poll();
            assert_eq!([b.level(1), b.level(3), b.sim.nets().level(input)], [level; 3]);
            if level == Level::Low {
                b.write(reg::ODR, Size::Word, 1).unwrap();
            }
        }
    }

    /// An input signal has the level that the pin's voltage reads as, and one
    /// nobody knows between VIL and VIH, 0.99 V and 2.31 V at 3.3 V.
    ///
    /// DS13867 rev 4 table 50.
    #[test]
    fn an_alternate_function_input_reads_the_voltage_of_its_pin() {
        let mut b = bench('B');
        let signal = b.net("TEST_IN");
        b.write(reg::PUPDR, Size::Word, 2 << 4).unwrap(); // PB2 pulled down
        b.alternate(2, 5);
        let gnd = b.sim.rails(b.bench).unwrap().gnd;
        let source = b.sim.source_add(b.nets[2], gnd, 0.0);
        for (volts, level) in [(0.98, Level::Low), (1.65, Level::Unknown), (2.32, Level::High)] {
            let time = b.clock.time_of_edge(b.cycle);
            b.sim.nets_mut().source_set(source, volts, time);
            b.poll();
            assert_eq!(b.sim.nets().level(signal), level, "{volts} V");
        }
    }

    /// A signal that goes both ways drives its pin open-drain, and its input
    /// signal follows the pin, whoever drives it.
    ///
    /// RM0490 rev 6 section 8.3.11 and figure 19: in alternate-function mode
    /// the output buffer "is driven by the signals coming from the
    /// peripheral", and the Schmitt trigger input, which feeds the alternate
    /// function input, "is activated".
    #[test]
    fn a_signal_that_goes_both_ways_drives_the_pin_and_follows_it() {
        let mut b = bench('B');
        let (signal, input) = (b.net("TEST_BUS"), b.net("TEST_BUS_IN"));
        let peripheral = b.sim.build(b.bench).driver_add(signal, Electrical::PLACEHOLDER);
        let outside = b.sim.build(b.bench).driver_add(b.nets[3], Electrical::PLACEHOLDER);
        // Drive at this cycle, and poll the port again as the pin's change
        // wakes it.
        let set = |b: &mut Bench, driver: DriverId, drive: Drive| {
            let time = b.clock.time_of_edge(b.cycle);
            b.sim.nets_mut().drive(driver, drive, time);
            b.poll();
            b.poll();
        };
        let input_level = |b: &Bench| b.sim.nets().level(input);
        b.write(reg::OTYPER, Size::Word, 1 << 3).unwrap();
        b.write(reg::PUPDR, Size::Word, 1 << 6).unwrap(); // PB3 pulled up
        b.alternate(3, 5);
        b.poll();
        assert_eq!(input_level(&b), Level::High, "the pull");
        set(&mut b, peripheral, Drive::Low);
        assert_eq!(b.driven(3), Drive::Low);
        assert_eq!(input_level(&b), Level::Low, "its own low, read back");
        set(&mut b, peripheral, Drive::High);
        assert_eq!(b.driven(3), Drive::PullUp, "open-drain: released");
        assert_eq!(input_level(&b), Level::High);
        set(&mut b, outside, Drive::Low);
        assert_eq!(input_level(&b), Level::Low, "another device's low");
        b.output(3);
        assert_eq!(input_level(&b), Level::Floating, "output mode: not connected");
    }

    /// The port asks to watch a net only while a pin is connected through
    /// a route: the signal of an output route, the pin of an input route.
    #[test]
    fn a_port_watches_only_the_nets_of_the_routes_its_pins_are_connected_through() {
        let mut b = bench('B');
        let requests = |b: &mut Bench| {
            b.poll();
            [b.waits.waves(), b.waits.nets()].concat()
        };
        assert_eq!(requests(&mut b), [], "no pin is in alternate-function mode");
        b.alternate(1, 5);
        assert_eq!(requests(&mut b), [b.net("TEST_OUT")]);
        b.alternate(2, 5);
        assert_eq!(requests(&mut b), [b.net("TEST_OUT"), b.net("PB2")]);
        b.alternate(1, 4);
        assert_eq!(requests(&mut b), [b.net("PB2")], "AF4 of PB1 is not a route");
        b.output(2);
        assert_eq!(requests(&mut b), []);
    }

    /// A read changes nothing, so the poll after it leaves the pins alone
    /// even when a register says otherwise. Only a write has the port look
    /// again.
    #[test]
    fn the_pins_are_looked_at_again_only_after_a_write() {
        let mut b = bench('B');
        b.output(3);
        let before = b.sim.nets().changes(b.nets[3]);
        b.read(reg::ODR, Size::Word).unwrap();
        b.poll();
        assert_eq!(b.sim.nets().changes(b.nets[3]), before);
        b.write(reg::BSRR, Size::Word, 1 << 3).unwrap();
        assert_eq!(b.level(3), Level::High);
    }

    /// The chip polls a port after every access to its registers, so a
    /// write leaves the pins to that poll, which drives each changed pin
    /// once.
    #[test]
    fn a_write_changes_the_pins_in_the_poll_that_follows_it() {
        let mut b = bench('B');
        b.output(3);
        let mut effects = vec![];
        let mut cx =
            BusCx::new(b.cycle, b.sim.nets(), &b.clock, &mut effects).with_shared(&mut b.shared);
        b.port.write(BASE + reg::BSRR, Size::Word, 1 << 3, &mut cx).unwrap();
        b.waits.poll(&mut b.port, &mut cx);
        let time = b.clock.time_of_edge(b.cycle);
        let driver = b.drivers[3];
        assert_eq!(effects, [Effect::Drive { driver, drive: Drive::High, time }]);
    }

    #[test]
    fn a_port_only_takes_its_own_routes() {
        let b = bench('B');
        assert_eq!(b.routes, 4);
    }

    /// A port whose clock is off in RCC refuses accesses.
    ///
    /// RM0490 rev 6 section 6.4.12 gates each port's clock. What a port does
    /// without it is not documented, so the model refuses.
    #[test]
    fn a_port_without_its_clock_refuses_accesses() {
        let mut b = bench('B');
        b.shared.gates.set(b.gate, false);
        let refused = |what| Err(PeripheralFault::Unmodelled { what });
        let refusal = refused("a GPIO port with its clock disabled in RCC");
        assert_eq!(b.read(reg::IDR, Size::Word), refusal);
        assert_eq!(b.write(reg::ODR, Size::Word, 1), refusal.map(|_| ()));
    }

    #[test]
    fn unmodelled_settings_are_refused() {
        let mut b = bench('B');
        let refused = |what| Err(PeripheralFault::Unmodelled { what });
        let refusal = refused("the reserved pull setting 0b11 in GPIO PUPDR");
        assert_eq!(b.write(reg::PUPDR, Size::Word, 3), refusal);
        let refusal = refused("locking the GPIO configuration (LCKR)");
        assert_eq!(b.write(reg::LCKR, Size::Word, 1 << 16), refusal);
        // Past the last register.
        let no_model = PeripheralFault::NoModel { register: None, offset: 0x2C };
        assert_eq!(b.read(0x2C, Size::Word), Err(no_model));
    }
}
