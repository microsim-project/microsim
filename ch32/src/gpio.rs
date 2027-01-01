//! The GPIO ports: reference manual V1.9 sections 7.2 and 7.3.1.
//!
//! GPIOx_CFGLR has four bits for each pin, MODE and CNF: an input, analog,
//! floating or with the pull that GPIOx_OUTDR selects, or an output, push-pull
//! or open-drain, of GPIOx_OUTDR or of a peripheral. An output has no pull
//! (section 7.2.7). The three speeds of an output act alike.
//!
//! A peripheral's signal is on the pin that AFIO_PCFR1 selects (sections 7.2.11
//! and 7.3.2.1). An output of it drives the pin with a "multiplexed function",
//! push-pull or open-drain. The manual does not say what the pin does if no
//! peripheral drives it, or more than one, so it is at an unknown level then,
//! or released if it is open-drain and nothing drives it. SPI1 is the
//! exception: the pin floats when it lets go of its signal, as of MOSI with
//! RXONLY (section 14.2.4) and of MISO after NSS rises, for which datasheet
//! V1.8 table 3-22 has the "data output disable time". An input follows the pin
//! in every mode but analog, as the "input driver" is on in all of figures 7-2
//! to 7-4. In analog mode what it sees is unknown.
//!
//! AFIO does not map the clock output MCO, which RCC drives on PC4 while
//! RCC_CFGR0 selects a clock.
// TODO: measure on hardware what a pin does without a peripheral that drives it,
// and with two of them.
//!
//! AFIO may give a pad to the debug interface or to the HSE (see
//! [`crate::afio`]), and the option bytes may make PD7 the reset pin. The port
//! does not drive such a pad. It keeps the mode of an input that it is given,
//! as firmware often sets up a whole port at once: ch32fun's examples dma_gpio
//! and uart_tx_dma do so with PD7 and with PD1, the debug interface's SWIO. An
//! output is a fault, but for PD1, of which dma_gpio makes one. The manual does
//! not say whether it reaches the pad, so that is at an unknown level.
// TODO: measure on hardware whether PD1 as an output drives the pad while SWCFG
// gives it to the debug interface.
//!
//! Not modelled, and a fault: locking the configuration (GPIOx_LCKR), the
//! reserved input mode, reserved bits, and accesses other than words, as the
//! registers "must be operated as words" (section 7.3.1). GPIOx_INDR and
//! GPIOx_OUTDR take a byte and a half-word all the same, which have all of
//! their eight bits: ch32fun's example dma_gpio has the DMA write bytes to
//! GPIOx_OUTDR.
//!
//! Every port has eight pins here. Those without a pad are on nets inside the
//! chip.

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets, Wave};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::Gate;
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Pin,
    PortInputs, Shared, Taken, input_signal, mco,
};

use crate::afio;
use crate::rcc::word_check;

const CFGLR: u32 = 0x00;
const INDR: u32 = 0x08;
const OUTDR: u32 = 0x0C;
const BSHR: u32 = 0x10;
const BCR: u32 = 0x14;
const LCKR: u32 = 0x18;

/// The pins of a port.
const PINS: usize = 8;

/// Every pin a floating input.
const CFGLR_RESET: u32 = 0x4444_4444;

/// The registers the model implements.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGLR", offset: CFGLR, reset: Some(CFGLR_RESET) },
    ModelledRegister { name: "INDR", offset: INDR, reset: None },
    ModelledRegister { name: "OUTDR", offset: OUTDR, reset: Some(0) },
    ModelledRegister { name: "BSHR", offset: BSHR, reset: Some(0) },
    ModelledRegister { name: "BCR", offset: BCR, reset: Some(0) },
    ModelledRegister { name: "LCKR", offset: LCKR, reset: Some(0) },
];

/// What a pin's MODE and CNF make of it: section 7.3.1.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Analog,
    Floating,
    Pulled,
    /// CNF 11 in input mode.
    Reserved,
    PushPull,
    OpenDrain,
    /// An output of a peripheral, push-pull or open-drain.
    MultiplexedPushPull,
    MultiplexedOpenDrain,
}

/// The mode of pin `pin`.
fn mode(cfglr: u32, pin: usize) -> Mode {
    let field = field(cfglr, pin);
    match (field & 0b11, field >> 2) {
        (0, 0b00) => Mode::Analog,
        (0, 0b01) => Mode::Floating,
        (0, 0b10) => Mode::Pulled,
        (0, _) => Mode::Reserved,
        (_, 0b00) => Mode::PushPull,
        (_, 0b01) => Mode::OpenDrain,
        (_, 0b10) => Mode::MultiplexedPushPull,
        _ => Mode::MultiplexedOpenDrain,
    }
}

/// CNF and MODE of pin `pin`.
fn field(cfglr: u32, pin: usize) -> u32 {
    cfglr >> (4 * pin) & 0xF
}

/// The pins that `cfglr` has in one of `modes`, one bit each.
fn in_mode(cfglr: u32, modes: &[Mode]) -> u16 {
    let pins = (0..PINS).filter(|&pin| modes.contains(&mode(cfglr, pin)));
    pins.fold(0, |bits, pin| bits | 1 << pin)
}

/// A port's registers.
#[derive(Clone)]
struct Regs {
    base: u32,
    names: Names,
    /// The port's letter, such as `'A'`.
    letter: char,
    gate: Gate,
    cfglr: u32,
    outdr: u32,
    /// The pins that were the reset pin when GPIOx_CFGLR was last written, one
    /// bit each. The option bytes only change with a reset.
    nrst: u16,
}

/// A peripheral's signal that one of the port's pins can carry.
#[derive(Clone)]
struct PinRoute {
    pin: usize,
    /// The nets of the peripheral's field of AFIO_PCFR1, the low bit first, and
    /// the value that selects this pin.
    field: Vec<NetId>,
    value: u32,
    /// The net that is high while the peripheral has a clock inside the chip in
    /// place of the pin, and that clock's.
    clock: Option<(NetId, NetId)>,
    /// The signal that drives the pin, for an output.
    output: Option<NetId>,
    /// The peripheral lets the pin go when it does not drive that signal.
    releases: bool,
    /// For an input, the port's driver on the signal that follows the pin.
    input: Option<DriverId>,
    /// What that driver was last asked to do.
    driven: Drive,
}

/// Where AFIO_PCFR1 has the signal of a [`PinRoute`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mapping {
    /// Not on this pin.
    Elsewhere,
    Pin,
    /// On no pin. The port gives the peripheral the clock on this net.
    Clock(NetId),
}

impl PinRoute {
    fn mapping(&self, nets: &Nets) -> Mapping {
        let is_high = |net| nets.level(net) == Level::High;
        let bits = self.field.iter().enumerate();
        let value = bits.fold(0, |value, (bit, &net)| value | u32::from(is_high(net)) << bit);
        match self.clock {
            _ if value != self.value => Mapping::Elsewhere,
            Some((selected, clock)) if is_high(selected) => Mapping::Clock(clock),
            _ => Mapping::Pin,
        }
    }
}

/// A port's side of its pins.
#[derive(Clone)]
struct Pads {
    /// The pins' nets and inputs.
    pins: [Pin; PINS],
    drivers: [DriverId; PINS],
    /// What each driver was last asked to do.
    driven: [Drive; PINS],
    /// The nets that are high while something else has some of the pads, and
    /// those pads, one bit each.
    taken: Vec<(NetId, u16)>,
    /// The pad that the debug interface can have, as a bit.
    debug: u16,
    routes: Vec<PinRoute>,
}

/// Add a port, with a net per pin named like `PA1`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let letter = description.name.chars().last().expect("a port name ends in its letter");
    let pins: [Pin; 16] = std::array::from_fn(|pin| {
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
    let routes = pin_routes(chip, letter, cx);
    let drivers = std::array::from_fn(|pin| {
        cx.sim.driver_add(pins[pin].net, cx.pad_drivers.of(&format!("P{letter}{pin}")))
    });
    let mut reserved = [None; 16];
    let mut taken = Vec::new();
    let mut debug = 0;
    for (signal, by, port, pads) in afio::TAKEN {
        if port == letter {
            let bits = pads.iter().fold(0, |bits, pad| bits | 1 << pad);
            taken.push((cx.signal(signal), bits));
            // The debug interface has its pad after a reset.
            if by == Taken::Debug {
                debug = bits;
                pads.iter().for_each(|&pad| reserved[pad] = Some(by));
            }
        }
    }
    let inputs = PortInputs {
        pins,
        pads: pins,
        loose: [None; 16],
        analog: 0,
        reserved,
        tamper: 0,
        timestamp: 0,
        rtc_output: 0,
        rtc_needs_input: 0,
        input_mode: in_mode(CFGLR_RESET, &[Mode::Floating]),
        alternate: 0,
        afr: [0; 2],
    };
    cx.shared.inputs.insert(letter, inputs);
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        letter,
        gate: cx.gate(&description.name),
        cfglr: CFGLR_RESET,
        outdr: 0,
        nrst: 0,
    };
    let own = std::array::from_fn(|pin| pins[pin]);
    let pads = Pads { pins: own, drivers, driven: [Drive::HighZ; PINS], taken, debug, routes };
    let last = description.base + description.size - 1;
    // The paths through the port have no clock.
    let port = Async::new(regs, move |cx| behaviour(cx, pads.clone())).between_edges();
    cx.builder.peripheral(&description.name, description.base, last, port);
}

/// The routes of the port with letter `letter`, with their signals' nets and
/// the port's drivers on the input signals.
fn pin_routes(chip: &Description, letter: char, cx: &mut Context) -> Vec<PinRoute> {
    let mut found = Vec::new();
    let of_port = |pad: &str| pad.strip_prefix(&format!("P{letter}"))?.parse().ok();
    // AFIO does not map MCO, so it is on its pin whenever RCC drives it.
    if let Some(pin) = chip.pad_of("MCO").and_then(of_port) {
        found.push(PinRoute {
            pin,
            field: Vec::new(),
            value: 0,
            clock: None,
            output: Some(cx.signal(mco::MCO)),
            releases: false,
            input: None,
            driven: Drive::HighZ,
        });
    }
    for route in &chip.routes {
        let Some(pin) = of_port(&route.pin) else { continue };
        let peripheral = route.signal.split('_').next().expect("a signal names its peripheral");
        let is_of = |name| name == peripheral || name == route.signal;
        let bits = afio::REMAPS.iter().find(|(name, _)| is_of(*name));
        let (_, bits) = bits.expect("AFIO_PCFR1 maps each signal with a route");
        let both = route.direction == Direction::Both;
        let input = match route.direction {
            Direction::In => Some(route.signal.clone()),
            _ => both.then(|| input_signal(&route.signal)),
        };
        let input = input.map(|signal| cx.signal(&signal));
        found.push(PinRoute {
            pin,
            field: bits.iter().map(|&bit| cx.signal(&afio::remap_signal(bit))).collect(),
            value: route.af.into(),
            clock: (route.signal == "TIM1_CH1")
                .then(|| (cx.signal(&afio::remap_signal(afio::TIM1_IREMAP)), cx.signal(mco::LSI))),
            releases: peripheral.starts_with("SPI"),
            output: (both || route.direction == Direction::Out).then(|| cx.signal(&route.signal)),
            input: input.map(|net| cx.sim.driver_add(net, Electrical::PLACEHOLDER)),
            driven: Drive::HighZ,
        });
    }
    found
}

/// Drive the pins and the peripherals' inputs as the registers say, again after
/// each write and whenever something else changes that they follow.
async fn behaviour(cx: Cx<Regs>, mut pads: Pads) {
    // These always matter: a write, and what AFIO says.
    let mut waits = vec![cx.written()];
    waits.extend(pads.taken.iter().map(|&(net, _)| cx.changed(net)));
    let fields = pads.routes.iter().flat_map(|route| {
        route.field.iter().copied().chain(route.clock.map(|(selected, _)| selected))
    });
    let mut fields: Vec<_> = fields.collect();
    fields.sort_unstable();
    fields.dedup();
    waits.extend(fields.into_iter().map(|net| cx.changed(net)));
    let always = waits.len();
    // The signals and pins that are followed seldom change, so their waits are
    // kept until they do.
    let mut followed = None;
    loop {
        let (cfglr, outdr, nrst) = cx.regs(|regs| (regs.cfglr, regs.outdr, regs.nrst));
        let mapped = cx.nets(|nets, _| {
            let mapped: Vec<_> = pads.routes.iter().map(|route| route.mapping(nets)).collect();
            pads.drive(cfglr, outdr, nrst, &mapped, nets, &cx);
            mapped
        });
        let now = Some((cfglr, mapped));
        if now != followed {
            waits.truncate(always);
            let (_, mapped) = now.as_ref().expect("it was just set");
            for (route, mapping) in pads.routes.iter().zip(mapped) {
                // A clock is passed on whole.
                match *mapping {
                    Mapping::Elsewhere => {}
                    Mapping::Pin => {
                        waits.extend(route.output.map(|net| cx.wave_changed(net)));
                        waits.extend(route.input.map(|_| cx.changed(pads.pins[route.pin].net)));
                    }
                    Mapping::Clock(clock) => waits.push(cx.wave_changed(clock)),
                }
            }
            followed = now;
        }
        waits.iter_mut().for_each(Wait::renew);
        first(&mut waits).await;
    }
}

impl Pads {
    /// Drive every pin and every peripheral's input for which that has changed.
    /// `mapped` says what AFIO_PCFR1 makes of each route.
    fn drive(
        &mut self,
        cfglr: u32,
        outdr: u32,
        nrst: u16,
        mapped: &[Mapping],
        nets: &Nets,
        cx: &Cx<Regs>,
    ) {
        let taken = self.taken.iter().filter(|&&(net, _)| nets.level(net) == Level::High);
        let taken = taken.fold(nrst, |all, (_, bits)| all | bits);
        for pin in 0..PINS {
            let drive = match taken >> pin & 1 {
                0 => self.drive_of(cfglr, outdr, pin, mapped, nets),
                _ if self.debug >> pin & 1 != 0 && field(cfglr, pin) & 0b11 != 0 => Drive::Unknown,
                _ => Drive::HighZ,
            };
            if let (Drive::Clock(_), Mode::MultiplexedOpenDrain) = (drive, mode(cfglr, pin)) {
                cx.fault(PeripheralFault::Unmodelled {
                    what: "a clock output on an open-drain GPIO pin",
                });
            }
            if drive != self.driven[pin] {
                self.driven[pin] = drive;
                cx.pass_on(self.drivers[pin], drive);
            }
        }
        for (route, &mapped) in self.routes.iter_mut().zip(mapped) {
            let Some(driver) = route.input else { continue };
            let is_off = mode(cfglr, route.pin) == Mode::Analog || taken >> route.pin & 1 != 0;
            let drive = match nets.reading(self.pins[route.pin].input) {
                _ if mapped == Mapping::Elsewhere => Drive::HighZ,
                // A clock that is off is at a level that nobody knows.
                _ if let Mapping::Clock(clock) = mapped => {
                    nets.wave(clock).clock().map_or(Drive::Unknown, Drive::Clock)
                }
                _ if is_off => Drive::Unknown,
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
    }

    /// What the port drives pin `pin` with.
    fn drive_of(
        &self,
        cfglr: u32,
        outdr: u32,
        pin: usize,
        mapped: &[Mapping],
        nets: &Nets,
    ) -> Drive {
        let high = outdr >> pin & 1 != 0;
        match (mode(cfglr, pin), high) {
            // Section 7.3.1.3: "1: Pull-up input; 0: Pull-down input."
            (Mode::Pulled, true) => Drive::PullUp,
            (Mode::Pulled, false) => Drive::PullDown,
            (Mode::PushPull, true) => Drive::High,
            (Mode::PushPull | Mode::OpenDrain, false) => Drive::Low,
            (Mode::MultiplexedPushPull, _) => match self.signal_of(pin, mapped, nets) {
                Some(Wave::Clock { clock, .. }) => Drive::Clock(clock),
                Some(Wave::Steady(Level::High)) => Drive::High,
                Some(Wave::Steady(Level::Low)) => Drive::Low,
                Some(Wave::Steady(Level::Floating)) if self.is_released(pin, mapped) => {
                    Drive::HighZ
                }
                _ => Drive::Unknown,
            },
            (Mode::MultiplexedOpenDrain, _) => match self.signal_of(pin, mapped, nets) {
                Some(Wave::Clock { clock, .. }) => Drive::Clock(clock),
                Some(Wave::Steady(Level::High | Level::Floating)) => Drive::HighZ,
                Some(Wave::Steady(Level::Low)) => Drive::Low,
                _ => Drive::Unknown,
            },
            (Mode::Analog | Mode::Floating | Mode::Reserved | Mode::OpenDrain, _) => Drive::HighZ,
        }
    }

    /// Whether a peripheral that can drive pin `pin` lets go of it when it does
    /// not.
    fn is_released(&self, pin: usize, mapped: &[Mapping]) -> bool {
        let mut routes = self.routes.iter().zip(mapped);
        routes.any(|(route, &mapped)| mapped == Mapping::Pin && route.pin == pin && route.releases)
    }

    /// What the peripherals make of pin `pin`: the signal of the one that
    /// drives it, a floating one if those that could do not, and None if two
    /// drive it or none can.
    fn signal_of(&self, pin: usize, mapped: &[Mapping], nets: &Nets) -> Option<Wave> {
        let routes = self.routes.iter().zip(mapped);
        let outputs = routes.filter(|&(route, &mapped)| mapped == Mapping::Pin && route.pin == pin);
        let waves = outputs.filter_map(|(route, _)| Some(nets.wave(route.output?)));
        let (idle, driving): (Vec<_>, Vec<_>) =
            waves.partition(|wave| matches!(wave, Wave::Steady(Level::Floating)));
        match driving[..] {
            [] => idle.first().copied(),
            [wave] => Some(wave),
            _ => None,
        }
    }
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The fault of making a pad that something else has an output.
fn taken_fault(taken: Taken) -> &'static str {
    match taken {
        Taken::Nrst => "a GPIO output on the pin that the option bytes make NRST (USER RST_MODE)",
        Taken::Hse => "a GPIO output on a pin that is the HSE's (AFIO_PCFR1 PA1PA2_RM)",
        other => other.gpio(),
    }
}

impl Regs {
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("a GPIO port with its clock disabled in RCC");
        }
        match addr - self.base {
            INDR | OUTDR => Ok(()),
            _ => word_check(size),
        }
    }

    fn inputs<'a>(&self, cx: &'a BusCx) -> &'a PortInputs {
        let inputs = cx.shared::<Shared>().inputs.get(&self.letter);
        inputs.expect("the port is in the shared state")
    }

    /// The input data register. Pins in analog mode read as 0 (section 7.2.9).
    ///
    /// A floating pin reads as 0 too, but on hardware it would be noise: if
    /// something on the board is connected to it, that is a finding. A pin at a
    /// level nobody knows, or at a voltage between VIL and VIH, reads as 0 and
    /// is always a finding.
    fn indr(&self, cx: &mut BusCx) -> u32 {
        const BY: &str = "a GPIO input data register";
        let time = cx.time();
        let pins = self.inputs(cx).pins;
        let mut value = 0;
        for pin in (0..PINS).filter(|&pin| mode(self.cfglr, pin) != Mode::Analog) {
            let Pin { net, input } = pins[pin];
            match cx.nets.reading_at(input, time) {
                Level::High => value |= 1 << pin,
                Level::Floating if cx.nets.component_count(net) > 1 => {
                    cx.report(Finding::floating_input(net, time, BY));
                }
                Level::Unknown | Level::Conflict => {
                    cx.report(Finding::unknown_input(net, time, BY));
                }
                _ => {}
            }
        }
        value
    }

    /// Take a new GPIOx_CFGLR.
    fn cfglr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if in_mode(value, &[Mode::Reserved]) != 0 {
            return refused("the reserved input mode, CNF 11, in GPIO CFGLR");
        }
        let reserved = self.inputs(cx).reserved;
        let output = |&pin: &usize| {
            field(value, pin) != field(self.cfglr, pin) && field(value, pin) & 0b11 != 0
        };
        let taken = (0..PINS).filter(output).filter_map(|pin| reserved[pin]);
        if let Some(by) = taken.into_iter().find(|&by| by != Taken::Debug) {
            return refused(taken_fault(by));
        }
        let nrst = (0..PINS).filter(|&pin| reserved[pin] == Some(Taken::Nrst));
        self.nrst = nrst.fold(0, |bits, pin| bits | 1 << pin);
        self.cfglr = value;
        self.modes_publish(cx);
        Ok(())
    }

    /// Tell the others which mode the pins are in.
    fn modes_publish(&self, cx: &mut BusCx) {
        let inputs = cx.shared_mut::<Shared>().inputs.get_mut(&self.letter);
        let inputs = inputs.expect("the port is in the shared state");
        inputs.analog = in_mode(self.cfglr, &[Mode::Analog]);
        inputs.input_mode = in_mode(self.cfglr, &[Mode::Floating, Mode::Pulled]);
        inputs.alternate =
            in_mode(self.cfglr, &[Mode::MultiplexedPushPull, Mode::MultiplexedOpenDrain]);
    }

    /// Change the output data register to `outdr`.
    fn outdr_set(&mut self, outdr: u32) -> Result<(), PeripheralFault> {
        if outdr > 0xFF {
            return refused("setting a reserved bit in GPIO OUTDR");
        }
        self.outdr = outdr;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(addr, size, cx)?;
        Ok(match addr - self.base {
            CFGLR => self.cfglr,
            INDR => self.indr(cx),
            OUTDR => self.outdr,
            BSHR | BCR | LCKR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(addr, size, cx)?;
        match addr - self.base {
            CFGLR => self.cfglr_write(value, cx),
            // Read-only.
            INDR => Ok(()),
            OUTDR => self.outdr_set(value),
            BSHR if value & 0xFF00_FF00 != 0 => refused("setting a reserved bit in GPIO BSHR"),
            // Section 7.3.1.4: "If both BR and BS bits are set, the BS bit
            // takes effect."
            BSHR => self.outdr_set(self.outdr & !(value >> 16) | value & 0xFF),
            BCR if value > 0xFF => refused("setting a reserved bit in GPIO BCR"),
            BCR => self.outdr_set(self.outdr & !value),
            LCKR => refused("locking the GPIO configuration (LCKR)"),
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        self.modes_publish(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
