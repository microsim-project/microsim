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
//! IDR, and the line to EXTI, read each pin through an input, by the pin's
//! voltage against the chip's rails and the pads' thresholds, VIL and VIH,
//! which the description gives: see [`input`]. A pin between the two reads
//! as a level nobody knows, which is a finding.
//!
//! A pad that the package leaves unbonded has no net: its bits can be
//! written to no effect, and IDR reads them as 0 (section 11.5).
//!
//! The SWIM pin is the port's only once CFG_GCR.SWD is set: until then
//! SWIM has it, and making it an output faults (section 1.3.3). OSCIN
//! and OSCOUT, the HSE crystal's pins, are the port's while the HSE is off,
//! and making one an output or pulling it up while it runs faults, as does
//! starting the HSE with one so (see [`crate::clk`]). With a clock on OSCIN in
//! place of the crystal, OSCOUT stays the port's. IDR reads both as 0 while
//! a crystal is between them and nothing drives them, as it does a floating pin
//! that nothing is connected to. No document says what it reads there.
//!
//! A peripheral's output, such as UART1's TX, reaches its pin over a net of its
//! own, named like `UART1.TX`. While the peripheral drives that net, it takes
//! the pin over from ODR and DDR, and CR1 makes the output push-pull or
//! pseudo-open-drain (section 11.8.1): without CR1 set, a high leaves the pin
//! floating. While the peripheral leaves its net undriven, the pin is the
//! port's again. A clock that a peripheral drives, CLK_CCO, reaches the pin as
//! a clock. The pin "must be set at 1 in the corresponding Px_CR1 register" for
//! it (section 9.7), and the clock faults without. A pin can carry several
//! outputs, such as the STM8S103's PD4, TIM2_CH1 and BEEP, and two that drive
//! it at once fault, as RM0016 does not say which wins. Which pin carries an
//! output, the AFR bits of OPT2 decide, as the FLASH loaded them at reset: see
//! [`crate::remap`]. A peripheral's input needs no route, as it reads the pin,
//! whatever the port does with it (section 11.7.1).
// TODO: check on hardware whether UART1's TX is push-pull with PD_CR1
// clear. RM0016 rev 14 section 11.8.1 says CR1 decides, and ST's library
// leaves PD5 as a floating input.
//!
//! CR2 enables the external interrupt of an input, on a pad that has one
//! (section 11.7.2). The port passes EXTI the level of that pin over a line
//! of its own, and nothing while no interrupt is enabled: see
//! [`crate::exti`]. A floating pin with its interrupt enabled is a finding.
//! RM0016 says that the pins of one port "are logically ORed" (section 6.2),
//! but not whether that is their levels or their edges, which differ, so
//! enabling the interrupts of two pins of a port faults.
//!
//! The ADC disables the digital input of the pin it samples, and of those
//! whose Schmitt trigger ADC_TDR disables, which IDR reads as 0. Making the
//! pin it samples an output, pulling it up or enabling its interrupt faults,
//! as does the ADC taking a pin so: see [`crate::adc`]. The port tells the
//! ADC what it does with its pins at each write. At reset it pulls up PD1
//! alone, which carries no channel of the ADC.
//!
//! Not modelled: the output speed that CR2 sets for an output, which has no
//! effect.
// TODO: check on hardware how old the level is that a read of IDR
// returns. The model reads the level at the start of the reading cycle,
// without the input's synchroniser.

use std::collections::BTreeMap;

use microsim_core::chip::oscillator::crystal_circuit;
use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{
    Drive, DriverId, Electrical, InputId, Level, NetId, Thresholds, Wave,
};
use microsim_core::sim::{Builder, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::PadDrivers;

use crate::description::{Description, ModelledRegister, PeripheralDescription};
use crate::remap::{self, Remap, When};
use crate::shared::Shared;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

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

/// The pads of the HSE crystal, OSCIN and OSCOUT, as their descriptions name
/// their functions.
pub const OSCILLATOR: [&str; 2] = ["CLK.OSCIN", "CLK.OSCOUT"];

/// The pads whose external interrupt the datasheets except from waking the
/// chip from Halt or Active-halt mode, by the footnote "Except PA1" to port
/// A's interrupt. DS6120 rev 15 and DS5855 rev 16 table 10 give it for both
/// modes, and DS7147 rev 10 and DS5839 rev 13 table 11 for Active-halt
/// mode alone.
const NO_WAKEUP: &[&str] = &["PA1"];

/// A port's registers, and what its pads are.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    odr: u8,
    ddr: u8,
    cr1: u8,
    cr2: u8,
    /// The net of each pad that the package bonds to a pin, and the input
    /// that reads it.
    pins: [Option<(NetId, InputId)>; 8],
    /// The true open-drain pads, one bit each.
    open_drain: u8,
    /// The pads with an external interrupt, one bit each.
    interrupts: u8,
    /// The pads among them in [`NO_WAKEUP`].
    no_wakeup: u8,
    /// The SWIM pad, one bit, if the port has it.
    swim: u8,
    /// The HSE crystal's pads, one bit each, if the port has them.
    oscillator: u8,
    /// OSCIN among them.
    oscin: u8,
}

/// A port's drivers on its pins, and on its line to EXTI.
#[derive(Clone)]
struct Pins {
    /// The nets of the peripheral outputs the pins can carry, by pin, each
    /// with when it does.
    outputs: [Vec<(When, NetId)>; 8],
    drivers: [Option<DriverId>; 8],
    /// What each driver was last asked to do.
    driven: [Drive; 8],
    line: Option<DriverId>,
    /// What the driver on the line was last asked to do.
    line_driven: Drive,
}

pub type Port = Async<Regs>;

/// The input that reads the pin on `net` by `thresholds`, the pads', against
/// the rails of the chip being built.
///
/// Every model that reads the pin asks for it, and gets the same one: the
/// nets give an input like one already on the net as that one.
pub fn input(sim: &mut Builder, net: NetId, thresholds: &[(f64, Thresholds)]) -> InputId {
    let rails = sim.rails(sim.component()).expect("a chip is built on its rails");
    let now = sim.now();
    sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now)
}

/// The port `description`, with a net for each of `device`'s pads that is
/// one of its bits, added to `pins`, which it pulls as `pulls` says, and the
/// input that reads it.
///
/// `line` is its line to EXTI, if EXTI has an interrupt for the port. `outputs`
/// are the nets of the peripheral outputs that a modelled peripheral drives, by
/// function, such as `UART1.TX`, which a pad carries as `remap` says. Refused
/// if the description does not define CR1's reset value, or if a pad can carry
/// two of `outputs` at once.
pub fn new(
    description: &PeripheralDescription,
    (device, pad_drivers): (&Description, &PadDrivers),
    remap: &Remap,
    line: Option<NetId>,
    outputs: &BTreeMap<String, NetId>,
    sim: &mut Builder,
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
        pins: [None; 8],
        open_drain: 0,
        interrupts: 0,
        no_wakeup: 0,
        swim: 0,
        oscillator: 0,
        oscin: 0,
    };
    let mut drivers = [None; 8];
    let mut routes: [Vec<(When, NetId)>; 8] = Default::default();
    for pad in device.pads.iter().filter(|pad| pad.port == *name) {
        let carried = remap
            .functions(pad)
            .filter_map(|(function, when)| outputs.get(function).map(|&net| (when, net)));
        routes[pad.bit as usize] = carried.collect();
        let bit = 1 << pad.bit;
        // The board's net, if the wiring put the pin on one.
        let net = *pins.entry(pad.name.clone()).or_insert_with(|| sim.net_add(&pad.name));
        regs.pins[pad.bit as usize] = Some((net, input(sim, net, &device.thresholds)));
        drivers[pad.bit as usize] = Some(sim.driver_add(net, pad_drivers.of(&pad.name)));
        if pad.open_drain {
            regs.open_drain |= bit;
        }
        // Such as EXTI.PD on a pad of PD.
        let interrupt = format!("EXTI.{name}");
        if line.is_some() && pad.functions.contains(&interrupt) {
            regs.interrupts |= bit;
            if NO_WAKEUP.contains(&&pad.name[..]) {
                regs.no_wakeup |= bit;
            }
        }
        if pad.functions.iter().any(|function| function == SWIM) {
            regs.swim |= bit;
        }
        if pad.functions.iter().any(|function| OSCILLATOR.contains(&&function[..])) {
            regs.oscillator |= bit;
        }
        if pad.functions.iter().any(|function| function == OSCILLATOR[0]) {
            regs.oscin |= bit;
        }
    }
    // The pull-ups are there from reset.
    let driven = std::array::from_fn(|pin| regs.drive_of(pin, None));
    let now = sim.now();
    for (driver, drive) in drivers.iter().zip(driven) {
        if let Some(driver) = *driver
            && drive != Drive::HighZ
        {
            sim.nets_mut().drive(driver, drive, now);
        }
    }
    let line = line.map(|net| sim.driver_add(net, INTERNAL));
    let pins = Pins { outputs: routes, drivers, driven, line, line_driven: Drive::HighZ };
    Ok(Async::new(regs, move |cx| behaviour(cx, pins.clone())).between_edges())
}

/// Drive the pins as the registers and the peripheral outputs say, and the
/// line to EXTI as the pin whose interrupt is enabled does: again after
/// each write, and when that pin or a peripheral output changes.
///
/// A peripheral output reaches its pin when it changes, even between the
/// chip's edges, as the beeper's does: "Alternate function outputs provide a
/// direct path from a peripheral to an output or to an I/O pad" (RM0016 rev
/// 14 section 11.8.1).
async fn behaviour(cx: Cx<Regs>, mut pins: Pins) {
    // In the instant of a reset, the outputs are still as before it.
    let mut settled = false;
    let mut waits = vec![cx.written()];
    waits.extend(pins.outputs.iter().flatten().map(|&(_, net)| cx.wave_changed(net)));
    // That for the pin of the interrupt comes after these. Which net that is
    // seldom changes, so the waits are kept until it does.
    let (always, mut followed) = (waits.len(), None);
    loop {
        // The outputs that their peripheral drives, which take their pins.
        let afr = cx.access(|_, bus| remap::afr(bus));
        let taken: [Option<Wave>; 8] = std::array::from_fn(|pin| {
            let carried = pins.outputs[pin].iter().filter(|(when, _)| when.holds(afr));
            let waves = carried.map(|&(_, net)| cx.nets(|nets, _| nets.wave(net)));
            let mut driven = waves.filter(|&wave| wave != Wave::Steady(Level::Floating));
            let wave = driven.next();
            if driven.next().is_some() {
                cx.fault(PeripheralFault::Unmodelled { what: "two peripheral outputs on one pin" });
            }
            wave
        });
        let clocks = taken.iter().enumerate();
        let clocks = clocks.filter(|(_, wave)| matches!(wave, Some(Wave::Clock { .. })));
        let clocks = clocks.fold(0, |mask, (pin, _)| mask | 1 << pin);
        if settled && clocks & !cx.regs(|regs| regs.p_buffers()) != 0 {
            cx.fault(PeripheralFault::Undefined {
                what: "a clock output on a pin whose Px_CR1 bit is clear",
            });
        }
        let drives: [Drive; 8] =
            cx.regs(|regs| std::array::from_fn(|pin| regs.drive_of(pin, taken[pin])));
        for (pin, drive) in drives.into_iter().enumerate() {
            let Some(driver) = pins.drivers[pin] else { continue };
            if drive != pins.driven[pin] {
                pins.driven[pin] = drive;
                cx.pass_on(driver, drive);
            }
        }
        let outputs = taken.iter().enumerate().filter(|(_, wave)| wave.is_some());
        let taken = outputs.fold(0, |mask, (pin, _)| mask | 1 << pin);
        let enabled = cx.regs(|regs| regs.enabled(taken));
        if let Some(line) = pins.line {
            let drive = match enabled {
                Some((net, input)) => line_drive(&cx, net, input),
                None => Drive::HighZ,
            };
            if drive != pins.line_driven {
                pins.line_driven = drive;
                cx.drive(line, drive);
            }
        }
        let interrupt = enabled.map(|(net, _)| net);
        if interrupt != followed {
            waits.truncate(always);
            waits.extend(interrupt.map(|net| cx.changed(net)));
            followed = interrupt;
        }
        waits.iter_mut().for_each(Wait::renew);
        first(&mut waits).await;
        settled = true;
    }
}

/// What the line to EXTI passes on of the pin on `net`, whose interrupt is
/// enabled, as `input` reads it. A pin that reads as no plain level is a
/// finding.
fn line_drive(cx: &Cx<Regs>, net: NetId, input: InputId) -> Drive {
    let now = cx.now();
    let (level, time) = cx.nets(|nets, clock| (nets.reading(input), clock.time_of_edge(now)));
    match level {
        Level::High => Drive::High,
        Level::Low => Drive::Low,
        Level::Floating => {
            cx.report(Finding::floating_input(net, time, "an external interrupt"));
            Drive::HighZ
        }
        Level::Unknown | Level::Conflict => {
            cx.report(Finding::unknown_input(net, time, "an external interrupt"));
            Drive::Unknown
        }
    }
}

impl Regs {
    /// The pins whose pull-up or P-buffer CR1 turns on, one bit each. A true
    /// open-drain pad lacks both.
    fn p_buffers(&self) -> u8 {
        self.cr1 & !self.open_drain
    }

    /// What pin `pin` is driven with, given what the peripheral output that has
    /// taken it carries, if one has. RM0016 rev 14, table 21 and section
    /// 11.8.1.
    fn drive_of(&self, pin: usize, output: Option<Wave>) -> Drive {
        let bit = 1 << pin;
        let p_buffer = self.p_buffers() & bit != 0;
        if let Some(wave) = output {
            return match wave {
                Wave::Steady(Level::Low) => Drive::Low,
                Wave::Steady(Level::High) if p_buffer => Drive::High,
                // Pseudo-open-drain.
                Wave::Steady(Level::High) => Drive::HighZ,
                Wave::Clock { clock, .. } if p_buffer => Drive::Clock(clock),
                _ => Drive::Unknown,
            };
        }
        match (self.ddr & bit != 0, self.odr & bit != 0) {
            (true, false) => Drive::Low,
            (true, true) if p_buffer => Drive::High,
            (false, _) if p_buffer => Drive::PullUp,
            // A released open-drain output, or a floating input.
            _ => Drive::HighZ,
        }
    }

    /// What the pins' inputs read at the start of the cycle. A pad that is
    /// not bonded reads as 0, as does one whose input the ADC disables. So does
    /// a floating pin, but on hardware it would be noise: if something on the
    /// board is connected to it, that is a finding. A pin nothing is connected
    /// to is usually one the firmware does not look at, although it reads the
    /// whole register. So are OSCIN and OSCOUT with a crystal. Any other pin at
    /// a level nobody knows, or at a voltage between the thresholds, reads as 0
    /// and is always a finding.
    fn idr(&self, cx: &mut BusCx) -> u8 {
        let time = cx.time();
        let mut value = 0;
        for (pin, reads) in self.pins.iter().enumerate() {
            let Some((net, input)) = *reads else { continue };
            if cx.shared::<Shared>().adc_inputs.contains(&net) {
                continue;
            }
            match cx.nets.reading_at(input, time) {
                Level::High => value |= 1 << pin,
                Level::Floating if cx.nets.driver_count(net) > 1 => {
                    cx.report(Finding::floating_input(net, time, "a GPIO input register"));
                }
                Level::Unknown if self.on_crystal(pin, cx) => {}
                Level::Unknown | Level::Conflict => {
                    cx.report(Finding::unknown_input(net, time, "a GPIO input register"));
                }
                _ => {}
            }
        }
        value
    }

    /// The pins whose external interrupt is enabled, one bit each: inputs
    /// with CR2 set, on a pad that has an interrupt. RM0016 rev 14, section
    /// 11.7.2.
    fn interrupts_enabled(&self) -> u8 {
        !self.ddr & self.cr2 & self.interrupts
    }

    /// The net of the pin whose external interrupt is enabled, and its
    /// input, if any, leaving out the pins in `taken`, which a peripheral
    /// output has made outputs (section 11.8.1).
    fn enabled(&self, taken: u8) -> Option<(NetId, InputId)> {
        let enabled = self.interrupts_enabled() & !taken;
        (enabled != 0).then(|| self.pins[enabled.trailing_zeros() as usize])?
    }

    /// Check what the registers set up, before it takes effect.
    fn check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.interrupts_enabled().count_ones() > 1 {
            return Err(PeripheralFault::Unmodelled {
                what: "the external interrupts of two pins of a port, which RM0016 rev 14 \
                       ORs without saying how",
            });
        }
        if self.ddr & self.swim != 0 && !cx.shared::<Shared>().swim_disabled {
            return Err(PeripheralFault::Unmodelled {
                what: "an output on the SWIM pin while SWIM has it (CFG_GCR.SWD = 0)",
            });
        }
        let shared = cx.shared::<Shared>();
        if let Some(sampled) = shared.adc_sampled
            && self.uses().any(|net| net == sampled)
        {
            return Err(PeripheralFault::Unmodelled {
                what: "an output, a pull-up or an interrupt on the pin the ADC samples",
            });
        }
        if shared.hse_on && self.drives_oscillator(shared.extclk) {
            return Err(PeripheralFault::Unmodelled {
                what: match shared.extclk {
                    true => "an output or a pull-up on OSCIN while the HSE runs from its clock",
                    false => "an output or a pull-up on OSCIN or OSCOUT while the HSE runs",
                },
            });
        }
        Ok(())
    }

    /// The nets of the pins that the port drives as outputs, pulls up or has
    /// an interrupt enabled on.
    fn uses(&self) -> impl Iterator<Item = NetId> + '_ {
        let used = self.ddr | self.cr1 | self.interrupts_enabled();
        let pins = self.pins.iter().enumerate().filter(move |(pin, _)| used >> pin & 1 != 0);
        pins.filter_map(|(_, reads)| Some(reads.as_ref()?.0))
    }

    /// Whether the port drives a pin that the HSE has while it is on as an
    /// output, or pulls it up. With `extclk`, OPT4's EXTCLK, that is OSCIN
    /// alone: "the OSCOUT pin is available as standard I/O" (RM0016 rev 14
    /// section 9.1.1).
    fn drives_oscillator(&self, extclk: bool) -> bool {
        let taken = if extclk { self.oscin } else { self.oscillator };
        (self.ddr | self.cr1) & taken != 0
    }

    /// Whether pad `pin` is OSCIN or OSCOUT, with a crystal between them and
    /// nothing that drives them.
    fn on_crystal(&self, pin: usize, cx: &BusCx) -> bool {
        self.oscillator & 1 << pin != 0
            && cx
                .shared::<Shared>()
                .oscillator
                .is_some_and(|pins| matches!(crystal_circuit(cx.nets, pins), Ok(Some(_))))
    }
}

/// An access wider than a byte.
const WIDE: PeripheralFault =
    PeripheralFault::Unmodelled { what: "an access to a GPIO port wider than a byte" };

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(WIDE);
        }
        let value = match addr - self.base {
            ODR => self.odr,
            IDR => self.idr(cx),
            DDR => self.ddr,
            CR1 => self.cr1,
            CR2 => self.cr2,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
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
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        new.check(cx)?;
        // Tell the HSE whether the port drives its pins, if it has them.
        let driven = new.drives_oscillator(cx.shared::<Shared>().extclk);
        if self.oscillator != 0 && cx.shared::<Shared>().oscillator_pins_driven != driven {
            cx.shared_mut::<Shared>().oscillator_pins_driven = driven;
        }
        // Tell the ADC which pins the port uses.
        let ours = self.pins.iter().flatten().map(|&(net, _)| net);
        let mut used = cx.shared::<Shared>().ports_use.clone();
        for net in ours {
            used.remove(&net);
        }
        used.extend(new.uses());
        if cx.shared::<Shared>().ports_use != used {
            cx.shared_mut::<Shared>().ports_use = used;
        }
        *self = new;
        Ok(())
    }
}

impl Registers for Regs {
    /// The datasheets disagree on whether PA1's interrupt wakes the chip
    /// from Halt mode, so it faults enabled.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.interrupts_enabled() & self.no_wakeup != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt mode with the external interrupt of PA1 enabled, which the \
                       datasheets' interrupt tables except from waking the chip",
            });
        }
        Ok(false)
    }
}
