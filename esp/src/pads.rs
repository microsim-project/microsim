//! The pins, which the GPIO, the IO MUX and the peripherals share.
//!
//! TRM 1.4 chapter 5. The IO MUX selects the function of a pin: the GPIO
//! matrix, which gives it the GPIO's own output or a peripheral's signal, or a
//! peripheral's signal directly. It has the pulls, the input enable and the
//! drive strength too. The pins are in the chip's shared state.
//!
//! A pad has a driver for each drive strength, of which one drives or pulls the
//! pin.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - the output of GPIO11, which is the pin VDD_SPI, and of GPIO18 and GPIO19
//!   while the USB Serial/JTAG has them, as after a reset
//! - a signal of a peripheral without a model as the output of a pin
//! - both pulls of a pin at once
//! - the filter of an input
//!
//! What sleep does to a pin has no effect, as no sleep has a model.

use std::collections::BTreeMap;

use microsim_core::peripheral::{BusCx, Signal};
use microsim_core::sim;
use microsim_core::sim::net::{Drive, DriverId, InputId, NetId, Rails, Thresholds};
use microsim_desc::PadDrivers;

use crate::Shared;
use crate::block::{Refused, WAKE};
use crate::signals::{GPIO, OUTPUTS};

/// GPIO0 to GPIO21 (section 5.1).
pub(crate) const PINS: usize = 22;

/// The fields of IO_MUX_GPIOn_REG (register 5.21).
const FUN_WPD: u32 = 1 << 7;
const FUN_WPU: u32 = 1 << 8;
const FUN_IE: u32 = 1 << 9;
const FUN_DRV: u32 = 10;
const MCU_SEL: u32 = 12;
const FILTER_EN: u32 = 1 << 15;
/// The bits that the register has.
const MUX_BITS: u32 = 0xFFFF;

/// The fields of GPIO_FUNCn_OUT_SEL_CFG_REG (register 5.17).
const OUT_SEL: u32 = 0xFF;
const OUT_INV_SEL: u32 = 1 << 8;
const OEN_SEL: u32 = 1 << 9;
const OEN_INV_SEL: u32 = 1 << 10;
/// The bits that the register has.
const SELECT_BITS: u32 = 0x7FF;

/// The kinds of output in the chip's description, one for each strength.
const STRENGTHS: [&str; 4] = ["drive_5", "drive_10", "drive_20", "drive_40"];

/// The signal of the UART0's transmitter, and that of its receiver. The signals
/// of both UARTs follow: TXD, RTS and DTR, and RXD, CTS and DSR.
pub(crate) const U0TXD: usize = 6;
/// The last of them.
const U1DTR: usize = 11;

/// The pins that have the signals 0 to 5 as their function 0: SPIQ, SPID,
/// SPIHD, SPIWP, SPICLK and SPICS0 (table 5.12-1).
const FLASH_PINS: [usize; 6] = [17, 16, 12, 13, 15, 14];

/// Those signals while the chip has no transfer with the flash: SPIQ and SPID
/// are released, SPICLK is low and the others are high. CTRL has SPIWP high
/// after a reset.
pub(crate) const FLASH_IDLE: [Output; 6] = {
    let released = Output { level: false, is_enabled: false };
    let high = Output { level: true, is_enabled: true };
    [released, released, high, high, Output { level: false, is_enabled: true }, high]
};

/// The fields of GPIO_FUNCn_IN_SEL_CFG_REG (register 5.16).
const IN_SEL: u32 = 0x1F;
const IN_INV_SEL: u32 = 1 << 5;
const SIG_IN_SEL: u32 = 1 << 6;
const IN_BITS: u32 = 0x7F;
/// What IN_SEL selects for a constant level (section 5.4.3).
const ALWAYS_HIGH: u32 = 0x1E;
const ALWAYS_LOW: u32 = 0x1F;

/// The input signals of the GPIO matrix.
pub(crate) const INPUTS: usize = 128;

/// D- and D+ (datasheet v2.5 table 2-7).
pub(crate) const USB_PINS: [usize; 2] = [18, 19];

/// The pin whose function 0 is U0RXD (table 5.12-1).
const U0RXD_PIN: usize = 20;

/// The name of a pin.
pub(crate) fn name(pin: usize) -> String {
    format!("GPIO{pin}")
}

/// The names of the pins, whether or not the package has them.
pub(crate) fn names() -> Vec<String> {
    (0..PINS).map(name).collect()
}

/// What MCU_SEL connects a pin to.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Function {
    /// The GPIO matrix.
    Matrix,
    /// The peripheral's output signal with this number.
    Output(usize),
    /// A peripheral's input signal, or JTAG's, which only drives its output
    /// while a debugger uses it.
    Input,
    /// A signal of a peripheral without a model.
    Unmodelled(&'static str),
    /// Nothing.
    Reserved,
}

/// The function of `pin` that `select` selects. Table 5.12-1.
fn function(pin: usize, select: u32) -> Function {
    match (select, pin) {
        (1, _) | (0, 0..=3 | 8..=11 | 18 | 19) => Function::Matrix,
        // MTMS, MTDI, MTCK and MTDO, and U0RXD.
        (0, 4..=7 | 20) => Function::Input,
        // SPIHD, SPIWP, SPICS0, SPICLK, SPID and SPIQ.
        (0, 12..=17) => Function::Output([2, 3, 5, 4, 1, 0][pin - 12]),
        (0, 21) => Function::Output(U0TXD),
        (2, 2 | 4..=7 | 10) => Function::Unmodelled("a pin's function of the SPI2"),
        _ => Function::Reserved,
    }
}

/// What the pin of the package is connected to.
#[derive(Clone, Copy)]
struct Pad {
    net: NetId,
    input: InputId,
    /// One for each of [`STRENGTHS`].
    drivers: [DriverId; 4],
}

/// An output signal of a peripheral.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct Output {
    pub level: bool,
    /// The peripheral enables the output.
    pub is_enabled: bool,
}

#[derive(Clone, Copy)]
pub(crate) struct Pin {
    /// The package may not have the pin.
    pad: Option<Pad>,
    /// IO_MUX_GPIOn_REG.
    pub mux: u32,
    /// GPIO_FUNCn_OUT_SEL_CFG_REG.
    pub select: u32,
    /// The pin's bits in GPIO_OUT_REG and GPIO_ENABLE_REG.
    pub out: bool,
    pub enable: bool,
    /// PAD_DRIVER of GPIO_PINn_REG.
    pub is_open_drain: bool,
    /// The USB Serial/JTAG has the pin.
    has_usb: bool,
}

impl Pin {
    fn function(&self, number: usize) -> Function {
        function(number, self.mux >> MCU_SEL & 7)
    }

    fn is_input(&self) -> bool {
        self.mux & FUN_IE != 0
    }

    /// The input of the pin, if the package has it and FUN_IE enables it.
    pub fn input(&self) -> Option<(NetId, InputId)> {
        let pad = self.pad.filter(|_| self.is_input())?;
        Some((pad.net, pad.input))
    }

    /// The level that the chip gives the pin with the number `number`, if its
    /// output is enabled.
    fn output(&self, number: usize, outputs: &[Output]) -> Option<bool> {
        let signal = match self.function(number) {
            Function::Output(signal) => outputs[signal],
            Function::Matrix => {
                let gpio = Output { level: self.out, is_enabled: self.enable };
                let signal = match outputs.get((self.select & OUT_SEL) as usize) {
                    // "If a value 128 is written to this field, bit n of
                    // GPIO_OUT_REG and GPIO_ENABLE_REG will be selected as the
                    // output value and output enable."
                    None => gpio,
                    Some(signal) if self.select & OEN_SEL == 0 => *signal,
                    Some(signal) => Output { is_enabled: self.enable, ..*signal },
                };
                Output {
                    level: signal.level != (self.select & OUT_INV_SEL != 0),
                    is_enabled: signal.is_enabled != (self.select & OEN_INV_SEL != 0),
                }
            }
            Function::Input | Function::Unmodelled(_) | Function::Reserved => return None,
        };
        signal.is_enabled.then_some(signal.level)
    }

    /// The index in [`STRENGTHS`] of the drive strength. Table 5.12-1: on some
    /// pins 1 is about 20 mA and 2 about 10 mA. Register 5.21 leaves GPIO4 out
    /// of them, and the datasheet has it among them (v2.5 table 2-1).
    fn strength(&self, number: usize) -> usize {
        match (self.mux >> FUN_DRV & 3, number) {
            (1, 2..=5 | 18 | 19) => 2,
            (2, 2..=5 | 18 | 19) => 1,
            (drive, _) => drive as usize,
        }
    }

    /// What each of the pad's drivers does.
    fn drives(&self, number: usize, outputs: &[Output]) -> [Drive; 4] {
        let pull = if self.mux & FUN_WPU != 0 {
            Drive::PullUp
        } else if self.mux & FUN_WPD != 0 {
            Drive::PullDown
        } else {
            Drive::HighZ
        };
        let mut drives = [Drive::HighZ; 4];
        drives[self.strength(number)] = match self.output(number, outputs) {
            Some(false) => Drive::Low,
            Some(true) if !self.is_open_drain => Drive::High,
            _ => pull,
        };
        drives
    }

    /// Whether the models have what the pin with the number `number` is set to
    /// do.
    fn check(&self, number: usize, outputs: &[Output]) -> Result<(), Refused> {
        if self.mux & FILTER_EN != 0 {
            return Err(Refused::Unmodelled("the filter of a pin's input"));
        }
        if self.mux & FUN_WPU != 0 && self.mux & FUN_WPD != 0 {
            return Err(Refused::Unmodelled("a pin with its pull-up and its pull-down"));
        }
        match self.function(number) {
            Function::Reserved => return Err(Refused::Undefined("a reserved function of a pin")),
            Function::Unmodelled(what) => return Err(Refused::Unmodelled(what)),
            _ => {}
        }
        match (number, self.output(number, outputs)) {
            (11, Some(_)) => Err(Refused::Unmodelled("the output of GPIO11, the pin VDD_SPI,")),
            (_, Some(_)) if self.has_usb => {
                Err(Refused::Unmodelled("the output of GPIO18 and GPIO19, which the USB has,"))
            }
            _ => Ok(()),
        }
    }
}

#[derive(Clone)]
pub(crate) struct Pads {
    pins: [Pin; PINS],
    /// The output signals of the peripherals, by number.
    outputs: [Output; GPIO as usize],
    /// GPIO_FUNCn_IN_SEL_CFG_REG.
    inputs: [u32; INPUTS],
    /// The addresses of the peripherals that take input signals.
    listeners: Vec<u32>,
}

/// Where an input signal of a peripheral comes from.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Input {
    Constant(bool),
    Pin { net: NetId, input: InputId, is_inverted: bool },
}

impl Pads {
    /// The pins of a chip whose package has the pads with `nets`, which reads
    /// by `thresholds` and drives as `drivers` say. `mux` has the reset value
    /// of each pin's IO_MUX_GPIOn_REG, and `select` that of its
    /// GPIO_FUNCn_OUT_SEL_CFG_REG.
    pub fn new(
        sim: &mut sim::Builder,
        rails: Rails,
        nets: &BTreeMap<&str, NetId>,
        thresholds: &[(f64, Thresholds)],
        drivers: &PadDrivers,
        [mux, select]: [&[u32; PINS]; 2],
        listeners: Vec<u32>,
    ) -> Pads {
        let mut outputs = [Output::default(); GPIO as usize];
        // Table 5.11-1 has the outputs of the UARTs always enabled. They are
        // high while nothing is sent, by the reset value of UART_STATUS_REG.
        outputs[U0TXD..=U1DTR].fill(Output { level: true, is_enabled: true });
        outputs[..FLASH_IDLE.len()].copy_from_slice(&FLASH_IDLE);
        let now = sim.now();
        let pins = std::array::from_fn(|number| {
            let name = name(number);
            let pad = nets.get(&name[..]).map(|&net| Pad {
                net,
                input: sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now),
                drivers: STRENGTHS.map(|kind| sim.driver_add(net, drivers.of_kind(&name, kind))),
            });
            let pin = Pin {
                pad,
                mux: mux[number],
                select: select[number],
                out: false,
                enable: false,
                is_open_drain: false,
                has_usb: USB_PINS.contains(&number),
            };
            for (driver, drive) in driven(&pin, number, &outputs) {
                sim.nets_mut().drive(driver, drive, now);
            }
            pin
        });
        Pads { pins, outputs, inputs: [0; INPUTS], listeners }
    }

    /// The GPIO_FUNCn_IN_SEL_CFG_REG of the input signal with the number
    /// `signal`.
    pub fn input_select(&self, signal: usize) -> u32 {
        self.inputs[signal]
    }

    /// Where the signal with the number `signal` comes from. Those that the
    /// models have are 0 if no pin is assigned to them (table 5.11-1).
    pub fn input(&self, signal: usize) -> Input {
        let select = self.inputs[signal];
        let (pin, is_inverted) = if select & SIG_IN_SEL != 0 {
            let is_inverted = select & IN_INV_SEL != 0;
            match select & IN_SEL {
                ALWAYS_HIGH => return Input::Constant(!is_inverted),
                ALWAYS_LOW => return Input::Constant(is_inverted),
                pin => (pin as usize, is_inverted),
            }
        } else if signal == U0TXD && self.pins[U0RXD_PIN].function(U0RXD_PIN) == Function::Input {
            (U0RXD_PIN, false)
        } else if let Some(&pin) = FLASH_PINS.get(signal)
            && self.pins[pin].function(pin) == Function::Output(signal)
        {
            (pin, false)
        } else {
            return Input::Constant(false);
        };
        // The input of a pin reads 0 while it is not enabled.
        let input = self.pins[pin].input();
        input.map_or(Input::Constant(is_inverted), |(net, input)| Input::Pin {
            net,
            input,
            is_inverted,
        })
    }

    pub fn pins(&self) -> &[Pin; PINS] {
        &self.pins
    }
}

/// The drivers of `pin` and what they do, if the package has it.
fn driven(
    pin: &Pin,
    number: usize,
    outputs: &[Output],
) -> impl Iterator<Item = (DriverId, Drive)> + use<> {
    let drives = pin.drives(number, outputs);
    pin.pad.into_iter().flat_map(move |pad| pad.drivers.into_iter().zip(drives))
}

/// Change the pin with the number `number`, and have the chip drive it as it
/// says from the time being processed. It stays as it was if the models do not
/// have what it is then set to do.
pub(crate) fn pin_change(
    bus: &mut BusCx,
    number: usize,
    change: impl FnOnce(&mut Pin),
) -> Result<(), Refused> {
    let Pads { pins, outputs, .. } = &mut bus.shared_mut::<Shared>().pads;
    let before = pins[number];
    let mut after = before;
    change(&mut after);
    after.check(number, outputs)?;
    pins[number] = after;
    let drives = driven(&before, number, outputs).zip(driven(&after, number, outputs));
    let changed = drives.filter(|(before, after)| before != after).map(|(_, after)| after);
    for (driver, drive) in changed.collect::<Vec<_>>() {
        bus.drive(driver, drive);
    }
    Ok(())
}

/// Set the IO_MUX_GPIOn_REG of the pin with the number `number`.
pub(crate) fn mux_set(bus: &mut BusCx, number: usize, value: u32) -> Result<(), Refused> {
    pin_change(bus, number, |pin| pin.mux = value & MUX_BITS)?;
    listeners_wake(bus);
    Ok(())
}

/// Set the GPIO_FUNCn_IN_SEL_CFG_REG of the input signal with the number
/// `signal`.
pub(crate) fn input_select_set(bus: &mut BusCx, signal: usize, value: u32) -> Result<(), Refused> {
    let pin = value & IN_SEL;
    if value & SIG_IN_SEL != 0 && pin >= PINS as u32 && pin < ALWAYS_HIGH {
        return Err(Refused::Undefined("an input signal from a pin that the chip does not have"));
    }
    bus.shared_mut::<Shared>().pads.inputs[signal] = value & IN_BITS;
    listeners_wake(bus);
    Ok(())
}

/// Give GPIO18 and GPIO19 to the USB Serial/JTAG, or take them from it.
pub(crate) fn usb_pads_set(bus: &mut BusCx, has_usb: bool) -> Result<(), Refused> {
    for number in USB_PINS {
        pin_change(bus, number, |pin| pin.has_usb = has_usb)?;
    }
    Ok(())
}

/// Have the peripherals that take input signals look where these come from.
fn listeners_wake(bus: &mut BusCx) {
    for address in bus.shared::<Shared>().pads.listeners.clone() {
        bus.peripheral_signal(address, Signal { number: WAKE, data: [0; 2] });
    }
}

/// Set the level of the output signal with the number `signal`, and have the
/// pins follow that it is connected to.
pub(crate) fn output_set(bus: &mut BusCx, signal: usize, level: bool) {
    let Pads { pins, outputs, .. } = &mut bus.shared_mut::<Shared>().pads;
    let before = *outputs;
    outputs[signal].level = level;
    let drives = pins
        .iter()
        .enumerate()
        .flat_map(|(number, pin)| driven(pin, number, &before).zip(driven(pin, number, outputs)));
    let changed = drives.filter(|(before, after)| before != after).map(|(_, after)| after);
    for (driver, drive) in changed.collect::<Vec<_>>() {
        bus.drive(driver, drive);
    }
}

/// Set the output signal with the number `signal`, which is one of the flash's.
/// It has a single pin, as [`select_set`] gives it to no other.
pub(crate) fn flash_output_set(bus: &mut BusCx, signal: usize, output: Output) {
    let Pads { pins, outputs, .. } = &mut bus.shared_mut::<Shared>().pads;
    let number = FLASH_PINS[signal];
    let pin = pins[number];
    let before = driven(&pin, number, outputs);
    outputs[signal] = output;
    let drives = before.zip(driven(&pin, number, outputs));
    let changed = drives.filter(|(before, after)| before != after).map(|(_, after)| after);
    for (driver, drive) in changed {
        bus.drive(driver, drive);
    }
}

/// Have every pin driven as the registers and the signals have it, after a
/// reset of a peripheral alone, which gives the drivers that it used back as
/// they were at power-on.
pub(crate) fn pins_drive(bus: &mut BusCx) {
    let Pads { pins, outputs, .. } = &bus.shared::<Shared>().pads;
    let drives = pins.iter().enumerate().flat_map(|(number, pin)| driven(pin, number, outputs));
    for (driver, drive) in drives.collect::<Vec<_>>() {
        bus.drive(driver, drive);
    }
}

/// Set the GPIO_FUNCn_OUT_SEL_CFG_REG of the pin with the number `number`.
pub(crate) fn select_set(bus: &mut BusCx, number: usize, value: u32) -> Result<(), Refused> {
    let signal = value & OUT_SEL;
    if signal != GPIO {
        let named = OUTPUTS.iter().find(|(n, _)| *n == signal as usize);
        let &(signal, name) = named.ok_or(Refused::Undefined("an output signal without a name"))?;
        if !(U0TXD..=U1DTR).contains(&signal) {
            return Err(Refused::Unmodelled(name));
        }
    }
    pin_change(bus, number, |pin| pin.select = value & SELECT_BITS)
}
