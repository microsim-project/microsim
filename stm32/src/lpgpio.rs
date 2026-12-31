//! The low-power GPIO of the STM32U5, which the LPDMA reaches down to Stop 2
//! mode: RM0456 rev 7 chapter 14.
//!
//! LPGPIO1 has 16 lines, P0 to P15, each of which is a pin's alternate function
//! AF11. A line in output mode drives its pin through the port, "open-drain or
//! push-pull depending on GPIO configuration" (DS14216 rev 5 section 3.14).
//! One in input mode leaves it to the port's pull.
//!
//! LPGPIO_IDR reads the pins that select the function, in either mode, as a
//! port's IDR does: a floating one that something on the board is connected to
//! is a finding, and one at a level that nobody knows always is. A line whose
//! pin does not select the function reads 0.
//!
//! With TrustZone on, a line is secure as its pin is, and `crate::trustzone`
//! hides its bits from Non-secure code (section 14.3.5).
//!
//! Not modelled, and a fault: an access with the clock disabled in RCC. The
//! accesses of the LPDMA in Stop mode need RCC_SRDAMR's LPGPIO1AMEN: see
//! [`crate::dma::u5`].
// TODO: measure on hardware: what LPGPIO_IDR reads for a line in output mode,
// and for one whose pin does not select the function.

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{Finding, PeripheralFault};

use crate::gate::Gate;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Pin, Shared,
};

pub mod reg {
    pub const MODER: u32 = 0x00;
    pub const IDR: u32 = 0x10;
    pub const ODR: u32 = 0x14;
    pub const BSRR: u32 = 0x18;
    pub const BRR: u32 = 0x28;
}

/// The registers, with the reset values of section 14.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "MODER", offset: reg::MODER, reset: Some(0) },
    ModelledRegister { name: "IDR", offset: reg::IDR, reset: Some(0) },
    ModelledRegister { name: "ODR", offset: reg::ODR, reset: Some(0) },
    ModelledRegister { name: "BSRR", offset: reg::BSRR, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
];

/// The lines' signals.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("P0", Direction::Both),
    ("P1", Direction::Both),
    ("P2", Direction::Both),
    ("P3", Direction::Both),
    ("P4", Direction::Both),
    ("P5", Direction::Both),
    ("P6", Direction::Both),
    ("P7", Direction::Both),
    ("P8", Direction::Both),
    ("P9", Direction::Both),
    ("P10", Direction::Both),
    ("P11", Direction::Both),
    ("P12", Direction::Both),
    ("P13", Direction::Both),
    ("P14", Direction::Both),
    ("P15", Direction::Both),
];

/// How many lines it has.
const LINES: usize = SIGNALS.len();

/// A pin that can have a line as its alternate function.
#[derive(Clone, Copy, Debug)]
struct LinePin {
    line: usize,
    port: char,
    gpio: usize,
    af: u8,
}

/// The low-power GPIO.
pub struct Lpgpio {
    base: u32,
    names: Names,
    gate: Gate,
    pins: Vec<LinePin>,
    /// The drivers of the lines' signals, and what they were last asked to do.
    drivers: [DriverId; LINES],
    driven: [Drive; LINES],
    /// LPGPIO_MODER and LPGPIO_ODR, a bit for each line.
    moder: u16,
    odr: u16,
}

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let signal = |line| format!("{name}_P{line}");
    let pins = (0..LINES).flat_map(|line| {
        let signal = signal(line);
        let routes = chip.routes.iter().filter(move |route| route.signal == signal);
        routes.map(move |route| {
            let mut pad = route.pin.strip_prefix('P').expect("a pad of a port").chars();
            let port = pad.next().expect("a port's letter");
            let gpio = pad.as_str().parse().expect("a GPIO's number");
            LinePin { line, port, gpio, af: route.af }
        })
    });
    let pins = pins.collect();
    let drivers = std::array::from_fn(|line| {
        let net = cx.signal(&signal(line));
        cx.sim.driver_add(net, Electrical::PLACEHOLDER)
    });
    let lpgpio = Lpgpio {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        pins,
        drivers,
        driven: [Drive::HighZ; LINES],
        moder: 0,
        odr: 0,
    };
    cx.add(description, lpgpio);
}

impl Lpgpio {
    fn clock_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.gate.is_on(cx) {
            Ok(())
        } else {
            Err(PeripheralFault::Unmodelled {
                what: "LPGPIO1 with its clock disabled in RCC_AHB3ENR",
            })
        }
    }

    /// LPGPIO_IDR.
    fn idr(&self, cx: &mut BusCx) -> u32 {
        const BY: &str = "the LPGPIO's input data register";
        let time = cx.time();
        let mut value = 0;
        for &LinePin { line, port, gpio, af } in &self.pins {
            // Non-secure code does not look at a secure pin.
            let secure = cx.shared::<Shared>().u5.aware.secure_pins(port);
            if !cx.rights().secure && secure >> gpio & 1 != 0 {
                continue;
            }
            let inputs = &cx.shared::<Shared>().inputs[&port];
            if !inputs.has_function(gpio, af) {
                continue;
            }
            let Pin { net, input } = inputs.pins[gpio];
            match cx.nets.reading_at(input, time) {
                Level::High => value |= 1 << line,
                Level::Floating if cx.nets.component_count(net) > 1 => {
                    cx.report(Finding::floating_input(net, time, BY));
                }
                Level::Unknown | Level::Conflict => {
                    cx.report(Finding::unknown_input(net, time, BY));
                }
                Level::Low | Level::Floating => {}
            }
        }
        value
    }

    /// Drive the lines as the registers say.
    fn drive(&mut self, cx: &mut BusCx) {
        for (line, (driver, driven)) in self.drivers.iter().zip(&mut self.driven).enumerate() {
            let drive = match (self.moder >> line & 1, self.odr >> line & 1) {
                (0, _) => Drive::HighZ,
                (_, 0) => Drive::Low,
                _ => Drive::High,
            };
            if std::mem::replace(driven, drive) != drive {
                cx.drive(*driver, drive);
            }
        }
    }
}

/// Section 14.4: "The peripheral registers can be written in word, half-word or
/// byte mode."
impl MemoryMapped for Lpgpio {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.clock_check(cx)?;
        let offset = addr - self.base;
        let value = match offset & !3 {
            reg::MODER => self.moder.into(),
            reg::IDR => self.idr(cx),
            reg::ODR => self.odr.into(),
            // "A read to these bits returns zero."
            reg::BSRR | reg::BRR => 0,
            _ => return Err(self.names.no_model(offset)),
        };
        Ok(value >> (8 * (offset & 3)) & mask(size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.clock_check(cx)?;
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        let (value, mask) = ((value & mask(size)) << shift, mask(size) << shift);
        let merge = |old: u16| old & !(mask as u16) | value as u16;
        match offset & !3 {
            reg::MODER => self.moder = merge(self.moder),
            reg::IDR => {}
            reg::ODR => self.odr = merge(self.odr),
            // "If both BSy and BRy are set, BSy has priority."
            reg::BSRR => self.odr = self.odr & !((value >> 16) as u16) | value as u16,
            reg::BRR => self.odr &= !(value as u16),
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

fn mask(size: Size) -> u32 {
    match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    }
}

impl Peripheral for Lpgpio {
    fn poll(&mut self, cx: &mut BusCx) {
        self.drive(cx);
    }

    fn reset(&mut self, _cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.reset_alone(cx)
    }

    fn reset_alone(&mut self, _cx: &mut BusCx) -> Result<(), PeripheralFault> {
        (self.moder, self.odr) = (0, 0);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
