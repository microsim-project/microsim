//! The external interrupt controller, EXTI. RM0016 rev 14, sections 6.6,
//! 6.9.3 and 6.9.4.
//!
//! Each port with an interrupt, A to E, passes EXTI a line: the level of
//! its pin whose external interrupt it enables, or nothing while it enables
//! none (see [`crate::gpio`]). EXTI_CR1 and EXTI_CR2 give each port's
//! sensitivity: falling edge and low level, rising edge, falling edge, or
//! both edges. An edge latches the port's interrupt until the core enters
//! its handler. In the mode of falling edge and low level, a low level
//! requests it too, for as long as it lasts: "if the given level is still
//! present at the end of the interrupt routine, the interrupt remains
//! activated", section 6.2.
//!
//! The sensitivity can only be written at interrupt level 3, section
//! 6.9.3. The core takes care of that, see [`crate::chip`].
//!
//! Not modelled: TLI, which needs an option byte on the 20-pin parts, so
//! that EXTI_CR2.TLIS is only stored.
// TODO: check on hardware whether enabling the interrupt of a pin that is
// already low, or disabling it, makes an edge. The model sees an edge only
// where an enabled pin changes between 0 and 1.

use std::iter;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Level, NetId};

use crate::description::ModelledRegister;

const CR1: u32 = 0x00;
const CR2: u32 = 0x01;

/// The registers the model implements. RM0016 rev 14, table 12.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: CR1, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: CR2, reset: Some(0x00) },
];

/// The ports that have an interrupt, in the order of their sensitivity
/// fields: PAIS to PDIS in EXTI_CR1, PEIS in EXTI_CR2.
pub const PORTS: [&str; 5] = ["PA", "PB", "PC", "PD", "PE"];

/// EXTI_CR2's bits that are not reserved: TLIS and PEIS. Section 6.9.4.
const CR2_BITS: u8 = 0b111;

/// The sensitivity of falling edge and low level, 00.
const FALLING_AND_LOW: u8 = 0b00;
/// Rising edge only, 01.
const RISING: u8 = 0b01;
/// Falling edge only, 10.
const FALLING: u8 = 0b10;

/// EXTI's registers, and what it latched.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    cr1: u8,
    cr2: u8,
    /// The IRQ of each port of [`PORTS`], if it has one.
    irqs: [Option<u32>; 5],
    /// The ports whose edge is latched, one bit each.
    pending: u8,
    /// The ports whose line is low, one bit each.
    low: u8,
}

pub type Exti = Async<Regs>;

/// EXTI at `base`, with the IRQ and line of each port of [`PORTS`] that has
/// an interrupt.
pub fn new(base: u32, irqs: [Option<u32>; 5], lines: [Option<NetId>; 5]) -> Exti {
    let regs = Regs { base, cr1: 0, cr2: 0, irqs, pending: 0, low: 0 };
    // A pulse shorter than a cycle of fMASTER counts.
    Async::new(regs, move |cx| behaviour(cx, lines)).between_edges()
}

/// Latch the edges on the lines, and keep up with their levels.
async fn behaviour(cx: Cx<Regs>, lines: [Option<NetId>; 5]) {
    let level = |line: Option<NetId>| line.map_or(Level::Floating, |net| cx.level(net));
    let mut before = lines.map(level);
    loop {
        let now = lines.map(level);
        cx.regs(|regs| regs.update(before, now));
        before = now;
        let changes = lines.iter().flatten().map(|&net| cx.changed(net));
        first(iter::once(cx.written()).chain(changes)).await;
    }
}

impl Regs {
    /// The sensitivity of port `port` of [`PORTS`].
    fn sensitivity(&self, port: usize) -> u8 {
        match port {
            4 => self.cr2 & 0b11,
            _ => self.cr1 >> (2 * port) & 0b11,
        }
    }

    /// The lines went from the levels `before` to `now`.
    fn update(&mut self, before: [Level; 5], now: [Level; 5]) {
        for port in 0..PORTS.len() {
            let bit = 1 << port;
            let falling = before[port] == Level::High && now[port] == Level::Low;
            let rising = before[port] == Level::Low && now[port] == Level::High;
            let edge = match self.sensitivity(port) {
                FALLING_AND_LOW | FALLING => falling,
                RISING => rising,
                _ => falling || rising,
            };
            if edge {
                self.pending |= bit;
            }
            self.low = if now[port] == Level::Low { self.low | bit } else { self.low & !bit };
        }
    }
}

/// An access wider than a byte.
const WIDE: PeripheralFault =
    PeripheralFault::Unmodelled { what: "an access to EXTI wider than a byte" };

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(WIDE);
        }
        match addr - self.base {
            CR1 => Ok(self.cr1.into()),
            CR2 => Ok(self.cr2.into()),
            _ => Err(PeripheralFault::BadDataAddress { addr }),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return Err(WIDE);
        }
        let value = value as u8;
        match addr - self.base {
            CR1 => self.cr1 = value,
            CR2 if value & !CR2_BITS != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "setting a reserved bit of EXTI_CR2",
                });
            }
            CR2 => self.cr2 = value,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        let mut lines = 0;
        for (port, irq) in self.irqs.iter().enumerate() {
            let Some(irq) = irq else { continue };
            let bit = 1 << port;
            let low = self.sensitivity(port) == FALLING_AND_LOW && self.low & bit != 0;
            if self.pending & bit != 0 || low {
                lines |= 1 << irq;
            }
        }
        lines
    }

    /// Entering a port's handler clears its latched edge.
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        let Some(port) = self.irqs.iter().position(|&irq| irq == Some(vector)) else {
            return false;
        };
        let pending = self.pending;
        self.pending &= !(1 << port);
        self.pending != pending
    }
}
