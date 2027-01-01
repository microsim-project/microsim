//! AFIO, which maps the peripherals' signals to pins: reference manual V1.9
//! section 7.3.2.
//!
//! AFIO_PCFR1 also says what has three of the pads. PD1 is the debug
//! interface's SWIO until SWCFG is 100, and PA1 and PA2 are the HSE's while
//! PA1PA2_RM is set. The ports leave such a pad alone: see [`crate::gpio`].
//!
//! A field for each peripheral selects one of its mappings to pins. The ports
//! follow the fields on signals of their own (see [`REMAPS`]).
//! TIM1_IREMAP gives TIM1 the LSI as the input of channel 1. The channel is on
//! no pin then, also as an output (the note under table 7-8).
//! AFIO_EXTICR gives each line of EXTI its port: see [`crate::exti`].
//!
//! Not modelled, and a fault: the values of SWCFG that are "Invalid", the value
//! 01 of a field of AFIO_EXTICR, moving a line that EXTI watches to another
//! port, as the manual does not say whether that is an edge, reserved bits,
//! clearing PA1PA2_RM while the HSE runs, and accesses other than words, as
//! AFIO "must be operated as words".

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_stm32::gate::Gate;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, Taken,
};

use crate::rcc::word_check;

const PCFR1: u32 = 0x04;
const EXTICR: u32 = 0x08;

/// The registers the model implements.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "PCFR1", offset: PCFR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR", offset: EXTICR, reset: Some(0) },
];

// AFIO_PCFR1, section 7.3.2.1.
const PA1PA2_RM: u32 = 1 << 15;
const SWCFG: u32 = 0b111 << 24;
const SWCFG_OFF: u32 = 0b100 << 24;
/// The bit of AFIO_PCFR1 that is TIM1_IREMAP.
pub const TIM1_IREMAP: u32 = 23;

/// The peripherals and the single signals that AFIO_PCFR1 maps to pins, with
/// the bits of the field of each, the low one first: SPI1_RM, I2C1_RM and
/// I2C1REMAP1, USART1_RM and USART1_RM1, TIM1_RM, TIM2_RM, ADC_ETRGINJ_RM and
/// ADC_ETRGREG_RM.
pub const REMAPS: [(&str, &[u32]); 7] = [
    ("SPI1", &[0]),
    ("I2C1", &[1, 22]),
    ("USART1", &[2, 21]),
    ("TIM1", &[6, 7]),
    ("TIM2", &[8, 9]),
    ("ADC1_AETR2", &[17]),
    ("ADC1_AETR", &[18]),
];

/// The bits of all of [`REMAPS`], and TIM1_IREMAP.
const REMAP_BITS: u32 = 0b111 | 0b1111 << 6 | 0b11 << 17 | 0b111 << 21;

/// The signal that has bit `bit` of AFIO_PCFR1, TIM1_IREMAP or one of
/// [`REMAPS`].
pub fn remap_signal(bit: u32) -> String {
    format!("AFIO_PCFR1_{bit}")
}

/// The lines of EXTI that AFIO_EXTICR has a port for.
const LINES: usize = 8;

/// The signal that is high while the debug interface has PD1.
pub const SWIO_TAKEN: &str = "AFIO_SWIO_TAKEN";
/// The signal that is high while the HSE has PA1 and PA2.
pub const HSE_TAKEN: &str = "AFIO_HSE_TAKEN";

/// The pads that the signal `signal` is about, by their port and the numbers of
/// their GPIOs.
pub const TAKEN: [(&str, Taken, char, &[usize]); 2] =
    [(SWIO_TAKEN, Taken::Debug, 'D', &[1]), (HSE_TAKEN, Taken::Hse, 'A', &[1, 2])];

#[derive(Clone)]
struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    pcfr1: u32,
    exticr: u32,
    /// The drivers of the signals of [`TAKEN`].
    taken: [DriverId; 2],
    /// The drivers of the signals of [`remap_signal`], with the bit that each
    /// has.
    remaps: Vec<(DriverId, u32)>,
}

/// Whether the owner of the pads of each of [`TAKEN`] has them.
fn taken(pcfr1: u32) -> [bool; 2] {
    [pcfr1 & SWCFG != SWCFG_OFF, pcfr1 & PA1PA2_RM != 0]
}

/// Add AFIO.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let taken = TAKEN.map(|(signal, ..)| {
        let net = cx.signal(signal);
        cx.sim.driver_add(net, Electrical::PLACEHOLDER)
    });
    let bits = REMAPS.iter().flat_map(|(_, bits)| *bits).chain(&[TIM1_IREMAP]);
    let remaps = bits.map(|&bit| {
        let net = cx.signal(&remap_signal(bit));
        (cx.sim.driver_add(net, Electrical::PLACEHOLDER), bit)
    });
    let remaps = remaps.collect();
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        pcfr1: 0,
        exticr: 0,
        taken,
        remaps,
    };
    cx.add(description, Async::new(regs, behaviour));
}

/// Tell the ports which pads they do not have, and which signals the others
/// carry, after each write.
async fn behaviour(cx: Cx<Regs>) {
    let remaps = cx.regs(|regs| regs.remaps.clone());
    loop {
        let (pcfr1, drivers) = cx.regs(|regs| (regs.pcfr1, regs.taken));
        for (driver, taken) in drivers.into_iter().zip(taken(pcfr1)) {
            cx.drive(driver, if taken { Drive::High } else { Drive::Low });
        }
        for &(driver, bit) in &remaps {
            cx.drive(driver, if pcfr1 >> bit & 1 != 0 { Drive::High } else { Drive::Low });
        }
        cx.written().await;
    }
}

impl Regs {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("AFIO with its clock disabled in RCC");
        }
        word_check(size)
    }

    /// Take a new AFIO_PCFR1.
    fn pcfr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(REMAP_BITS | PA1PA2_RM | SWCFG) != 0 {
            return refused("setting a reserved bit in AFIO_PCFR1");
        }
        if value & SWCFG > SWCFG_OFF {
            return refused("an invalid SWCFG in AFIO_PCFR1");
        }
        if value & PA1PA2_RM == 0 && cx.shared::<Shared>().hse.is_some() {
            return refused("clearing AFIO_PCFR1's PA1PA2_RM while HSEON is set");
        }
        self.pcfr1 = value;
        self.taken_publish(cx);
        Ok(())
    }

    /// Take a new AFIO_EXTICR, section 7.3.2.2, which has two bits for each
    /// line, and give EXTI's lines their ports.
    fn exticr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value > 0xFFFF {
            return refused("setting a reserved bit in AFIO_EXTICR");
        }
        let port = |line: usize| value >> (2 * line) & 0b11;
        if (0..LINES).any(|line| port(line) == 0b01) {
            return refused("a port B, which the chip does not have, in AFIO_EXTICR");
        }
        let moved = (0..LINES).filter(|line| (value ^ self.exticr) >> (2 * line) & 0b11 != 0);
        let shared = cx.shared::<Shared>();
        if moved.fold(0, |lines, line| lines | 1 << line) & shared.exti_watched != 0 {
            return refused("moving an EXTI line with an edge selected to another port");
        }
        self.exticr = value;
        // What is shared has four bits for each line, as SYSCFG_EXTICRx of an
        // STM32 does.
        let ports = |first: usize| (0..4).fold(0, |all, i| all | port(first + i) << (4 * i));
        let exticr = [ports(0), ports(4), 0, 0];
        if exticr != shared.exticr {
            cx.shared_mut::<Shared>().exticr = exticr;
        }
        Ok(())
    }

    /// Tell the ports' inputs what has the pads.
    fn taken_publish(&self, cx: &mut BusCx) {
        let inputs = &mut cx.shared_mut::<Shared>().inputs;
        for ((_, by, port, pins), taken) in TAKEN.into_iter().zip(taken(self.pcfr1)) {
            let port = inputs.get_mut(&port).expect("the chip has the port");
            for &pin in pins {
                port.reserved[pin] = taken.then_some(by);
            }
        }
    }
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        match addr - self.base {
            PCFR1 => Ok(self.pcfr1),
            EXTICR => Ok(self.exticr),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        match addr - self.base {
            PCFR1 => self.pcfr1_write(value, cx),
            EXTICR => self.exticr_write(value, cx),
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.pcfr1_write(initial.pcfr1, cx)?;
        self.exticr_write(initial.exticr, cx)
    }
}

#[cfg(test)]
mod tests;
