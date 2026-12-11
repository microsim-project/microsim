//! Reset and clock control, as on the STM32C0: RM0490, section "Reset and
//! clock control (RCC)".
//!
//! Only what the first firmware needs: the clock control register reads
//! as it does after reset, and RCC_IOPENR switches the GPIO ports' clocks.
//! Every other register is a fault for now.

use microsim_core::Fault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Size};

use crate::gate::Gate;
use crate::{Context, Description, PeripheralDescription};

const CR: u32 = 0x00;
const IOPENR: u32 = 0x34;

/// RCC_CR after reset: HSI48 on and ready (HSION, HSIRDY), divided by 4
/// (HSIDIV = 0b010), so the core runs at 12 MHz.
// TODO: check against RM0490.
const CR_RESET: u32 = 0x0000_1500;

pub struct Rcc {
    base: u32,
    iopenr: u32,
    /// The gates of each enable register: offset, bit, gate.
    gates: Vec<(u32, u8, Gate)>,
}

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let gates = chip.gates.iter().map(|&(offset, bit, name)| (offset, bit, cx.gate(name))).collect();
    let rcc = Rcc { base: description.base, iopenr: 0, gates };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(description.name, description.base, last, rcc);
}

impl Rcc {
    /// The bits of an enable register that have a gate behind them.
    fn implemented(&self, offset: u32) -> u32 {
        self.gates.iter().filter(|&&(at, _, _)| at == offset).fold(0, |bits, &(_, bit, _)| bits | 1 << bit)
    }
}

impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, Fault> {
        if size != Size::Word {
            return Err(Fault::Unmodelled { what: "a byte or halfword access to RCC" });
        }
        match addr - self.base {
            CR => Ok(CR_RESET),
            IOPENR => Ok(self.iopenr),
            _ => Err(Fault::Unmodelled { what: "this RCC register" }),
        }
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, _: &mut BusCx) -> Result<(), Fault> {
        if size != Size::Word {
            return Err(Fault::Unmodelled { what: "a byte or halfword access to RCC" });
        }
        match addr - self.base {
            IOPENR => {
                // TODO: check on hardware how many cycles pass before a
                // newly clocked peripheral can be accessed. The model
                // allows it at once.
                self.iopenr = value & self.implemented(IOPENR);
                for (offset, bit, gate) in &self.gates {
                    if *offset == IOPENR {
                        gate.set(self.iopenr >> bit & 1 != 0);
                    }
                }
                Ok(())
            }
            _ => Err(Fault::Unmodelled { what: "this RCC register" }),
        }
    }
}

/// Nothing here changes over time yet.
impl Peripheral for Rcc {
    fn poll(&mut self, _: &mut BusCx) {}
}
