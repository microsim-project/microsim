//! Reset and clock control, as on the STM32C0: RM0490, section 6.
//!
//! The clock configuration stays as it is after reset: HSISYS (HSI48
//! divided by 4) drives SYSCLK, HCLK and PCLK at 12 MHz. RCC_CR and
//! RCC_CFGR read their reset values, and a write that would change them
//! is a fault for now. The peripheral clock enable registers switch the
//! clock gates of the peripherals, from [`Description::gates`].
//!
//! Every other register is a fault.

use microsim_core::Fault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Size};

use crate::gate::Gate;
use crate::{Context, Description, PeripheralDescription};

const CR: u32 = 0x00;
const CFGR: u32 = 0x08;

/// RCC_CR after a power-on reset (RM0490 section 6.4.1): HSI48 on and
/// ready (HSION, HSIRDY), HSIDIV = 4, HSIKERDIV = 3.
const CR_RESET: u32 = 0x0000_1540;

/// The bits of RCC_CR that software writes (the rest are status bits or
/// reserved): CSSON, HSEBYP, HSEON, HSIDIV, HSIKERON, HSION, HSIKERDIV.
/// SYSDIV is reserved on the C031.
const CR_WRITABLE: u32 = 0x000D_3BE0;

/// RCC_CFGR after reset: HSISYS as SYSCLK, no prescalers, no clock
/// outputs.
const CFGR_RESET: u32 = 0;

/// The bits of RCC_CFGR that software writes: all but SWS and the
/// reserved ones. MCOPRE[3] and MCO2PRE[3] are reserved on the C031.
const CFGR_WRITABLE: u32 = 0x7777_7F07;

/// A peripheral clock enable register and the gates behind its bits.
struct Enable {
    offset: u32,
    value: u32,
    /// The bits that exist on this chip.
    mask: u32,
    gates: Vec<(u8, &'static str, Gate)>,
}

pub struct Rcc {
    base: u32,
    enables: Vec<Enable>,
}

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let rcc = Rcc { base: description.base, enables: enables(chip, cx) };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(description.name, description.base, last, rcc);
}

/// The enable registers of `chip`, in their reset state, with the gates
/// from `cx`.
fn enables(chip: &Description, cx: &Context) -> Vec<Enable> {
    let mut enables: Vec<Enable> = vec![];
    for gate in chip.gates {
        let index = match enables.iter().position(|enable| enable.offset == gate.register) {
            Some(index) => index,
            None => {
                enables.push(Enable { offset: gate.register, value: 0, mask: 0, gates: vec![] });
                enables.len() - 1
            }
        };
        let enable = &mut enables[index];
        enable.mask |= 1 << gate.bit;
        if gate.reset {
            enable.value |= 1 << gate.bit;
        }
        enable.gates.push((gate.bit, gate.peripheral, cx.gate(gate.peripheral)));
    }
    enables
}

/// The bits of a register that an access of `size` at byte `offset & 3`
/// covers, and how far its value is shifted.
fn lanes(offset: u32, size: Size) -> (u32, u32) {
    let shift = 8 * (offset & 3);
    let mask = match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    };
    (mask << shift, shift)
}

impl Rcc {
    fn register(&self, offset: u32) -> Result<u32, Fault> {
        match offset {
            CR => Ok(CR_RESET),
            CFGR => Ok(CFGR_RESET),
            _ => match self.enables.iter().find(|enable| enable.offset == offset) {
                Some(enable) => Ok(enable.value),
                None => Err(Fault::Unmodelled { what: "this RCC register" }),
            },
        }
    }
}

/// RCC takes byte, halfword and word accesses, except RCC_CR, which takes
/// no byte accesses (RM0490 section 6.4).
impl MemoryMapped for Rcc {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, Fault> {
        let offset = addr - self.base;
        if offset & !3 == CR && size == Size::Byte {
            return Err(Fault::Unmodelled { what: "a byte access to RCC_CR, which the bus does not support" });
        }
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, _: &mut BusCx) -> Result<(), Fault> {
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let value = value << shift;
        match offset & !3 {
            CR => {
                if size == Size::Byte {
                    return Err(Fault::Unmodelled { what: "a byte access to RCC_CR, which the bus does not support" });
                }
                if (value ^ CR_RESET) & mask & CR_WRITABLE != 0 {
                    return Err(Fault::Unmodelled { what: "changing the clock configuration in RCC_CR" });
                }
            }
            CFGR => {
                if (value ^ CFGR_RESET) & mask & CFGR_WRITABLE != 0 {
                    return Err(Fault::Unmodelled { what: "changing the clock configuration in RCC_CFGR" });
                }
            }
            register => {
                let Some(enable) = self.enables.iter_mut().find(|enable| enable.offset == register) else {
                    return Err(Fault::Unmodelled { what: "this RCC register" });
                };
                let new = (enable.value & !mask) | (value & mask);
                if new & !enable.mask != 0 {
                    return Err(Fault::Unmodelled { what: "setting a reserved bit in an RCC clock enable register" });
                }
                // TODO: check on hardware how many cycles pass before a
                // newly clocked peripheral can be accessed. The model
                // allows it at once.
                for (bit, peripheral, gate) in &enable.gates {
                    let on = new >> bit & 1 != 0;
                    if *peripheral == "FLASH" && !on {
                        // RM0490 section 6.4.13: FLASHEN "can only be
                        // cleared when the flash memory is in power down
                        // mode".
                        return Err(Fault::Unmodelled { what: "stopping the flash memory's clock" });
                    }
                    gate.set(on);
                }
                enable.value = new;
            }
        }
        Ok(())
    }
}

/// Nothing here changes over time yet.
impl Peripheral for Rcc {
    fn poll(&mut self, _: &mut BusCx) {}
}

#[cfg(test)]
mod tests {
    use microsim_arm::Config;
    use microsim_arm::mcu::Builder;
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::c0::STM32C031;

    struct Bench {
        sim: Sim,
        rcc: Rcc,
        clock: Clock,
        gates: Vec<(&'static str, Gate)>,
    }

    fn bench() -> Bench {
        let mut sim = Sim::new();
        let mut builder = Builder::new(Config::cortex_m0plus(), 12_000_000);
        let cx = Context::new(&mut sim, &mut builder, STM32C031.gates);
        let gates = ["GPIOA", "USART1", "USART2", "FLASH"].map(|name| (name, cx.gate(name))).to_vec();
        let rcc = Rcc { base: 0x4002_1000, enables: enables(&STM32C031, &cx) };
        Bench { sim, rcc, clock: Clock::new(12_000_000), gates }
    }

    impl Bench {
        fn read(&mut self, offset: u32, size: Size) -> Result<u32, Fault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects);
            self.rcc.read(self.rcc.base + offset, size, &mut cx)
        }

        fn write(&mut self, offset: u32, size: Size, value: u32) -> Result<(), Fault> {
            let mut effects = vec![];
            let mut cx = BusCx::new(1, self.sim.nets(), &self.clock, &mut effects);
            self.rcc.write(self.rcc.base + offset, size, value, &mut cx)
        }

        fn gate(&self, name: &str) -> bool {
            self.gates.iter().find(|(n, _)| *n == name).unwrap().1.is_on()
        }
    }

    /// RM0490 section 6.4: reset values of CR, CFGR and the enable
    /// registers. Only FLASHEN is set.
    #[test]
    fn registers_start_with_their_reset_values() {
        let mut b = bench();
        assert_eq!(b.read(CR, Size::Word), Ok(0x0000_1540));
        assert_eq!(b.read(CFGR, Size::Word), Ok(0));
        assert_eq!(b.read(0x34, Size::Word), Ok(0));
        assert_eq!(b.read(0x38, Size::Word), Ok(0x0000_0100));
        assert_eq!((b.read(0x3C, Size::Word), b.read(0x40, Size::Word)), (Ok(0), Ok(0)));
        assert!(b.gate("FLASH") && !b.gate("USART1") && !b.gate("USART2") && !b.gate("GPIOA"));
    }

    #[test]
    fn enable_bits_switch_their_gates_and_nothing_else() {
        let mut b = bench();
        b.write(0x3C, Size::Word, 1 << 17).unwrap();
        assert!(b.gate("USART2") && !b.gate("USART1"));
        b.write(0x40, Size::Word, 1 << 14).unwrap();
        assert!(b.gate("USART1"));
        b.write(0x3C, Size::Word, 0).unwrap();
        assert!(!b.gate("USART2") && b.gate("USART1"));
    }

    /// Byte and halfword writes change only their lanes.
    #[test]
    fn narrow_accesses_touch_only_their_bytes() {
        let mut b = bench();
        b.write(0x40, Size::Word, 1 << 0).unwrap(); // SYSCFGEN
        b.write(0x41, Size::Byte, 1 << 6).unwrap(); // USART1EN, bit 14
        assert_eq!(b.read(0x40, Size::Word), Ok(1 << 14 | 1));
        assert_eq!(b.read(0x41, Size::Byte), Ok(1 << 6));
        assert!(b.gate("USART1"));
        assert_eq!(b.read(CR + 2, Size::Half), Ok(0));
        assert_eq!(b.read(CR, Size::Half), Ok(0x1540));
    }

    #[test]
    fn unmodelled_writes_are_refused() {
        let mut b = bench();
        assert!(b.write(0x3C, Size::Word, 1 << 18).is_err(), "USART3EN does not exist on the C031");
        assert!(b.write(0x38, Size::Word, 0).is_err(), "stopping the flash clock");
        assert!(b.write(CR, Size::Word, 0x0000_0540).is_err(), "HSIDIV = 1");
        assert!(b.write(CR, Size::Byte, 0x40).is_err(), "byte access to CR");
        assert!(b.write(CFGR, Size::Word, 0b100 << 12).is_err(), "PCLK = HCLK / 2");
        assert!(b.read(0x04, Size::Word).is_err(), "ICSCR holds a factory value");
        // Writing what is already there is fine.
        assert_eq!(b.write(CR, Size::Word, 0x0000_1540 | 1 << 10), Ok(()));
        assert_eq!(b.write(CFGR, Size::Word, 0), Ok(()));
    }
}
