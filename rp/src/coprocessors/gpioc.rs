//! The GPIO coprocessor of the RP2350, the GPIOC: section 3.6.1 of its
//! datasheet.
//!
//! Each of its instructions is an access of the SIO's registers for the pins,
//! or of the two for GPIO0 to 31 and for the others at once.
//!
//! "Any combinations not listed in the preceding tables are reserved for future
//! use", and stop the run. So does the number of a bit or register past the
//! last.

#[cfg(test)]
mod tests;

use microsim_arm::v8m::{Context, Coprocessor, Instruction, Operation, Outcome};
use microsim_core::ComponentFault;

/// The SIO's registers GPIO_IN and GPIO_OUT. GPIO_OE and the registers that
/// write it follow those of GPIO_OUT, and each is followed by the one for the
/// pins from GPIO32 on.
const GPIO_IN: u32 = 0xD000_0004;
const GPIO_OUT: u32 = 0xD000_0010;
const TO_OE: u32 = 0x20;
const TO_HIGH: u32 = 4;

/// What bits 1:0 of opc1 have a write do (section 3.6.1.6).
#[derive(Clone, Copy)]
enum Write {
    Put,
    Xor,
    Set,
    Clear,
}

impl Write {
    fn new(opc1: u8) -> Write {
        match opc1 & 3 {
            0 => Write::Put,
            1 => Write::Xor,
            2 => Write::Set,
            _ => Write::Clear,
        }
    }

    /// Where the register is that does so to the one at `base`.
    fn register(self, base: u32) -> u32 {
        base + match self {
            Write::Put => 0x00,
            Write::Set => 0x08,
            Write::Clear => 0x10,
            Write::Xor => 0x18,
        }
    }

    /// Do so to both registers with these values.
    fn both(self, base: u32, [low, high]: [u32; 2]) -> Outcome {
        let register = self.register(base);
        Outcome::Store([Some((register, low)), Some((register + TO_HIGH, high))])
    }

    /// Do so to bit `number` of the two.
    fn bit(self, base: u32, number: u32) -> Option<Outcome> {
        let bit = 1 << (number % 32);
        let register = self.register(base) + high(number / 32)?;
        Some(Outcome::Store([Some((register, bit)), None]))
    }
}

/// From the register for the pins up to GPIO31 to that with this index.
fn high(index: u32) -> Option<u32> {
    (index < 2).then_some(index * TO_HIGH)
}

/// The group of registers that bits 3:2 of CRm name.
fn group(crm: u8) -> Option<u32> {
    match crm >> 2 {
        0 => Some(GPIO_OUT),
        1 => Some(GPIO_OUT + TO_OE),
        2 => Some(GPIO_IN),
        _ => None,
    }
}

/// The accesses that an instruction makes, or `None` if the datasheet does not
/// list it.
fn accesses(operation: Operation) -> Option<Outcome> {
    match operation {
        // Tables 109 and 110, a single register.
        Operation::Mcr {
            opc1: opc1 @ 0..=3,
            crn: 0,
            crm: crm @ (0 | 1 | 4 | 5),
            opc2: 0,
            value,
        } => {
            let register = Write::new(opc1).register(group(crm)?) + high(u32::from(crm & 1))?;
            Some(Outcome::Store([Some((register, value)), None]))
        }
        // Table 111, unconditionally.
        Operation::Mcr { opc1: opc1 @ 5..=7, crn: 0, crm: crm @ (0 | 4), opc2: 0, value } => {
            Write::new(opc1).bit(group(crm)?, value)
        }
        Operation::Mcrr { opc1, crm: crm @ (0 | 4), values } => {
            let (base, [value, second]) = (group(crm)?, values);
            match opc1 {
                0..=3 => Some(Write::new(opc1).both(base, values)),
                // Table 111, by bit 0 of Rt2.
                4 if second & 1 != 0 => Write::Set.bit(base, value),
                4 => Write::Clear.bit(base, value),
                5..=7 => {
                    let store = Write::new(opc1).bit(base, value)?;
                    Some(if second & 1 != 0 { store } else { Outcome::Done([0; 2]) })
                }
                // Table 112.
                8..=11 => {
                    let register = Write::new(opc1).register(base) + high(second)?;
                    Some(Outcome::Store([Some((register, value)), None]))
                }
                _ => None,
            }
        }
        // Table 113.
        Operation::Mrc { opc1: 0, crn: 0, crm, opc2: 0, .. } if crm & 2 == 0 => {
            Some(Outcome::Load([group(crm)? + high(u32::from(crm & 1))?, 0]))
        }
        Operation::Mrrc { opc1: 0, crm } if crm & 3 == 0 => {
            let register = group(crm)?;
            Some(Outcome::Load([register, register + TO_HIGH]))
        }
        _ => None,
    }
}

/// The coprocessor.
#[derive(Debug)]
pub(crate) struct Gpioc;

impl Coprocessor for Gpioc {
    /// It has no state.
    fn reset(&mut self) {}

    fn execute(
        &mut self,
        Instruction { second, operation }: Instruction,
        Context { rights, pc, .. }: Context,
    ) -> Result<Outcome, ComponentFault> {
        let Some(outcome) = accesses(operation).filter(|_| !second) else {
            let what = "a reserved instruction of the GPIO coprocessor, or one for a pin past 63";
            return Err(ComponentFault::Unsupported { pc, what });
        };
        // "GPIOs not granted for Non-secure use will ignore writes from the
        // Non-secure state, and read back as zero": ACCESSCTRL's GPIO_NSMASK0
        // and GPIO_NSMASK1 grant none after reset, and have no model.
        Ok(if rights.secure { outcome } else { Outcome::Done([0; 2]) })
    }
}
