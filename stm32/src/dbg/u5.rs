//! DBGMCU, the MCU debug component of the STM32U5: RM0456 rev 7 section 75.12.
//!
//! It does what the DBG of the STM32C0 does (see [`dbg`](super)), with a
//! freeze register for each bus and the identity registers of a CoreSight
//! component. It is on the core's private peripheral bus, at 0xE004_4000, so
//! only privileged code reaches it. It has no clock enable.
//!
//! Only a power-on reset clears its registers: "not reset by a system reset,
//! only by a power-on reset" (section 75.12.4).
//!
//! Not modelled, and a fault: the trace port, with TRACE_IOEN and TRACE_EN,
//! which access ports are open, in DBGMCU_SR, the authentication that a
//! regression of the readout protection takes, reserved bits, and accesses
//! narrower than a word, of which the manual says nothing.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::{DBG_STANDBY, DBG_STOP, REV_ID, deep_sleep_refuse};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription};

pub mod reg {
    pub const IDCODE: u32 = 0x00;
    pub const CR: u32 = 0x04;
    pub const APB1LFZR: u32 = 0x08;
    pub const APB1HFZR: u32 = 0x0C;
    pub const APB2FZR: u32 = 0x10;
    pub const APB3FZR: u32 = 0x14;
    pub const AHB1FZR: u32 = 0x20;
    pub const AHB3FZR: u32 = 0x28;
    pub const SR: u32 = 0xFC;
    pub const DBG_AUTH_HOST: u32 = 0x100;
    pub const DBG_AUTH_DEVICE: u32 = 0x104;
    pub const PIDR4: u32 = 0xFD0;
    pub const PIDR0: u32 = 0xFE0;
    pub const PIDR1: u32 = 0xFE4;
    pub const PIDR2: u32 = 0xFE8;
    pub const PIDR3: u32 = 0xFEC;
    pub const CIDR0: u32 = 0xFF0;
    pub const CIDR1: u32 = 0xFF4;
    pub const CIDR2: u32 = 0xFF8;
    pub const CIDR3: u32 = 0xFFC;
}

// DBGMCU_CR. Its DBG_STOP and DBG_STANDBY are those of the C0.
pub const TRACE_IOEN: u32 = 1 << 4;
pub const TRACE_EN: u32 = 1 << 5;
/// Which pins the trace port takes. It does nothing without TRACE_IOEN.
pub const TRACE_MODE: u32 = 0b11 << 6;

/// A freeze register, whose bits stop a counter while a debugger halts the
/// core.
struct Freeze {
    offset: u32,
    /// The bits it has.
    bits: u32,
    /// The fault of another.
    reserved: &'static str,
}

/// The freeze registers, section 75.12.4.
const FREEZE: [Freeze; 6] = [
    // TIM2 to TIM7, WWDG, IWDG, I2C1 and I2C2.
    Freeze {
        offset: reg::APB1LFZR,
        bits: 0b11 << 21 | 0b11 << 11 | 0x3F,
        reserved: "a reserved bit of DBGMCU_APB1LFZR",
    },
    // I2C4 and LPTIM2, and I2C5 and I2C6 of [`OPTIONAL_FREEZE`].
    Freeze {
        offset: reg::APB1HFZR,
        bits: 1 << 5 | 1 << 1,
        reserved: "a reserved bit of DBGMCU_APB1HFZR",
    },
    // TIM1, TIM8 and TIM15 to TIM17.
    Freeze {
        offset: reg::APB2FZR,
        bits: 0b111 << 16 | 1 << 13 | 1 << 11,
        reserved: "a reserved bit of DBGMCU_APB2FZR",
    },
    // I2C3, LPTIM1, LPTIM3, LPTIM4 and RTC.
    Freeze {
        offset: reg::APB3FZR,
        bits: 1 << 30 | 0b111 << 17 | 1 << 10,
        reserved: "a reserved bit of DBGMCU_APB3FZR",
    },
    // The 16 channels of GPDMA1.
    Freeze { offset: reg::AHB1FZR, bits: 0xFFFF, reserved: "a reserved bit of DBGMCU_AHB1FZR" },
    // The 4 channels of LPDMA1.
    Freeze { offset: reg::AHB3FZR, bits: 0xF, reserved: "a reserved bit of DBGMCU_AHB3FZR" },
];

/// The bits that a chip has with the peripheral, and the place of their
/// register in [`FREEZE`].
const OPTIONAL_FREEZE: [(&str, usize, u32); 2] = [("I2C5", 1, 1 << 6), ("I2C6", 1, 1 << 7)];

/// The registers of DBGMCU. DBGMCU_IDCODE's value is the device's.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "IDCODE", offset: reg::IDCODE, reset: None },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "APB1LFZR", offset: reg::APB1LFZR, reset: Some(0) },
    ModelledRegister { name: "APB1HFZR", offset: reg::APB1HFZR, reset: Some(0) },
    ModelledRegister { name: "APB2FZR", offset: reg::APB2FZR, reset: Some(0) },
    ModelledRegister { name: "APB3FZR", offset: reg::APB3FZR, reset: Some(0) },
    ModelledRegister { name: "AHB1FZR", offset: reg::AHB1FZR, reset: Some(0) },
    ModelledRegister { name: "AHB3FZR", offset: reg::AHB3FZR, reset: Some(0) },
    ModelledRegister { name: "PIDR4", offset: reg::PIDR4, reset: Some(0) },
    ModelledRegister { name: "PIDR0", offset: reg::PIDR0, reset: Some(0) },
    ModelledRegister { name: "PIDR1", offset: reg::PIDR1, reset: Some(0) },
    ModelledRegister { name: "PIDR2", offset: reg::PIDR2, reset: Some(0x0A) },
    ModelledRegister { name: "PIDR3", offset: reg::PIDR3, reset: Some(0) },
    ModelledRegister { name: "CIDR0", offset: reg::CIDR0, reset: Some(0x0D) },
    ModelledRegister { name: "CIDR1", offset: reg::CIDR1, reset: Some(0xF0) },
    ModelledRegister { name: "CIDR2", offset: reg::CIDR2, reset: Some(0x05) },
    ModelledRegister { name: "CIDR3", offset: reg::CIDR3, reset: Some(0xB1) },
];

/// Add DBGMCU.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let register = description.register("IDCODE").expect("DBGMCU has DBGMCU_IDCODE");
    let mut idcode = register.reset.value;
    if let Some(revision) = &cx.revision {
        idcode = revision.number << REV_ID | idcode & 0xFFFF;
    }
    let mut freeze_bits = FREEZE.map(|freeze| freeze.bits);
    for (_, index, bit) in OPTIONAL_FREEZE.iter().filter(|(of, ..)| chip.peripheral(of).is_some()) {
        freeze_bits[*index] |= bit;
    }
    let dbgmcu = Dbgmcu {
        base: description.base,
        names: Names::new(description),
        idcode,
        cr: 0,
        freeze_bits,
        freeze: [0; 6],
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, dbgmcu);
}

/// DBGMCU's registers.
#[derive(Clone, Debug)]
pub struct Dbgmcu {
    base: u32,
    names: Names,
    idcode: u32,
    cr: u32,
    /// The bits that the chip has in the registers of [`FREEZE`].
    freeze_bits: [u32; 6],
    /// Those registers.
    freeze: [u32; 6],
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn check(size: Size) -> Result<(), PeripheralFault> {
    match size {
        Size::Word => Ok(()),
        _ => unmodelled("an access to DBGMCU narrower than a word"),
    }
}

impl MemoryMapped for Dbgmcu {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        check(size)?;
        let offset = addr - self.base;
        if let Some(index) = FREEZE.iter().position(|freeze| freeze.offset == offset) {
            return Ok(self.freeze[index]);
        }
        match offset {
            reg::IDCODE => Ok(self.idcode),
            reg::CR => Ok(self.cr),
            reg::SR => unmodelled("reading which access ports are open, in DBGMCU_SR"),
            reg::DBG_AUTH_HOST | reg::DBG_AUTH_DEVICE => unmodelled(AUTHENTICATION),
            _ => {
                let identity = REGISTERS.iter().find(|register| register.offset == offset);
                let value = identity.and_then(|register| register.reset);
                value.ok_or_else(|| self.names.no_model(offset))
            }
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        check(size)?;
        let offset = addr - self.base;
        if let Some(index) = FREEZE.iter().position(|freeze| freeze.offset == offset) {
            if value & !self.freeze_bits[index] != 0 {
                return unmodelled(FREEZE[index].reserved);
            }
            self.freeze[index] = value;
            return Ok(());
        }
        match offset {
            reg::CR => {
                if value & (TRACE_IOEN | TRACE_EN) != 0 {
                    return unmodelled("the trace port, with DBGMCU_CR's TRACE_IOEN or TRACE_EN");
                }
                if value & !(DBG_STOP | DBG_STANDBY | TRACE_MODE) != 0 {
                    return unmodelled("a reserved bit of DBGMCU_CR");
                }
                self.cr = value;
                Ok(())
            }
            reg::DBG_AUTH_HOST | reg::DBG_AUTH_DEVICE => unmodelled(AUTHENTICATION),
            // Read-only.
            reg::IDCODE | reg::SR => Ok(()),
            _ if REGISTERS.iter().any(|register| register.offset == offset) => Ok(()),
            _ => Err(self.names.no_model(offset)),
        }
    }
}

const AUTHENTICATION: &str = "the authentication for a regression of the readout protection";

/// Nothing here changes over time.
impl Peripheral for Dbgmcu {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Section 75.12.2: DBG_STOP and DBG_STANDBY "maintain the clock and power
    /// to the processor".
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        deep_sleep_refuse(self.cr, mode, cx)
    }

    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if matches!(cause, Reset::PowerOn | Reset::Standby | Reset::Shutdown) {
            self.cr = 0;
            self.freeze = [0; 6];
        }
        Ok(())
    }
}
