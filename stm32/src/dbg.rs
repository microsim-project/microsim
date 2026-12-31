//! The MCU debug component, DBG, of the STM32C0 and G0: RM0490 rev 6 section
//! 30.10 and RM0444 rev 6 section 40.10. The sections cited are RM0490's. That
//! of the STM32F3, STM32F4 and STM32U5, DBGMCU, is in the modules [`f3`],
//! [`f4`] and [`u5`].
//!
//! DBG identifies the device and its revision, and sets what the chip does
//! for a debugger in the low-power modes and while the core is halted.
//! DBG_IDCODE reads the device's DEV_ID, 0x453 for the STM32C031 (table
//! 178) and 0x460 for the STM32G071 (RM0444 table 265), and its die
//! revision's REV_ID, from the errata sheet: that of the revision that
//! [`Config::revision`](crate::Config::revision) chooses.
//!
//! DBG_CR's DBG_STOP and DBG_STANDBY keep the clocks running in Stop,
//! Standby and Shutdown. The model refuses to enter Stop with DBG_STOP set, and
//! the other two with DBG_STANDBY set. The freeze bits in
//! DBG_APB_FZ1 and DBG_APB_FZ2 stop counters while a debugger halts the core,
//! which nothing in the model does. So they are kept, and change nothing else.
//! The three are reset at power-on, "not affected by the system reset"
//! (sections 30.10.2 to 30.10.4), and lost in Standby and Shutdown (section
//! 6.1.1).
//!
//! Not modelled, and a fault: accesses narrower than a word, which sections
//! 30.10.1 to 30.10.4 rule out ("Only 32-bit access supported"), accesses
//! with the clock disabled in RCC, and reserved bits, among them the freeze
//! bits of peripherals the chip does not have.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

#[cfg(feature = "stm32f3")]
pub mod f3;
#[cfg(feature = "stm32f4")]
pub mod f4;
#[cfg(feature = "stm32u5")]
pub mod u5;

pub mod reg {
    pub const IDCODE: u32 = 0x00;
    pub const CR: u32 = 0x04;
    pub const APB_FZ1: u32 = 0x08;
    pub const APB_FZ2: u32 = 0x0C;
}

/// The lowest bit of DBG_IDCODE's REV_ID, bits 31:16, section 30.10.1.
pub const REV_ID: u32 = 16;

// DBG_CR, section 30.10.2.
pub const DBG_STOP: u32 = 1 << 1;
pub const DBG_STANDBY: u32 = 1 << 2;

// DBG_APB_FZ1, section 30.10.3.
pub const DBG_TIM2_STOP: u32 = 1 << 0;
pub const DBG_TIM3_STOP: u32 = 1 << 1;
/// RM0444 rev 6 section 40.10.3, as are TIM6, TIM7, I2C2, LPTIM1 and
/// LPTIM2's.
pub const DBG_TIM4_STOP: u32 = 1 << 2;
pub const DBG_TIM6_STOP: u32 = 1 << 4;
pub const DBG_TIM7_STOP: u32 = 1 << 5;
pub const DBG_RTC_STOP: u32 = 1 << 10;
pub const DBG_WWDG_STOP: u32 = 1 << 11;
pub const DBG_IWDG_STOP: u32 = 1 << 12;
pub const DBG_I2C1_SMBUS_TIMEOUT: u32 = 1 << 21;
pub const DBG_I2C2_SMBUS_TIMEOUT: u32 = 1 << 22;
pub const DBG_LPTIM2_STOP: u32 = 1 << 30;
pub const DBG_LPTIM1_STOP: u32 = 1 << 31;

// DBG_APB_FZ2, section 30.10.4.
pub const DBG_TIM1_STOP: u32 = 1 << 11;
pub const DBG_TIM14_STOP: u32 = 1 << 15;
pub const DBG_TIM15_STOP: u32 = 1 << 16;
pub const DBG_TIM16_STOP: u32 = 1 << 17;
pub const DBG_TIM17_STOP: u32 = 1 << 18;

/// The registers of DBG. DBG_IDCODE's value is the device's, and the
/// description has to agree with it.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "IDCODE", offset: reg::IDCODE, reset: None },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "APB_FZ1", offset: reg::APB_FZ1, reset: Some(0) },
    ModelledRegister { name: "APB_FZ2", offset: reg::APB_FZ2, reset: Some(0) },
];

/// Add DBG.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let has = |name: &str| chip.peripheral(name).is_some();
    let timer = |name: &str, bit: u32| if has(name) { bit } else { 0 };
    let fz1 = DBG_RTC_STOP | DBG_WWDG_STOP | DBG_IWDG_STOP | DBG_I2C1_SMBUS_TIMEOUT;
    let fz1 = fz1
        | timer("TIM2", DBG_TIM2_STOP)
        | timer("TIM3", DBG_TIM3_STOP)
        | timer("TIM4", DBG_TIM4_STOP)
        | timer("TIM6", DBG_TIM6_STOP)
        | timer("TIM7", DBG_TIM7_STOP)
        | timer("I2C2", DBG_I2C2_SMBUS_TIMEOUT)
        | timer("LPTIM1", DBG_LPTIM1_STOP)
        | timer("LPTIM2", DBG_LPTIM2_STOP);
    let fz2 = timer("TIM1", DBG_TIM1_STOP)
        | timer("TIM14", DBG_TIM14_STOP)
        | timer("TIM15", DBG_TIM15_STOP)
        | timer("TIM16", DBG_TIM16_STOP)
        | timer("TIM17", DBG_TIM17_STOP);
    let register = description.register("IDCODE").expect("DBG has DBG_IDCODE");
    assert_eq!(register.reset.defined, u32::MAX, "DBG_IDCODE's value is not defined in full");
    let bits = Bits { cr: DBG_STOP | DBG_STANDBY, fz: [fz1, fz2] };
    let mut idcode = register.reset.value;
    if let Some(revision) = &cx.revision {
        idcode = revision.number << REV_ID | idcode & 0xFFFF;
    }
    add_with(description, cx, bits, Some(idcode));
}

/// The bits that DBG's registers have on a chip.
#[derive(Clone, Copy, Debug)]
pub struct Bits {
    pub cr: u32,
    /// Those of DBG_APB_FZ1 and DBG_APB_FZ2, for the chip's peripherals.
    pub fz: [u32; 2],
}

/// How a chip's DBG names its registers in its faults.
#[derive(Debug)]
pub struct Wording {
    narrow: &'static str,
    cr: &'static str,
    fz: [&'static str; 2],
    /// The bit of DBG_CR that gives pins to the trace port, if there is one,
    /// which the model refuses.
    trace: (u32, &'static str),
}

const WORDING: Wording = Wording {
    narrow: "an access to DBG narrower than a word",
    cr: "a reserved bit of DBG_CR",
    fz: ["a reserved bit of DBG_APB_FZ1", "a reserved bit of DBG_APB_FZ2"],
    trace: (0, ""),
};

/// Add a DBG with the bits `bits`, whose DBG_IDCODE reads `idcode`. Reading
/// it is a fault if that is not known.
pub fn add_with(
    description: &PeripheralDescription,
    cx: &mut Context,
    bits: Bits,
    idcode: Option<u32>,
) {
    add_worded(description, cx, bits, idcode, &WORDING);
}

fn add_worded(
    description: &PeripheralDescription,
    cx: &mut Context,
    bits: Bits,
    idcode: Option<u32>,
    wording: &'static Wording,
) {
    let dbg = Dbg {
        wording,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        idcode,
        bits,
        cr: 0,
        fz: [0; 2],
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, dbg);
}

/// DBG's registers.
#[derive(Clone, Debug)]
pub struct Dbg {
    wording: &'static Wording,
    base: u32,
    names: Names,
    gate: Gate,
    idcode: Option<u32>,
    bits: Bits,
    cr: u32,
    fz: [u32; 2],
}

impl Dbg {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "DBG with its clock disabled in RCC_APBENR1",
            });
        }
        if size != Size::Word {
            return Err(PeripheralFault::Unmodelled { what: self.wording.narrow });
        }
        Ok(())
    }

    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        Ok(match addr - self.base {
            reg::IDCODE => self.idcode.ok_or(PeripheralFault::Unmodelled {
                what: "reading DBG_IDCODE, whose value on this chip is not known",
            })?,
            reg::CR => self.cr,
            reg::APB_FZ1 => self.fz[0],
            reg::APB_FZ2 => self.fz[1],
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn register_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        let reserved = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        match addr - self.base {
            // Read-only.
            reg::IDCODE => {}
            reg::CR => {
                reserved(self.bits.cr, self.wording.cr)?;
                let (trace, what) = self.wording.trace;
                reserved(!trace, what)?;
                self.cr = value;
            }
            reg::APB_FZ1 => {
                reserved(self.bits.fz[0], self.wording.fz[0])?;
                self.fz[0] = value;
            }
            reg::APB_FZ2 => {
                reserved(self.bits.fz[1], self.wording.fz[1])?;
                self.fz[1] = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl MemoryMapped for Dbg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.register_read(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.register_write(addr, size, value, cx)
    }
}

/// Refuse to enter a mode whose clocks DBG_CR, `cr`, keeps running.
fn deep_sleep_refuse(cr: u32, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
    if mode.is_some() && cx.shared::<Shared>().standby.is_some() {
        if cr & DBG_STANDBY != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Standby or Shutdown mode with DBG_CR's DBG_STANDBY set, which keeps \
                       HCLK running",
            });
        }
        return Ok(());
    }
    if mode.is_some() && cr & DBG_STOP != 0 {
        return Err(PeripheralFault::Unmodelled {
            what: "Stop mode with DBG_CR's DBG_STOP set, which keeps HCLK running",
        });
    }
    Ok(())
}

/// Nothing here changes over time.
impl Peripheral for Dbg {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Section 30.10.2: with DBG_STOP, "FCLK and HCLK running" in Stop mode,
    /// and DBG_STANDBY keeps the supply on in Standby and Shutdown.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        deep_sleep_refuse(self.cr, mode, cx)
    }

    /// Of the resets, only a power-on reset clears the registers: sections
    /// 30.10.2 to 30.10.4, "asynchronously reset by the POR, but not affected
    /// by the system reset". Standby and Shutdown take the supply from them
    /// (section 6.1.1).
    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if matches!(cause, Reset::PowerOn | Reset::Standby | Reset::Shutdown) {
            self.cr = 0;
            self.fz = [0; 2];
        }
        Ok(())
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr = 0;
        self.fz = [0; 2];
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests;
