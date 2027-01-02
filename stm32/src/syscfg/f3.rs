//! The system configuration controller of the STM32F3: RM0316 rev 10
//! chapter 12.
//!
//! SYSCFG shares its block with COMP and OPAMP (table 3), and answers at its
//! own registers only.
//!
//! SYSCFG_EXTICR1 to SYSCFG_EXTICR4 select the port of each GPIO line of EXTI
//! (sections 12.1.3 to 12.1.6), which [EXTI](crate::exti::f3) reads from
//! [`Shared::exticr`]. A line that EXTI watches may not move to another port,
//! as neither document says whether the move is an edge. Port H is there for
//! lines 0 to 2 only.
//!
//! The Fm+ bits of SYSCFG_CFGR1 raise the drive of a pin (section 12.1.1):
//! I2C_PBx_FMP that of PB6 to PB9, and I2C1_FMP and I2C3_FMP that of the pins
//! configured as the I2C's. SYSCFG drives a net for each, which has the GPIO
//! port drive the pin through a stronger output (see [`crate::strength`]).
//! Section 12.1.1 gives I2C2_FMP to the STM32F303xB/C only, so on the others it
//! is reserved.
//!
//! SYSCFG hears FPSCR's cumulative exception flags from the core, and requests
//! the FPU interrupt while one that FPU_IE enables is set (section 12.1.1). A
//! revision Y STM32F303RET6 requests it as a level, which pends the interrupt
//! again after its handler returns, until the handler clears the flag. The
//! handler sees the flags in the FPSCR it stacked, as its own floating-point
//! context starts with them clear (PM0214 rev 10 section 4.6.7). FPU_IE bit 4,
//! "Input normal interrupt enable", is taken to enable IDC, the input denormal
//! flag, the one left.
//!
//! SYSCFG_RCR's bits write-protect the pages of 1 Kbyte of the CCM SRAM
//! (section 12.1.2). Software sets them, and ES0261 rev 5 section 2.1.4 has
//! only a power-on reset clear them. RM0316 does not say what a write to a
//! protected page does, so it faults. SYSCFG_CFGR2's lock bits are set by
//! software and cleared by a system reset (section 12.1.7). A lockup ends the
//! run with a fault in the model, and there are no parity errors, so
//! LOCKUP_LOCK, SRAM_PARITY_LOCK and BYP_ADDR_PAR are kept, and SRAM_PEF reads
//! 0.
// TODO: check on hardware whether RCC's SYSCFGRST clears SYSCFG_RCR (the
// model: it does not).
//!
//! MEM_MODE in SYSCFG_CFGR1 has address 0 show the main flash or the SRAM. A
//! reset puts back the one that the chip booted from: see `boot`.
//!
//! Not modelled, and a fault: accesses narrower than a word, and accesses with
//! the clock disabled in RCC; the system memory and the FMC's banks at address
//! 0 (MEM_MODE); the remaps of SYSCFG_CFGR1 and SYSCFG_CFGR4, and ENCODER_MODE,
//! whose peripherals have no model; PVD_LOCK, as the PVD has no model; reserved
//! values of EXTIx; and reserved bits.

use microsim_arm::fp_flags;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    BusCx, Guard, MemoryMapped, MemoryRequest, Peripheral, Reset, Signal, Size,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use crate::boot::{self, Boot1};
use crate::gate::Gate;
use crate::strength::{Pads, Strength};
use crate::syscfg::fpu_requests;
use crate::{
    BootMemory, Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

const CFGR1: u32 = 0x00;
const RCR: u32 = 0x04;
const EXTICR1: u32 = 0x08;
const EXTICR4: u32 = 0x14;
const CFGR2: u32 = 0x18;
const CFGR4: u32 = 0x48;

// SYSCFG_CFGR1, section 12.1.1.
const MEM_MODE: u32 = 0b111;
const MODE_SRAM: u32 = 0b011;
/// USB_IT_RMP, TIM1_ITR3_RMP, DAC1_TRIG_RMP, ADC2_DMA_RMP, TIM16_DMA_RMP,
/// TIM17_DMA_RMP, TIM6_DAC1_CH1_DMA_RMP and TIM7_DAC1_CH2_DMA_RMP.
const REMAPS: u32 = 0b1111 << 5 | 0b1111 << 11;
const ENCODER_MODE: u32 = 0b11 << 22;
const FPU_IE: u32 = 0b11_1111 << 26;
/// FPU_IE's reset value: all but the inexact interrupt.
const CFGR1_RESET: u32 = 0b01_1111 << 26;

// SYSCFG_CFGR2, section 12.1.7.
const LOCKUP_LOCK: u32 = 1 << 0;
const SRAM_PARITY_LOCK: u32 = 1 << 1;
const PVD_LOCK: u32 = 1 << 2;
const BYP_ADDR_PAR: u32 = 1 << 4;
const SRAM_PEF: u32 = 1 << 8;

/// The kind of output of a pin in Fast-mode Plus.
const FM_PLUS: &[&str] = &["FM_plus"];

/// What the Fm+ bits of SYSCFG_CFGR1 make stronger, section 12.1.1, with
/// their bits in `FMP_BITS`. The signal is `SYSCFG_` and the bit's name.
pub const FAST_MODE_PLUS: &[Strength] = &[
    fast_mode_plus("SYSCFG_I2C_PB6_FMP", Pads::Named("PB6")),
    fast_mode_plus("SYSCFG_I2C_PB7_FMP", Pads::Named("PB7")),
    fast_mode_plus("SYSCFG_I2C_PB8_FMP", Pads::Named("PB8")),
    fast_mode_plus("SYSCFG_I2C_PB9_FMP", Pads::Named("PB9")),
    fast_mode_plus("SYSCFG_I2C1_FMP", Pads::Carrying(&["I2C1_SCL", "I2C1_SDA"])),
    fast_mode_plus("SYSCFG_I2C3_FMP", Pads::Carrying(&["I2C3_SCL", "I2C3_SDA"])),
];

/// The bits of SYSCFG_CFGR1 of [`FAST_MODE_PLUS`]: I2C_PB6_FMP to
/// I2C_PB9_FMP, I2C1_FMP and I2C3_FMP.
const FMP_BITS: [u32; 6] = [16, 17, 18, 19, 20, 24];

const fn fast_mode_plus(signal: &'static str, pads: Pads) -> Strength {
    Strength { signal, pads, kinds: FM_PLUS }
}

/// The registers of SYSCFG that the model implements, with the reset values of
/// section 12.1. MEM_MODE's is the boot mode's, here that of the main flash.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: CFGR1, reset: Some(CFGR1_RESET) },
    ModelledRegister { name: "RCR", offset: RCR, reset: Some(0) },
    ModelledRegister { name: "EXTICR1", offset: EXTICR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR2", offset: EXTICR1 + 4, reset: Some(0) },
    ModelledRegister { name: "EXTICR3", offset: EXTICR1 + 8, reset: Some(0) },
    ModelledRegister { name: "EXTICR4", offset: EXTICR4, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR4", offset: CFGR4, reset: Some(0) },
];

/// The system configuration controller of the STM32F3.
pub struct Syscfg {
    base: u32,
    names: Names,
    gate: Gate,
    /// The drivers of the nets of [`FAST_MODE_PLUS`].
    fast: Vec<DriverId>,
    cfgr1: u32,
    rcr: u32,
    cfgr2: u32,
    /// The address of the CCM SRAM, whose pages SYSCFG_RCR protects.
    ccm: u32,
    /// Where the main flash and the SRAM are.
    flash: u32,
    sram: u32,
    /// The FPU's interrupt.
    irq: u32,
    /// FPSCR's flags, as the core told them.
    fp_flags: u32,
}

/// The size of a page of the CCM SRAM that SYSCFG_RCR protects: RM0316 rev 10
/// section 3.3.2, table 5.
const CCM_PAGE: u32 = 0x400;

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let nboot1 = chip.option_in(&cx.options, "nBOOT1").is_none_or(|value| value != 0);
    boot::add(Boot1::Inverse(nboot1), chip, cx);
    let syscfg = Syscfg::new(description, chip, cx);
    let id = cx.add(description, syscfg);
    cx.builder.hears_core(id);
}

/// SYSCFG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The port value that `exticr` gives `line`, of those of SYSCFG_EXTICRx.
pub fn port_value(exticr: &[u32; 4], line: usize) -> u32 {
    exticr[line / 4] >> (4 * (line % 4)) & 0xF
}

/// The port that a port value selects, if it is one of line `line`'s.
///
/// Sections 12.1.3 to 12.1.6: x000 to x110 select ports A to G, and x111 port
/// H for lines 0 to 2.
pub fn port(value: u32, line: usize) -> Option<char> {
    let port = value & 0b111;
    (port < 7 || line < 3).then(|| char::from(b'A' + port as u8))
}

impl Syscfg {
    fn new(description: &PeripheralDescription, chip: &Description, cx: &mut Context) -> Self {
        let (ccm, _) = chip.ccm.expect("the STM32F3 has CCM SRAM");
        let mut fast = Vec::new();
        for strength in FAST_MODE_PLUS {
            let net = cx.signal(strength.signal);
            let driver = cx.sim.driver_add(net, INTERNAL);
            let now = cx.sim.now();
            cx.sim.nets_mut().drive(driver, Drive::Low, now);
            fast.push(driver);
        }
        let &[irq] = description.interrupts.as_slice() else {
            panic!("SYSCFG has the FPU's interrupt")
        };
        Syscfg {
            base: description.base,
            names: Names::new(description),
            gate: cx.gate(&description.name),
            fast,
            cfgr1: CFGR1_RESET,
            rcr: 0,
            cfgr2: 0,
            ccm,
            flash: chip.flash.0,
            sram: chip.ram.0,
            irq,
            fp_flags: 0,
        }
    }

    /// Have the CCM SRAM take no writes to the pages that SYSCFG_RCR protects.
    fn ccm_protect(&self, cx: &mut BusCx) {
        let pages = (0..16).filter(|page| self.rcr & 1 << page != 0);
        let page = |page: u32| (self.ccm + page * CCM_PAGE, self.ccm + (page + 1) * CCM_PAGE - 1);
        let read_only: Vec<_> = pages.map(page).collect();
        let guard = (!read_only.is_empty()).then_some(Guard {
            private: None,
            own_code: false,
            read_only,
            what: "a write to a page of the CCM SRAM that SYSCFG_RCR protects",
        });
        cx.memory(MemoryRequest::Guard { addr: self.ccm, guard });
    }

    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("SYSCFG with its clock disabled in RCC_APB2ENR");
        }
        let offset = addr - self.base;
        if !REGISTERS.iter().any(|register| register.offset == offset & !3) {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to SYSCFG narrower than a word");
        }
        Ok(offset)
    }

    fn register(&self, offset: u32, shared: &Shared) -> u32 {
        match offset {
            CFGR1 if shared.at_zero == BootMemory::Sram => self.cfgr1 & !MEM_MODE | MODE_SRAM,
            CFGR1 => self.cfgr1,
            RCR => self.rcr,
            EXTICR1..=EXTICR4 => shared.exticr[((offset - EXTICR1) / 4) as usize],
            CFGR2 => self.cfgr2,
            _ => 0,
        }
    }

    fn cfgr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let fmp = FMP_BITS.iter().fold(0, |bits, bit| bits | 1 << bit);
        if value & !(MEM_MODE | REMAPS | fmp | ENCODER_MODE | FPU_IE) != 0 {
            return refused("setting a reserved bit of SYSCFG_CFGR1");
        }
        // "0x0: Main Flash memory", "001: System Flash memory", "011: Embedded
        // SRAM", "1xx: FMC Bank".
        let memory = match value & MEM_MODE {
            0b000 | 0b010 => BootMemory::Flash,
            MODE_SRAM => BootMemory::Sram,
            0b001 => return refused("the system memory at address 0 (SYSCFG_CFGR1 MEM_MODE)"),
            _ => return refused("a bank of the FMC at address 0 (SYSCFG_CFGR1 MEM_MODE)"),
        };
        if value & REMAPS != 0 {
            return refused("a remap of SYSCFG_CFGR1, whose peripherals have no model");
        }
        if value & ENCODER_MODE != 0 {
            return refused("TIM15's inputs from another timer (SYSCFG_CFGR1 ENCODER_MODE)");
        }
        self.cfgr1 = value;
        self.show(memory, cx);
        self.fmp_drive(cx);
        Ok(())
    }

    /// Have address 0 show `memory`.
    fn show(&self, memory: BootMemory, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().at_zero = memory;
        let addr = if memory == BootMemory::Sram { self.sram } else { self.flash };
        cx.memory(MemoryRequest::Show { at: 0, addr });
    }

    /// Drive the nets of Fm+ as SYSCFG_CFGR1 says.
    fn fmp_drive(&self, cx: &mut BusCx) {
        for (&driver, bit) in self.fast.iter().zip(FMP_BITS) {
            cx.drive(driver, if self.cfgr1 >> bit & 1 != 0 { Drive::High } else { Drive::Low });
        }
    }

    /// Set the port of each line of SYSCFG_EXTICRx `index`.
    fn exticr_write(
        &self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & !0xFFFF != 0 {
            return refused("setting a reserved bit of SYSCFG_EXTICRx");
        }
        let mut exticr = cx.shared::<Shared>().exticr;
        let old = exticr;
        exticr[index] = value;
        for line in 4 * index..4 * index + 4 {
            if port(port_value(&exticr, line), line).is_none() {
                return refused("a reserved value of SYSCFG_EXTICRx");
            }
        }
        exticr_set(old, exticr, cx)
    }

    fn cfgr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let locks = LOCKUP_LOCK | SRAM_PARITY_LOCK | PVD_LOCK | BYP_ADDR_PAR;
        if value & !(locks | SRAM_PEF) != 0 {
            return refused("setting a reserved bit of SYSCFG_CFGR2");
        }
        if value & PVD_LOCK != 0 {
            return refused("locking the PVD, which has no model (SYSCFG_CFGR2 PVD_LOCK)");
        }
        // Software can only set the locks, and SRAM_PEF, which is never set,
        // is cleared by writing 1.
        self.cfgr2 |= value & locks;
        Ok(())
    }
}

/// Give the GPIO lines the ports of `exticr`, unless that moves one that EXTI
/// watches from those of `old`.
pub(super) fn exticr_set(
    old: [u32; 4],
    exticr: [u32; 4],
    cx: &mut BusCx,
) -> Result<(), PeripheralFault> {
    let shared = cx.shared::<Shared>();
    let moved = (0..16).filter(|&line| port_value(&old, line) != port_value(&exticr, line));
    let moved = moved.fold(0u32, |lines, line| lines | 1 << line);
    if moved & shared.exti_watched != 0 {
        return refused(
            "moving an unmasked EXTI line with an edge selected to another port (SYSCFG_EXTICRx)",
        );
    }
    if shared.exti_triggers.values().any(|&lines| moved & u32::from(lines) != 0) {
        return refused(
            "moving an EXTI line that triggers a peripheral to another port (SYSCFG_EXTICRx)",
        );
    }
    if exticr != old {
        cx.shared_mut::<Shared>().exticr = exticr;
    }
    Ok(())
}

/// SYSCFG's registers take word accesses only.
impl MemoryMapped for Syscfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        Ok(self.register(offset, cx.shared::<Shared>()))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.check(addr, size, cx)? {
            CFGR1 => self.cfgr1_write(value, cx),
            RCR => {
                if value & !0xFFFF != 0 {
                    return refused("setting a reserved bit of SYSCFG_RCR");
                }
                // Section 12.1.2: "They can be cleared only by system reset."
                self.rcr |= value;
                self.ccm_protect(cx);
                Ok(())
            }
            offset @ EXTICR1..=EXTICR4 => {
                self.exticr_write(((offset - EXTICR1) / 4) as usize, value, cx)
            }
            CFGR2 => self.cfgr2_write(value),
            _ if value != 0 => refused("an ADC trigger remap (SYSCFG_CFGR4)"),
            _ => Ok(()),
        }
    }
}

/// Nothing here changes over time.
impl Peripheral for Syscfg {
    fn poll(&mut self, _: &mut BusCx) {}

    /// The FPU interrupt, while a flag that FPU_IE enables is set.
    fn interrupts(&self, _cycle: u64) -> u64 {
        if fpu_requests(self.cfgr1 >> 26, self.fp_flags) { 1 << self.irq } else { 0 }
    }

    /// The core tells FPSCR's flags.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal.number != fp_flags::FP_FLAGS {
            return refused("a signal to SYSCFG other than FPSCR's flags");
        }
        self.fp_flags = signal.data[0];
        Ok(())
    }

    /// Every reset puts the registers back, but SYSCFG_RCR, which only a
    /// power-on reset clears (ES0261 rev 5 section 2.1.4). The chip puts back
    /// what is shared. FPSCR's flags are clear after it, as the core's are.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cfgr1 = CFGR1_RESET;
        self.cfgr2 = 0;
        self.fp_flags = 0;
        if cause == Reset::PowerOn {
            self.rcr = 0;
        }
        self.ccm_protect(cx);
        self.show(cx.shared::<Shared>().booted_from, cx);
        self.fmp_drive(cx);
        Ok(())
    }

    /// RCC's SYSCFGRST puts back the registers but SYSCFG_RCR, and the ports
    /// of the EXTI lines, unless that moves one that EXTI watches.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        exticr_set(cx.shared::<Shared>().exticr, [0; 4], cx)?;
        self.cfgr1 = CFGR1_RESET;
        self.cfgr2 = 0;
        self.show(cx.shared::<Shared>().booted_from, cx);
        self.fmp_drive(cx);
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32f3"))]
mod tests;
