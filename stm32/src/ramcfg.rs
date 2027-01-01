//! The RAM configuration controller of the STM32U5: RM0456 rev 7 chapter 6, for
//! SRAM1 to SRAM5, of which not every chip has SRAM3 and SRAM5, and the backup
//! SRAM.
//!
//! WSC in RAMCFG_MxCR has the wait states of a read. In voltage range 4, the
//! SRAMs need one above 16 MHz (table 47). SRAM1, SRAM2, SRAM3 or SRAM5 without
//! it is a finding, once HCLK or the voltage range makes it one: "To correctly
//! read data from SRAMs, the number of wait states must be correctly
//! programmed" (section 6.3.4). The model does not check the others, which
//! firmware may leave unused, and WSC does not change how long an access takes.
//!
//! SRAMER erases a memory, once the keys in RAMCFG_MxERKEYR have unlocked it,
//! and does nothing without them. SRAMBUSY is set for as long as that takes, or
//! an erase by a tamper. The guards of [`access`] keep the memory from being
//! reached meanwhile, and the pages in RAMCFG_M2WPR1 and RAMCFG_M2WPR2 from
//! being written.
//!
//! SRAM2, SRAM3 and the backup SRAM have the ECC of [`ecc`], which the options
//! SRAM2_ECC, SRAM3_ECC and BKPRAM_ECC switch on at reset, and ECCE. Its errors
//! set SEDC and DED, which RAMCFG_MxIER has request the interrupt or the NMI,
//! and DED is a break of the timers with SYSCFG_CFGR2's SPL. "The associated
//! ECC single error address RAMCFG_MxSEAR is updated only if the single error
//! interrupt is enabled [...], and if the ALE bit is set" (section 6.3.2), and
//! so is RAMCFG_MxDEAR with DEIE or ECCNMI (ES0587 rev 6 section 2.2.13).
//!
//! The flags themselves are set whether the interrupts are enabled or not, as
//! section 6.3.2 has it. ES0587's title and workaround have it otherwise: "SRAM
//! ECC error flags and addresses are updated only if interrupt is enabled".
//!
//! Not modelled, and a fault: accesses narrower than a word, of which chapter 6
//! says nothing, accesses with the clock disabled in RCC, SRAMER or a clear of
//! ECCE without a new sequence of keys after the last, of which it does not say
//! whether it takes one, an erase of the backup SRAM without its clock or DBP,
//! or of an SRAM2 that TAMP blocks or that has protected pages, one while
//! another runs, Stop mode during an erase, the ECC of SRAM2 or SRAM3 on a
//! chip built without SRAM2_ECC or SRAM3_ECC, the registers of the SRAMs that
//! the chip does not have, and reserved bits.
// TODO: measure on hardware:
//
// - what the wait states cost, and model them with those of the flash
// - whether the keys unlock SRAMER and ECCE for more than one write
// - whether RAMCFG_MxSEAR and RAMCFG_MxDEAR have an address or an offset
// - whether SEDC and DED are set with SEIE and DEIE clear

use std::task::Waker;

use microsim_arm::nvic::NMI_LINE;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use self::access::{BACKUP, Guards, MEMORIES, SRAM1, SRAM2, SRAM3, SRAM5};
use crate::gate::Gate;
use crate::pwr::u5::monitor::BREAK_TIMERS;
use crate::timer::internal_break_of;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, signal_interrupt,
};

pub mod access;
pub mod ecc;

/// The offsets of a memory's registers from its first.
const CR: u32 = 0x00;
const IER: u32 = 0x04;
const ISR: u32 = 0x08;
const SEAR: u32 = 0x0C;
const DEAR: u32 = 0x10;
const ICR: u32 = 0x14;
const WPR1: u32 = 0x18;
const WPR2: u32 = 0x1C;
const ECCKEYR: u32 = 0x24;
const ERKEYR: u32 = 0x28;
/// The distance between the registers of two memories.
const STRIDE: u32 = 0x40;

/// WSC, section 6.6.1.
const WSC: u32 = 0b111 << 16;
const SRAMER: u32 = 1 << 8;
/// RAMCFG_MxISR's, section 6.6.3.
const SRAMBUSY: u32 = 1 << 8;
const ALE: u32 = 1 << 4;
const ECCE: u32 = 1 << 0;
// RAMCFG_MxIER, section 6.6.2.
const ECCNMI: u32 = 1 << 3;
const DEIE: u32 = 1 << 1;
const SEIE: u32 = 1 << 0;
// RAMCFG_MxISR and RAMCFG_MxICR, sections 6.6.3 and 6.6.6.
const DED: u32 = 1 << 1;
const SEDC: u32 = 1 << 0;
/// The keys of RAMCFG_MxECCKEYR and RAMCFG_MxERKEYR, sections 6.6.9 and 6.6.10.
const ECC_KEYS: [u32; 2] = [0xAE, 0x75];
const ERASE_KEYS: [u32; 2] = [0xCA, 0x53];

const fn register(name: &'static str, memory: u32, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset: STRIDE * (memory - 1) + offset, reset: Some(0) }
}

/// The registers of SRAM1, SRAM2, SRAM4 and the backup SRAM, memory 5, with the
/// reset values of section 6.6, and the ECC off, as the option bytes have it on
/// a new chip.
pub const REGISTERS: &[ModelledRegister] = &[
    register("M1CR", 1, CR),
    register("M1ISR", 1, ISR),
    register("M1ERKEYR", 1, ERKEYR),
    register("M2CR", 2, CR),
    register("M2IER", 2, IER),
    register("M2ISR", 2, ISR),
    register("M2SEAR", 2, SEAR),
    register("M2DEAR", 2, DEAR),
    register("M2ICR", 2, ICR),
    register("M2WPR1", 2, WPR1),
    register("M2WPR2", 2, WPR2),
    register("M2ECCKEYR", 2, ECCKEYR),
    register("M2ERKEYR", 2, ERKEYR),
    register("M4CR", 4, CR),
    register("M4ISR", 4, ISR),
    register("M4ERKEYR", 4, ERKEYR),
    register("M5CR", 5, CR),
    register("M5IER", 5, IER),
    register("M5ISR", 5, ISR),
    register("M5SEAR", 5, SEAR),
    register("M5DEAR", 5, DEAR),
    register("M5ICR", 5, ICR),
    register("M5ECCKEYR", 5, ECCKEYR),
    register("M5ERKEYR", 5, ERKEYR),
];

/// The most that HCLK runs at in voltage range 4 without a wait state of the
/// SRAMs (table 47).
const RANGE_4_HZ: u64 = 16_000_000;

/// Report SRAM1 or SRAM2 having too few wait states for HCLK, if they do.
///
/// RCC and PWR call it after a change of HCLK or of the voltage range.
pub fn check(cx: &mut BusCx) {
    let shared = cx.shared::<Shared>();
    let needs_one = shared.clocks.range() == 4 && shared.clocks.hclk() > RANGE_4_HZ;
    if needs_one && !shared.u5.srams_wait {
        cx.report(Finding {
            kind: FindingKind::SpeedGrade,
            net: None,
            time: cx.clock.time_of_edge(cx.cycle),
            by: "HCLK above 16 MHz in voltage range 4, with no wait state of SRAM1, \
                 SRAM2, SRAM3 or SRAM5 (RAMCFG_MxCR WSC)",
            component: (),
        });
    }
}

/// The registers of SRAM3, on a chip that has it.
pub const SRAM3_REGISTERS: &[ModelledRegister] = &[
    register("M3CR", 3, CR),
    register("M3IER", 3, IER),
    register("M3ISR", 3, ISR),
    register("M3SEAR", 3, SEAR),
    register("M3DEAR", 3, DEAR),
    register("M3ICR", 3, ICR),
    register("M3ECCKEYR", 3, ECCKEYR),
    register("M3ERKEYR", 3, ERKEYR),
];

/// The registers of SRAM5, memory 6, on a chip that has it.
pub const SRAM5_REGISTERS: &[ModelledRegister] =
    &[register("M6CR", 6, CR), register("M6ISR", 6, ISR), register("M6ERKEYR", 6, ERKEYR)];

/// Those that only some chips have.
pub const EXTRA_REGISTERS: &[ModelledRegister] = &[
    SRAM3_REGISTERS[0],
    SRAM3_REGISTERS[1],
    SRAM3_REGISTERS[2],
    SRAM3_REGISTERS[3],
    SRAM3_REGISTERS[4],
    SRAM3_REGISTERS[5],
    SRAM3_REGISTERS[6],
    SRAM3_REGISTERS[7],
    SRAM5_REGISTERS[0],
    SRAM5_REGISTERS[1],
    SRAM5_REGISTERS[2],
];

/// The write protection of SRAMER or ECCE.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Lock {
    #[default]
    Shut,
    /// The first key has come.
    Half,
    Open,
    /// It was open for a write that needed it.
    Used,
}

impl Lock {
    /// Take `value`, written to the key register whose keys are `keys`.
    /// "Writing a wrong key reactivates the write protection."
    fn key(&mut self, value: u32, keys: [u32; 2]) {
        *self = match self {
            Lock::Half if value == keys[1] => Lock::Open,
            Lock::Half => Lock::Shut,
            _ if value == keys[0] => Lock::Half,
            _ => Lock::Shut,
        };
    }

    /// Whether a write that needs the lock open takes effect.
    fn open(&mut self) -> Result<bool, PeripheralFault> {
        match self {
            Lock::Shut | Lock::Half => Ok(false),
            Lock::Open => {
                *self = Lock::Used;
                Ok(true)
            }
            Lock::Used => refused(
                "a second write that the keys in RAMCFG_MxERKEYR or RAMCFG_MxECCKEYR unlock, \
                 without new ones",
            ),
        }
    }
}

/// The registers of one memory.
#[derive(Clone, Copy, Debug, Default)]
struct Registers {
    /// WSC and ALE.
    cr: u32,
    ier: u32,
    /// The cycle until which an erase by SRAMER runs.
    erases_until: u64,
    erase_lock: Lock,
    ecc_lock: Lock,
}

/// The RAM configuration controller.
pub struct Ramcfg {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    has_sram3: bool,
    has_sram5: bool,
    /// The registers of memories 1 to 6.
    memories: [Registers; MEMORIES],
    /// The pages of SRAM2 in RAMCFG_M2WPR1 and RAMCFG_M2WPR2.
    protected: u64,
    /// The memories whose ECC the option bytes switch on.
    ecc_at_reset: [bool; MEMORIES],
    guards: Guards,
    requests: bool,
    /// The driver of the NMI, and those of the timers' breaks, and whether they
    /// are high.
    nmi: DriverId,
    breaks: [DriverId; BREAK_TIMERS.len()],
    driven: [bool; 2],
    waker: Option<Waker>,
    /// The cycle that it waits for, the end of an erase.
    wait: Option<u64>,
}

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("RAMCFG has one interrupt") };
    let ecc_at_reset = std::array::from_fn(|memory| ecc::is_on(memory, &cx.options));
    for (ecc, on) in cx.shared.u5.srams.ecc.iter_mut().zip(ecc_at_reset) {
        ecc.on = on;
    }
    let nmi = cx.signal("RAMCFG_ECC_NMI");
    signal_interrupt::add("RAMCFG_NMI", nmi, NMI_LINE, cx);
    let nmi = cx.sim.driver_add(nmi, Electrical::PLACEHOLDER);
    cx.sim.drive(nmi, Drive::Low);
    let breaks = BREAK_TIMERS.map(|timer| {
        let net = cx.signal(&internal_break_of(timer));
        cx.sim.driver_add(net, Electrical::PLACEHOLDER)
    });
    let ramcfg = Ramcfg {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        has_sram3: chip.sram3.is_some(),
        has_sram5: chip.sram5.is_some(),
        memories: Default::default(),
        protected: 0,
        ecc_at_reset,
        guards: Guards::new(chip),
        requests: false,
        nmi,
        breaks,
        driven: [false; 2],
        waker: None,
        wait: None,
    };
    cx.add(description, ramcfg);
}

/// RAMCFG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Ramcfg {
    /// The memory, from 0, and its register that `addr` has.
    fn find(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<(usize, u32), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("RAMCFG with its clock disabled in RCC_AHB1ENR");
        }
        let offset = addr - self.base;
        let of_sram3 = if self.has_sram3 { SRAM3_REGISTERS } else { &[] };
        let of_sram5 = if self.has_sram5 { SRAM5_REGISTERS } else { &[] };
        let mut registers = REGISTERS.iter().chain(of_sram3).chain(of_sram5);
        if !registers.any(|register| register.offset == offset & !3) {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to RAMCFG narrower than a word");
        }
        Ok(((offset / STRIDE) as usize, offset % STRIDE))
    }

    fn cr_write(
        &mut self,
        memory: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let ecc = if matches!(memory, SRAM2 | SRAM3 | BACKUP) { ALE | ECCE } else { 0 };
        if value & !(WSC | SRAMER | ecc) != 0 {
            return refused("setting a reserved bit of RAMCFG_MxCR");
        }
        let was_on = cx.shared::<Shared>().u5.srams.ecc[memory].on;
        let on = value & ECCE != 0;
        if on && !was_on && memory != BACKUP && !self.ecc_at_reset[memory] {
            return refused(
                "the ECC of SRAM2 or SRAM3 (RAMCFG_MxCR ECCE) on a chip built without the option \
                 SRAM2_ECC or SRAM3_ECC at 0",
            );
        }
        if on != was_on && (on || self.memories[memory].ecc_lock.open()?) {
            cx.shared_mut::<Shared>().u5.srams.ecc[memory].on = on;
        }
        self.memories[memory].cr = value & (WSC | ALE);
        self.latches_publish(memory, cx);
        self.waits_publish(cx);
        // "rs": a write of what a read gave while the erase runs does nothing.
        let runs = self.memories[memory].erases_until > cx.cycle;
        if value & SRAMER != 0 && !runs && self.memories[memory].erase_lock.open()? {
            self.erase(memory, cx)?;
        }
        Ok(())
    }

    /// Start the erase of `memory` that SRAMER asks for.
    fn erase(&mut self, memory: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if shared.u5.srams.is_erasing(memory, cx.cycle) {
            return refused("an erase of an SRAM by SRAMER while a tamper has it erased");
        }
        if shared.u5.srams.blocked[memory] {
            return refused("an erase of an SRAM by SRAMER while TAMP blocks it");
        }
        if memory == SRAM2 && self.protected != 0 {
            return refused("an erase of SRAM2 by SRAMER with pages under write protection");
        }
        if memory == BACKUP && !(shared.u5.backup_sram_clocked && shared.dbp && !shared.rtc.held) {
            return refused(
                "an erase of the backup SRAM by SRAMER without its clock, with PWR_DBPR's DBP \
                 clear or while BDRST holds it in reset",
            );
        }
        self.guards.banks.erase(memory, cx);
        self.memories[memory].erases_until = cx.shared::<Shared>().u5.srams.erasing[memory];
        Ok(())
    }

    fn waits_publish(&self, cx: &mut BusCx) {
        let on_sysclk =
            [(SRAM1, true), (SRAM2, true), (SRAM3, self.has_sram3), (SRAM5, self.has_sram5)];
        let mut memories = on_sysclk.into_iter().filter(|(_, is_there)| *is_there);
        let waits = memories.all(|(memory, _)| self.memories[memory].cr & WSC != 0);
        cx.shared_mut::<Shared>().u5.srams_wait = waits;
        check(cx);
    }

    /// Tell the ECC of `memory` whether RAMCFG_MxSEAR and RAMCFG_MxDEAR take
    /// the address of an error.
    fn latches_publish(&self, memory: usize, cx: &mut BusCx) {
        let Registers { cr, ier, .. } = self.memories[memory];
        let latches = [SEIE, DEIE | ECCNMI].map(|bits| cr & ALE != 0 && ier & bits != 0);
        cx.shared_mut::<Shared>().u5.srams.ecc[memory].latches = latches;
    }

    /// Request the interrupt and the NMI, and break the timers, as the flags of
    /// the ECC have it.
    fn errors_publish(&mut self, cx: &mut BusCx) {
        let srams = &cx.shared::<Shared>().u5.srams;
        let (mut nmi, mut breaks) = (false, false);
        self.requests = false;
        for (ecc, Registers { ier, .. }) in srams.ecc.iter().zip(self.memories) {
            let has_nmi = ier & ECCNMI != 0;
            nmi |= ecc.double && has_nmi;
            breaks |= ecc.double && srams.breaks_timers;
            // "if ECCNMI is set, the RAMCFG maskable interrupt is not generated
            // whatever DEIE bit value."
            self.requests |=
                ecc.single && ier & SEIE != 0 || ecc.double && ier & DEIE != 0 && !has_nmi;
        }
        let was = std::mem::replace(&mut self.driven, [nmi, breaks]);
        if was[0] != nmi {
            cx.drive(self.nmi, if nmi { Drive::High } else { Drive::Low });
        }
        if was[1] != breaks {
            let drive = if breaks { Drive::High } else { Drive::PullDown };
            self.breaks.iter().for_each(|&driver| cx.drive(driver, drive));
        }
    }

    /// The registers go back to their reset values.
    fn clear(&mut self, cx: &mut BusCx) {
        self.memories = Default::default();
        self.protected = 0;
        for (ecc, on) in cx.shared_mut::<Shared>().u5.srams.ecc.iter_mut().zip(self.ecc_at_reset) {
            *ecc = ecc::Ecc { on, ..Default::default() };
        }
        self.waits_publish(cx);
    }
}

/// RAMCFG's registers take word accesses only.
impl MemoryMapped for Ramcfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (memory, register) = self.find(addr, size, cx)?;
        let srams = &cx.shared::<Shared>().u5.srams;
        let ecc = srams.ecc[memory];
        let bit = |is_set: bool, bit: u32| if is_set { bit } else { 0 };
        let flags = bit(ecc.double, DED) | bit(ecc.single, SEDC);
        let registers = &self.memories[memory];
        Ok(match register {
            CR => registers.cr | bit(ecc.on, ECCE) | bit(registers.erases_until > cx.cycle, SRAMER),
            IER => registers.ier,
            ISR => flags | bit(srams.is_erasing(memory, cx.cycle), SRAMBUSY),
            // "Reading this flag returns the DED value."
            ICR => flags,
            SEAR => ecc.addresses[0],
            DEAR => ecc.addresses[1],
            WPR1 => self.protected as u32,
            WPR2 => (self.protected >> 32) as u32,
            // Write-only.
            _ => 0,
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (memory, register) = self.find(addr, size, cx)?;
        match register {
            CR => self.cr_write(memory, value, cx)?,
            IER if value & !(ECCNMI | DEIE | SEIE) != 0 => {
                return refused("setting a reserved bit of RAMCFG_MxIER");
            }
            IER => {
                // ECCNMI is "cleared only by a global RAMCFG reset".
                let ier = &mut self.memories[memory].ier;
                *ier = *ier & ECCNMI | value;
                self.latches_publish(memory, cx);
            }
            // PxWP are too.
            WPR1 => self.protected |= u64::from(value),
            WPR2 => self.protected |= u64::from(value) << 32,
            // ST's `HAL_RAMCFG_Init` writes all flags of RAMCFG_MxISR to it.
            ICR if value & !(DED | SEDC | SRAMBUSY) != 0 => {
                return refused("setting a reserved bit of RAMCFG_MxICR");
            }
            ICR => {
                let ecc = &mut cx.shared_mut::<Shared>().u5.srams.ecc[memory];
                ecc.double &= value & DED == 0;
                ecc.single &= value & SEDC == 0;
            }
            ECCKEYR | ERKEYR if value & !0xFF != 0 => {
                return refused("setting a reserved bit of a key register of RAMCFG");
            }
            ECCKEYR => self.memories[memory].ecc_lock.key(value, ECC_KEYS),
            ERKEYR => self.memories[memory].erase_lock.key(value, ERASE_KEYS),
            // Read-only.
            _ => {}
        }
        Ok(())
    }
}

/// RAMCFG follows what TAMP and the ECC tell it, and the ends of the erases.
impl Peripheral for Ramcfg {
    fn poll(&mut self, cx: &mut BusCx) {
        self.guards.publish(self.protected, cx);
        self.errors_publish(cx);
        let erasing = cx.shared::<Shared>().u5.srams.erasing;
        let next = erasing.into_iter().filter(|&end| end > cx.cycle).min();
        let Some(waker) = &self.waker else { return };
        let old = std::mem::replace(&mut self.wait, next);
        if old == next {
            return;
        }
        if let Some(end) = old {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(end)));
        }
        if let Some(end) = next {
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(end), waker.clone()));
        }
    }

    fn interrupts(&self, _: u64) -> u64 {
        if self.requests { 1 << self.irq } else { 0 }
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// No document has an erase go on without HCLK.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mut erasing = cx.shared::<Shared>().u5.srams.erasing.into_iter();
        if mode.is_some() && erasing.any(|end| end > cx.cycle) {
            return refused("Stop, Standby or Shutdown mode while an SRAM is erased");
        }
        Ok(())
    }

    fn reset(&mut self, _cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clear(cx);
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clear(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
