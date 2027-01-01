//! The tamper and backup registers, TAMP, of the STM32U5: RM0456 rev 7 chapter
//! 64.
//!
//! The 32 backup registers keep what firmware writes to them until a power-on
//! reset or RCC_BDCR's BDRST resets the backup domain, which the other
//! registers are in too. They need no RTCCLK, only the APB clock that RTCAPBEN
//! switches on (section 64.4.2), and PWR_DBPR's DBP to be written (section
//! 64.4.4).
//!
//! TAMP_COUNT1R counts the writes to it. TAMP_SECCFGR's BHKLOCK keeps firmware
//! from backup registers 0 to 7, which then read as 0 and ignore writes, until
//! the backup domain's reset.
//!
//! TAMP_SECCFGR and TAMP_PRIVCFGR say who reaches the backup registers, by
//! their zone, TAMP_COUNT1R, and the others (sections 64.4.5 to 64.4.7). An
//! access that does not reads 0 or changes nothing. With TrustZone off, nothing
//! is secure, and TAMPSEC and CNT1SEC cannot be written (section 64.7.9).
//!
//! The tamper inputs are on the pads that the chip's description gives them.
//! The LQFP64 package has a pin for TAMP_IN1, TAMP_IN2 and TAMP_IN5, on PC13,
//! PA0 and PA1 (DS14216 rev 5 table 27). Their edge detection and their level
//! detection with filtering are those of the STM32G071, whose TAMP was measured
//! (see [`crate::tamp`]): the manuals describe them in the same words, with the
//! flag "two to three ck_apre clock cycles" after the event with filtering or
//! RTC_CR's TAMPTS, also if the input is disabled meanwhile (ES0587 rev 6
//! section 2.14.3). The caution of section 64.4.11, that an input which is high
//! already "may be detected" as it is enabled for a rising edge, comes true
//! outside the backup domain, on PA0 and PA1, and not on PC13.
//!
//! Internal tamper 5 is the overflow of the RTC's calendar, 8 a write of
//! TAMP_COUNT1R at its maximum, where it stays, and 11 a reset by the IWDG
//! while a flag is set. Nothing in the model sets off the others that can be
//! enabled, but the LSE's clock security system, on whose failure RCC faults
//! with internal tamper 3 enabled. The supply and the temperature have no
//! monitors, the readout protection is off, and what the cryptographic
//! peripherals would report is a fault.
//!
//! A flag requests TAMP's interrupt with its bit in TAMP_IER, drives TAMPALRM
//! with RTC_CR's TAMPOE, and is a source of PWR's WKUP8.
//!
//! # The device secrets
//!
//! A tamper in confirmed mode, TAMPxNOER at 0, erases them, and so does
//! BKERASE (table 644): the backup registers with BHKLOCK, SRAM2, the backup
//! SRAM if ERCFG0 is set, the lines of the DCACHE1, the keys of the OTFDECs,
//! and the SAES, the AES, the HASH and the PKA with its RAM, which are reset. A
//! tamper in potential mode or BKBLOCK erases of these only the last four, and
//! the ICACHE, whose content the model does not have.
//!
//! While any flag or BKBLOCK is set, "the device secrets access is not
//! possible" (section 64.4.10): the backup registers read 0 and ignore writes.
//! An access to SRAM2, or with ERCFG0 to the backup SRAM, is a fault then, as
//! is the use of the PKA and of the hardware keys of the SAES. So is one while
//! the erase runs, for as many cycles of HCLK as the memory has words (see
//! `crate::ramcfg::access`). A stack in SRAM2 thus ends the run at a tamper.
//!
//! Not modelled, and a fault: active tamper detection, ADC4's watchdogs,
//! internal tampers 7, 12 and 13, an internal tamper with TAMPTS, whose flag no
//! document has the delay of, a change of TAMPxNOER or ITAMPxNOER while its
//! flag is set, reserved bits, accesses narrower than a word, which section
//! 64.7 rules out, accesses with RTCAPBEN clear or while BDRST holds the domain
//! in reset, writes with DBP clear, and what [`crate::tamp`] refuses of the
//! inputs. The triggers to the LPTIMs are theirs to refuse, and SYSCFG_MESR,
//! which tells that an erase is over, is SYSCFG's.
//!
//! ES0587 rev 6 section 2.14.5, by which a switch to VBAT with a debugger sets
//! ITAMP6F, cannot come up: the model has no VBAT mode.
// TODO: measure on hardware:
//
// - the detection of the inputs, which is the STM32G071's here
// - whether SRAM2 opens again as the erase of a confirmed tamper ends, or only
//   as its flag is cleared, as here
// - when ITAMP5F and ITAMP8F rise with TAMPTS
// - whether a write without DBP is ignored

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Rights, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Time, first};

use super::input::{Control, Found, Inputs, Setup};
use crate::gate::Gate;
use crate::gtzc::{self, Verdict};
use crate::otfdec::Regions;
use crate::ramcfg::access::{BACKUP, Banks, SRAM2};
use crate::rcc::RTC_DOMAIN_RESET;
use crate::rtc::{self, CALENDAR_OVERFLOW, RTCAPBAMEN};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, pwr};

/// What TAMP signals to the cryptographic peripherals to have them erased.
pub const ERASE: Signal = Signal { number: 0, data: [0; 2] };

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const CR3: u32 = 0x08;
    pub const FLTCR: u32 = 0x0C;
    pub const ATCR1: u32 = 0x10;
    pub const ATSEEDR: u32 = 0x14;
    pub const ATOR: u32 = 0x18;
    pub const ATCR2: u32 = 0x1C;
    pub const SECCFGR: u32 = 0x20;
    pub const PRIVCFGR: u32 = 0x24;
    pub const IER: u32 = 0x2C;
    pub const SR: u32 = 0x30;
    pub const MISR: u32 = 0x34;
    pub const SMISR: u32 = 0x38;
    pub const SCR: u32 = 0x3C;
    pub const COUNT1R: u32 = 0x40;
    pub const ERCFGR: u32 = 0x54;
    pub const BKP0R: u32 = 0x100;
    pub const BKP31R: u32 = 0x17C;
}

/// The bits of tamper inputs 1 to 8 in TAMP_CR1, TAMP_IER and TAMP_SCR, and in
/// TAMP_CR2 for TAMPxNOER. Sections 64.7.1, 64.7.2, 64.7.11 and 64.7.15.
pub const TAMP: u32 = 0xFF;
/// The bits of internal tampers 1 to 13 in TAMP_CR3, which has no 4 and 10.
/// Section 64.7.3.
pub const ITAMP_NOER: u32 = 0x1DF7;
/// Their bits in TAMP_CR1, TAMP_IER and TAMP_SCR.
pub const ITAMP: u32 = ITAMP_NOER << 16;
/// The bit of internal tamper 3, the LSE's clock security system, there.
pub const ITAMP3: u32 = 1 << 18;
/// The bit of internal tamper 5, the calendar's overflow, there.
pub const ITAMP5: u32 = 1 << 20;
/// The bit of internal tamper 8, the overflow of TAMP_COUNT1R, there.
pub const ITAMP8: u32 = 1 << 23;
/// The bit of internal tamper 11, a reset by the IWDG with a flag set, there.
pub const ITAMP11: u32 = 1 << 26;
/// Those of internal tampers 7, 12 and 13, ADC4's watchdogs, there.
pub const ITAMP_ADC4: u32 = 1 << 22 | 0b11 << 27;
// TAMP_CR2, section 64.7.2.
/// TAMP1MSK to TAMP3MSK.
pub const TAMPMSK: u32 = 0b111 << 16;
pub const BKBLOCK: u32 = 1 << 22;
pub const BKERASE: u32 = 1 << 23;
const CR2_BITS: u32 = TAMP << 24 | TAMPMSK | TAMP;
/// Section 64.7.4.
const FLTCR_BITS: u32 = 0xFF;
/// TAMP_ATCR1 after a backup domain reset. Section 64.7.5.
pub const ATCR1_RESET: u32 = 0x0007_0000;
// TAMP_SECCFGR, section 64.7.9.
pub const TAMPSEC: u32 = 1 << 31;
pub const BHKLOCK: u32 = 1 << 30;
pub const CNT1SEC: u32 = 1 << 15;
/// BKPWSEC and BKPRWSEC, which are from 0 to 32.
const BKPWSEC: u32 = 0xFF << 16;
const BKPRWSEC: u32 = 0xFF;
const ZONES: u32 = BKPWSEC | BKPRWSEC;
// TAMP_PRIVCFGR, section 64.7.10.
pub const TAMPPRIV: u32 = 1 << 31;
pub const BKPWPRIV: u32 = 1 << 30;
pub const BKPRWPRIV: u32 = 1 << 29;
pub const CNT1PRIV: u32 = 1 << 15;
const ZONE_MAX: u32 = 32;
/// ERCFG0, section 64.7.17: the backup SRAM is one of the secrets that a tamper
/// erases.
pub const ERCFG0: u32 = 1 << 0;
/// The backup registers that BHKLOCK locks.
const BOOT_KEY: usize = 8;

/// What findings of the tamper inputs name.
const BY: &str = "a tamper input of TAMP";

const RESERVED: &str = "setting a reserved bit of a register of TAMP";

/// TAMP's registers, with their reset values after a backup domain reset.
pub const REGISTERS: &[ModelledRegister] = &{
    const OTHERS: [ModelledRegister; 17] = [
        ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
        ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
        ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
        ModelledRegister { name: "FLTCR", offset: reg::FLTCR, reset: Some(0) },
        ModelledRegister { name: "ATCR1", offset: reg::ATCR1, reset: Some(ATCR1_RESET) },
        ModelledRegister { name: "ATSEEDR", offset: reg::ATSEEDR, reset: Some(0) },
        ModelledRegister { name: "ATOR", offset: reg::ATOR, reset: Some(0) },
        ModelledRegister { name: "ATCR2", offset: reg::ATCR2, reset: Some(0) },
        ModelledRegister { name: "SECCFGR", offset: reg::SECCFGR, reset: Some(0) },
        ModelledRegister { name: "PRIVCFGR", offset: reg::PRIVCFGR, reset: Some(0) },
        ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
        ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
        ModelledRegister { name: "MISR", offset: reg::MISR, reset: Some(0) },
        ModelledRegister { name: "SMISR", offset: reg::SMISR, reset: Some(0) },
        ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
        ModelledRegister { name: "COUNT1R", offset: reg::COUNT1R, reset: Some(0) },
        ModelledRegister { name: "ERCFGR", offset: reg::ERCFGR, reset: Some(0) },
    ];
    const BACKUP: [&str; 32] = [
        "BKP0R", "BKP1R", "BKP2R", "BKP3R", "BKP4R", "BKP5R", "BKP6R", "BKP7R", "BKP8R", "BKP9R",
        "BKP10R", "BKP11R", "BKP12R", "BKP13R", "BKP14R", "BKP15R", "BKP16R", "BKP17R", "BKP18R",
        "BKP19R", "BKP20R", "BKP21R", "BKP22R", "BKP23R", "BKP24R", "BKP25R", "BKP26R", "BKP27R",
        "BKP28R", "BKP29R", "BKP30R", "BKP31R",
    ];
    let mut registers = [OTHERS[0]; OTHERS.len() + BACKUP.len()];
    let mut i = 0;
    while i < registers.len() {
        registers[i] = match i.checked_sub(OTHERS.len()) {
            None => OTHERS[i],
            Some(x) => {
                let offset = reg::BKP0R + 4 * x as u32;
                ModelledRegister { name: BACKUP[x], offset, reset: Some(0) }
            }
        };
        i += 1;
    }
    registers
};

/// The registers that the backup domain's reset resets.
#[derive(Clone, Copy, Debug, Default)]
struct Domain {
    cr1: u32,
    cr2: u32,
    cr3: u32,
    fltcr: u32,
    seccfgr: u32,
    privcfgr: u32,
    ier: u32,
    sr: u32,
    count: u32,
    ercfgr: u32,
    backup: [u32; 32],
}

/// TAMP's registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    domain: Domain,
    /// The last reset of the backup domain seen.
    domain_reset_at: Time,
    /// The last overflow of the calendar seen.
    overflowed: Option<Time>,
    /// The IWDG has reset the chip with a flag set and internal tamper 11
    /// enabled.
    timed_out: bool,
    inputs: Inputs,
    banks: Banks,
    /// The bases of the SAES, the AES, the HASH and the PKA.
    crypto: Vec<u32>,
    /// The nets of [`RTC_DOMAIN_RESET`] and [`CALENDAR_OVERFLOW`].
    nets: [NetId; 2],
    /// The driver of [`pwr::TAMP_WAKES`], and whether it drives it high.
    wakes: (DriverId, bool),
    /// The driver of [`rtc::TAMPER_EVENT`], and whether it drives it high.
    event: (DriverId, bool),
    /// The driver of [`rtc::output::TAMPER_FLAGS`], and whether it drives it
    /// high.
    flags: (DriverId, bool),
}

/// Add TAMP.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("TAMP has one interrupt") };
    let inputs = Inputs::new(chip, cx);
    let crypto = ["SAES", "AES", "HASH", "PKA"];
    let crypto = crypto.iter().filter_map(|name| chip.peripheral(name));
    let mut driver = |name| {
        let net = cx.signal(name);
        (cx.sim.driver_add(net, Electrical::PLACEHOLDER), false)
    };
    let wakes = driver(pwr::TAMP_WAKES);
    let event = driver(rtc::TAMPER_EVENT);
    let flags = driver(rtc::output::TAMPER_FLAGS);
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        domain: Domain::default(),
        domain_reset_at: Time::ZERO,
        overflowed: None,
        timed_out: false,
        inputs,
        banks: Banks::new(chip),
        crypto: crypto.map(|peripheral| peripheral.base).collect(),
        nets: [cx.signal(RTC_DOMAIN_RESET), cx.signal(CALENDAR_OVERFLOW)],
        wakes,
        event,
        flags,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Follow the tampers and the backup domain's resets.
async fn behaviour(cx: Cx<Regs>) {
    let [reset, overflow] = cx.regs(|regs| regs.nets);
    loop {
        let (pins, wake) = cx.access(|regs, bus| {
            if let Err(fault) = regs.catch_up(bus) {
                bus.fault(fault);
            }
            regs.publish(bus);
            (regs.inputs.watched(&regs.setup(bus)), regs.next_wake(bus))
        });
        let changes = [reset, overflow].into_iter().chain(pins).map(|net| cx.changed(net));
        let waits = std::iter::once(cx.written()).chain(changes);
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// TAMP refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Domain {
    /// Whether BHKLOCK keeps firmware from backup register `x`.
    fn is_locked(&self, x: usize) -> bool {
        self.seccfgr & BHKLOCK != 0 && x < BOOT_KEY
    }

    /// Whether a flag or BKBLOCK keeps firmware from the device secrets.
    fn is_blocked(&self) -> bool {
        self.sr != 0 || self.cr2 & BKBLOCK != 0
    }

    /// The tampers in potential mode, by the bits of their flags.
    fn potential(&self) -> u32 {
        self.cr3 << 16 | self.cr2 & TAMP
    }

    /// Lose the backup registers. BHKLOCK "is cleared by hardware following a
    /// tamper event", and "It is also cleared with BKERASE command" (section
    /// 64.4.8).
    fn erase(&mut self) {
        self.backup = [0; 32];
        self.seccfgr &= !BHKLOCK;
    }

    /// Count a write to TAMP_COUNT1R. Returns whether it is internal tamper 8.
    ///
    /// Section 64.7.16: it "does not roll-over and freezes upon reaching its
    /// maximum value".
    fn count(&mut self) -> bool {
        let next = self.count.checked_add(1);
        self.count = next.unwrap_or(self.count);
        next.is_none() && self.cr1 & ITAMP8 != 0
    }

    fn cr1_check(value: u32) -> Result<(), PeripheralFault> {
        if value & !(ITAMP | TAMP) != 0 {
            return refused(RESERVED);
        }
        if value & ITAMP_ADC4 != 0 {
            return refused(
                "internal tampers 7, 12 and 13, ADC4's watchdogs (TAMP_CR1 ITAMP7E, 12E and 13E)",
            );
        }
        Ok(())
    }

    /// Section 64.4.11: "Setting TAMPxIE is not allowed when the corresponding
    /// TAMPxMSK is set."
    fn masks_check(cr2: u32, ier: u32) -> Result<(), PeripheralFault> {
        if (cr2 & TAMPMSK) >> 16 & ier != 0 {
            return refused(
                "TAMP_IER's TAMPxIE with TAMP_CR2's TAMPxMSK set, which is not allowed",
            );
        }
        Ok(())
    }

    /// Refuse another mode for a tamper whose flag is set.
    fn modes_check(&self, cr2: u32, cr3: u32) -> Result<(), PeripheralFault> {
        let new = Domain { cr2, cr3, ..*self };
        if (self.potential() ^ new.potential()) & self.sr != 0 {
            return refused("a change of TAMPxNOER or ITAMPxNOER while the tamper's flag is set");
        }
        Ok(())
    }

    /// Who an access to the register at `offset` has to be from: whether it has
    /// to be secure, with TrustZone on, and privileged.
    fn protection(&self, offset: u32, reads: bool) -> (bool, bool) {
        let (secure, privileged) = (self.seccfgr, self.privcfgr);
        match offset {
            reg::SECCFGR if reads => (false, false),
            reg::SECCFGR => (true, privileged & TAMPPRIV != 0),
            reg::PRIVCFGR => (!reads && secure & TAMPSEC != 0, !reads),
            reg::MISR => (!reads && secure & TAMPSEC != 0, privileged & TAMPPRIV != 0),
            reg::COUNT1R => (secure & CNT1SEC != 0, privileged & CNT1PRIV != 0),
            reg::BKP0R..=reg::BKP31R => {
                let x = (offset - reg::BKP0R) / 4;
                if x < secure & BKPRWSEC {
                    (true, privileged & BKPRWPRIV != 0)
                } else if x < (secure & BKPWSEC) >> 16 {
                    (!reads, !reads && privileged & BKPWPRIV != 0)
                } else {
                    (false, false)
                }
            }
            _ => (secure & TAMPSEC != 0, privileged & TAMPPRIV != 0),
        }
    }

    /// Whether something of TAMP is secure.
    fn is_secure(&self) -> bool {
        self.seccfgr & !BHKLOCK != 0
    }

    /// Write TAMP_SECCFGR with `rights`, which may be of unprivileged code.
    /// TAMPSEC and CNT1SEC "cannot be written" with TrustZone off, and BHKLOCK
    /// "can only be written to 1".
    ///
    /// Section 64.4.7 has BKPRWPRIV keep BKPWSEC for privileged code, and
    /// section 64.7.9 BKPRWSEC, which is the end of the zone that it is about.
    /// The model goes by the second.
    fn seccfgr_write(
        &mut self,
        value: u32,
        rights: Rights,
        has_trustzone: bool,
    ) -> Result<(), PeripheralFault> {
        if value & !(TAMPSEC | BHKLOCK | CNT1SEC | ZONES) != 0 {
            return refused(RESERVED);
        }
        if value & 0xFF > ZONE_MAX || value >> 16 & 0xFF > ZONE_MAX {
            return refused("a protection zone past the backup registers (TAMP_SECCFGR)");
        }
        let mut kept = if has_trustzone { 0 } else { TAMPSEC | CNT1SEC };
        if !rights.privileged {
            let privileged = |bit| self.privcfgr & bit != 0;
            for (is_kept, bits) in [
                (privileged(CNT1PRIV), CNT1SEC),
                (privileged(BKPRWPRIV), BKPRWSEC | BHKLOCK),
                (privileged(BKPWPRIV), ZONES),
            ] {
                kept |= if is_kept { bits } else { 0 };
            }
        }
        self.seccfgr = self.seccfgr & (kept | BHKLOCK) | value & !kept;
        Ok(())
    }

    /// Write TAMP_PRIVCFGR with `rights`, which are of privileged code.
    /// "BKPWPRIV and BKPRWPRIV can be written in secure mode only" with
    /// TrustZone on.
    fn privcfgr_write(
        &mut self,
        value: u32,
        rights: Rights,
        has_trustzone: bool,
    ) -> Result<(), PeripheralFault> {
        if value & !(TAMPPRIV | BKPWPRIV | BKPRWPRIV | CNT1PRIV) != 0 {
            return refused(RESERVED);
        }
        let counter = if self.seccfgr & CNT1SEC != 0 { CNT1PRIV } else { 0 };
        let of_secure = BKPWPRIV | BKPRWPRIV | counter;
        let kept = if has_trustzone && !rights.secure { of_secure } else { 0 };
        self.privcfgr = self.privcfgr & kept | value & !kept;
        Ok(())
    }

    fn control(&self) -> Control {
        Control { cr1: self.cr1 & TAMP, cr2: self.cr2 & CR2_BITS, fltcr: self.fltcr }
    }
}

impl Regs {
    /// Catch up with RCC, the RTC and the pins.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let (reset_at, overflowed) = (shared.rtc.reset_at, shared.calendar_overflowed);
        if reset_at != self.domain_reset_at {
            self.domain_reset_at = reset_at;
            self.domain = Domain::default();
            self.inputs.domain_reset();
        }
        if std::mem::take(&mut self.timed_out) {
            self.internal(ITAMP11, cx)?;
        }
        // The RTC says so again after a system reset.
        if overflowed.is_some() && overflowed != self.overflowed {
            self.overflowed = overflowed;
            if self.domain.cr1 & ITAMP5 != 0 {
                self.internal(ITAMP5, cx)?;
            }
        }
        let setup = self.setup(cx);
        let found = self.inputs.detect(&setup, self.domain.sr & TAMP, cx)?;
        self.take(found, cx);
        if setup.tampts && setup.fltcr & super::TAMPFLT != 0 && setup.enabled & setup.masked != 0 {
            return refused(
                "the timestamp, with RTC_CR's TAMPTS, of a tamper input with TAMPxMSK set",
            );
        }
        let found = self.inputs.follow(&setup, self.domain.sr & TAMP, cx)?;
        cx.shared_mut::<Shared>().tamp_needs_clock = self.inputs.needs_clock();
        self.take(found, cx);
        Ok(())
    }

    /// The setup of the tamper inputs.
    fn setup(&self, cx: &BusCx) -> Setup {
        let shared = cx.shared::<Shared>();
        Setup {
            enabled: self.domain.cr1 & TAMP,
            trg: self.domain.cr2 >> 24,
            masked: (self.domain.cr2 & TAMPMSK) >> 16,
            fltcr: self.domain.fltcr,
            tampts: shared.tampts,
            at_enable: false,
            at_sample: false,
            prescaler: shared.rtc_prescaler,
            by: BY,
        }
    }

    /// Take the internal tamper `flag`, which is enabled.
    fn internal(&mut self, flag: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().tampts {
            return refused("the timestamp, with RTC_CR's TAMPTS, of an internal tamper");
        }
        self.raise(flag, cx);
        Ok(())
    }

    /// Raise the flags found, and tell the RTC of the tamper events that take a
    /// timestamp.
    fn take(&mut self, found: Found, cx: &mut BusCx) {
        if found.flags != 0 {
            self.raise(found.flags, cx);
        }
        for edge in found.stamps {
            cx.shared_mut::<Shared>().tamper_events.push(edge);
            let (driver, high) = &mut self.event;
            *high = !*high;
            cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
        }
    }

    /// Raise `flags`, and erase what their tampers erase.
    fn raise(&mut self, flags: u32, cx: &mut BusCx) {
        self.domain.sr |= flags;
        if flags & !self.domain.potential() != 0 {
            self.erase(cx);
        } else {
            self.crypto_erase(cx);
        }
    }

    /// Erase the device secrets: `tamp_confirmed` of table 644.
    fn erase(&mut self, cx: &mut BusCx) {
        self.domain.erase();
        self.banks.erase(SRAM2, cx);
        if self.domain.ercfgr & ERCFG0 != 0 {
            self.banks.erase(BACKUP, cx);
        }
        let shared = cx.shared_mut::<Shared>();
        shared.u5.dcache.erase();
        shared.u5.otfdecs.iter_mut().for_each(Regions::keys_erase);
        self.crypto_erase(cx);
    }

    /// Erase what `tamp_potential` of table 644 erases too.
    fn crypto_erase(&self, cx: &mut BusCx) {
        for &peripheral in &self.crypto {
            cx.peripheral_signal(peripheral, ERASE);
        }
    }

    /// The cycle at which the next sample, precharge or flag of a tamper input
    /// is due.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let edge = self.inputs.next_edge(&self.setup(cx));
        let time = edge.and_then(|edge| rtc::rtcclk(cx)?.edge(edge));
        time.map(|time| cx.clock.edge_at_or_after(time))
    }

    /// The flags whose interrupt is enabled, which are in TAMP_MISR, or with
    /// TAMPSEC in TAMP_SMISR.
    fn misr(&self) -> u32 {
        self.domain.sr & self.domain.ier
    }

    /// Whether an access may reach the register at `offset`. If not, it reads 0
    /// or changes nothing, and is an illegal one if it is not secure (section
    /// 64.4.5).
    fn passes(&self, offset: u32, reads: bool, cx: &mut BusCx) -> bool {
        let rights = cx.rights();
        let (secure, privileged) = self.domain.protection(offset, reads);
        let has_trustzone = cx.shared::<Shared>().u5.gtzc.has_trustzone();
        let verdict = if has_trustzone && secure && !rights.secure {
            Verdict::Illegal
        } else if privileged && !rights.privileged {
            Verdict::Denied
        } else {
            Verdict::Open
        };
        gtzc::passes(verdict, gtzc::TAMP, cx)
    }

    /// Tell RAMCFG whether TAMP blocks the SRAMs, RCC whether internal tamper
    /// 3 is enabled, PWR of the interrupt request, and the RTC of a flag.
    fn publish(&mut self, cx: &mut BusCx) {
        let is_blocked = self.domain.is_blocked();
        let shared = cx.shared_mut::<Shared>();
        shared.u5.aware.is_tamp_secure = self.domain.is_secure();
        shared.u5.lse_tamper = self.domain.cr1 & ITAMP3 != 0;
        shared.u5.srams.blocked[SRAM2] = is_blocked;
        shared.u5.srams.blocked[BACKUP] = is_blocked && self.domain.ercfgr & ERCFG0 != 0;
        let (requests, flagged) = (self.misr() != 0, self.domain.sr != 0);
        for ((driver, high), on) in [(&mut self.wakes, requests), (&mut self.flags, flagged)] {
            if *high != on {
                *high = on;
                cx.drive(*driver, if on { Drive::High } else { Drive::Low });
            }
        }
    }

    /// The offset of the register at `addr`, which an access of `size` reaches.
    fn offset(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("TAMP with its clock disabled in RCC_APB3ENR (RTCAPBEN)");
        }
        if cx.shared::<Shared>().rtc.held {
            return refused("an access to TAMP while RCC_BDCR's BDRST holds it in reset");
        }
        let offset = addr - self.base;
        if !REGISTERS.iter().any(|register| register.offset == offset & !3) {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to TAMP narrower than a word");
        }
        Ok(offset)
    }

    /// Refuse a new setup of the inputs that the model does not have.
    fn inputs_check(&self, new: Domain, cx: &BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let clocked = rtc::rtcclk(cx).is_some_and(|clock| clock.edge_at_or_before(now).is_some());
        self.inputs.change_check(self.domain.control(), new.control(), clocked)
    }

    fn cr2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CR2_BITS | BKERASE | BKBLOCK) != 0 {
            return refused(RESERVED);
        }
        // "This bit is always read as 0."
        let cr2 = value & !BKERASE;
        Domain::masks_check(cr2, self.domain.ier)?;
        self.domain.modes_check(cr2, self.domain.cr3)?;
        self.inputs_check(Domain { cr2, ..self.domain }, cx)?;
        let blocks = cr2 & !self.domain.cr2 & BKBLOCK != 0;
        self.domain.cr2 = cr2;
        if value & BKERASE != 0 {
            self.erase(cx);
        } else if blocks {
            self.crypto_erase(cx);
        }
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CR1 => {
                Domain::cr1_check(value)?;
                self.inputs_check(Domain { cr1: value, ..self.domain }, cx)?;
                self.inputs.outputs_check(value & !self.domain.cr1 & TAMP, cx)?;
                self.domain.cr1 = value;
            }
            reg::CR2 => self.cr2_write(value, cx)?,
            reg::CR3 if value & !ITAMP_NOER != 0 => return refused(RESERVED),
            reg::CR3 => {
                self.domain.modes_check(self.domain.cr2, value)?;
                self.domain.cr3 = value;
            }
            reg::FLTCR if value & !FLTCR_BITS != 0 => return refused(RESERVED),
            reg::FLTCR => {
                self.inputs_check(Domain { fltcr: value, ..self.domain }, cx)?;
                self.domain.fltcr = value;
            }
            reg::ATCR1 if value != ATCR1_RESET => {
                return refused("active tamper detection (TAMP_ATCR1)");
            }
            reg::ATCR2 if value != 0 => return refused("active tamper detection (TAMP_ATCR2)"),
            reg::ATSEEDR => return refused("active tamper detection (TAMP_ATSEEDR)"),
            reg::SECCFGR | reg::PRIVCFGR => {
                let has_trustzone = cx.shared::<Shared>().u5.gtzc.has_trustzone();
                let rights = cx.rights();
                match offset {
                    reg::SECCFGR => self.domain.seccfgr_write(value, rights, has_trustzone)?,
                    _ => self.domain.privcfgr_write(value, rights, has_trustzone)?,
                }
            }
            reg::IER | reg::SCR if value & !(ITAMP | TAMP) != 0 => return refused(RESERVED),
            reg::IER => {
                Domain::masks_check(self.domain.cr2, value)?;
                self.domain.ier = value;
            }
            reg::SCR => self.domain.sr &= !value,
            reg::COUNT1R => {
                if self.domain.count() {
                    self.internal(ITAMP8, cx)?;
                }
            }
            reg::ERCFGR if value & !ERCFG0 != 0 => return refused(RESERVED),
            reg::ERCFGR => self.domain.ercfgr = value,
            reg::BKP0R..=reg::BKP31R => {
                let x = ((offset - reg::BKP0R) / 4) as usize;
                if !self.domain.is_locked(x) && !self.domain.is_blocked() {
                    self.domain.backup[x] = value;
                }
            }
            // Read-only, or with nothing to change.
            _ => {}
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, size, cx)?;
        self.catch_up(cx)?;
        if !self.passes(offset, true, cx) {
            return Ok(0);
        }
        let domain = &self.domain;
        let is_secure = domain.seccfgr & TAMPSEC != 0;
        Ok(match offset {
            reg::CR1 => domain.cr1,
            reg::CR2 => domain.cr2,
            reg::CR3 => domain.cr3,
            reg::FLTCR => domain.fltcr,
            reg::ATCR1 => ATCR1_RESET,
            reg::SECCFGR => domain.seccfgr,
            reg::PRIVCFGR => domain.privcfgr,
            reg::IER => domain.ier,
            reg::SR => domain.sr,
            reg::MISR if !is_secure => self.misr(),
            reg::SMISR if is_secure => self.misr(),
            reg::COUNT1R => domain.count,
            reg::ERCFGR => domain.ercfgr,
            reg::BKP0R..=reg::BKP31R => {
                let x = ((offset - reg::BKP0R) / 4) as usize;
                if domain.is_locked(x) || domain.is_blocked() { 0 } else { domain.backup[x] }
            }
            // Write-only, or with nothing to show. No document says what
            // TAMP_MISR and TAMP_SMISR have for the other state's flags, whose
            // names say it.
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
        let offset = self.offset(addr, size, cx)?;
        if !cx.shared::<Shared>().dbp {
            return refused("a write to TAMP while PWR_DBPR's DBP is clear");
        }
        self.catch_up(cx)?;
        if !self.passes(offset, false, cx) {
            return Ok(());
        }
        self.register_write(offset, value, cx)?;
        self.catch_up(cx)
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        if self.misr() != 0 { 1 << self.irq } else { 0 }
    }

    /// Sections 64.7.1 to 64.7.18: "System reset: not affected". Standby and
    /// Shutdown leave the backup domain its supply.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if cause == Reset::PowerOn {
            // It gives back the pins as it follows them again.
            let inputs = self.inputs;
            self.clone_from(initial);
            self.inputs = inputs;
            self.inputs.domain_reset();
        }
        // Table 644: "IWDG reset when tamper flag is set".
        let is_timeout = self.domain.sr != 0 && self.domain.cr1 & ITAMP11 != 0;
        self.timed_out |= cause == Reset::Watchdog && is_timeout;
        // The function starts again, and has let go of the lines.
        self.inputs.reset();
        (self.wakes, self.event, self.flags) = (initial.wakes, initial.event, initial.flags);
    }

    /// Refuse the modes that the chip would not go into, or not leave.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            return Ok(false);
        }
        let shared = cx.shared::<Shared>();
        let on = self.domain.cr1 & self.domain.ier & (ITAMP5 | TAMP) != 0;
        let masked = match shared.stop_3_with {
            _ if shared.standby.is_some() || !on => None,
            Some(with) => (!with.tamp).then_some(
                "Stop 3 mode with an interrupt of TAMP on and not as the source of WKUP8 \
                 (PWR_WUCR1 and PWR_WUCR3), so that it does not wake the chip",
            ),
            None => (shared.srdamr & RTCAPBAMEN == 0).then_some(
                "Stop mode with an interrupt of TAMP on and RCC_SRDAMR's RTCAPBAMEN clear, so \
                 that it does not wake the chip",
            ),
        };
        if let Some(what) = masked {
            return refused(what);
        }
        if self.misr() != 0 {
            return refused(
                "Stop, Standby or Shutdown mode with a flag of TAMP and its interrupt enable set, \
                 which aborts the entry",
            );
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
