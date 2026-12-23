//! The tamper detection and backup registers, TAMP, of the STM32G071: RM0444
//! rev 6 chapter 31.
//!
//! Five backup registers keep what firmware writes to them through a system
//! reset, Standby and Shutdown. TAMP is in the RTC domain, which only a
//! power-on reset or RCC_BDCR's BDRST resets.
//!
//! Internal tamper 5 is the overflow of the RTC's calendar. ITAMP5F rises as
//! the calendar reaches its largest value, if ITAMP5E is set, as it is after a
//! reset (section 31.6.1), and requests the interrupt with ITAMP5IE. While a
//! tamper flag is set, the backup registers are "forced to reset value"
//! (section 31.6.8): they read 0 and take no writes.
// TODO: measure on hardware: whether ITAMP5F rises again after firmware clears
// it while the calendar stands at its largest value, and whether it rises when
// ITAMP5E is set there (the model: neither), and whether it does when firmware
// sets the calendar to that value (the model: it does).
//!
//! The other internal tampers have nothing in the model that sets them off:
//! crystals do not fail, which 3 and 4 watch the LSE and the HSE for, and
//! nobody reads out the chip as its maker, which is 6. Their enables are kept.
//!
//! The interrupt goes to the NVIC, on the RTC's vector, and to PWR's internal
//! wake-up line, which wakes the chip from Standby and Shutdown. It wakes it
//! from Stop mode if EXTI_IMR1 unmasks EXTI's line 21 (table 65), and sends the
//! core an event if EXTI_EMR1 does. As with the RTC, Stop mode is a fault while
//! both mask the line and an interrupt of TAMP is on, and any of the modes is
//! while it is requested, which aborts the entry.
//!
//! Not modelled, and a fault: the tamper inputs TAMP_INx, whose settings in
//! TAMP_CR2 and TAMP_FLTCR are kept, as they change nothing while TAMPxE is
//! clear. So are accesses narrower than a word, which section 31.6 rules out,
//! accesses with RTCAPBEN clear or while BDRST holds the domain in reset, and
//! writes with PWR_CR1's DBP clear, as section 31.3.3 does not say what comes
//! of one.
// TODO: measure on hardware: whether DBP protects TAMP_SCR too, and whether a
// write without it is ignored.
//!
//! ES0418 rev 6 section 2.10.2, by which internal tamper 3 fails to raise its
//! flag with RTC_CR's TAMPTS set, cannot come up: the model has neither.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Time, first};

use crate::exti::DirectLine;
use crate::gate::Gate;
use crate::rcc::RTC_DOMAIN_RESET;
use crate::rtc::CALENDAR_OVERFLOW;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, pwr};

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const FLTCR: u32 = 0x0C;
    pub const IER: u32 = 0x2C;
    pub const SR: u32 = 0x30;
    pub const MISR: u32 = 0x34;
    pub const SCR: u32 = 0x3C;
    pub const BKP0R: u32 = 0x100;
    pub const BKP4R: u32 = 0x110;
}

/// The bits of tamper inputs 1 to 3 in TAMP_CR1, TAMP_IER, TAMP_SR, TAMP_MISR
/// and TAMP_SCR. Section 31.6.1.
pub const TAMP: u32 = 0b111;
/// The bits of internal tampers 3 to 6 there.
pub const ITAMP: u32 = 0b1111 << 18;
/// The bit of internal tamper 5, the calendar's overflow, there.
pub const ITAMP5: u32 = 1 << 20;
/// TAMP_CR1 after a reset, with the internal tampers enabled. Its other bits
/// from 16 are reserved.
pub const CR1_RESET: u32 = 0xFFFF_0000;
/// TAMP_CR2's TAMPxTRG, TAMPxMSK and TAMPxNOER. Section 31.6.2.
const CR2_BITS: u32 = TAMP << 24 | TAMP << 16 | TAMP;
/// Section 31.6.3.
const FLTCR_BITS: u32 = 0xFF;

/// TAMP's line in EXTI. Table 65.
const EXTI_LINE: u32 = 21;

/// TAMP's registers, with their reset values after an RTC domain reset.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(CR1_RESET) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "FLTCR", offset: reg::FLTCR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "MISR", offset: reg::MISR, reset: Some(0) },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
    ModelledRegister { name: "BKP0R", offset: reg::BKP0R, reset: Some(0) },
    ModelledRegister { name: "BKP1R", offset: reg::BKP0R + 4, reset: Some(0) },
    ModelledRegister { name: "BKP2R", offset: reg::BKP0R + 8, reset: Some(0) },
    ModelledRegister { name: "BKP3R", offset: reg::BKP0R + 12, reset: Some(0) },
    ModelledRegister { name: "BKP4R", offset: reg::BKP4R, reset: Some(0) },
];

pub type Tamp = Async<Regs>;

/// Add TAMP.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("TAMP has one interrupt") };
    let wakes = cx.signal(pwr::TAMP_WAKES);
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        line: DirectLine::new(EXTI_LINE),
        cr1: CR1_RESET,
        cr2: 0,
        fltcr: 0,
        ier: 0,
        sr: 0,
        bkp: [0; 5],
        overflowed: None,
        domain_reset_at: Time::ZERO,
        nets: [cx.signal(RTC_DOMAIN_RESET), cx.signal(CALENDAR_OVERFLOW)],
        wakes: (cx.sim.add_driver(wakes, Electrical::PLACEHOLDER), false),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Follow the calendar's overflow and the RTC domain's resets, and tell PWR of
/// an interrupt request.
async fn behaviour(cx: Cx<Regs>) {
    let [reset, overflow] = cx.regs(|regs| regs.nets);
    loop {
        cx.access(|regs, bus| {
            regs.sync(bus);
            regs.publish(bus);
        });
        first([cx.written(), cx.changed(reset), cx.changed(overflow)]).await;
    }
}

/// TAMP's registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// The line in EXTI that the interrupt request is on.
    line: DirectLine,
    cr1: u32,
    cr2: u32,
    fltcr: u32,
    ier: u32,
    sr: u32,
    bkp: [u32; 5],
    /// The last overflow of the calendar seen.
    overflowed: Option<Time>,
    /// The last RTC domain reset seen.
    domain_reset_at: Time,
    /// The nets of [`RTC_DOMAIN_RESET`] and [`CALENDAR_OVERFLOW`].
    nets: [NetId; 2],
    /// The driver of [`pwr::TAMP_WAKES`], and whether it drives it high.
    wakes: (DriverId, bool),
}

impl Regs {
    /// Catch up with RCC and the RTC.
    fn sync(&mut self, cx: &BusCx) {
        let shared = cx.shared::<Shared>();
        let reset_at = shared.rtc.reset_at;
        if reset_at != self.domain_reset_at {
            let regs = self.clone();
            *self = Regs {
                cr1: CR1_RESET,
                cr2: 0,
                fltcr: 0,
                ier: 0,
                sr: 0,
                bkp: [0; 5],
                domain_reset_at: reset_at,
                ..regs
            };
        }
        // The RTC says so again after a system reset.
        let overflowed = shared.calendar_overflowed;
        if overflowed.is_some() && overflowed != self.overflowed {
            self.overflowed = overflowed;
            if self.cr1 & ITAMP5 != 0 {
                self.sr |= ITAMP5;
                self.bkp = [0; 5];
            }
        }
    }

    /// TAMP_MISR: the flags whose interrupt is enabled.
    fn misr(&self) -> u32 {
        self.sr & self.ier
    }

    /// Tell EXTI and PWR whether TAMP requests its interrupt.
    fn publish(&mut self, cx: &mut BusCx) {
        let requests = self.misr() != 0;
        self.line.follow(requests, cx);
        let (driver, high) = &mut self.wakes;
        if *high != requests {
            *high = requests;
            cx.drive(*driver, if requests { Drive::High } else { Drive::Low });
        }
    }

    fn check(&self, size: Size, cx: &BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if !shared.gates.is_on(self.gate) {
            return refuse("TAMP with its clock disabled in RCC_APBENR1 (RTCAPBEN)");
        }
        if shared.rtc.held {
            return refuse("an access to TAMP while RCC_BDCR's BDRST holds it in reset");
        }
        if size != Size::Word {
            return refuse("an access to TAMP narrower than a word");
        }
        Ok(())
    }

    fn read_register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::FLTCR => self.fltcr,
            reg::IER => self.ier,
            reg::SR => self.sr,
            reg::MISR => self.misr(),
            // Write-only.
            reg::SCR => 0,
            reg::BKP0R..=reg::BKP4R => self.bkp[((offset - reg::BKP0R) / 4) as usize],
            _ => return Err(self.names.no_model(offset)),
        })
    }

    fn write_register(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        match offset {
            reg::CR1 if (value ^ CR1_RESET) & !(ITAMP | TAMP) != 0 => {
                return refuse("a reserved bit of TAMP_CR1");
            }
            reg::CR1 if value & TAMP != 0 => {
                return refuse("the tamper inputs (TAMP_CR1 TAMP1E, TAMP2E, TAMP3E)");
            }
            reg::CR1 => self.cr1 = value,
            reg::CR2 if value & !CR2_BITS != 0 => return refuse("a reserved bit of TAMP_CR2"),
            reg::CR2 => self.cr2 = value,
            reg::FLTCR if value & !FLTCR_BITS != 0 => {
                return refuse("a reserved bit of TAMP_FLTCR");
            }
            reg::FLTCR => self.fltcr = value,
            reg::IER if value & !(ITAMP | TAMP) != 0 => {
                return refuse("a reserved bit of TAMP_IER");
            }
            reg::IER => self.ier = value,
            // Read-only.
            reg::SR | reg::MISR => {}
            reg::SCR if value & !(ITAMP | TAMP) != 0 => {
                return refuse("a reserved bit of TAMP_SCR");
            }
            reg::SCR => self.sr &= !value,
            reg::BKP0R..=reg::BKP4R => {
                // Section 31.6.8: "It is forced to reset value as long as there
                // is at least one internal or external tamper flag being set."
                if self.sr == 0 {
                    self.bkp[((offset - reg::BKP0R) / 4) as usize] = value;
                }
            }
            _ => return Err(self.names.no_model(offset)),
        }
        // Sections 31.3.4 and 31.6.2.
        if self.cr2 >> 16 & self.ier & TAMP != 0 {
            return refuse("TAMP_IER's TAMPxIE with TAMP_CR2's TAMPxMSK set, which is not allowed");
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx);
        self.read_register(addr - self.base)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        if !cx.shared::<Shared>().dbp {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to TAMP while PWR_CR1's DBP is clear",
            });
        }
        self.sync(cx);
        self.write_register(addr - self.base, value)
    }
}

impl Registers for Regs {
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.misr() != 0 { 1 << self.irq } else { 0 }
    }

    /// TAMP is in the RTC domain, which only a power-on reset resets here:
    /// sections 5.1.2, 31.6.1 to 31.6.6 and 31.6.8, "System reset: not
    /// affected". Standby and Shutdown leave its supply (section 5.1.1).
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if cause == Reset::PowerOn {
            self.clone_from(initial);
        }
        // The function starts again, and has let go of the line.
        self.wakes = initial.wakes;
    }

    /// Refuse the modes that the chip would not go into, or not leave.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            return Ok(false);
        }
        let shared = cx.shared::<Shared>();
        let on = self.cr1 & self.ier & ITAMP5 != 0;
        if shared.standby.is_none() && on && !self.line.wakes(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with an interrupt of TAMP on and its line 21 masked in EXTI_IMR1 \
                       and EXTI_EMR1, so that it does not wake the chip",
            });
        }
        if self.misr() != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop, Standby or Shutdown mode with a flag of TAMP and its interrupt enable \
                       set, which aborts the entry",
            });
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
