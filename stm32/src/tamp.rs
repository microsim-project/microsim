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
//! Tamper inputs 1 and 2 are TAMP_IN1 and TAMP_IN2, on the pads that the
//! chip's description gives them, PC13 and PA0 on the G071 (DS12232 rev 5
//! table 12). The model has their edge detection, with TAMP_FLTCR's TAMPFLT
//! 0. While TAMPxE is set, TAMP has the pad as an input: the port's output
//! and pulls do not act on it, but IDR and EXTI still read it (see
//! `crate::gpio`). A revision B STM32G071 on a NUCLEO-G071RB has it so on
//! both, as section 30.3.3 gives it for PC13, "whatever the GPIO
//! configuration". Where the package bonds another pad to the same pin, that
//! pad's port drives it as before.
//!
//! The detection sees the pin's level, inverted by TAMPxTRG: TAMPxF is set
//! when a change of the pin, of TAMPxE or of TAMPxTRG makes that level rise
//! while TAMPxE is set. That is the rising edge, or with TAMPxTRG the falling
//! one, of section 31.3.4. While TAMPxE is clear, it sees the pin as low,
//! unless the pad is in the RTC domain (section 4.1.2), so that a pin already
//! high as TAMPxE is set with TAMPxTRG 0 sets the flag, as the caution there
//! has it, but only on a pad outside that domain. The chip above has it so,
//! without RTCCLK too: on PA0, enabling at high with TAMPxTRG 0 sets the flag
//! and enabling at low with TAMPxTRG 1 does not, while on PC13 enabling at
//! high sets nothing. On both, changing TAMPxTRG while TAMPxE is set sets it
//! if the pin goes to the active level, clearing TAMPxE never does, and
//! clearing the flag while the pin stays at its active level does not set it
//! again. The flag is set at once: the chip has it by the second read of
//! TAMP_SR after the write that enables the input. A floating pin, or one at a
//! level nobody knows, is seen as low and is a finding while TAMPxE is set.
// TODO: measure on hardware a falling edge of the pin itself with TAMPxTRG 1,
// which needs something outside the chip to drive the pin (the model: as the
// rising one).
//!
//! Level detection with filtering, TAMPFLT not 0, samples each enabled input
//! on RTCCLK, every period that TAMPFREQ gives. The first sample comes 30
//! RTCCLK edges after the write that enables the input. Before each sample the
//! precharge pulls the pin up for TAMPPRCH's edges, unless TAMPPUDIS is set.
//! TAMPxTRG 0 makes low the active level, and 1 high (section 31.6.2). After
//! TAMPFLT's 2, 4 or 8 samples in a row at the active level, the flag rises at
//! the third tick of ck_apre, of the RTC's asynchronous prescaler: "3 ck_apre
//! cycles" (section 31.3.4). Samples up to the flag and while it is set do not
//! count, and the count starts again after it. With TAMPxMSK the flag stays
//! clear and erases nothing. A revision B STM32G071 on a NUCLEO-G071RB has all
//! of this, with the latency from 30 edges and 3 ticks of ck_apre at PREDIV_A
//! 0, and from 30 edges and 2 to 3 ticks at PREDIV_A 127 by the phase of
//! ck_apre. Without a calendar, the RTC's prescaler ticks from RTCEN with the
//! PREDIV_A that a domain reset leaves.
// TODO: measure on hardware: whether inputs enabled at different times share
// their samples (the model: each has its own), and the edge from which the
// precharge pulls (the model: TAMPPRCH's edges before the sample, which it
// reads with the pull on).
//!
//! With RTC_CR's TAMPTS, a tamper event takes a timestamp (see [`crate::rtc`]),
//! and in edge detection too, its flag rises at the third tick of ck_apre
//! after it: "3 ck_apre cycles when TAMPTS = 1" (section 31.3.4). An event on
//! an input whose flag is due or set is not detected then. A revision B
//! STM32G071 on a NUCLEO-G071RB has TAMP1F at the third tick with TAMPTS, in
//! edge detection.
//!
//! The sampling needs RTCCLK, which RCC then refuses to change, and runs on
//! in Stop mode and Standby on the LSE or the LSI (table 162). In Shutdown on
//! the LSI, which stops, RCC refuses the RTC already.
//!
//! A tamper flag erases the backup registers, unless it is that of an input
//! whose TAMPxNOER is set. While a flag that erases them is set, they read 0
//! and take no writes. The chip above takes writes with only the flag of an
//! input with TAMPxNOER set.
//!
//! While a flag is set, TAMP drives [`rtc::output::TAMPER_FLAGS`] high, which
//! RTC_CR's TAMPOE puts on the RTC's output TAMPALRM.
//!
//! The interrupt goes to the NVIC, on the RTC's vector, and to PWR's internal
//! wake-up line, which wakes the chip from Standby and Shutdown. It wakes it
//! from Stop mode if EXTI_IMR1 unmasks EXTI's line 21 (table 65), and sends the
//! core an event if EXTI_EMR1 does. As with the RTC, Stop mode is a fault while
//! both mask the line and an interrupt of TAMP is on, and any of the modes is
//! while it is requested, which aborts the entry.
//!
//! Not modelled, and a fault: a tamper input without a pin on the part's
//! package, as TAMP_IN3 on the G071, one on a pin that an output of the RTC
//! drives, which RM0444 rev 6 table 153 orders, filtering without RTCCLK or
//! while the RTC's prescaler stands in initialisation mode, TAMPxMSK in edge
//! detection, which does not have it, and a change of TAMP_FLTCR, or of
//! TAMP_CR2 for an input with filtering, while an input is enabled, which
//! section 31.6.1 has set up before. So are the timestamps of a masked input
//! and of internal tamper 5, which the manual does not describe. The trigger to
//! the LPTIMs is LPTIM's to refuse. So are
//! accesses narrower than a word, which section 31.6 rules out, accesses with
//! RTCAPBEN clear or while BDRST holds the domain in reset, and writes with
//! PWR_CR1's DBP clear, as section 31.3.3 does not say what comes of one.
// TODO: measure on hardware: whether DBP protects TAMP_SCR too, and whether a
// write without it is ignored.
//!
//! The detection is in [`input`], which the STM32U5's TAMP shares (see [`u5`]),
//! and the RTC of the STM32F3 and the STM32F4 for its own tamper inputs.
// TODO: measure on hardware: whether PWR's pulls act on a pin that TAMP has, in
// Standby and Shutdown (the model: they do).
//!
//! ES0418 rev 6 section 2.10.2, by which internal tamper 3 fails to raise its
//! flag with RTC_CR's TAMPTS set, cannot come up: the model has neither.

#[cfg(all(test, any(feature = "stm32g0", feature = "stm32u5")))]
pub use input::TAMPPUDIS;
use input::{Control, Found, Inputs, Setup};
pub use input::{MOST, TAKEN, TAMPFLT};
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Time, first};

use crate::exti::DirectLine;
use crate::gate::Gate;
use crate::rcc::RTC_DOMAIN_RESET;
use crate::rtc::{self, CALENDAR_OVERFLOW};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, pwr};

pub mod input;
#[cfg(feature = "stm32u5")]
pub mod u5;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const FLTCR: u32 = 0x0C;
    pub const IER: u32 = 0x2C;
    pub const SR: u32 = 0x30;
    pub const MISR: u32 = 0x34;
    pub const SCR: u32 = 0x3C;
    pub const BKP0R: u32 = 0x100;
}

/// What differs between the TAMPs of the chips that share this model.
#[derive(Clone, Copy, Debug)]
pub struct Layout {
    /// The bits of the tamper inputs in TAMP_CR1, TAMP_IER, TAMP_SR, TAMP_MISR
    /// and TAMP_SCR.
    pub inputs: u32,
    /// The bits of the internal tampers there.
    pub internal: u32,
    /// That of the calendar's overflow.
    pub overflow: u32,
    /// TAMP_CR1 after a reset. Its other bits are reserved.
    pub cr1_reset: u32,
    /// The bits of TAMP_FLTCR.
    pub fltcr_bits: u32,
    /// Those that the chip lacks and the detection takes as set.
    pub fltcr_fixed: u32,
    /// An input enabled at its active level in edge detection is an event.
    pub at_enable: bool,
    /// See [`Setup::at_sample`].
    pub at_sample: bool,
    /// Its line in EXTI, and the fault of Stop mode with that masked.
    pub line: (u32, &'static str),
}

/// The STM32G071's.
pub const G0: Layout = Layout {
    inputs: 0b111,
    internal: 0b1111 << 18,
    overflow: ITAMP5,
    cr1_reset: CR1_RESET,
    fltcr_bits: 0xFF,
    fltcr_fixed: 0,
    // A revision B STM32G071 has none on PC13: see the module's documentation.
    at_enable: false,
    at_sample: false,
    // Table 65.
    line: (
        21,
        "Stop mode with an interrupt of TAMP on and its line 21 masked in EXTI_IMR1 and \
         EXTI_EMR1, so that it does not wake the chip",
    ),
};

/// The bit of internal tamper 5, the calendar's overflow, of the STM32G071.
/// Section 31.6.1.
pub const ITAMP5: u32 = 1 << 20;
/// TAMP_CR1 after a reset, with the internal tampers enabled. Its other bits
/// from 16 are reserved.
pub const CR1_RESET: u32 = 0xFFFF_0000;
/// What findings of the tamper inputs name.
const BY: &str = "a tamper input of TAMP";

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
    ModelledRegister { name: "BKP4R", offset: reg::BKP0R + 16, reset: Some(0) },
];

/// Add the STM32G0's TAMP.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&G0, description, chip, cx);
}

/// Add TAMP, laid out as `layout`, with as many backup registers as the
/// description gives.
pub fn add_with(
    layout: &'static Layout,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let &[irq] = description.interrupts.as_slice() else { panic!("TAMP has one interrupt") };
    let inputs = Inputs::new(chip, cx);
    let wakes = cx.signal(pwr::TAMP_WAKES);
    let event = cx.signal(rtc::TAMPER_EVENT);
    let flags = cx.signal(rtc::output::TAMPER_FLAGS);
    let backups = description.registers.iter().filter(|register| register.name.starts_with("BKP"));
    let regs = Regs {
        layout,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        line: DirectLine::new(layout.line.0),
        cr1: layout.cr1_reset,
        cr2: 0,
        fltcr: 0,
        ier: 0,
        sr: 0,
        bkp: vec![0; backups.count()],
        erases: 0,
        overflowed: None,
        domain_reset_at: Time::ZERO,
        nets: [cx.signal(RTC_DOMAIN_RESET), cx.signal(CALENDAR_OVERFLOW)],
        inputs,
        wakes: (cx.sim.driver_add(wakes, Electrical::PLACEHOLDER), false),
        event: (cx.sim.driver_add(event, Electrical::PLACEHOLDER), false),
        flags: (cx.sim.driver_add(flags, Electrical::PLACEHOLDER), false),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Follow the calendar's overflow, the RTC domain's resets and the tamper
/// inputs, and tell PWR of an interrupt request.
async fn behaviour(cx: Cx<Regs>) {
    let [reset, overflow] = cx.regs(|regs| regs.nets);
    loop {
        let (pins, wake) = cx.access(|regs, bus| {
            let caught = regs.sync(bus).and_then(|()| regs.detect(bus));
            if let Err(fault) = caught.and_then(|()| regs.follow(bus)) {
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

/// TAMP's registers.
#[derive(Clone)]
pub struct Regs {
    layout: &'static Layout,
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
    bkp: Vec<u32>,
    /// The last of [`Shared::backup_erases`] seen.
    erases: u32,
    /// The last overflow of the calendar seen.
    overflowed: Option<Time>,
    /// The last RTC domain reset seen.
    domain_reset_at: Time,
    /// The nets of [`RTC_DOMAIN_RESET`] and [`CALENDAR_OVERFLOW`].
    nets: [NetId; 2],
    /// The driver of [`pwr::TAMP_WAKES`], and whether it drives it high.
    wakes: (DriverId, bool),
    /// The driver of [`rtc::TAMPER_EVENT`], and whether it drives it high.
    event: (DriverId, bool),
    /// The driver of [`rtc::output::TAMPER_FLAGS`], and whether it drives it
    /// high.
    flags: (DriverId, bool),
    inputs: Inputs,
}

impl Regs {
    /// Catch up with RCC and the RTC.
    fn sync(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if shared.backup_erases != self.erases {
            self.erases = shared.backup_erases;
            self.bkp.fill(0);
        }
        let reset_at = shared.rtc.reset_at;
        if reset_at != self.domain_reset_at {
            let regs = self.clone();
            *self = Regs {
                cr1: self.layout.cr1_reset,
                cr2: 0,
                fltcr: 0,
                ier: 0,
                sr: 0,
                bkp: vec![0; self.bkp.len()],
                domain_reset_at: reset_at,
                ..regs
            };
            self.inputs.domain_reset();
        }
        // The RTC says so again after a system reset.
        let overflowed = shared.calendar_overflowed;
        if overflowed.is_some() && overflowed != self.overflowed {
            self.overflowed = overflowed;
            if self.cr1 & self.layout.overflow != 0 {
                if shared.tampts {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the timestamp of internal tamper 5, the calendar's overflow, with \
                               RTC_CR's TAMPTS",
                    });
                }
                self.sr |= self.layout.overflow;
                self.bkp.fill(0);
            }
        }
        Ok(())
    }

    /// The flags that erase the backup registers: all of them but those of the
    /// inputs with TAMPxNOER set.
    fn erasing(&self) -> u32 {
        self.sr & !(self.cr2 & self.layout.inputs)
    }

    /// The setup of the tamper inputs.
    fn setup(&self, cx: &BusCx) -> Setup {
        let shared = cx.shared::<Shared>();
        Setup {
            enabled: self.cr1 & self.layout.inputs,
            trg: self.cr2 >> 24 & self.layout.inputs,
            masked: self.cr2 >> 16 & self.layout.inputs,
            fltcr: self.fltcr | self.layout.fltcr_fixed,
            tampts: shared.tampts,
            at_enable: self.layout.at_enable,
            at_sample: self.layout.at_sample,
            prescaler: shared.rtc_prescaler,
            by: BY,
        }
    }

    /// Take the events of the tamper inputs in edge detection.
    fn detect(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let found = self.inputs.detect(&self.setup(cx), self.sr & self.layout.inputs, cx)?;
        self.take(found, cx);
        Ok(())
    }

    /// Raise the flags found, erase the backup registers for them, and tell the
    /// RTC of the tamper events that take a timestamp.
    fn take(&mut self, found: Found, cx: &mut BusCx) {
        self.sr |= found.flags;
        if self.erasing() != 0 {
            self.bkp.fill(0);
        }
        for edge in found.stamps {
            cx.shared_mut::<Shared>().tamper_events.push(edge);
            let (driver, high) = &mut self.event;
            *high = !*high;
            cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
        }
    }

    /// Whether TAMP_FLTCR selects level detection with filtering.
    fn filtering(&self) -> bool {
        self.fltcr & TAMPFLT != 0
    }

    /// Give and take the pins, and take the samples and raise the flags that
    /// are due.
    fn follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let setup = self.setup(cx);
        if setup.tampts && self.filtering() && setup.enabled & setup.masked != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the timestamp, with RTC_CR's TAMPTS, of a tamper input with TAMPxMSK set",
            });
        }
        let found = self.inputs.follow(&setup, self.sr & self.layout.inputs, cx)?;
        cx.shared_mut::<Shared>().tamp_needs_clock = self.inputs.needs_clock();
        self.take(found, cx);
        Ok(())
    }

    /// The cycle at which the next sample, precharge or flag of a tamper input
    /// is due.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let edge = self.inputs.next_edge(&self.setup(cx))?;
        Some(cx.clock.edge_at_or_after(rtc::rtcclk(cx)?.edge(edge)?))
    }

    /// Refuse a setup of the tamper inputs that the model does not have.
    fn inputs_check(
        &self,
        (cr1, cr2, fltcr): (u32, u32, u32),
        clocked: bool,
    ) -> Result<(), PeripheralFault> {
        let inputs = self.layout.inputs;
        let was = Control { cr1: self.cr1 & inputs, cr2: self.cr2, fltcr: self.fltcr };
        self.inputs.change_check(was, Control { cr1: cr1 & inputs, cr2, fltcr }, clocked)
    }

    /// TAMP_MISR: the flags whose interrupt is enabled.
    fn misr(&self) -> u32 {
        self.sr & self.ier
    }

    /// Tell EXTI and PWR whether TAMP requests its interrupt, and the RTC
    /// whether a flag is set.
    fn publish(&mut self, cx: &mut BusCx) {
        let requests = self.misr() != 0;
        self.line.follow(requests, cx);
        let flagged = self.sr != 0;
        for ((driver, high), on) in [(&mut self.wakes, requests), (&mut self.flags, flagged)] {
            if *high != on {
                *high = on;
                cx.drive(*driver, if on { Drive::High } else { Drive::Low });
            }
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

    fn register_read(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::FLTCR => self.fltcr,
            reg::IER => self.ier,
            reg::SR => self.sr,
            reg::MISR => self.misr(),
            // Write-only.
            reg::SCR => 0,
            _ => match self.backup(offset) {
                Some(index) => self.bkp[index],
                None => return Err(self.names.no_model(offset)),
            },
        })
    }

    /// Which backup register is at `offset`, if one is.
    fn backup(&self, offset: u32) -> Option<usize> {
        let index = (offset.checked_sub(reg::BKP0R)? / 4) as usize;
        (index < self.bkp.len()).then_some(index)
    }

    /// Take a write of `value` at `offset`. `clocked` says that RTCCLK runs.
    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        clocked: bool,
    ) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let &Layout { inputs, internal, cr1_reset, fltcr_bits, .. } = self.layout;
        let cr2_bits = inputs << 24 | inputs << 16 | inputs;
        match offset {
            reg::CR1 if (value ^ cr1_reset) & !(internal | inputs) != 0 => {
                return refuse("a reserved bit of TAMP_CR1");
            }
            reg::CR1 => {
                self.inputs_check((value, self.cr2, self.fltcr), clocked)?;
                self.cr1 = value;
            }
            reg::CR2 if value & !cr2_bits != 0 => return refuse("a reserved bit of TAMP_CR2"),
            reg::CR2 => {
                self.inputs_check((self.cr1, value, self.fltcr), clocked)?;
                self.cr2 = value;
            }
            reg::FLTCR if value & !fltcr_bits != 0 => {
                return refuse("a reserved bit of TAMP_FLTCR");
            }
            reg::FLTCR => {
                self.inputs_check((self.cr1, self.cr2, value), clocked)?;
                self.fltcr = value;
            }
            reg::IER if value & !(internal | inputs) != 0 => {
                return refuse("a reserved bit of TAMP_IER");
            }
            reg::IER => self.ier = value,
            // Read-only.
            reg::SR | reg::MISR => {}
            reg::SCR if value & !(internal | inputs) != 0 => {
                return refuse("a reserved bit of TAMP_SCR");
            }
            reg::SCR => self.sr &= !value,
            _ => {
                let Some(index) = self.backup(offset) else {
                    return Err(self.names.no_model(offset));
                };
                // Section 31.6.8: "It is forced to reset value as long as there
                // is at least one internal or external tamper flag being set."
                // The chip has it so only for the flags that erase them.
                if self.erasing() == 0 {
                    self.bkp[index] = value;
                }
            }
        }
        // Sections 31.3.4 and 31.6.2.
        if self.cr2 >> 16 & self.ier & inputs != 0 {
            return refuse("TAMP_IER's TAMPxIE with TAMP_CR2's TAMPxMSK set, which is not allowed");
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx)?;
        self.detect(cx)?;
        self.follow(cx)?;
        self.register_read(addr - self.base)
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
        self.sync(cx)?;
        self.detect(cx)?;
        self.follow(cx)?;
        let now = cx.time();
        let clocked = rtc::rtcclk(cx).is_some_and(|clock| clock.edge_at_or_before(now).is_some());
        if addr - self.base == reg::CR1 {
            self.inputs.outputs_check(value & !self.cr1 & self.layout.inputs, cx)?;
        }
        self.register_write(addr - self.base, value, clocked)?;
        self.detect(cx)?;
        self.follow(cx)
    }
}

impl Registers for Regs {
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.misr() != 0 { 1 << self.irq } else { 0 }
    }

    /// TAMP is in the RTC domain, which only a power-on reset resets here:
    /// sections 5.1.2, 31.6.1 to 31.6.6 and 31.6.8, "System reset: not
    /// affected". Standby and Shutdown leave its supply (section 5.1.1).
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        if cause == Reset::PowerOn {
            // Give back the pins that TAMP had.
            let inputs = self.inputs;
            self.clone_from(initial);
            self.erases = cx.shared::<Shared>().backup_erases;
            self.inputs = inputs;
            self.inputs.domain_reset();
            self.inputs.pins_give(0, cx);
        }
        // The function starts again, and has let go of the lines.
        self.inputs.reset();
        self.wakes = initial.wakes;
        self.event = initial.event;
        self.flags = initial.flags;
    }

    /// Refuse the modes that the chip would not go into, or not leave.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            return Ok(false);
        }
        let shared = cx.shared::<Shared>();
        let on = self.cr1 & self.ier & (self.layout.overflow | self.layout.inputs) != 0;
        if shared.standby.is_none() && on && !self.line.wakes(cx) {
            return Err(PeripheralFault::Unmodelled { what: self.layout.line.1 });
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

#[cfg(all(test, feature = "stm32g0"))]
mod tests;
