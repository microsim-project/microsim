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
//! [`crate::gpio`]). A revision B STM32G071 on a NUCLEO-G071RB has it so on
//! both, as section 30.3.3 gives it for PC13, "whatever the GPIO
//! configuration". Where the package bonds another pad to the same pin, that
//! pad's port drives it as before.
//!
//! The pin is seen as low while TAMPxE is clear, and TAMPxTRG inverts it:
//! TAMPxF is set when a change of the pin, of TAMPxE or of TAMPxTRG makes
//! that level rise while TAMPxE is set. That is the rising edge, or with
//! TAMPxTRG the falling one, of section 31.3.4, and its caution that a pin
//! already high as TAMPxE is set with TAMPxTRG 0 sets the flag. The chip
//! above has it so, without RTCCLK too: enabling at high with TAMPxTRG 0
//! sets the flag, enabling at low with TAMPxTRG 1 does not, changing
//! TAMPxTRG while TAMPxE is set sets it if the pin goes to the active level,
//! clearing TAMPxE never does, and clearing the flag while the pin stays at
//! its active level does not set it again. The flag is set at once: the chip
//! has it by the second read of TAMP_SR after the write that enables the
//! input. A floating pin, or one at a level nobody knows, is seen as low and
//! is a finding.
// TODO: measure on hardware a falling edge of the pin itself with TAMPxTRG 1,
// which needs something outside the chip to drive the pin (the model: as the
// rising one).
//!
//! A tamper flag erases the backup registers, unless it is that of an input
//! whose TAMPxNOER is set. While a flag that erases them is set, they read 0
//! and take no writes. The chip above takes writes with only the flag of an
//! input with TAMPxNOER set.
//!
//! The interrupt goes to the NVIC, on the RTC's vector, and to PWR's internal
//! wake-up line, which wakes the chip from Standby and Shutdown. It wakes it
//! from Stop mode if EXTI_IMR1 unmasks EXTI's line 21 (table 65), and sends the
//! core an event if EXTI_EMR1 does. As with the RTC, Stop mode is a fault while
//! both mask the line and an interrupt of TAMP is on, and any of the modes is
//! while it is requested, which aborts the entry.
//!
//! Not modelled, and a fault: level detection with filtering (TAMPFLT not 0),
//! with TAMPxMSK and the trigger to the LPTIMs, which only it has, and a
//! tamper input without a pin on the part's package, as TAMP_IN3 on the G071.
//! The other settings of TAMP_FLTCR are kept, as they change nothing in edge
//! detection. So are accesses narrower than a word, which section 31.6 rules
//! out, accesses with RTCAPBEN clear or while BDRST holds the domain in reset,
//! and writes with PWR_CR1's DBP clear, as section 31.3.3 does not say what
//! comes of one.
// TODO: measure on hardware: whether DBP protects TAMP_SCR too, and whether a
// write without it is ignored.
// TODO: measure on hardware: whether PWR's pulls act on a pin that TAMP has, in
// Standby and Shutdown (the model: they do).
//!
//! ES0418 rev 6 section 2.10.2, by which internal tamper 3 fails to raise its
//! flag with RTC_CR's TAMPTS set, cannot come up: the model has neither.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::exti::DirectLine;
use crate::gate::Gate;
use crate::rcc::RTC_DOMAIN_RESET;
use crate::rtc::CALENDAR_OVERFLOW;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Pin, Shared, pwr,
};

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
/// TAMP_FLTCR's TAMPFLT, 0 for edge detection.
pub const TAMPFLT: u32 = 0b11 << 3;

/// The signals by which TAMP tells the port of TAMP_IN1 to TAMP_IN3 that it
/// has the pin, while they are high.
pub const TAKEN: [&str; 3] = ["TAMP_IN1_TAKEN", "TAMP_IN2_TAKEN", "TAMP_IN3_TAKEN"];

/// What findings of the tamper inputs name.
const BY: &str = "a tamper input of TAMP";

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
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("TAMP has one interrupt") };
    let mut inputs = [None; 3];
    for (bit, pad) in chip.tamper_inputs.iter().enumerate() {
        let Some(pad) = pad else { continue };
        let mut name = pad.strip_prefix('P').expect("a tamper input is on a GPIO's pad").chars();
        let letter = name.next().expect("a pad has a port");
        let number: usize = name.as_str().parse().expect("a pad has a number");
        let Some(port) = cx.shared.inputs.get(&letter) else {
            panic!("no port before TAMP has the tamper input on {pad}")
        };
        let pin = port.pads[number];
        let net = cx.signal(TAKEN[bit]);
        let taken = cx.sim.add_driver(net, Electrical::PLACEHOLDER);
        let now = cx.sim.now();
        cx.sim.nets_mut().drive(taken, Drive::Low, now);
        let gpio = (letter, number);
        inputs[bit] = Some(Input { pin, gpio, taken, has: false, seen: false, level: None });
    }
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
        inputs,
        wakes: (cx.sim.add_driver(wakes, Electrical::PLACEHOLDER), false),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Follow the calendar's overflow, the RTC domain's resets and the tamper
/// inputs, and tell PWR of an interrupt request.
async fn behaviour(cx: Cx<Regs>) {
    let [reset, overflow] = cx.regs(|regs| regs.nets);
    loop {
        let pins = cx.access(|regs, bus| {
            regs.sync(bus);
            regs.detect(bus);
            regs.give_pins(bus);
            regs.publish(bus);
            regs.watched()
        });
        let changes = [reset, overflow].into_iter().chain(pins).map(|net| cx.changed(net));
        first(std::iter::once(cx.written()).chain(changes)).await;
    }
}

/// A tamper input that a pin of the part's package carries.
#[derive(Clone, Copy)]
struct Input {
    pin: Pin,
    /// Its pad's GPIO, by its port's letter and its number.
    gpio: (char, usize),
    /// The driver of its signal in [`TAKEN`].
    taken: DriverId,
    /// TAMP has the pin.
    has: bool,
    /// The level last seen, the pin's while TAMPxE is set and low while it is
    /// clear, inverted by TAMPxTRG.
    seen: bool,
    /// The pin's level last read while TAMPxE is set, for the findings.
    level: Option<Level>,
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
    /// The tamper inputs by number, from 1, each if the package has its pin.
    inputs: [Option<Input>; 3],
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

    /// The flags that erase the backup registers: all of them but those of the
    /// inputs with TAMPxNOER set.
    fn erasing(&self) -> u32 {
        self.sr & !(self.cr2 & TAMP)
    }

    /// Set the flags of the tamper inputs whose seen level rises, as the pins
    /// are now and the registers have them.
    fn detect(&mut self, cx: &mut BusCx) {
        let now = cx.time();
        for bit in 0..3 {
            let Some(input) = &mut self.inputs[bit] else { continue };
            let on = self.cr1 >> bit & 1 != 0;
            let high = on && {
                let level = cx.nets.reading_at(input.pin.input, now);
                if input.level != Some(level) {
                    input.level = Some(level);
                    if let Some(finding) = Finding::unclear_input(level, input.pin.net, now, BY) {
                        cx.report(finding);
                    }
                }
                level == Level::High
            };
            if !on {
                input.level = None;
            }
            let seen = high != (self.cr2 >> (24 + bit) & 1 != 0);
            if on && seen && !input.seen {
                self.sr |= 1 << bit;
            }
            input.seen = seen;
        }
        if self.erasing() != 0 {
            self.bkp = [0; 5];
        }
    }

    /// Take the pins of the enabled tamper inputs from their ports, and give
    /// back the others.
    fn give_pins(&mut self, cx: &mut BusCx) {
        for bit in 0..3 {
            let Some(input) = &mut self.inputs[bit] else { continue };
            let on = self.cr1 >> bit & 1 != 0;
            if input.has == on {
                continue;
            }
            input.has = on;
            let (letter, number) = input.gpio;
            let inputs = cx.shared_mut::<Shared>().inputs.get_mut(&letter);
            let port = inputs.expect("the port of a tamper input is in the shared state");
            port.tamper = port.tamper & !(1 << number) | u16::from(on) << number;
            cx.drive(input.taken, if on { Drive::High } else { Drive::Low });
        }
    }

    /// The nets of the pins of the enabled tamper inputs.
    fn watched(&self) -> Vec<NetId> {
        let on = |(bit, input): (usize, &Option<Input>)| {
            input.filter(|_| self.cr1 >> bit & 1 != 0).map(|input| input.pin.net)
        };
        self.inputs.iter().enumerate().filter_map(on).collect()
    }

    /// Refuse a setup of the tamper inputs that the model does not have.
    fn check_inputs(&self, cr1: u32, cr2: u32, fltcr: u32) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let on = cr1 & TAMP;
        let pinned = (0..3).filter(|&bit| self.inputs[bit].is_some());
        if on & !pinned.fold(0, |bits, bit| bits | 1 << bit) != 0 {
            return refuse("a tamper input without a pin on the part's package (TAMP_CR1 TAMPxE)");
        }
        if on != 0 && fltcr & TAMPFLT != 0 {
            return refuse(
                "level detection with filtering of the tamper inputs (TAMP_FLTCR TAMPFLT)",
            );
        }
        if on & cr2 >> 16 != 0 {
            return refuse(
                "TAMP_CR2's TAMPxMSK in edge detection, which only level detection with \
                 filtering has",
            );
        }
        Ok(())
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
            reg::CR1 => {
                self.check_inputs(value, self.cr2, self.fltcr)?;
                self.cr1 = value;
            }
            reg::CR2 if value & !CR2_BITS != 0 => return refuse("a reserved bit of TAMP_CR2"),
            reg::CR2 => {
                self.check_inputs(self.cr1, value, self.fltcr)?;
                self.cr2 = value;
            }
            reg::FLTCR if value & !FLTCR_BITS != 0 => {
                return refuse("a reserved bit of TAMP_FLTCR");
            }
            reg::FLTCR => {
                self.check_inputs(self.cr1, self.cr2, value)?;
                self.fltcr = value;
            }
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
                // The chip has it so only for the flags that erase them.
                if self.erasing() == 0 {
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
        self.detect(cx);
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
        self.detect(cx);
        self.write_register(addr - self.base, value)?;
        self.detect(cx);
        self.give_pins(cx);
        Ok(())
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
            let inputs = self.inputs;
            self.clone_from(initial);
            // Give back the pins that TAMP had.
            for (input, had) in self.inputs.iter_mut().zip(inputs) {
                if let (Some(input), Some(had)) = (input, had) {
                    input.has = had.has;
                }
            }
            self.give_pins(cx);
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
        let on = self.cr1 & self.ier & (ITAMP5 | TAMP) != 0;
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
