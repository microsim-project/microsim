//! The PY32L090's PWM timer: PY32L090 Reference Manual (Chinese) V0.2 chapter
//! 22.
//!
//! It is a timer that only compares, with four channels, two complementary
//! outputs with a dead-time, and a break. The model is the STM32's timer,
//! [`microsim_stm32::timer`], with a front that packs its registers as this
//! one's are: PWM_CMR has the modes and the preloads of all four channels, and
//! PWM_CR2 the sources of ETR and of the break, which other timers have in
//! TIMx_AF1.
//!
//! The voltage detector breaks it through SYSCFG (see
//! [`crate::syscfg::l090`]).
//!
//! OCxM 00 is a reserved value, which the field has after reset. It is a fault
//! on a channel with an output enabled.
//!
//! Not modelled, and a fault:
//!
//! - ETRSEL 100 and 101, with which the counter runs on the system clock or on
//!   a fast pin, PWM_ETR_HS, apart from PCLK. No document says how long the
//!   registers take then, which ARROK to CCR1OK tell.
//! - A DMA burst that reaches PWM_CR2, PWM_CMR or a place without a register.
//! - A break that is active low, or that has a filter, with more than one of
//!   its pin and the comparators as sources.
// TODO: measure on hardware what a channel puts out with OCxM 00 and 01, and
// how long ARROK to CCR1OK take.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Peripheral, Size};
use microsim_stm32::apb::Word;
use microsim_stm32::front::{Filter, Front};
use microsim_stm32::timer::{
    self, AOE, ARPE, BIE, BKCMPE, BKCMPP, BKE, BKINE, BKINP, BKP, CC1E, CC1NE, CEN, CKD, CMS,
    Capabilities, ClearInput, DIR, DTG, ETRSEL, LOCK, MOE, TiSource, UDE, UDIS, UG, UIE, URS, ccde,
    ccie, reg as tim,
};
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription,
};

use crate::timer::f032;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SMCR: u32 = 0x08;
    pub const DIER: u32 = 0x0C;
    pub const SR: u32 = 0x10;
    pub const EGR: u32 = 0x14;
    pub const CMR: u32 = 0x18;
    pub const CER: u32 = 0x20;
    pub const CNT: u32 = 0x24;
    pub const PSC: u32 = 0x28;
    pub const ARR: u32 = 0x2C;
    pub const CCR1: u32 = 0x34;
    pub const BDTR: u32 = 0x44;
    pub const DCR: u32 = 0x48;
    pub const DMAR: u32 = 0x4C;
}

/// The bits of PWM_CR2 that TIMx_AF1 has at the same places, and ETRSEL, which
/// is one bit lower here: section 22.4.2.
const BREAKS: u32 = BKINE | BKCMPE | BKINP | BKCMPP;
const ETRSEL_CR2: u32 = 0b111 << 13;
/// OC1M to OC4M and OC1PE to OC4PE in PWM_CMR, section 22.4.7.
const CMR_BITS: u32 = 0xFFF;
/// The last register that a DMA burst reaches: PWM_BDTR.
const LAST: u32 = reg::BDTR / 4;

/// The timer without its packing.
pub const PWM: Capabilities = Capabilities {
    channels: 4,
    // Section 22.4.8.
    complementary: 2,
    negated: 2,
    // Section 22.4.1.
    cr1: CEN | UDIS | URS | DIR | CMS | ARPE | CKD,
    cr2: 0,
    // Section 22.4.3: ETP, ECE, ETPS and ETF.
    smcr: 0xFF00,
    triggers: [None; 4],
    further_triggers: &[],
    ocref_clear: false,
    clear_input: ClearInput::Unconnected,
    retriggerable: false,
    ocm_3: false,
    // Section 22.4.4.
    dier: UIE
        | ccie(1)
        | ccie(2)
        | ccie(3)
        | ccie(4)
        | BIE
        | UDE
        | ccde(1)
        | ccde(2)
        | ccde(3)
        | ccde(4),
    // Section 22.4.6.
    egr: UG,
    event_requests: &[],
    rcr: 0,
    // Section 22.4.16.
    bdtr: DTG | LOCK | BKE | BKP | AOE | MOE,
    system_flag: false,
    shows_edges: false,
    af1: Some(BREAKS | ETRSEL),
    af2: 0,
    etr_sources: &[
        f032::TIM1.etr_sources[0],
        f032::TIM1.etr_sources[1],
        (0b0100, TiSource::Unmodelled("the PWM timer on the system clock (PWM_CR2 ETRSEL 100)")),
        (0b0101, TiSource::Unmodelled("the PWM timer on PWM_ETR_HS (PWM_CR2 ETRSEL 101)")),
    ],
    tisel: timer::Tisel::Absent,
    interrupts: 1,
    generation: timer::Generation::First,
    unmodelled: &[],
    ..f032::TIM1
};

const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(reset) }
}

/// The registers, with the reset values of section 22.4.
pub const REGISTERS: &[ModelledRegister] = &[
    register("CR1", reg::CR1, 0),
    register("CR2", reg::CR2, 1),
    register("SMCR", reg::SMCR, 0),
    register("DIER", reg::DIER, 0),
    register("SR", reg::SR, 0),
    register("EGR", reg::EGR, 0),
    register("CMR", reg::CMR, 0),
    register("CER", reg::CER, 0),
    register("CNT", reg::CNT, 0),
    register("PSC", reg::PSC, 0),
    register("ARR", reg::ARR, 0xFFFF),
    register("CCR1", reg::CCR1, 0),
    register("CCR2", reg::CCR1 + 4, 0),
    register("CCR3", reg::CCR1 + 8, 0),
    register("CCR4", reg::CCR1 + 12, 0),
    register("BDTR", reg::BDTR, 0),
    register("DCR", reg::DCR, 0),
    register("DMAR", reg::DMAR, 0),
];

/// The signals. ETR_HS has no model.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Out),
    ("CH2", Direction::Out),
    ("CH3", Direction::Out),
    ("CH4", Direction::Out),
    ("CH1N", Direction::Out),
    ("CH2N", Direction::Out),
    ("ETR", Direction::In),
    ("BKIN", Direction::In),
];

/// Add the PWM timer.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&PWM, description, cx);
    let id = cx.builder.find(&description.name).expect("the timer was added");
    let packing = Packing { base: description.base, names: Names::new(description) };
    cx.builder.wrap(id, |inner| Front { inner, filter: packing });
}

/// Packs the registers of the timer's model as the PWM timer's are.
struct Packing {
    base: u32,
    names: Names,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The OCxM and OCxPE of PWM_CMR as channels 1 and 2, and 3 and 4, have them in
/// TIMx_CCMR1 and TIMx_CCMR2.
fn cmr_split(cmr: u32) -> Result<[u32; 2], PeripheralFault> {
    let mut ccmr = [0; 2];
    for channel in 0..4 {
        let mode = match cmr >> (2 * channel) & 0b11 {
            0b00 => 0,
            0b01 => return refused("the reserved value 01 of an OCxM in PWM_CMR"),
            pwm => 0b100 | pwm,
        };
        let preload = cmr >> (8 + channel) & 1;
        ccmr[channel / 2] |= (mode << 4 | preload << 3) << (8 * (channel % 2));
    }
    Ok(ccmr)
}

/// PWM_CMR for these TIMx_CCMR1 and TIMx_CCMR2.
fn cmr_join(ccmr: [u32; 2]) -> u32 {
    (0..4).fold(0, |cmr, channel| {
        let fields = ccmr[channel / 2] >> (8 * (channel % 2));
        cmr | (fields >> 4 & 0b11) << (2 * channel) | (fields >> 3 & 1) << (8 + channel)
    })
}

impl Packing {
    fn timer_read(
        &self,
        inner: &mut dyn Peripheral,
        register: u32,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        inner.read(self.base + register, Size::Word, cx)
    }

    /// Whether the register at `offset` is packed, if the timer has it.
    fn is_packed(&self, offset: u32, size: Size) -> Result<bool, PeripheralFault> {
        match offset {
            reg::CR2 | reg::CMR if size == Size::Byte => {
                refused("a byte access to a register of the PWM timer")
            }
            reg::CR2 | reg::CMR => Ok(true),
            // The timer's model has TIMx_CCMR2 and TIMx_AF1 here.
            tim::CCMR2 | tim::AF1 => Err(self.names.no_model(offset)),
            _ => Ok(false),
        }
    }

    /// The packed register at `offset`.
    fn packed(
        &self,
        inner: &mut dyn Peripheral,
        offset: u32,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        if offset == reg::CR2 {
            let af1 = self.timer_read(inner, tim::AF1, cx)?;
            return Ok(af1 & BREAKS | (af1 & ETRSEL) >> 1);
        }
        let first = self.timer_read(inner, tim::CCMR1, cx)?;
        Ok(cmr_join([first, self.timer_read(inner, tim::CCMR2, cx)?]))
    }

    fn packed_write(
        &self,
        inner: &mut dyn Peripheral,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let mut write = |register, value| inner.write(self.base + register, Size::Word, value, cx);
        if offset == reg::CR2 {
            if value & !(BREAKS | ETRSEL_CR2) != 0 {
                return refused("a reserved bit of PWM_CR2");
            }
            return write(tim::AF1, value & BREAKS | (value & ETRSEL_CR2) << 1);
        }
        if value & !CMR_BITS != 0 {
            return refused("a reserved bit of PWM_CMR");
        }
        let [first, second] = cmr_split(value)?;
        write(tim::CCMR1, first)?;
        write(tim::CCMR2, second)
    }

    /// Refuse an output that is enabled with its OCxM at 00.
    fn modes_check(
        &self,
        inner: &mut dyn Peripheral,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let cer = self.timer_read(inner, tim::CCER, cx)?;
        let cmr = self.packed(inner, reg::CMR, cx)?;
        let is_lacking = |channel: u32| {
            cer >> (4 * channel) & (CC1E | CC1NE) != 0 && cmr >> (2 * channel) & 0b11 == 0
        };
        if (0..4).any(is_lacking) {
            return refused("an enabled output with the reserved value 00 of its OCxM in PWM_CMR");
        }
        Ok(())
    }
}

/// Refuse a burst of PWM_DCR `dcr` that reaches what the timer's model has laid
/// out otherwise, or nothing.
fn burst_check(dcr: u32) -> Result<(), PeripheralFault> {
    let (first, more) = (dcr & 0x1F, dcr >> 8 & 0x1F);
    let reaches = |index| (first..=first + more).contains(&index);
    if first + more > LAST || [reg::CR2 / 4, reg::CMR / 4, tim::CCMR2 / 4].into_iter().any(reaches)
    {
        return refused(
            "a DMA burst (PWM_DCR) that reaches PWM_CR2, PWM_CMR or a place without a register",
        );
    }
    Ok(())
}

impl Filter for Packing {
    fn read(
        &mut self,
        inner: &mut dyn Peripheral,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let word = Word::of(addr, size);
        let offset = word.addr - self.base;
        if !self.is_packed(offset, size)? {
            return inner.read(addr, size, cx);
        }
        Ok(word.read(self.packed(inner, offset, cx)?))
    }

    fn write(
        &mut self,
        inner: &mut dyn Peripheral,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let word = Word::of(addr, size);
        let offset = word.addr - self.base;
        if self.is_packed(offset, size)? {
            // All their bits are in the lower half.
            self.packed_write(inner, offset, word.written_but(value, !0xFFFF), cx)?;
        } else {
            if offset == reg::DCR {
                burst_check(word.written_but(value, !0xFFFF))?;
            }
            inner.write(addr, size, value, cx)?;
        }
        match offset {
            reg::CMR | reg::CER | reg::DMAR => self.modes_check(inner, cx),
            _ => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests;
