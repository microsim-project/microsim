//! The general-purpose timers TIM3 and TIM14: RM0490 rev 6 chapters 18 and
//! 19. A counter with a prescaler, an update interrupt, and channels as
//! outputs, for output compare and PWM.
//!
//! TIM14 counts up and has one channel. TIM3 also counts down, or up and down
//! (centre-aligned), and has four channels. Both are the one model, which
//! takes the registers and settings of its [`Kind`].
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which count in [`Regs::sync`] before every access,
//! and the function wakes at each tick that does more than count, to drive the
//! pins and to raise the interrupt. Channel n's pin is the signal
//! `<TIMx>_CHn`, which the GPIO ports route to pins in alternate-function mode.
//!
//! # Timing model
//!
//! The prescaler counts CK_PSC, the timer clock TIMPCLK. That is PCLK when the
//! APB prescaler is 1, else twice PCLK (RM0490 rev 6 section 6.2.11), so one
//! CK_PSC cycle lasts one HCLK cycle with an APB prescaler of 1 or 2 and half
//! the prescaler's HCLK cycles above that. The APB prescaler cannot change
//! while the counter runs.
//!
//! The counter starts one CK_PSC cycle after CEN is set (section 18.3.1,
//! figures 168 and 169) and steps once every PSC + 1 CK_PSC cycles, the
//! prescaler counting from where it stopped. Counting up, it counts from 0 to the auto-reload value and
//! back to 0, which is the overflow. Counting down, it counts from the
//! auto-reload value to 0 and back to the auto-reload value, which is the
//! underflow. Centre-aligned, it counts up from 0 to the auto-reload value,
//! the overflow, and down to 0, the underflow, turning at each (section
//! 18.3.2, figure 131). The overflow and the underflow are update events (UEV)
//! unless UDIS is set. An update event sets UIF and loads the active PSC, ARR
//! and CCRx from their preload registers, before a counter counting down
//! takes the auto-reload value. ARR and CCRx without preload take a write at
//! once. UG in TIMx_EGR clears the counter and the prescaler, or sets the
//! counter to the auto-reload value counting down, and is an update event
//! unless UDIS is set, which sets UIF unless URS is set too (section 18.4.6).
//!
//! The comparison of a channel (section 18.3.8) matches on the tick that
//! makes the counter equal to the active CCRx. That sets CCxIF and, in the
//! output compare modes, sets, clears or toggles OCxREF. With CCRx above ARR
//! the counter never matches, and CCxIF goes high at the overflow, or the
//! underflow counting down, instead (section 18.4.5). Centre-aligned, CMS
//! chooses whether a match counting up, counting down or both sets CCxIF.
//!
//! PWM mode 1 holds OCxREF high while the counter is below CCRx counting up,
//! and while it is not above CCRx counting down. PWM mode 2 is the inverse
//! (section 18.4.8). OCxREF follows the comparison when its result changes,
//! and when the mode switches from frozen to PWM. The pin is OCxREF, inverted
//! by CCxP, while CCxE is set, and not driven otherwise (table 86).
//!
//! A flag raised at one tick requests the interrupt from the next HCLK edge
//! on. The interrupt is any flag with its enable bit set in TIMx_DIER.
// TODO: measure on hardware: the phase of CK_PSC against HCLK when the APB
// prescaler divides; how long after UG the counter steps; whether a counter
// cleared by UG matches CCRx = 0; whether OCxREF follows a CCRx or CNT write
// in PWM mode at once or at the next tick; whether switching to a PWM mode
// from a mode other than frozen, or between the two PWM modes, changes OCxREF
// before the comparison changes (the model: it does not, as section 18.4.8
// reads); whether the overflow with CCRx above ARR acts on OCxREF in the
// output compare modes (the model: it does not, as section 18.3.8 asks for a
// match); which CMS values set CCxIF at a match where the centre-aligned
// counter turns, at 0 and at ARR (the model: all, as figure 148 seems to
// show); which way a centre-aligned counter counts after UG (the model: up, as
// it restarts from 0) and after a write to TIMx_CNT while stopped (the model:
// up after 0, down after ARR and on as before otherwise, as the hints under
// figure 148 give for a running counter).
//!
//! Not modelled, and a fault when selected: input capture, one-pulse mode,
//! the slave modes, encoder mode, the external clocks, the trigger and ETR
//! settings, OCREF clear, the combined, asymmetric and retriggerable one-pulse
//! PWM modes, master mode (TRGO), DMA, CNT written above ARR, ARR written
//! below CNT without preload, ARR = 0, which blocks the counter, CCxNP, which
//! only input capture uses, changing the direction or the counting mode while
//! the counter runs, writing CNT while centre-aligned counting runs, which
//! the hints under figure 148 advise against, reserved settings, and the
//! accesses sections 18.4 and 19.4 rule out.

use std::iter;

use microsim_core::Fault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId};

use crate::Shared;
use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription};

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SMCR: u32 = 0x08;
    pub const DIER: u32 = 0x0C;
    pub const SR: u32 = 0x10;
    pub const EGR: u32 = 0x14;
    pub const CCMR1: u32 = 0x18;
    pub const CCMR2: u32 = 0x1C;
    pub const CCER: u32 = 0x20;
    pub const CNT: u32 = 0x24;
    pub const PSC: u32 = 0x28;
    pub const ARR: u32 = 0x2C;
    pub const CCR1: u32 = 0x34;
    pub const CCR2: u32 = 0x38;
    pub const CCR3: u32 = 0x3C;
    pub const CCR4: u32 = 0x40;
    pub const DCR: u32 = 0x48;
    pub const DMAR: u32 = 0x4C;
    pub const AF1: u32 = 0x60;
    pub const TISEL: u32 = 0x68;

    /// TIMx_CCRn, for channels 1 to 4.
    pub const fn ccr(n: usize) -> u32 {
        CCR1 + 4 * (n as u32 - 1)
    }

    /// The TIMx_CCMRx that sets up channel n.
    pub const fn ccmr(n: usize) -> u32 {
        if n <= 2 { CCMR1 } else { CCMR2 }
    }
}

// TIMx_CR1, sections 18.4.1 and 19.4.1.
pub const CEN: u32 = 1 << 0;
pub const UDIS: u32 = 1 << 1;
pub const URS: u32 = 1 << 2;
pub const OPM: u32 = 1 << 3;
pub const DIR: u32 = 1 << 4;
pub const CMS: u32 = 0b11 << 5;
pub const ARPE: u32 = 1 << 7;
pub const CKD: u32 = 0b11 << 8;
pub const UIFREMAP: u32 = 1 << 11;

/// CMS values, section 18.4.1.
pub mod cms {
    pub const EDGE: u32 = 0b00 << 5;
    /// Compare flags set counting down.
    pub const CENTRE_1: u32 = 0b01 << 5;
    /// Compare flags set counting up.
    pub const CENTRE_2: u32 = 0b10 << 5;
    /// Compare flags set both ways.
    pub const CENTRE_3: u32 = 0b11 << 5;
}

// TIMx_CR2, section 18.4.2.
pub const CCDS: u32 = 1 << 3;
pub const MMS: u32 = 0b111 << 4;
pub const TI1S: u32 = 1 << 7;

// TIMx_SMCR, section 18.4.3.
/// `SMS[2:0]`. `SMS[3]` is [`SMS_3`].
pub const SMS: u32 = 0b111;
pub const SMS_3: u32 = 1 << 16;
pub const ECE: u32 = 1 << 14;

// TIMx_DIER, sections 18.4.4 and 19.4.2.
pub const UIE: u32 = 1 << 0;
pub const CC1IE: u32 = 1 << 1;
pub const TIE: u32 = 1 << 6;
pub const UDE: u32 = 1 << 8;
pub const TDE: u32 = 1 << 14;

/// CCnIE, for channels 1 to 4.
pub const fn ccie(n: usize) -> u32 {
    1 << n
}

/// CCnDE, for channels 1 to 4.
pub const fn ccde(n: usize) -> u32 {
    1 << (8 + n)
}

// TIMx_SR, sections 18.4.5 and 19.4.3.
pub const UIF: u32 = 1 << 0;
pub const CC1IF: u32 = 1 << 1;
pub const TIF: u32 = 1 << 6;

/// CCnIF, for channels 1 to 4.
pub const fn ccif(n: usize) -> u32 {
    1 << n
}

/// CCnOF, for channels 1 to 4.
pub const fn ccof(n: usize) -> u32 {
    1 << (8 + n)
}

// TIMx_EGR, sections 18.4.6 and 19.4.4.
pub const UG: u32 = 1 << 0;
pub const CC1G: u32 = 1 << 1;
pub const TG: u32 = 1 << 6;

/// CCnG, for channels 1 to 4.
pub const fn ccg(n: usize) -> u32 {
    1 << n
}

// The byte of TIMx_CCMRx for a channel in output compare mode, sections
// 18.4.8, 18.4.10 and 19.4.6. Channel 1 and 3 have the low byte, 2 and 4 the
// next.
pub const CC1S: u32 = 0b11;
pub const OC1FE: u32 = 1 << 2;
pub const OC1PE: u32 = 1 << 3;
/// `OC1M[2:0]`. `OC1M[3]` is [`OC1M_3`].
pub const OC1M: u32 = 0b111 << 4;
pub const OC1CE: u32 = 1 << 7;
pub const OC1M_3: u32 = 1 << 16;

/// The shift of channel n's bits in its TIMx_CCMRx.
const fn ccmr_shift(n: usize) -> u32 {
    8 * ((n as u32 - 1) % 2)
}

/// TIMx_CCMRx with channel n's OCnM set to `mode`.
pub const fn ocm(n: usize, mode: u32) -> u32 {
    ((mode & 0b111) << 4 | (mode >> 3) << 16) << ccmr_shift(n)
}

/// TIMx_CCMR1 with OC1M set to `mode`.
pub const fn oc1m(mode: u32) -> u32 {
    ocm(1, mode)
}

/// Channel n's CCnS, OCnFE, OCnPE or OCnCE: `bit` is channel 1's.
pub const fn ccmr_bit(n: usize, bit: u32) -> u32 {
    bit << ccmr_shift(n)
}

// TIMx_CCER, sections 18.4.11 and 19.4.7.
pub const CC1E: u32 = 1 << 0;
pub const CC1P: u32 = 1 << 1;
pub const CC1NP: u32 = 1 << 3;

/// CCnE, for channels 1 to 4.
pub const fn cce(n: usize) -> u32 {
    CC1E << (4 * (n - 1))
}

/// CCnP, for channels 1 to 4.
pub const fn ccp(n: usize) -> u32 {
    CC1P << (4 * (n - 1))
}

/// CCnNP, for channels 1 to 4.
pub const fn ccnp(n: usize) -> u32 {
    CC1NP << (4 * (n - 1))
}

/// TIMx_CNT bit 31, a copy of UIF while UIFREMAP is set (section 18.4.13).
pub const UIFCPY: u32 = 1 << 31;

/// OCxM values, section 18.4.8.
pub mod mode {
    pub const FROZEN: u32 = 0b0000;
    pub const ACTIVE_ON_MATCH: u32 = 0b0001;
    pub const INACTIVE_ON_MATCH: u32 = 0b0010;
    pub const TOGGLE: u32 = 0b0011;
    pub const FORCE_INACTIVE: u32 = 0b0100;
    pub const FORCE_ACTIVE: u32 = 0b0101;
    pub const PWM1: u32 = 0b0110;
    pub const PWM2: u32 = 0b0111;
}

/// A kind of general-purpose timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// One channel, counting up (chapter 19).
    Tim14,
    /// Four channels, counting up, down or centre-aligned, with the slave
    /// mode controller and DMA (chapter 18).
    Tim3,
}

impl Kind {
    pub fn channels(self) -> usize {
        match self {
            Kind::Tim14 => 1,
            Kind::Tim3 => 4,
        }
    }

    /// Whether it has what TIM3 has beyond TIM14: DIR and CMS, CR2, SMCR,
    /// the trigger, DMA and AF1.
    fn general(self) -> bool {
        self == Kind::Tim3
    }
}

/// The registers of TIM14, with the reset values of section 19.4.
pub const TIM14_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// The registers of TIM3, with the reset values of section 18.4. ARR is 16
/// bits, as TIM3's counter is (section 18.2).
pub const TIM3_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

pub type Timer = Async<Regs>;

/// Add TIM14, with its CH1 signal.
pub fn add_tim14(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add(Kind::Tim14, description, cx);
}

/// Add TIM3, with its CH1 to CH4 signals.
pub fn add_tim3(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add(Kind::Tim3, description, cx);
}

fn add(kind: Kind, description: &PeripheralDescription, cx: &mut Context) {
    let name = &description.name;
    let outputs = (1..=kind.channels())
        .map(|n| {
            let signal = cx.signal(&format!("{name}_CH{n}"));
            cx.sim.add_driver(signal)
        })
        .collect();
    let &[irq] = description.interrupts.as_slice() else { panic!("{name} has one interrupt") };
    let regs = Regs::new(kind, description, cx.gate(name), irq, outputs);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up and drive the pins, again at each tick that does more than count
/// and whenever an interrupt request can change. The counting itself is in
/// [`Regs::sync`], which the registers also run before each access.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            let now = bus.cycle;
            regs.sync(now);
            regs.drive_outputs(bus);
            regs.next_wake(now)
        });
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// A channel, as an output.
#[derive(Clone)]
struct Channel {
    output: DriverId,
    /// The preload register, as firmware reads and writes it.
    ccr: u32,
    /// The active register, which the comparison uses.
    ccr_now: u32,
    /// The output reference, OCxREF.
    ocref: bool,
    /// The last result of the comparison: CNT < CCRx counting up, CNT <=
    /// CCRx counting down.
    compare: bool,
    /// What the pin is driven with.
    driven: Drive,
}

/// The flags of TIMx_SR that request the interrupt, each at the bit of its
/// enable in TIMx_DIER: UIF, CC1IF to CC4IF and TIF.
const INTERRUPT_FLAGS: u32 = 0b101_1111;

/// The registers, the counter and the channels.
#[derive(Clone)]
pub struct Regs {
    kind: Kind,
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    channels: Vec<Channel>,
    /// TIMx_CR1 but for DIR, which is [`Regs::down`].
    cr1: u32,
    cr2: u32,
    dier: u32,
    sr: u32,
    ccmr: [u32; 2],
    ccer: u32,
    tisel: u32,
    cnt: u32,
    /// Whether the counter counts down.
    down: bool,
    /// The preload registers, as firmware reads and writes them.
    psc: u32,
    arr: u32,
    /// The active registers, which the counter uses.
    psc_now: u32,
    arr_now: u32,
    /// The cycle at which each flag of TIMx_SR was last set, by bit.
    raised_at: [u64; 7],
    /// HCLK cycles per CK_PSC cycle, from the clock tree when CEN is set.
    /// The clock tree keeps it while CEN is.
    ck_psc: u64,
    /// The cycle of the counter's next tick while it runs.
    next_tick: Option<u64>,
    /// CK_PSC cycles the prescaler had counted when the counter stopped.
    prescaled: u64,
}

impl Regs {
    fn new(
        kind: Kind,
        description: &PeripheralDescription,
        gate: Gate,
        irq: u32,
        outputs: Vec<DriverId>,
    ) -> Self {
        let channels = outputs
            .into_iter()
            .map(|output| Channel {
                output,
                ccr: 0,
                ccr_now: 0,
                ocref: false,
                compare: false,
                driven: Drive::HighZ,
            })
            .collect();
        Regs {
            kind,
            base: description.base,
            names: Names::new(description),
            gate,
            irq,
            channels,
            cr1: 0,
            cr2: 0,
            dier: 0,
            sr: 0,
            ccmr: [0; 2],
            ccer: 0,
            tisel: 0,
            cnt: 0,
            down: false,
            psc: 0,
            arr: 0xFFFF,
            psc_now: 0,
            arr_now: 0xFFFF,
            raised_at: [0; 7],
            ck_psc: 1,
            next_tick: None,
            prescaled: 0,
        }
    }

    fn centre(&self) -> bool {
        self.cr1 & CMS != 0
    }

    fn running(&self) -> bool {
        self.cr1 & CEN != 0
    }

    /// The OCxM of channel `index`, from 0.
    fn mode(&self, index: usize) -> u32 {
        let n = index + 1;
        let ccmr = self.ccmr[index / 2] >> ccmr_shift(n);
        (ccmr & OC1M) >> 4 | (ccmr & OC1M_3) >> 13
    }

    /// For the PWM modes, whether it is mode 2.
    fn pwm2(&self, index: usize) -> Option<bool> {
        match self.mode(index) {
            mode::PWM1 => Some(false),
            mode::PWM2 => Some(true),
            _ => None,
        }
    }

    /// HCLK cycles per counter tick.
    fn period(&self) -> u64 {
        self.ck_psc * (u64::from(self.psc_now) + 1)
    }

    /// Set the flag at `bit` of TIMx_SR.
    fn raise(&mut self, bit: u32, cycle: u64) {
        self.sr |= bit;
        self.raised_at[bit.trailing_zeros() as usize] = cycle;
    }

    // ---- counting ----

    /// Catch up with every tick at or before `cycle`.
    pub fn sync(&mut self, cycle: u64) {
        while let Some(next) = self.next_tick
            && next <= cycle
        {
            let period = self.period();
            let available = (cycle - next) / period + 1;
            let quiet = self.ticks_to_event() - 1;
            if quiet >= available {
                self.count(available as u32);
                self.next_tick = Some(next + available * period);
                break;
            }
            self.count(quiet as u32);
            let at = next + quiet * period;
            self.tick(at);
            self.next_tick = Some(at + self.period());
        }
    }

    /// Ticks that only count, `ticks` of them.
    fn count(&mut self, ticks: u32) {
        if self.down {
            self.cnt -= ticks;
        } else {
            self.cnt += ticks;
        }
    }

    /// The number of ticks up to and including the next one that does more
    /// than count: the overflow or underflow, a turn, or one that makes CNT
    /// equal a CCRx.
    fn ticks_to_event(&self) -> u64 {
        let (cnt, arr) = (self.cnt, self.arr_now);
        let wrap = match (self.centre(), self.down) {
            (false, false) => arr - cnt + 1,
            (false, true) => cnt + 1,
            (true, false) => arr - cnt,
            (true, true) => cnt,
        };
        debug_assert!(wrap > 0, "the counter steps before it turns");
        let compare = self.channels.iter().filter_map(|channel| {
            let ccr = channel.ccr_now;
            if self.down {
                (ccr < cnt).then(|| cnt - ccr)
            } else {
                (ccr > cnt && ccr <= arr).then(|| ccr - cnt)
            }
        });
        u64::from(compare.fold(wrap, u32::min))
    }

    /// One tick of the counter, at `cycle`.
    fn tick(&mut self, cycle: u64) {
        let centre = self.centre();
        let counting_down = self.down;
        // The overflow or the underflow.
        let wrapped = match (centre, counting_down) {
            (false, false) => {
                let wrapped = self.cnt == self.arr_now;
                self.cnt = if wrapped { 0 } else { self.cnt + 1 };
                wrapped
            }
            (false, true) => {
                let wrapped = self.cnt == 0;
                self.cnt = self.cnt.wrapping_sub(1);
                wrapped
            }
            (true, false) => {
                self.cnt += 1;
                self.down = self.cnt == self.arr_now;
                self.down
            }
            (true, true) => {
                self.cnt -= 1;
                self.down = self.cnt != 0;
                !self.down
            }
        };
        if wrapped && self.cr1 & UDIS == 0 {
            self.update();
            self.raise(UIF, cycle);
        }
        if wrapped && !centre && counting_down {
            // Section 18.3.2: "the auto-reload is updated before the counter
            // is reloaded".
            self.cnt = self.arr_now;
        }
        // Section 18.4.1: CMS chooses the direction in which a match sets
        // the flag. Where the counter turns, figure 148 shows the flag for
        // every CMS.
        let flags = !centre
            || wrapped
            || match self.cr1 & CMS {
                cms::CENTRE_1 => counting_down,
                cms::CENTRE_2 => !counting_down,
                _ => true,
            };
        // Section 18.4.5: with CCRx above ARR the flag goes high "on the
        // counter overflow (in up-counting and up/down-counting modes) or
        // underflow (in down-counting mode)".
        let past_arr = wrapped && !(centre && counting_down);
        for index in 0..self.channels.len() {
            let ccr = self.channels[index].ccr_now;
            let matched = self.cnt == ccr;
            if flags && (matched || (past_arr && ccr > self.arr_now)) {
                self.raise(ccif(index + 1), cycle);
            }
            if matched {
                let mode = self.mode(index);
                let channel = &mut self.channels[index];
                match mode {
                    mode::ACTIVE_ON_MATCH => channel.ocref = true,
                    mode::INACTIVE_ON_MATCH => channel.ocref = false,
                    mode::TOGGLE => channel.ocref = !channel.ocref,
                    _ => {}
                }
            }
        }
        self.compare();
    }

    /// An update event: the active registers take the preload values.
    /// Without preload, ARR and CCRx already hold them.
    fn update(&mut self) {
        (self.psc_now, self.arr_now) = (self.psc, self.arr);
        for channel in &mut self.channels {
            channel.ccr_now = channel.ccr;
        }
    }

    /// Compare CNT with each CCRx again, which in PWM mode moves OCxREF when
    /// the result changes.
    fn compare(&mut self) {
        for index in 0..self.channels.len() {
            let pwm2 = self.pwm2(index);
            let (cnt, down) = (self.cnt, self.down);
            let channel = &mut self.channels[index];
            let compare = if down { cnt <= channel.ccr_now } else { cnt < channel.ccr_now };
            if compare != channel.compare {
                channel.compare = compare;
                if let Some(pwm2) = pwm2 {
                    channel.ocref = compare != pwm2;
                }
            }
        }
    }

    /// The cycle of the next tick that does more than count, or after
    /// `cycle` at which [`Regs::interrupts`] can change without a register
    /// access. The counter must be synced to `cycle`.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let event = self.next_tick.map(|next| next + (self.ticks_to_event() - 1) * self.period());
        let pending = (0..7)
            .filter(|&bit| self.sr & self.dier & INTERRUPT_FLAGS & 1 << bit != 0)
            .map(|bit| self.raised_at[bit])
            .filter(|&raised| raised >= cycle)
            .map(|raised| raised + 1)
            .min();
        event.into_iter().chain(pending).min()
    }

    /// Drive the pins with OCxREF and CCxP, where that changed.
    fn drive_outputs(&mut self, cx: &mut BusCx) {
        for (index, channel) in self.channels.iter_mut().enumerate() {
            let n = index + 1;
            let drive = match (self.ccer & cce(n) != 0, channel.ocref != (self.ccer & ccp(n) != 0))
            {
                (false, _) => Drive::HighZ,
                (true, true) => Drive::High,
                (true, false) => Drive::Low,
            };
            if drive != channel.driven {
                channel.driven = drive;
                cx.drive(channel.output, drive);
            }
        }
    }

    // ---- registers ----

    /// The register at `offset`, a multiple of four, as a word.
    fn register(&self, offset: u32) -> Result<u32, Fault> {
        let general = self.kind.general();
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        Ok(match offset {
            reg::CR1 => self.cr1 | bit(self.down, DIR),
            reg::CR2 if general => self.cr2,
            // The model refuses all but the reset values of these.
            reg::SMCR | reg::DCR | reg::AF1 if general => 0,
            reg::DIER => self.dier,
            reg::SR => self.sr,
            reg::EGR => 0,
            reg::CCMR1 => self.ccmr[0],
            reg::CCMR2 if self.channels.len() > 2 => self.ccmr[1],
            reg::CCER => self.ccer,
            reg::CNT => self.cnt | bit(self.sr & UIF != 0 && self.cr1 & UIFREMAP != 0, UIFCPY),
            reg::PSC => self.psc,
            reg::ARR => self.arr,
            reg::CCR1..=reg::CCR4 if self.channel_of(offset).is_some() => {
                self.channels[self.channel_of(offset).unwrap()].ccr
            }
            reg::DMAR if general => {
                return Err(Fault::Unmodelled { what: "timer DMA bursts (TIMx_DMAR)" });
            }
            reg::TISEL => self.tisel,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// The index of the channel whose TIMx_CCRx is at `offset`, a multiple of
    /// four.
    fn channel_of(&self, offset: u32) -> Option<usize> {
        let index = (offset.checked_sub(reg::CCR1)? / 4) as usize;
        (index < self.channels.len()).then_some(index)
    }

    /// All channel bits of a register in which channel n has `bit << (step *
    /// (n - 1))`.
    fn per_channel(&self, bit: u32, step: u32) -> u32 {
        (0..self.channels.len() as u32).map(|index| bit << (step * index)).fold(0, |a, b| a | b)
    }

    fn write_register(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        let general = self.kind.general();
        let reserved = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(Fault::Unmodelled { what }) } else { Ok(()) }
        };
        match offset {
            reg::CR1 => self.write_cr1(value, cx)?,
            reg::CR2 if general => {
                reserved(CCDS | MMS | TI1S, "a reserved bit of TIMx_CR2")?;
                if value & TI1S != 0 {
                    return Err(Fault::Unmodelled { what: "the timer input XOR (TI1S)" });
                }
                if value & MMS != 0 {
                    return Err(Fault::Unmodelled { what: "timer master mode (MMS)" });
                }
                // CCDS only chooses when DMA requests go, and DMA is refused.
                self.cr2 = value;
            }
            reg::SMCR if general => {
                reserved(0xFFFF | 0b11 << 20 | SMS_3, "a reserved bit of TIMx_SMCR")?;
                let sms = value & SMS | (value & SMS_3) >> 13;
                if (1..=3).contains(&sms) {
                    return Err(Fault::Unmodelled { what: "timer encoder mode (SMS)" });
                }
                if sms != 0 {
                    return Err(Fault::Unmodelled { what: "the timer slave modes (SMS)" });
                }
                if value & ECE != 0 {
                    return Err(Fault::Unmodelled { what: "timer external clock mode 2 (ECE)" });
                }
                if value != 0 {
                    return Err(Fault::Unmodelled {
                        what: "the timer trigger and ETR settings in TIMx_SMCR",
                    });
                }
            }
            reg::DIER => {
                let interrupts = UIE | self.per_channel(CC1IE, 1);
                let dma = UDE | self.per_channel(ccde(1), 1) | TDE;
                if general {
                    reserved(interrupts | TIE | dma, "a reserved bit of TIMx_DIER")?;
                    if value & dma != 0 {
                        return Err(Fault::Unmodelled { what: "timer DMA requests" });
                    }
                } else {
                    reserved(interrupts, "a reserved bit of TIMx_DIER")?;
                }
                self.dier = value;
            }
            // rc_w0: writing 0 clears a flag. Other bits are left alone, as
            // firmware commonly clears a flag by writing its complement.
            reg::SR => self.sr &= value,
            reg::EGR => {
                let channels = self.per_channel(CC1G, 1);
                reserved(
                    UG | channels | if general { TG } else { 0 },
                    "a reserved bit of TIMx_EGR",
                )?;
                if value & UG != 0 {
                    self.generate_update(cx.cycle);
                }
                // Section 18.4.6: with the channel an output, "CC1IF flag is
                // set".
                for n in 1..=self.channels.len() {
                    if value & ccg(n) != 0 {
                        self.raise(ccif(n), cx.cycle);
                    }
                }
                // Section 18.4.6: "The TIF flag is set".
                if value & TG != 0 {
                    self.raise(TIF, cx.cycle);
                }
            }
            reg::CCMR1 => self.write_ccmr(0, value)?,
            reg::CCMR2 if self.channels.len() > 2 => self.write_ccmr(1, value)?,
            reg::CCER => {
                reserved(self.per_channel(CC1E | CC1P | CC1NP, 4), "a reserved bit of TIMx_CCER")?;
                if value & self.per_channel(CC1NP, 4) != 0 {
                    // Section 18.4.11: "CC1 channel configured as output:
                    // CC1NP must be kept cleared in this case."
                    return Err(Fault::Unmodelled {
                        what: "TIMx_CCER CCxNP, which only input capture uses",
                    });
                }
                self.ccer = value;
            }
            reg::CNT => self.write_cnt(value & !UIFCPY)?,
            reg::PSC => {
                reserved(0xFFFF, "a reserved bit of TIMx_PSC")?;
                self.psc = value;
            }
            reg::ARR => {
                reserved(0xFFFF, "a reserved bit of TIMx_ARR")?;
                if value == 0 {
                    // Section 18.4.15: "The counter is blocked while the
                    // auto-reload value is null."
                    return Err(Fault::Unmodelled {
                        what: "a timer auto-reload value of 0, which blocks the counter",
                    });
                }
                if self.cr1 & ARPE == 0 {
                    self.check_arr(value)?;
                    self.arr_now = value;
                }
                self.arr = value;
            }
            reg::CCR1..=reg::CCR4 if self.channel_of(offset).is_some() => {
                reserved(0xFFFF, "a reserved bit of TIMx_CCRx")?;
                let index = self.channel_of(offset).unwrap();
                self.channels[index].ccr = value;
                if self.ccmr[index / 2] & ccmr_bit(index + 1, OC1PE) == 0 {
                    self.channels[index].ccr_now = value;
                    self.compare();
                }
            }
            reg::DCR if general => {
                reserved(0b1_1111 << 8 | 0b1_1111, "a reserved bit of TIMx_DCR")?;
                if value != 0 {
                    return Err(Fault::Unmodelled { what: "timer DMA bursts (TIMx_DCR)" });
                }
            }
            reg::DMAR if general => {
                return Err(Fault::Unmodelled { what: "timer DMA bursts (TIMx_DMAR)" });
            }
            reg::AF1 if general => {
                // Section 18.4.23: ETRSEL values but 0000 are reserved.
                reserved(0, "a reserved TIMx_AF1 value")?;
            }
            reg::TISEL => {
                if general {
                    // Section 18.4.25: TIxSEL values but 0000 are reserved.
                    reserved(0, "a reserved TIMx_TISEL value")?;
                } else {
                    reserved(0xF, "a reserved bit of TIMx_TISEL")?;
                    // Section 19.4.12: values above 0100 are reserved. Input
                    // capture alone uses the selection.
                    if value > 0b0100 {
                        return Err(Fault::Unmodelled {
                            what: "a reserved TIMx_TISEL TI1SEL value",
                        });
                    }
                }
                self.tisel = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Whether ARR can take `arr` at once, without preload.
    fn check_arr(&self, arr: u32) -> Result<(), Fault> {
        // Counting up centre-aligned, the counter would never reach ARR = CNT.
        if arr < self.cnt || (self.centre() && !self.down && arr == self.cnt) {
            return Err(Fault::Unmodelled { what: "TIMx_ARR set below TIMx_CNT without preload" });
        }
        Ok(())
    }

    fn write_cr1(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        let general = self.kind.general();
        let mut known = CEN | UDIS | URS | OPM | ARPE | CKD | UIFREMAP;
        if general {
            known |= DIR | CMS;
        }
        if value & !known != 0 {
            return Err(Fault::Unmodelled { what: "a reserved bit of TIMx_CR1" });
        }
        if value & OPM != 0 {
            return Err(Fault::Unmodelled { what: "timer one-pulse mode (OPM)" });
        }
        if value & CKD == CKD {
            return Err(Fault::Unmodelled { what: "the reserved TIMx_CR1 CKD value 11" });
        }
        let old = self.cr1;
        let running = old & CEN != 0;
        let cms_changed = (old ^ value) & CMS != 0;
        let dir = value & DIR != 0;
        if running && cms_changed {
            // Section 18.4.1: "It is not allowed to switch from edge-aligned
            // mode to center-aligned mode as long as the counter is enabled".
            return Err(Fault::Unmodelled { what: "changing TIMx_CR1 CMS while the counter runs" });
        }
        if cms_changed && dir != self.down {
            // Section 18.3.9: "the DIR and CMS bits must not be changed at
            // the same time by the software".
            return Err(Fault::Unmodelled { what: "changing TIMx_CR1 DIR and CMS at once" });
        }
        // DIR is read-only centre-aligned (section 18.4.1).
        let centre = value & CMS != 0;
        let down = if centre { self.down } else { dir };
        if running && down != self.down {
            return Err(Fault::Unmodelled { what: "changing TIMx_CR1 DIR while the counter runs" });
        }
        if value & ARPE == 0 && self.arr != self.arr_now {
            self.check_arr(self.arr)?;
        }
        let arr_now = if value & ARPE == 0 { self.arr } else { self.arr_now };
        let start = !running && value & CEN != 0;
        if start && centre && (if down { self.cnt == 0 } else { self.cnt >= arr_now }) {
            return Err(Fault::Unmodelled {
                what: "starting centre-aligned counting where the counter turns",
            });
        }
        self.arr_now = arr_now;
        self.cr1 = value & !DIR;
        self.down = down;
        let cycle = cx.cycle;
        match (running, value & CEN != 0) {
            (false, true) => {
                let shared = cx.shared_mut::<Shared>();
                shared.clocks.hold_pclk(true);
                shared.gates.hold(self.gate, true);
                // RM0490 rev 6 section 6.2.11: TIMPCLK is PCLK with the APB
                // prescaler at 1, else twice PCLK.
                self.ck_psc = (shared.clocks.apb_divider() / 2).max(1);
                // Section 18.3.1: "the actual counter enable signal CNT_EN is
                // set 1 clock cycle after CEN".
                let left = u64::from(self.psc_now) + 1 - self.prescaled;
                self.next_tick = Some(cycle + self.ck_psc * left);
            }
            (true, false) => {
                let shared = cx.shared_mut::<Shared>();
                shared.clocks.hold_pclk(false);
                shared.gates.hold(self.gate, false);
                let next = self.next_tick.take().expect("a running counter has a next tick");
                let last = next - self.period();
                self.prescaled = (cycle - last) / self.ck_psc;
            }
            _ => {}
        }
        self.compare();
        Ok(())
    }

    fn write_cnt(&mut self, value: u32) -> Result<(), Fault> {
        if value & !0xFFFF != 0 {
            return Err(Fault::Unmodelled { what: "a reserved bit of TIMx_CNT" });
        }
        if value > self.arr_now {
            return Err(Fault::Unmodelled { what: "TIMx_CNT set above TIMx_ARR" });
        }
        if self.centre() {
            if self.running() {
                // The hints under figure 148: "Writing to the counter while
                // running in center-aligned mode is not recommended".
                return Err(Fault::Unmodelled {
                    what: "writing TIMx_CNT while centre-aligned counting runs",
                });
            }
            // The hints under figure 148: "The direction is updated if 0 or
            // the TIMx_ARR value is written in the counter".
            if value == 0 {
                self.down = false;
            } else if value == self.arr_now {
                self.down = true;
            }
        }
        self.cnt = value;
        self.compare();
        Ok(())
    }

    /// UG: clear the counter and the prescaler, or set the counter to ARR
    /// counting down, with an update event unless UDIS is set (section
    /// 18.4.6).
    fn generate_update(&mut self, cycle: u64) {
        if self.cr1 & UDIS == 0 {
            self.update();
            if self.cr1 & URS == 0 {
                self.raise(UIF, cycle);
            }
        }
        if self.centre() {
            // Section 18.3.2: "the counter restarts counting from 0".
            self.down = false;
        }
        self.cnt = if self.down { self.arr_now } else { 0 };
        self.prescaled = 0;
        if self.next_tick.is_some() {
            self.next_tick = Some(cycle + self.period());
        }
        self.compare();
    }

    /// TIMx_CCMR1 or, for `index` 1, TIMx_CCMR2.
    fn write_ccmr(&mut self, index: usize, value: u32) -> Result<(), Fault> {
        let general = self.kind.general();
        let first = 2 * index;
        let channels = first..self.channels.len().min(first + 2);
        let mut known = 0;
        for index in channels.clone() {
            let n = index + 1;
            known |= ccmr_bit(n, CC1S | OC1FE | OC1PE | OC1M | OC1M_3);
            if general {
                known |= ccmr_bit(n, OC1CE);
            }
        }
        if value & !known != 0 {
            return Err(Fault::Unmodelled { what: "a reserved bit of TIMx_CCMRx" });
        }
        for index in channels.clone() {
            let n = index + 1;
            if value & ccmr_bit(n, CC1S) != 0 {
                return Err(Fault::Unmodelled { what: "timer input capture (CCxS)" });
            }
            if value & ccmr_bit(n, OC1CE) != 0 {
                return Err(Fault::Unmodelled { what: "timer OCREF clear (OCxCE)" });
            }
            let ccmr = value >> ccmr_shift(n);
            match (ccmr & OC1M) >> 4 | (ccmr & OC1M_3) >> 13 {
                0b0000..=0b0111 => {}
                0b1000 | 0b1001 if general => {
                    return Err(Fault::Unmodelled {
                        what: "timer retriggerable one-pulse mode (OCxM)",
                    });
                }
                0b1100..=0b1111 if general => {
                    return Err(Fault::Unmodelled {
                        what: "timer combined and asymmetric PWM (OCxM)",
                    });
                }
                _ => return Err(Fault::Unmodelled { what: "a reserved TIMx_CCMRx OCxM value" }),
            }
        }
        let old: Vec<u32> = channels.clone().map(|index| self.mode(index)).collect();
        self.ccmr[index] = value;
        for (index, old) in channels.zip(old) {
            let mode = self.mode(index);
            let channel = &mut self.channels[index];
            match mode {
                mode::FORCE_INACTIVE => channel.ocref = false,
                mode::FORCE_ACTIVE => channel.ocref = true,
                // Section 18.4.8: OCxREF changes "when the output compare
                // mode switches from “frozen” mode to “PWM” mode".
                mode @ (mode::PWM1 | mode::PWM2) if old == mode::FROZEN => {
                    channel.ocref = channel.compare != (mode == mode::PWM2);
                }
                _ => {}
            }
            if value & ccmr_bit(index + 1, OC1PE) == 0 {
                channel.ccr_now = channel.ccr;
            }
        }
        self.compare();
        Ok(())
    }

    fn check_gate(&self, cx: &mut BusCx) -> Result<(), Fault> {
        if !self.gate.is_on(cx) {
            return Err(Fault::Unmodelled { what: "a timer with its clock disabled in RCC" });
        }
        Ok(())
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u32 {
        let pending = self.sr & self.dier & INTERRUPT_FLAGS;
        let requested = (0..7).any(|bit| pending & 1 << bit != 0 && self.raised_at[bit] < cycle);
        if requested { 1 << self.irq } else { 0 }
    }
}

/// The bits of a word that an access of `size` covers, before the shift to
/// its offset.
fn size_mask(size: Size) -> u32 {
    match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    }
}

impl Regs {
    fn read_register(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        self.check_gate(cx)?;
        if size == Size::Byte && self.kind.general() {
            // Section 18.4: "The peripheral registers can be accessed by
            // half-words (16-bit) or words (32-bit)."
            return Err(Fault::Unmodelled { what: "a byte access to a timer register" });
        }
        self.sync(cx.cycle);
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        Ok(self.register(offset & !3)? >> shift & size_mask(size))
    }

    fn write_sized(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Fault> {
        self.check_gate(cx)?;
        if size == Size::Byte {
            // Sections 18.4 and 19.4: registers are written by half-words or
            // words.
            return Err(Fault::Unmodelled { what: "a byte access to a timer register" });
        }
        self.sync(cx.cycle);
        let offset = addr - self.base;
        let (register, shift) = (offset & !3, 8 * (offset & 3));
        let mask = size_mask(size) << shift;
        // A halfword keeps the other half of the word. SR keeps its flags
        // that way, as writing 1 leaves a flag alone.
        let value = self.register(register)? & !mask | value << shift & mask;
        self.write_register(register, value, cx)?;
        self.drive_outputs(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        self.read_register(addr, size, cx).map_err(|fault| self.names.name(fault))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        self.write_sized(addr, size, value, cx).map_err(|fault| self.names.name(fault))
    }

    fn interrupts(&self, cycle: u64) -> u32 {
        Regs::interrupts(self, cycle)
    }
}

#[cfg(test)]
mod tim14_tests;
#[cfg(test)]
mod tim3_tests;
