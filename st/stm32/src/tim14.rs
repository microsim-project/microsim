//! TIM14, the general-purpose timer with one channel: RM0490 rev 6 chapter 19.
//! An up-counter with a prescaler, an update interrupt, and channel 1 as an
//! output, for output compare and PWM.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which count in [`Regs::sync`] before every access,
//! and the function wakes at each tick that does more than count, to drive the
//! pin and to raise the interrupt. The pin is the signal `TIM14_CH1`, which
//! the GPIO ports route to pins in alternate-function mode.
//!
//! # Timing model
//!
//! The prescaler counts CK_PSC, the timer clock TIMPCLK. That is PCLK when the
//! APB prescaler is 1, else twice PCLK (RM0490 rev 6 section 6.2.11), so one
//! CK_PSC cycle lasts one HCLK cycle with an APB prescaler of 1 or 2 and half
//! the prescaler's HCLK cycles above that. The APB prescaler cannot change
//! while the counter runs.
//!
//! The counter starts one CK_PSC cycle after CEN is set (figures 168 and 169)
//! and steps once every PSC + 1 CK_PSC cycles, the prescaler counting from
//! where it stopped. It counts from 0 to the auto-reload value and back to 0,
//! which is the overflow (section 19.3.2). The overflow is an update event
//! (UEV) unless UDIS is set. An update event sets UIF and loads the active
//! PSC, ARR and CCR1 from their preload registers. ARR and CCR1 without
//! preload take a write at once. UG in TIM14_EGR clears the counter and the
//! prescaler, and is an update event unless UDIS is set, which sets UIF
//! unless URS is set too (section 19.4.1).
//!
//! The comparison of channel 1 (section 19.3.7) matches on the tick that
//! makes the counter equal to the active CCR1. That sets CC1IF and, in the
//! output compare modes, sets, clears or toggles OC1REF. With CCR1 above ARR
//! the counter never matches, and CC1IF goes high at the overflow instead
//! (section 19.4.3). PWM mode 1 holds OC1REF high while the counter is below
//! CCR1 and PWM mode 2 holds it low (section 19.3.8). OC1REF follows the
//! comparison when its result changes, and when the mode switches from frozen
//! to PWM (section 19.4.6). The pin is OC1REF, inverted by CC1P, while CC1E is
//! set, and not driven otherwise (table 88).
//!
//! A flag raised at one tick requests the interrupt from the next HCLK edge
//! on. The interrupt is UIF & UIE or CC1IF & CC1IE.
// TODO: measure on hardware: the phase of CK_PSC against HCLK when the APB
// prescaler divides; how long after UG the counter steps; whether a counter
// cleared by UG matches CCR1 = 0; whether OC1REF follows a CCR1 or CNT write
// in PWM mode at once or at the next tick; whether switching to a PWM mode
// from a mode other than frozen, or between the two PWM modes, changes OC1REF
// before the comparison changes (the model: it does not, as section 19.4.6
// reads); whether the overflow with CCR1 above ARR acts on OC1REF in the
// output compare modes (the model: it does not, as section 19.3.7 asks for a
// match).
//!
//! Not modelled, and a fault when selected: input capture, one-pulse mode,
//! CNT written above ARR, ARR written below CNT without preload, ARR = 0,
//! which blocks the counter, CC1NP, which only input capture uses, reserved
//! settings, and byte writes, which section 19.4 rules out.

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
    pub const DIER: u32 = 0x0C;
    pub const SR: u32 = 0x10;
    pub const EGR: u32 = 0x14;
    pub const CCMR1: u32 = 0x18;
    pub const CCER: u32 = 0x20;
    pub const CNT: u32 = 0x24;
    pub const PSC: u32 = 0x28;
    pub const ARR: u32 = 0x2C;
    pub const CCR1: u32 = 0x34;
    pub const TISEL: u32 = 0x68;
}

// TIM14_CR1, section 19.4.1.
pub const CEN: u32 = 1 << 0;
pub const UDIS: u32 = 1 << 1;
pub const URS: u32 = 1 << 2;
pub const OPM: u32 = 1 << 3;
pub const ARPE: u32 = 1 << 7;
pub const CKD: u32 = 0b11 << 8;
pub const UIFREMAP: u32 = 1 << 11;

// TIM14_DIER, section 19.4.2.
pub const UIE: u32 = 1 << 0;
pub const CC1IE: u32 = 1 << 1;

// TIM14_SR, section 19.4.3.
pub const UIF: u32 = 1 << 0;
pub const CC1IF: u32 = 1 << 1;

// TIM14_EGR, section 19.4.4.
pub const UG: u32 = 1 << 0;
pub const CC1G: u32 = 1 << 1;

// TIM14_CCMR1 in output compare mode, section 19.4.6.
pub const CC1S: u32 = 0b11;
pub const OC1FE: u32 = 1 << 2;
pub const OC1PE: u32 = 1 << 3;
/// `OC1M[2:0]`. `OC1M[3]` is [`OC1M_3`].
pub const OC1M: u32 = 0b111 << 4;
pub const OC1M_3: u32 = 1 << 16;

// TIM14_CCER, section 19.4.7.
pub const CC1E: u32 = 1 << 0;
pub const CC1P: u32 = 1 << 1;
pub const CC1NP: u32 = 1 << 3;

/// TIM14_CNT bit 31, a copy of UIF while UIFREMAP is set (section 19.4.8).
pub const UIFCPY: u32 = 1 << 31;

/// OC1M values, section 19.4.6.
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

/// TIM14_CCMR1 with OC1M set to `mode`.
pub fn oc1m(mode: u32) -> u32 {
    (mode & 0b111) << 4 | (mode >> 3) << 16
}

/// Index into `Regs::raised_at`.
#[derive(Clone, Copy)]
enum Flag {
    Update,
    Compare,
}

/// The registers of TIM14, with the reset values of section 19.4.
pub const REGISTERS: &[ModelledRegister] = &[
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

pub type Tim14 = Async<Regs>;

/// Add TIM14, with its CH1 signal.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let signal = cx.signal(&format!("{name}_CH1"));
    let ch1 = cx.sim.add_driver(signal);
    let &[irq] = description.interrupts.as_slice() else { panic!("TIM14 has one interrupt") };
    let regs = Regs::new(description, cx.gate(name), irq, ch1);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up and drive the pin, again at each tick that does more than count
/// and whenever an interrupt request can change. The counting itself is in
/// [`Regs::sync`], which the registers also run before each access.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            let now = bus.cycle;
            regs.sync(now);
            regs.drive_output(bus);
            regs.next_wake(now)
        });
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// The registers, the counter and the channel.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    ch1: DriverId,
    cr1: u32,
    dier: u32,
    ccmr1: u32,
    ccer: u32,
    tisel: u32,
    cnt: u32,
    /// The preload registers, as firmware reads and writes them.
    psc: u32,
    arr: u32,
    ccr1: u32,
    /// The active registers, which the counter and the comparison use.
    psc_now: u32,
    arr_now: u32,
    ccr1_now: u32,
    uif: bool,
    cc1if: bool,
    /// The cycle at which each flag was last set.
    raised_at: [u64; 2],
    /// HCLK cycles per CK_PSC cycle, from the clock tree when CEN is set.
    /// The clock tree keeps it while CEN is.
    ck_psc: u64,
    /// The cycle of the counter's next tick while it runs.
    next_tick: Option<u64>,
    /// CK_PSC cycles the prescaler had counted when the counter stopped.
    prescaled: u64,
    /// The output reference, OC1REF.
    oc1ref: bool,
    /// The last result of the comparison CNT < CCR1.
    below: bool,
    /// What the pin is driven with.
    driven: Drive,
}

impl Regs {
    fn new(description: &PeripheralDescription, gate: Gate, irq: u32, ch1: DriverId) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            irq,
            ch1,
            cr1: 0,
            dier: 0,
            ccmr1: 0,
            ccer: 0,
            tisel: 0,
            cnt: 0,
            psc: 0,
            arr: 0xFFFF,
            ccr1: 0,
            psc_now: 0,
            arr_now: 0xFFFF,
            ccr1_now: 0,
            uif: false,
            cc1if: false,
            raised_at: [0; 2],
            ck_psc: 1,
            next_tick: None,
            prescaled: 0,
            oc1ref: false,
            below: false,
            driven: Drive::HighZ,
        }
    }

    fn mode(&self) -> u32 {
        (self.ccmr1 & OC1M) >> 4 | (self.ccmr1 & OC1M_3) >> 13
    }

    /// For the PWM modes, whether it is mode 2.
    fn pwm2(&self) -> Option<bool> {
        match self.mode() {
            mode::PWM1 => Some(false),
            mode::PWM2 => Some(true),
            _ => None,
        }
    }

    /// HCLK cycles per counter tick.
    fn period(&self) -> u64 {
        self.ck_psc * (u64::from(self.psc_now) + 1)
    }

    fn raise(&mut self, flag: Flag, cycle: u64) {
        match flag {
            Flag::Update => self.uif = true,
            Flag::Compare => self.cc1if = true,
        }
        self.raised_at[flag as usize] = cycle;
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
                self.cnt += available as u32;
                self.next_tick = Some(next + available * period);
                break;
            }
            self.cnt += quiet as u32;
            let at = next + quiet * period;
            self.tick(at);
            self.next_tick = Some(at + self.period());
        }
    }

    /// The number of ticks up to and including the next one that does more
    /// than count: the overflow, or the one that makes CNT equal CCR1.
    fn ticks_to_event(&self) -> u64 {
        let overflow = self.arr_now - self.cnt + 1;
        let compare = (self.ccr1_now > self.cnt && self.ccr1_now <= self.arr_now)
            .then(|| self.ccr1_now - self.cnt);
        u64::from(compare.map_or(overflow, |compare| compare.min(overflow)))
    }

    /// One tick of the counter, at `cycle`.
    fn tick(&mut self, cycle: u64) {
        let overflow = self.cnt == self.arr_now;
        if overflow {
            self.cnt = 0;
            if self.cr1 & UDIS == 0 {
                self.update();
                self.raise(Flag::Update, cycle);
            }
        } else {
            self.cnt += 1;
        }
        let matched = self.cnt == self.ccr1_now;
        if matched || (overflow && self.ccr1_now > self.arr_now) {
            self.raise(Flag::Compare, cycle);
        }
        if matched {
            match self.mode() {
                mode::ACTIVE_ON_MATCH => self.oc1ref = true,
                mode::INACTIVE_ON_MATCH => self.oc1ref = false,
                mode::TOGGLE => self.oc1ref = !self.oc1ref,
                _ => {}
            }
        }
        self.compare();
    }

    /// An update event: the active registers take the preload values.
    /// Without preload, ARR and CCR1 already hold them.
    fn update(&mut self) {
        (self.psc_now, self.arr_now, self.ccr1_now) = (self.psc, self.arr, self.ccr1);
    }

    /// Compare CNT with CCR1 again, which in PWM mode moves OC1REF when the
    /// result changes.
    fn compare(&mut self) {
        let below = self.cnt < self.ccr1_now;
        if below != self.below {
            self.below = below;
            if let Some(pwm2) = self.pwm2() {
                self.oc1ref = below != pwm2;
            }
        }
    }

    /// The cycle of the next tick that does more than count, or after
    /// `cycle` at which [`Regs::interrupts`] can change without a register
    /// access. The counter must be synced to `cycle`.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let event = self.next_tick.map(|next| next + (self.ticks_to_event() - 1) * self.period());
        let pending = [(self.uif, UIE, Flag::Update), (self.cc1if, CC1IE, Flag::Compare)]
            .into_iter()
            .filter(|&(set, enable, flag)| {
                set && self.dier & enable != 0 && self.raised_at[flag as usize] >= cycle
            })
            .map(|(_, _, flag)| self.raised_at[flag as usize] + 1)
            .min();
        event.into_iter().chain(pending).min()
    }

    /// Drive the pin with OC1REF and CC1P, if that changed.
    fn drive_output(&mut self, cx: &mut BusCx) {
        let drive = match (self.ccer & CC1E != 0, self.oc1ref != (self.ccer & CC1P != 0)) {
            (false, _) => Drive::HighZ,
            (true, true) => Drive::High,
            (true, false) => Drive::Low,
        };
        if drive != self.driven {
            self.driven = drive;
            cx.drive(self.ch1, drive);
        }
    }

    // ---- registers ----

    /// The register at `offset`, a multiple of four, as a word.
    fn register(&self, offset: u32) -> Result<u32, Fault> {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::DIER => self.dier,
            reg::SR => bit(self.uif, UIF) | bit(self.cc1if, CC1IF),
            reg::EGR => 0,
            reg::CCMR1 => self.ccmr1,
            reg::CCER => self.ccer,
            reg::CNT => self.cnt | bit(self.uif && self.cr1 & UIFREMAP != 0, UIFCPY),
            reg::PSC => self.psc,
            reg::ARR => self.arr,
            reg::CCR1 => self.ccr1,
            reg::TISEL => self.tisel,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write_register(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        let reserved = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(Fault::Unmodelled { what }) } else { Ok(()) }
        };
        match offset {
            reg::CR1 => {
                reserved(
                    CEN | UDIS | URS | OPM | ARPE | CKD | UIFREMAP,
                    "a reserved bit of TIM14_CR1",
                )?;
                if value & OPM != 0 {
                    return Err(Fault::Unmodelled { what: "TIM14 one-pulse mode (OPM)" });
                }
                if value & CKD == CKD {
                    return Err(Fault::Unmodelled { what: "the reserved TIM14_CR1 CKD value 11" });
                }
                self.write_cr1(value, cx)?;
            }
            reg::DIER => {
                reserved(UIE | CC1IE, "a reserved bit of TIM14_DIER")?;
                self.dier = value;
            }
            // rc_w0: writing 0 clears a flag. Other bits are left alone, as
            // firmware commonly clears a flag by writing its complement.
            reg::SR => {
                self.uif &= value & UIF != 0;
                self.cc1if &= value & CC1IF != 0;
            }
            reg::EGR => {
                reserved(UG | CC1G, "a reserved bit of TIM14_EGR")?;
                if value & UG != 0 {
                    self.generate_update(cx.cycle);
                }
                if value & CC1G != 0 {
                    // Section 19.4.4: with the channel an output, "CC1IF flag
                    // is set".
                    self.raise(Flag::Compare, cx.cycle);
                }
            }
            reg::CCMR1 => {
                reserved(CC1S | OC1FE | OC1PE | OC1M | OC1M_3, "a reserved bit of TIM14_CCMR1")?;
                self.write_ccmr1(value)?;
            }
            reg::CCER => {
                reserved(CC1E | CC1P | CC1NP, "a reserved bit of TIM14_CCER")?;
                if value & CC1NP != 0 {
                    // Section 19.4.7: "CC1 channel configured as output:
                    // CC1NP must be kept cleared."
                    return Err(Fault::Unmodelled {
                        what: "TIM14_CCER CC1NP, which only input capture uses",
                    });
                }
                self.ccer = value;
            }
            reg::CNT => {
                // UIFCPY is read-only.
                let value = value & !UIFCPY;
                reserved(0xFFFF, "a reserved bit of TIM14_CNT")?;
                if value > self.arr_now {
                    return Err(Fault::Unmodelled { what: "TIM14_CNT set above TIM14_ARR" });
                }
                self.cnt = value;
                self.compare();
            }
            reg::PSC => {
                reserved(0xFFFF, "a reserved bit of TIM14_PSC")?;
                self.psc = value;
            }
            reg::ARR => {
                reserved(0xFFFF, "a reserved bit of TIM14_ARR")?;
                if value == 0 {
                    // Section 19.4.10: "The counter is blocked while the
                    // auto-reload value is null."
                    return Err(Fault::Unmodelled {
                        what: "a TIM14 auto-reload value of 0, which blocks the counter",
                    });
                }
                self.arr = value;
                if self.cr1 & ARPE == 0 {
                    self.load_arr()?;
                }
            }
            reg::CCR1 => {
                reserved(0xFFFF, "a reserved bit of TIM14_CCR1")?;
                self.ccr1 = value;
                if self.ccmr1 & OC1PE == 0 {
                    self.ccr1_now = value;
                    self.compare();
                }
            }
            reg::TISEL => {
                reserved(0xF, "a reserved bit of TIM14_TISEL")?;
                // Section 19.4.12: values above 0100 are reserved. Input
                // capture alone uses the selection.
                if value > 0b0100 {
                    return Err(Fault::Unmodelled { what: "a reserved TIM14_TISEL TI1SEL value" });
                }
                self.tisel = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// ARR without preload: the active register takes it at once.
    fn load_arr(&mut self) -> Result<(), Fault> {
        if self.arr < self.cnt {
            return Err(Fault::Unmodelled {
                what: "TIM14_ARR set below TIM14_CNT without preload",
            });
        }
        self.arr_now = self.arr;
        Ok(())
    }

    fn write_cr1(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        if value & ARPE == 0 && self.arr != self.arr_now {
            self.load_arr()?;
        }
        let old = std::mem::replace(&mut self.cr1, value);
        let cycle = cx.cycle;
        match (old & CEN != 0, value & CEN != 0) {
            (false, true) => {
                let shared = cx.shared_mut::<Shared>();
                shared.clocks.hold_pclk(true);
                shared.gates.hold(self.gate, true);
                // RM0490 rev 6 section 6.2.11: TIMPCLK is PCLK with the APB
                // prescaler at 1, else twice PCLK.
                self.ck_psc = (shared.clocks.apb_divider() / 2).max(1);
                // Figure 168: the counter starts one CK_PSC cycle after CEN.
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
        Ok(())
    }

    /// UG: clear the counter and the prescaler, with an update event unless
    /// UDIS is set (section 19.4.1).
    fn generate_update(&mut self, cycle: u64) {
        if self.cr1 & UDIS == 0 {
            self.update();
            if self.cr1 & URS == 0 {
                self.raise(Flag::Update, cycle);
            }
        }
        self.cnt = 0;
        self.prescaled = 0;
        if self.next_tick.is_some() {
            self.next_tick = Some(cycle + self.period());
        }
        self.compare();
    }

    fn write_ccmr1(&mut self, value: u32) -> Result<(), Fault> {
        if value & CC1S != 0 {
            return Err(Fault::Unmodelled { what: "TIM14 input capture (CC1S)" });
        }
        let old = self.mode();
        self.ccmr1 = value;
        match self.mode() {
            mode::FORCE_INACTIVE => self.oc1ref = false,
            mode::FORCE_ACTIVE => self.oc1ref = true,
            mode::PWM1 | mode::PWM2 if old == mode::FROZEN => {
                self.oc1ref = self.below != (self.mode() == mode::PWM2);
            }
            mode::FROZEN
            | mode::ACTIVE_ON_MATCH
            | mode::INACTIVE_ON_MATCH
            | mode::TOGGLE
            | mode::PWM1
            | mode::PWM2 => {}
            _ => {
                self.ccmr1 = old;
                return Err(Fault::Unmodelled { what: "a reserved TIM14_CCMR1 OC1M value" });
            }
        }
        if value & OC1PE == 0 {
            self.ccr1_now = self.ccr1;
            self.compare();
        }
        Ok(())
    }

    fn check_gate(&self, cx: &mut BusCx) -> Result<(), Fault> {
        if !self.gate.is_on(cx) {
            return Err(Fault::Unmodelled { what: "TIM14 with its clock disabled in RCC" });
        }
        Ok(())
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u32 {
        let on = |set: bool, enable: u32, flag: Flag| {
            set && self.dier & enable != 0 && self.raised_at[flag as usize] < cycle
        };
        if on(self.uif, UIE, Flag::Update) || on(self.cc1if, CC1IE, Flag::Compare) {
            1 << self.irq
        } else {
            0
        }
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
            // Section 19.4: "The peripheral registers have to be written by
            // half-words (16 bits) or words (32 bits)."
            return Err(Fault::Unmodelled { what: "a byte write to a TIM14 register" });
        }
        self.sync(cx.cycle);
        let offset = addr - self.base;
        let (register, shift) = (offset & !3, 8 * (offset & 3));
        let mask = size_mask(size) << shift;
        // A halfword keeps the other half of the word. SR keeps its flags
        // that way, as writing 1 leaves a flag alone.
        let value = self.register(register)? & !mask | value << shift & mask;
        self.write_register(register, value, cx)?;
        self.drive_output(cx);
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
mod tests;
