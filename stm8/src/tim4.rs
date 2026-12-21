//! TIM4, the 8-bit basic timer. RM0016 rev 14, chapter 19, with the time
//! base of section 17.3.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which count in [`Regs::sync`] before every access,
//! and the function wakes at each overflow, to raise the interrupt.
//!
//! # Timing model
//!
//! The prescaler counts CK_PSC, which is fMASTER, the chip's clock (section
//! 19.5). The counter starts one CK_PSC cycle after CEN is set ("The actual
//! counter enable signal CNT_EN is set 1 clock cycle after CEN", section
//! 17.3), and steps once every 2^PSC CK_PSC cycles, the prescaler counting
//! from where it stopped. It counts from 0 to the auto-reload value and back
//! to 0, which is the overflow (section 17.3.4). The overflow is an update
//! event (UEV) unless UDIS is set. An update event sets UIF and loads the
//! active PSC from TIM4_PSCR, and the active ARR from TIM4_ARR with preload
//! (ARPE). ARR without preload takes a write at once. UG in TIM4_EGR clears
//! the counter and the prescaler, and is an update event unless UDIS is set,
//! which sets UIF unless URS is set too (section 19.6.5).
//!
//! A flag raised at one tick requests the interrupt from the next cycle on.
//! The interrupt is UIF & UIE.
// TODO: measure on hardware: how long after UG the counter steps, and
// whether a CNTR written above ARR counts on to 0xFF and wraps.
//!
//! The registers are where the product puts them, in one of two layouts: see
//! [`Layout`].
//!
//! The registers work only while the gate in CLK_PCKENR1 is open, and the
//! gate stays open while the counter runs: see [`crate::gate`].
//!
//! Not modelled, and a fault when selected: one-pulse mode, CNTR written
//! above ARR, ARR written below CNTR without preload, ARR = 0, which RM0016
//! does not describe, and reserved bits.

use std::iter;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;

use crate::description::ModelledRegister;
use crate::gate::Gate;

// The offsets of the spaced layout. The compact one has each register after CR1
// two bytes lower.
const CR1: u32 = 0x00;
const IER: u32 = 0x03;
const SR: u32 = 0x04;
const EGR: u32 = 0x05;
const CNTR: u32 = 0x06;
const PSCR: u32 = 0x07;
const ARR: u32 = 0x08;

/// Where a product places TIM4's registers, which a variant of the kind file
/// names.
///
/// RM0016 rev 14 section 19.6.10: "In some STM8S and STM8AF devices, TIM4
/// register locations at offset 0x01 and 0x02 are reserved. In this case the
/// TIM4_IER and subsequent registers in the TIM4 block are offset by 2 more
/// bytes."
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// TIM4_IER follows TIM4_CR1, as on the STM8S105 (DS5855 rev 16 table 8).
    Compact,
    /// Two bytes are reserved after TIM4_CR1, as on the STM8S103 and STM8S003
    /// (DS6120 rev 15 and DS7147 rev 10, table 8).
    Spaced,
}

impl Layout {
    /// The layout that the kind file's variant `variant` names.
    pub fn of(variant: Option<&str>) -> Option<Layout> {
        match variant {
            Some("compact") => Some(Layout::Compact),
            Some("spaced") => Some(Layout::Spaced),
            _ => None,
        }
    }

    /// The registers the model implements, where this layout has them. RM0016
    /// rev 14 table 43.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Layout::Compact => COMPACT,
            Layout::Spaced => SPACED,
        }
    }

    /// The offset in the spaced layout of the register at `offset` in this one.
    fn spaced(self, offset: u32) -> u32 {
        match self {
            Layout::Compact if offset > CR1 => offset + 2,
            _ => offset,
        }
    }
}

const SPACED: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: CR1, reset: Some(0x00) },
    ModelledRegister { name: "IER", offset: IER, reset: Some(0x00) },
    ModelledRegister { name: "SR", offset: SR, reset: Some(0x00) },
    ModelledRegister { name: "EGR", offset: EGR, reset: Some(0x00) },
    ModelledRegister { name: "CNTR", offset: CNTR, reset: Some(0x00) },
    ModelledRegister { name: "PSCR", offset: PSCR, reset: Some(0x00) },
    ModelledRegister { name: "ARR", offset: ARR, reset: Some(0xFF) },
];

const COMPACT: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: 0x00, reset: Some(0x00) },
    ModelledRegister { name: "IER", offset: 0x01, reset: Some(0x00) },
    ModelledRegister { name: "SR", offset: 0x02, reset: Some(0x00) },
    ModelledRegister { name: "EGR", offset: 0x03, reset: Some(0x00) },
    ModelledRegister { name: "CNTR", offset: 0x04, reset: Some(0x00) },
    ModelledRegister { name: "PSCR", offset: 0x05, reset: Some(0x00) },
    ModelledRegister { name: "ARR", offset: 0x06, reset: Some(0xFF) },
];

// TIM4_CR1's bits. Section 19.6.1.
const ARPE: u8 = 1 << 7;
const OPM: u8 = 1 << 3;
const URS: u8 = 1 << 2;
const UDIS: u8 = 1 << 1;
const CEN: u8 = 1 << 0;
/// TIM4_IER's UIE, section 19.6.4.
const UIE: u8 = 1 << 0;
/// TIM4_SR's UIF, section 19.6.5.
const UIF: u8 = 1 << 0;
/// TIM4_EGR's UG, section 19.6.6.
const UG: u8 = 1 << 0;
/// TIM4_PSCR's PSC, section 19.6.8.
const PSC: u8 = 0b111;

/// TIM4's registers and counter.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    layout: Layout,
    gate: Gate,
    irq: u32,
    cr1: u8,
    ier: u8,
    cnt: u8,
    /// The preload registers, as firmware reads and writes them.
    psc: u8,
    arr: u8,
    /// The active registers, which the counter uses.
    psc_now: u8,
    arr_now: u8,
    uif: bool,
    /// The cycle at which UIF was last set.
    raised_at: u64,
    /// The cycle of the counter's next tick while it runs.
    next_tick: Option<u64>,
    /// CK_PSC cycles the prescaler had counted when the counter stopped.
    prescaled: u64,
}

pub type Tim4 = Async<Regs>;

/// TIM4 at `base` with its registers in `layout`, behind `gate`, requesting IRQ
/// `irq`.
pub fn new(base: u32, layout: Layout, gate: Gate, irq: u32) -> Tim4 {
    let regs = Regs {
        base,
        layout,
        gate,
        irq,
        cr1: 0,
        ier: 0,
        cnt: 0,
        psc: 0,
        arr: 0xFF,
        psc_now: 0,
        arr_now: 0xFF,
        uif: false,
        raised_at: 0,
        next_tick: None,
        prescaled: 0,
    };
    Async::new(regs, behaviour)
}

/// Wake at each overflow, and when a raised flag starts to request the
/// interrupt.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            regs.sync(bus.cycle);
            regs.next_wake(bus.cycle)
        });
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// Cycles per counter tick.
    fn period(&self) -> u64 {
        1 << self.psc_now
    }

    // ---- counting ----

    /// Catch up with every tick at or before `cycle`.
    pub fn sync(&mut self, cycle: u64) {
        while let Some(next) = self.next_tick
            && next <= cycle
        {
            let period = self.period();
            let available = (cycle - next) / period + 1;
            // The ticks up to and including the overflow.
            let to_overflow = u64::from(self.arr_now - self.cnt) + 1;
            if to_overflow > available {
                self.cnt += available as u8;
                self.next_tick = Some(next + available * period);
                break;
            }
            let at = next + (to_overflow - 1) * period;
            self.overflow(at);
            self.next_tick = Some(at + self.period());
        }
    }

    /// The tick that takes the counter from ARR back to 0, at `cycle`.
    fn overflow(&mut self, cycle: u64) {
        self.cnt = 0;
        if self.cr1 & UDIS == 0 {
            self.update();
            self.raise(cycle);
        }
    }

    /// An update event: the active registers take the preload values.
    /// Without preload, ARR already holds its.
    fn update(&mut self) {
        (self.psc_now, self.arr_now) = (self.psc, self.arr);
    }

    fn raise(&mut self, cycle: u64) {
        self.uif = true;
        self.raised_at = cycle;
    }

    /// The cycle of the next overflow, or after `cycle` at which
    /// [`Regs::interrupts`] can change without a register access. The
    /// counter must be synced to `cycle`.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let overflow = self.next_tick.map(|next| {
            let quiet = u64::from(self.arr_now - self.cnt);
            next + quiet * self.period()
        });
        let pending = (self.uif && self.ier & UIE != 0 && self.raised_at >= cycle)
            .then_some(self.raised_at + 1);
        overflow.into_iter().chain(pending).min()
    }

    // ---- registers ----

    /// Write `value` to the register at `addr`.
    fn write_register(
        &mut self,
        addr: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let reserved = |bits: u8, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        match self.layout.spaced(addr - self.base) {
            CR1 => {
                reserved(ARPE | OPM | URS | UDIS | CEN, "setting a reserved bit of TIM4_CR1")?;
                if value & OPM != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "TIM4 one-pulse mode (OPM)" });
                }
                self.write_cr1(value, cx)?;
            }
            IER => {
                reserved(UIE, "setting a reserved bit of TIM4_IER")?;
                self.ier = value;
            }
            // rc_w0: writing 0 clears UIF. Other bits are left alone, as
            // firmware commonly clears a flag by writing its complement.
            SR => self.uif &= value & UIF != 0,
            EGR => {
                reserved(UG, "setting a reserved bit of TIM4_EGR")?;
                if value & UG != 0 {
                    self.generate_update(cx.cycle);
                }
            }
            CNTR => {
                if value > self.arr_now {
                    return Err(PeripheralFault::Unmodelled {
                        what: "TIM4_CNTR set above TIM4_ARR",
                    });
                }
                self.cnt = value;
            }
            PSCR => {
                reserved(PSC, "setting a reserved bit of TIM4_PSCR")?;
                self.psc = value;
            }
            ARR => {
                if value == 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a TIM4 auto-reload value of 0, which RM0016 does not describe",
                    });
                }
                self.arr = value;
                if self.cr1 & ARPE == 0 {
                    self.load_arr()?;
                }
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }

    /// ARR without preload: the active register takes it at once.
    fn load_arr(&mut self) -> Result<(), PeripheralFault> {
        if self.arr < self.cnt {
            return Err(PeripheralFault::Unmodelled {
                what: "TIM4_ARR set below TIM4_CNTR without preload",
            });
        }
        self.arr_now = self.arr;
        Ok(())
    }

    fn write_cr1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & ARPE == 0 && self.arr != self.arr_now {
            self.load_arr()?;
        }
        let old = std::mem::replace(&mut self.cr1, value);
        let cycle = cx.cycle;
        match (old & CEN != 0, value & CEN != 0) {
            (false, true) => {
                self.gate.hold(cx, true);
                // Section 17.3: the counter starts one CK_PSC cycle after
                // CEN.
                let left = self.period() - self.prescaled;
                self.next_tick = Some(cycle + left);
            }
            (true, false) => {
                self.gate.hold(cx, false);
                let next = self.next_tick.take().expect("a running counter has a next tick");
                let last = next - self.period();
                self.prescaled = cycle - last;
            }
            _ => {}
        }
        Ok(())
    }

    /// UG: clear the counter and the prescaler, with an update event unless
    /// UDIS is set. Sections 19.6.5 and 19.6.6.
    fn generate_update(&mut self, cycle: u64) {
        if self.cr1 & UDIS == 0 {
            self.update();
            if self.cr1 & URS == 0 {
                self.raise(cycle);
            }
        }
        self.cnt = 0;
        self.prescaled = 0;
        if self.next_tick.is_some() {
            self.next_tick = Some(cycle + self.period());
        }
    }

    fn check(&self, size: Size, cx: &BusCx) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to TIM4 wider than a byte",
            });
        }
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "TIM4 with its clock gated off in CLK_PCKENR1",
            });
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx.cycle);
        let value = match self.layout.spaced(addr - self.base) {
            CR1 => self.cr1,
            IER => self.ier,
            SR => u8::from(self.uif),
            EGR => 0,
            CNTR => self.cnt,
            PSCR => self.psc,
            ARR => self.arr,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx.cycle);
        self.write_register(addr, value as u8, cx)
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        if self.uif && self.ier & UIE != 0 && self.raised_at < cycle { 1 << self.irq } else { 0 }
    }

    /// Halt mode stops fMASTER, which the model cannot stop under a counter
    /// that runs. RM0016 rev 14 section 10.2.2.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.cr1 & CEN != 0 {
            return Err(PeripheralFault::Unmodelled { what: "Halt mode while the counter runs" });
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
