//! The system window watchdog, WWDG, as on the STM32C0: RM0490 rev 6 chapter
//! 23.
//!
//! A 7-bit downcounter, clocked by PCLK through a prescaler, resets the chip
//! unless firmware reloads it in a window of its values.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out the counter from the cycles of the
//! chip's clock, and the function wakes when the counter reaches 0x40 and
//! when it runs out.
//!
//! The counter steps down once every 4096 × 2^WDGTB PCLK cycles (section
//! 23.5.1). It "is free-running, counting down even if the watchdog is
//! disabled" (section 23.3.3), and wraps through its 7 bits. The prescaler is
//! free-running too: a write of WWDG_CR loads the counter but leaves the
//! prescaler, so a timeout "varies between a minimum and a maximum value, due
//! to the unknown status of the prescaler". A change of WDGTB takes the
//! prescaler's tap for the new division, so the next step comes when the
//! prescaler next reaches a multiple of it.
//!
//! The prescaler and the counter start as RCC enables the WWDG's clock, the
//! counter from the 0x7F it resets to. From the WWDG's first access on, the
//! model holds PCLK and the WWDG's clock, so that RCC refuses to change the APB
//! prescaler or stop the clock.
//!
//! If the APB prescaler changed between the two, the model does not know where
//! they stand. Then it starts the prescaler at the first access, and a read of
//! WWDG_CR before a write is a fault.
//!
//! Where RCC can reset the WWDG alone, as on the STM32F3 and F4, that stops the
//! watchdog, starts the prescaler and the counter again, and lets go of the
//! clocks.
//!
//! Setting WDGA starts the watchdog, which only a reset stops (section
//! 23.3.2). Then the chip is reset when the counter steps from 0x40 to 0x3F,
//! when firmware writes WWDG_CR while the counter is above the window, W in
//! WWDG_CFR, and at once when a write clears T6 (section 23.3.3). The write
//! that sets WDGA is not checked against the window, as "When WDGA = 1, the
//! watchdog can generate a reset" (section 23.5.1) and WDGA is 0 before it.
//! Each reset sets WWDGRSTF (section 6.4.23), and shows on NRST as a software
//! reset does (see [`crate::reset`]).
//!
//! While the watchdog runs, the step to 0x40 sets EWIF in WWDG_SR, and EWIF
//! with EWI in WWDG_CFR requests the WWDG interrupt (section 23.4). Firmware
//! clears EWIF by writing 0.
// TODO: check on hardware whether firmware can stop the WWDG's clock. RM0490
// rev 6 section 6.4.14 and RM0444 rev 6 section 5.4.15 have WWDGEN "Set by
// software" and "Cleared by hardware system reset", but mark the bit as "rw",
// which writing 0 would clear. The model refuses it.
// TODO: measure on hardware: whether the prescaler and the counter start as the
// WWDG's clock is enabled, and again as RCC puts the WWDG in reset rather than
// as it lets it out; where the prescaler stands after a change of WDGTB;
// whether the write that sets WDGA resets the chip if the counter is above the
// window; whether EWIF is set when the counter reaches 0x40 with the watchdog
// stopped, or when a write loads 0x40; and whether the counter wraps from 0x00
// to 0x7F.
//!
//! The STM32F3's WWDG is the same, with WDGTB in bits 8:7 of WWDG_CFR, and on
//! PCLK1 (RM0316 rev 10 chapter 26). It has no option WWDG_SW. A revision Y
//! STM32F303RET6 on a NUCLEO-F303RE resets 32.8 ms after WDGA is set with T at
//! 0x7F, WDGTB at 0 and PCLK1 at 8 MHz: 64 steps of 4096 PCLK1 cycles. The
//! STM32F4's is as the STM32F3's (RM0383 rev 4 chapter 16).
//!
//! The STM32U5's is that of the STM32C0, on PCLK1 (RM0456 rev 7 chapter 62).
//!
//! Not modelled, and a fault: byte accesses, which section 23.5 rules out, and
//! reserved bits. The option WWDG_SW has to be as shipped, a software watchdog.
//! The core never halts for a debugger in the model, so DBG_WWDG_STOP does not
//! apply.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::first;

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const CFR: u32 = 0x04;
    pub const SR: u32 = 0x08;
}

// WWDG_CR, section 23.5.1.
pub const WDGA: u32 = 1 << 7;
pub const T6: u32 = 1 << 6;
/// The counter T in WWDG_CR, and the window W in WWDG_CFR.
pub const COUNTER: u32 = 0x7F;

// WWDG_CFR, section 23.5.2.
pub const EWI: u32 = 1 << 9;
/// The prescaler, which other families have elsewhere.
pub const WDGTB: u32 = 0b111 << 11;

// WWDG_SR, section 23.5.3.
pub const EWIF: u32 = 1 << 0;

/// The PCLK cycles of a step of the counter with WDGTB at 0: "decremented
/// every (4096 x 2^WDGTB[2:0]) PCLK cycles" (section 23.5.1).
const DIVIDER: u64 = 4096;

/// The counter's value at which EWIF is set (section 23.4).
const EARLY: u32 = 0x40;

/// The registers of the WWDG, with the reset values of section 23.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(COUNTER) },
    ModelledRegister { name: "CFR", offset: reg::CFR, reset: Some(COUNTER) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
];

/// Add the WWDG.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add_with(description, cx, WDGTB);
}

/// WDGTB in the WWDG_CFR of the STM32F3 and the STM32F4: RM0316 rev 10 section
/// 26.5.2 and RM0383 rev 4 section 16.6.2.
pub const F3_WDGTB: u32 = 0b11 << 7;

/// Add the WWDG of the STM32F3 or the STM32F4, with WDGTB in two bits.
pub fn f3_add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add_with(description, cx, F3_WDGTB);
}

/// Add a WWDG whose WWDG_CFR has WDGTB in the bits `wdgtb`.
pub fn add_with(description: &PeripheralDescription, cx: &mut Context, wdgtb: u32) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the WWDG has one interrupt") };
    let regs = Regs::new(description, cx.gate(&description.name), irq, wdgtb);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Set EWIF when the counter reaches 0x40, and reset the chip when it runs
/// out. Wake for those, and after a write.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            regs.sync(bus.cycle);
            if regs.timeout().is_some_and(|timeout| timeout <= bus.cycle) {
                bus.hold_in_reset(Reset::WindowWatchdog);
                return None;
            }
            regs.early().into_iter().chain(regs.timeout()).min()
        });
        match wake {
            Some(cycle) => {
                first([cx.written(), cx.until(cycle)]).await;
            }
            None => cx.written().await,
        }
    }
}

/// The prescaler: from which cycle it counts PCLK cycles, and how many
/// cycles of the chip's clock a PCLK cycle is.
#[derive(Clone, Copy, Debug)]
struct Prescaler {
    from: u64,
    apb: u64,
}

/// The registers and the counter.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// WDGTB's bits in WWDG_CFR.
    wdgtb: u32,
    /// `None` until the WWDG's first access.
    prescaler: Option<Prescaler>,
    /// WDGA: the watchdog runs.
    active: bool,
    cfr: u32,
    ewif: bool,
    /// The counter's value at a cycle, from which it steps down at each
    /// step of the prescaler. `None` while it is not known.
    loaded: Option<(u64, u32)>,
}

impl Regs {
    fn new(description: &PeripheralDescription, gate: Gate, irq: u32, wdgtb: u32) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            irq,
            wdgtb,
            prescaler: None,
            active: false,
            cfr: COUNTER,
            ewif: false,
            loaded: None,
        }
    }

    /// PCLK cycles per step of the counter.
    fn period(&self) -> u64 {
        DIVIDER << ((self.cfr & self.wdgtb) >> self.wdgtb.trailing_zeros())
    }

    /// The steps of the prescaler from its start to `cycle`.
    fn steps(&self, cycle: u64) -> u64 {
        let Prescaler { from, apb } = self.prescaler.expect("a loaded counter has a prescaler");
        (cycle - from) / apb / self.period()
    }

    /// The cycle of the prescaler's step `step`.
    fn step_cycle(&self, step: u64) -> u64 {
        let Prescaler { from, apb } = self.prescaler.expect("a loaded counter has a prescaler");
        from + step * self.period() * apb
    }

    /// The counter at `cycle`, which wraps through its 7 bits.
    fn count_at(&self, cycle: u64) -> Option<u32> {
        let (at, count) = self.loaded?;
        // Only the steps modulo 128 count, so truncating them is fine.
        let steps = self.steps(cycle) - self.steps(at);
        Some(count.wrapping_sub(steps as u32) & COUNTER)
    }

    /// The cycle at which the counter steps down to `to`, while the
    /// watchdog runs.
    fn reaches(&self, to: u32) -> Option<u64> {
        let (at, count) = self.loaded.filter(|_| self.active)?;
        let steps = count.checked_sub(to).filter(|&steps| steps > 0)?;
        Some(self.step_cycle(self.steps(at) + u64::from(steps)))
    }

    /// The cycle at which the counter reaches 0x40, and sets EWIF.
    fn early(&self) -> Option<u64> {
        self.reaches(EARLY)
    }

    /// The cycle at which the counter steps from 0x40 to 0x3F, and resets
    /// the chip.
    fn timeout(&self) -> Option<u64> {
        self.reaches(EARLY - 1)
    }

    /// Set EWIF if the counter has reached 0x40 by `cycle`.
    fn sync(&mut self, cycle: u64) {
        if let Some(early) = self.early().filter(|&early| early <= cycle) {
            self.ewif = true;
            // The counter is 0x40 from then on, so that it is not set again.
            self.loaded = Some((early, EARLY));
        }
    }

    /// At the first access, see since when the prescaler and the counter have
    /// run, and hold the clocks they count.
    fn start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "the WWDG with its clock disabled in RCC",
            });
        }
        if self.prescaler.is_none() {
            let shared = cx.shared_mut::<Shared>();
            shared.clocks.pclk_hold(true);
            shared.gates.hold(self.gate, true);
            let apb = shared.clocks.apb_divider();
            let since = shared.gates.opened(self.gate);
            self.prescaler = Some(Prescaler { from: since.unwrap_or(cx.cycle), apb });
            self.loaded = since.map(|since| (since, COUNTER));
        }
        self.sync(cx.cycle);
        Ok(())
    }

    // ---- registers ----

    fn register(&self, offset: u32, cycle: u64) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR => {
                let count = self.count_at(cycle).ok_or(PeripheralFault::Unmodelled {
                    what: "reading WWDG_CR before writing it, after a change of PCLK's divider",
                })?;
                if self.active { WDGA | count } else { count }
            }
            reg::CFR => self.cfr,
            reg::SR => u32::from(self.ewif),
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) {
        // Section 23.3: "If the software reloads the counter while the
        // counter is greater than the value stored in the window register,
        // then a reset is generated."
        let count = self.count_at(cx.cycle);
        if self.active && count.is_some_and(|count| count > self.cfr & COUNTER) {
            cx.hold_in_reset(Reset::WindowWatchdog);
            return;
        }
        // WDGA is set by software and "only cleared by hardware after a
        // reset" (section 23.5.1).
        self.active |= value & WDGA != 0;
        self.loaded = Some((cx.cycle, value & COUNTER));
        if self.active && value & T6 == 0 {
            // Section 23.3.3: "The T6 bit can be used to generate a software
            // reset (the WDGA bit is set and the T6 bit is cleared)."
            cx.hold_in_reset(Reset::WindowWatchdog);
        }
    }

    fn cfr_write(&mut self, value: u32, cycle: u64) {
        // A new division counts from where the counter is now.
        self.loaded = self.count_at(cycle).map(|count| (cycle, count));
        // EWI is set by software and "cleared by hardware after a reset"
        // (section 23.5.2).
        self.cfr = value | self.cfr & EWI;
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let reserved = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        match offset {
            reg::CR => {
                reserved(WDGA | COUNTER, "a reserved bit of WWDG_CR")?;
                self.cr_write(value, cx);
            }
            reg::CFR => {
                reserved(self.wdgtb | EWI | COUNTER, "a reserved bit of WWDG_CFR")?;
                self.cfr_write(value, cx.cycle);
            }
            reg::SR => {
                // Section 23.5.3: "cleared by software by writing 0. Writing
                // 1 has no effect." The vendors' HALs clear it by writing the
                // complement, with all reserved bits set.
                self.ewif &= value & EWIF != 0;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn size_check(size: Size) -> Result<(), PeripheralFault> {
        // Section 23.5: "The peripheral registers can be accessed by
        // halfwords (16-bit) or words (32-bit)."
        if size == Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "a byte access to a WWDG register" });
        }
        Ok(())
    }

    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        Regs::size_check(size)?;
        self.start(cx)?;
        let offset = addr - self.base;
        if offset & 2 != 0 {
            // The upper half of every register is reserved.
            return Ok(0);
        }
        // Every register's bits are in its lower half.
        self.register(offset, cx.cycle)
    }

    fn write_sized(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Regs::size_check(size)?;
        self.start(cx)?;
        let offset = addr - self.base;
        if offset & 2 != 0 {
            // The upper half of every register is reserved.
            if value != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved bit of a WWDG register",
                });
            }
            return Ok(());
        }
        let value = if size == Size::Half { value & 0xFFFF } else { value };
        self.register_write(offset, value, cx)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.register_read(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.write_sized(addr, size, value, cx)
    }
}

impl Registers for Regs {
    /// The WWDG interrupt: EWIF with EWI (section 23.4).
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.ewif && self.cfr & EWI != 0 { 1 << self.irq } else { 0 }
    }

    /// The watchdog stops, and the prescaler and the counter start again.
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let cycle = cx.cycle;
        let shared = cx.shared_mut::<Shared>();
        if self.prescaler.is_some() {
            shared.clocks.pclk_hold(false);
            shared.gates.hold(self.gate, false);
        }
        shared.gates.restarted(self.gate, cycle);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests;
#[cfg(all(test, feature = "stm32u5"))]
mod u5_tests;
