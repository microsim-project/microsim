//! The window watchdog, WWDG. RM0016 rev 14, chapter 15.
//!
//! A 7-bit downcounter, clocked by fCPU through a prescaler of 12288, that
//! resets the chip unless firmware reloads it in a window of its values.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out the counter from the cycles of the
//! chip's clock, and the function wakes when the counter runs out.
//!
//! The counter "is free-running: It counts down even if the watchdog is
//! disabled" (section 15.3), from WWDG_CR's reset value of 0x7F, and wraps
//! through its 7 bits. The prescaler counts from the cycle the chip leaves
//! reset, and a write of WWDG_CR does not restart it, so a timeout "varies
//! between a minimum and a maximum value due to the unknown status of the
//! prescaler". The prescaler counts the edges of fCPU, which CLK_CKDIVR's
//! CPUDIV divides fMASTER for (see [`crate::clk`]).
//!
//! Setting WDGA starts the watchdog, which only a reset stops. Then the chip
//! is reset when the counter "rolls over from 0x40 to 0x3F (T6 becomes
//! cleared)", when firmware writes WWDG_CR "while the counter is greater
//! than the value stored in the window register", and at once when a write
//! clears T6, which is the software reset (section 8.3.3). Each sets
//! RST_SR.WWDGF, and pulls NRST low as every internal reset does (see
//! [`crate::reset`]). A reset stops the watchdog.
//!
//! With WWDG_HW set in OPT3, "the watchdog is always active and the WDGA bit
//! in the WWDG_CR register is not used" (section 15.6): it runs from the
//! cycle the chip leaves reset, after every reset. WDGA reads as the program
//! last set it, which does nothing.
// TODO: measure on hardware what WDGA reads with WWDG_HW, which section 15.6
// leaves open: the model has it as the program set it.
//
// TODO: measure on hardware: where the prescaler stands when the chip
// leaves reset; whether the counter wraps from 0x00 to 0x7F while the
// watchdog is stopped; and whether a write that sets WDGA resets the chip
// if the counter is above the window then.
//!
//! # Halt and Active-halt mode
//!
//! fCPU is in fMASTER's cycles (see [`crate::clk`]), which Halt and
//! Active-halt mode stop, and the WWDG is in fMASTER's clock domain (see
//! [`crate::gate`]): its counter and prescaler hold while the chip halts,
//! and count on as it wakes. Section 15.5 table 31 adds:
//!
//! - In Halt mode, "The watchdog counter is decremented once and then stops
//!   counting", without a reset. The model takes one from the counter as the
//!   chip halts, and keeps the prescaler where it was. As the chip wakes from
//!   an interrupt, "the watchdog restarts counting after the stabilization
//!   delay": fMASTER runs again then, tWU(H) after the interrupt (see
//!   [`crate::halt`]).
//! - With WWDG_HALT set in OPT3, "A reset is generated instead of entering Halt
//!   mode", if the watchdog runs: "Reset generated on halt if WWDG active"
//!   (DS6120 rev 15 table 12). It sets RST_SR.WWDGF.
//! - In Active-halt mode, "The watchdog counter is not decremented. It stops
//!   counting", and "restarts counting immediately" as the chip wakes.
// TODO: measure on hardware whether the counter is decremented as Halt mode
// starts while the watchdog is stopped, which table 31 does not single out:
// the model takes one from it either way. Also whether a Halt reset sets
// WWDGF, and where the prescaler stands after the decrement.
//!
//! Not modelled, and a fault: changing CPUDIV while the watchdog runs, as
//! the model works out the cycle it runs out at as the watchdog starts or
//! is written. A write that sets WDGA while the counter is
//! above the window, WWDG_WR's reserved bit, accesses wider than a byte, and
//! accesses while the chip is held in reset. Halt mode while the watchdog
//! runs at 0x40, which the decrement would take to 0x3F, a reset that table
//! 31 rules out until the chip wakes.

use std::iter;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::first;

use crate::clk::CpuClock;
use crate::description::{ModelledRegister, OptionBit};
use crate::halt;
use crate::shared::Shared;

const CR: u32 = 0x00;
const WR: u32 = 0x01;

/// The registers the model implements. RM0016 rev 14, table 32.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: CR, reset: Some(0x7F) },
    ModelledRegister { name: "WR", offset: WR, reset: Some(0x7F) },
];

/// WWDG_CR.WDGA, which starts the watchdog. Section 15.9.1.
const WDGA: u8 = 1 << 7;

/// WWDG_CR.T6: the chip is reset when it clears. Section 15.9.1.
const T6: u8 = 1 << 6;

/// The counter's bits, T[6:0] and W[6:0]. Sections 15.9.1 and 15.9.2.
const COUNTER: u8 = 0x7F;

/// The counter's value after reset. Table 32.
const START: u8 = 0x7F;

/// The fCPU cycles of a step of the counter: "It is decremented every 12288
/// fCPU cycles" (section 15.9.1).
const PRESCALER: u64 = 12288;

/// The registers and the counter.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// WWDG_HW in OPT3, if the chip has it.
    hardware: Option<OptionBit>,
    /// WWDG_HALT in OPT3, if the chip has it.
    halt_option: Option<OptionBit>,
    /// WWDG_HALT is set: HALT resets the chip while the watchdog runs.
    halt_resets: bool,
    /// The watchdog runs: WDGA is set, or WWDG_HW.
    active: bool,
    /// WDGA as the program set it.
    wdga: bool,
    wr: u8,
    /// The counter's value at a cycle, from which it steps down at each
    /// step of the prescaler. `None` for [`START`] from the cycle the chip
    /// left reset.
    loaded: Option<(u64, u8)>,
}

pub type Wwdg = Async<Regs>;

/// The WWDG at `base`, as after reset, which WWDG_HW at `hardware` starts,
/// and WWDG_HALT at `halt` has reset the chip on HALT.
pub fn new(base: u32, hardware: Option<OptionBit>, halt: Option<OptionBit>) -> Wwdg {
    let regs = Regs {
        base,
        hardware,
        halt_option: halt,
        halt_resets: false,
        active: false,
        wdga: false,
        wr: START,
        loaded: None,
    };
    Async::new(regs, behaviour)
}

/// Whether the option bit `bit` is set.
async fn option(cx: &Cx<Regs>, bit: OptionBit) -> bool {
    let byte = cx.bus_read(bit.addr, Size::Byte).await;
    byte.expect("the WWDG reads the option bytes") as u8 & bit.mask != 0
}

/// Start the watchdog if WWDG_HW is set, and reset the chip when the
/// counter runs out. Wake for that, after a write, and as the chip leaves
/// reset, from which the counter counts.
async fn behaviour(cx: Cx<Regs>) {
    if let Some(bit) = cx.regs(|regs| regs.halt_option) {
        let set = option(&cx, bit).await;
        cx.regs(|regs| regs.halt_resets = set);
    }
    if let Some(bit) = cx.regs(|regs| regs.hardware)
        && option(&cx, bit).await
    {
        cx.access(Regs::start);
    }
    loop {
        let wake = cx.access(|regs, bus| {
            let timeout = regs.timeout(bus)?;
            if timeout <= bus.cycle {
                bus.hold_in_reset(Reset::WindowWatchdog);
                return None;
            }
            Some(timeout)
        });
        let held = cx.running_since().is_none().then(|| cx.running());
        let waits = iter::once(cx.written()).chain(held);
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// The cycle the chip left reset, from which the prescaler counts.
    fn since(cx: &BusCx) -> Result<u64, PeripheralFault> {
        cx.running_since().ok_or(PeripheralFault::Unmodelled {
            what: "an access to the WWDG while the chip is in reset",
        })
    }

    /// Start the watchdog, which runs until a reset.
    fn start(&mut self, cx: &mut BusCx) {
        self.active = true;
        cx.shared_mut::<Shared>().wwdg_running = true;
    }

    /// The prescaler's steps from `since` to `cycle`, of fCPU `cpu`.
    fn steps(cpu: &CpuClock, since: u64, cycle: u64) -> u64 {
        cpu.edges_before(cycle).saturating_sub(cpu.edges_before(since)) / PRESCALER
    }

    /// Where the counter was loaded: its value and the prescaler's steps by
    /// then.
    fn origin(&self, cpu: &CpuClock, since: u64) -> (u64, u8) {
        let (cycle, count) = self.loaded.unwrap_or((since, START));
        (Regs::steps(cpu, since, cycle), count)
    }

    /// The counter at `cycle`, which wraps through its 7 bits.
    fn count_at(&self, cpu: &CpuClock, since: u64, cycle: u64) -> u8 {
        let (from, count) = self.origin(cpu, since);
        let steps = (Regs::steps(cpu, since, cycle) - from) % (u64::from(COUNTER) + 1);
        count.wrapping_sub(steps as u8) & COUNTER
    }

    /// The cycle at which the counter goes from 0x40 to 0x3F while the
    /// watchdog runs, or the one it was loaded at if T6 was clear.
    fn timeout(&self, cx: &BusCx) -> Option<u64> {
        if !self.active {
            return None;
        }
        let since = cx.running_since()?;
        let cpu = &cx.shared::<Shared>().cpu_clock;
        let (from, count) = self.origin(cpu, since);
        if count & T6 == 0 {
            return self.loaded.map(|(cycle, _)| cycle);
        }
        let step = from + u64::from(count - (T6 - 1));
        Some(cpu.cycle_of(cpu.edges_before(since) + step * PRESCALER))
    }

    fn write_cr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let since = Regs::since(cx)?;
        let count = self.count_at(&cx.shared::<Shared>().cpu_clock, since, cx.cycle);
        if self.active && count > self.wr {
            cx.hold_in_reset(Reset::WindowWatchdog);
            return Ok(());
        }
        if !self.active && value & WDGA != 0 && count > self.wr {
            return Err(PeripheralFault::Unmodelled {
                what: "starting the WWDG while its counter is above WWDG_WR",
            });
        }
        self.wdga |= value & WDGA != 0;
        if self.wdga && !self.active {
            self.start(cx);
        }
        self.loaded = Some((cx.cycle, value & COUNTER));
        if self.active && value & T6 == 0 {
            cx.hold_in_reset(Reset::WindowWatchdog);
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the WWDG wider than a byte",
            });
        }
        let value = match addr - self.base {
            CR => {
                let wdga = if self.wdga { WDGA } else { 0 };
                let since = Regs::since(cx)?;
                wdga | self.count_at(&cx.shared::<Shared>().cpu_clock, since, cx.cycle)
            }
            WR => self.wr,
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
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the WWDG wider than a byte",
            });
        }
        let value = value as u8;
        match addr - self.base {
            CR => self.write_cr(value, cx)?,
            WR if value & !COUNTER != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "WWDG_WR's reserved bit 7 (RM0016 rev 14 section 15.9.2)",
                });
            }
            WR => self.wr = value,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// Halt mode takes one from the counter, or resets the chip with
    /// WWDG_HALT while the watchdog runs. Active-halt mode leaves it. See
    /// the module's documentation.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode != Some(halt::HALT) {
            return Ok(false);
        }
        if self.active && self.halt_resets {
            cx.hold_in_reset(Reset::WindowWatchdog);
            return Ok(false);
        }
        let since = Regs::since(cx)?;
        let count = self.count_at(&cx.shared::<Shared>().cpu_clock, since, cx.cycle);
        if self.active && count == T6 {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt mode with the WWDG's counter at 0x40, which the decrement as it \
                       starts takes to 0x3F",
            });
        }
        self.loaded = Some((cx.cycle, count.wrapping_sub(1) & COUNTER));
        Ok(true)
    }
}

#[cfg(test)]
mod tests;
