//! The watchdog. DS40002204A chapter 19.
//!
//! It counts the 1.024 kHz that OSCULP32K gives, in every sleep mode, and
//! resets the chip once it has counted PERIOD without a WDR. In window mode, a
//! WDR within WINDOW of the last one resets the chip too, and PERIOD counts
//! from the end of WINDOW. "The first closed period is activated after the
//! first WDR instruction" (section 19.3.3.2), so before that PERIOD counts
//! alone.
//!
//! WDR takes effect at the third edge of the watchdog's clock after it, as it
//! "will need two to three cycles of the WDT clock to be synchronized", and one
//! that comes meanwhile is ignored (section 19.3.6). The count goes on until
//! then, and can time out.
//!
//! A chip whose fuse WDTCFG has a PERIOD starts with the watchdog on and
//! locked. The count starts as the chip leaves reset.
//!
//! Not settled:
//!
//! - How long a write of CTRLA takes to be synchronised. The model takes as
//!   long as for a WDR. A second write meanwhile "is not allowed", and faults.
//! - Whether a WDR counts from when it is executed or from when it is
//!   synchronised, for the closed window and for the new period. The model
//!   takes the latter.
//! - Whether a new PERIOD or WINDOW starts the count again. The model lets it
//!   go on, and faults if it is over by the new setting.
// TODO: measure these on an ATtiny1614.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;

use super::description::ModelledRegister;
use super::ulp::Ulp;

const CTRLA: u32 = 0;
const STATUS: u32 = 1;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: CTRLA, reset: None },
    ModelledRegister { name: "STATUS", offset: STATUS, reset: None },
];

/// The registers that CCP protects, by their offsets. Table 19-1.
pub const PROTECTED: [u32; 2] = [CTRLA, STATUS];

/// The bits of CTRLA. Section 19.5.1.
const WINDOW_SHIFT: u8 = 4;
const PERIOD: u8 = 0b1111;
/// The bits of STATUS. Section 19.5.2.
const LOCK: u8 = 1 << 7;
const SYNCBUSY: u8 = 1 << 0;

/// The last setting of PERIOD and WINDOW that is not reserved.
const LAST_PERIOD: u8 = 0xB;

/// What OSCULP32K is divided by. Section 19.3.2.
const DIVIDER: u64 = 32;

/// The edges of its clock at which a WDR or a write of CTRLA takes effect.
const SYNC_EDGES: u64 = 3;

/// What the core tells the watchdog with the WDR instruction.
pub const RESTART: Signal = Signal { number: 0, data: [0; 2] };

/// Whether `ctrla` has a reserved PERIOD or WINDOW.
pub fn is_reserved(ctrla: u8) -> bool {
    ctrla & PERIOD > LAST_PERIOD || ctrla >> WINDOW_SHIFT > LAST_PERIOD
}

/// The clocks that a setting of PERIOD or WINDOW counts.
fn clocks(setting: u8) -> u64 {
    if setting == 0 { 0 } else { 4 << setting }
}

/// The registers and the count.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    ulp: Ulp,
    ctrla: u8,
    locked: bool,
    /// What the watchdog counts by, which is CTRLA once that is synchronised.
    active: u8,
    /// The edge at which CTRLA is.
    syncing: Option<u64>,
    /// The edge at which a WDR takes effect.
    restarting: Option<u64>,
    /// While the watchdog is on: the edge from which it counts.
    since: Option<u64>,
    /// The count starts with a closed window.
    windowed: bool,
}

pub type Wdt = Async<Regs>;

/// The watchdog at `base` of a chip whose OSCULP32K runs at `hz` and whose fuse
/// WDTCFG is `fuse`.
pub fn new(base: u16, hz: u64, fuse: u8) -> Wdt {
    let regs = Regs {
        base: base.into(),
        ulp: Ulp::new(hz, DIVIDER),
        ctrla: fuse,
        locked: fuse & PERIOD != 0,
        active: fuse,
        syncing: None,
        restarting: None,
        since: None,
        windowed: false,
    };
    Async::new(regs, behaviour)
}

async fn behaviour(cx: Cx<Regs>) {
    cx.running().await;
    cx.access(|regs, bus| {
        regs.since = (regs.active & PERIOD != 0).then(|| regs.ulp.edge(bus));
    });
    loop {
        let wake = cx.access(|regs, bus| {
            regs.catch_up(bus);
            regs.next_edge().map(|edge| regs.ulp.cycle_of(edge, bus))
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// The edge of the time-out.
    fn time_out(&self) -> Option<u64> {
        let window = if self.windowed { clocks(self.active >> WINDOW_SHIFT) } else { 0 };
        Some(self.since? + window + clocks(self.active & PERIOD))
    }

    /// The next edge at which something happens.
    fn next_edge(&self) -> Option<u64> {
        [self.syncing, self.restarting, self.time_out()].into_iter().flatten().min()
    }

    /// Do what is due by the cycle being processed.
    fn catch_up(&mut self, cx: &mut BusCx) {
        let now = self.ulp.edge(cx);
        while let Some(edge) = self.next_edge().filter(|&edge| edge <= now) {
            if self.time_out() == Some(edge) {
                return self.bite(cx);
            }
            if self.syncing == Some(edge) {
                self.syncing = None;
                self.synchronise(edge, cx);
            }
            if self.restarting == Some(edge) {
                self.restarting = None;
                if self.restart(edge) {
                    return self.bite(cx);
                }
            }
        }
    }

    /// Reset the chip.
    fn bite(&mut self, cx: &mut BusCx) {
        self.since = None;
        cx.hold_in_reset(Reset::Watchdog);
    }

    /// Count by CTRLA from the edge `edge` on.
    fn synchronise(&mut self, edge: u64, cx: &mut BusCx) {
        self.active = self.ctrla;
        if self.active & PERIOD == 0 {
            (self.since, self.windowed) = (None, false);
            return;
        }
        self.since.get_or_insert(edge);
        self.windowed &= self.active >> WINDOW_SHIFT != 0;
        if self.time_out().is_some_and(|over| over <= edge) {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a change of the watchdog's period to one that is over already (WDT.CTRLA)",
            });
            self.since = None;
        }
    }

    /// Take a WDR at the edge `edge`. Whether it came too early.
    fn restart(&mut self, edge: u64) -> bool {
        let Some(since) = self.since else { return false };
        let window = clocks(self.active >> WINDOW_SHIFT);
        let is_early = self.windowed && edge < since + window;
        (self.since, self.windowed) = (Some(edge), window != 0);
        is_early
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        if addr - self.base == CTRLA {
            return Ok(self.ctrla.into());
        }
        let lock = if self.locked { LOCK } else { 0 };
        let busy = if self.syncing.is_some() { SYNCBUSY } else { 0 };
        Ok((lock | busy).into())
    }

    /// The chip lets a write through only while CCP allows it.
    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        let value = value as u8;
        if addr - self.base == STATUS {
            // "It is only possible to write this bit to '1'."
            self.locked |= value & LOCK != 0;
            return Ok(());
        }
        if self.locked {
            return Ok(());
        }
        if self.syncing.is_some() {
            return Err(PeripheralFault::Undefined {
                what: "a write of WDT.CTRLA while SYNCBUSY is set, which is not allowed",
            });
        }
        if is_reserved(value) {
            return Err(PeripheralFault::Undefined {
                what: "a reserved period or window of the watchdog (WDT.CTRLA)",
            });
        }
        self.ctrla = value;
        self.syncing = Some(self.ulp.edge(cx) + SYNC_EDGES);
        Ok(())
    }
}

impl Registers for Regs {
    /// WDR. "Issuing a new WDR instruction while a WDR instruction is being
    /// synchronized will be ignored." Section 19.3.6.
    fn signal(&mut self, _: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        let edge = self.ulp.edge(cx) + SYNC_EDGES;
        self.restarting.get_or_insert(edge);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
