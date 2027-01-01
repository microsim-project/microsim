//! The limit on PA0 of AN1112 V1.1 section 13: it must not change its level, as
//! an input or an output, while the PLL is the system clock. That is a finding,
//! once for each switch to the PLL.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::Context;

use super::{PLL, Rcc};

/// The signal that is high while the PLL is the system clock.
pub(super) const RUNS_FROM_PLL: &str = "RCC_RUNS_FROM_PLL";

/// Add what watches PA0.
pub(super) fn add(cx: &mut Context) {
    let pa0 = cx.shared.inputs[&'A'].pads[0].net;
    let watch = Watch { pa0, runs_from_pll: cx.signal(RUNS_FROM_PLL) };
    cx.builder.unmapped("PLL", Async::new(watch, behaviour));
}

impl Rcc {
    /// Tell the watch whether the PLL is the system clock.
    pub(super) fn pll_signal(&mut self, cx: &mut BusCx) {
        let drive = if self.tree.sws == PLL { Drive::High } else { Drive::Low };
        self.runs_from_pll.set(drive, cx);
    }
}

#[derive(Clone)]
struct Watch {
    pa0: NetId,
    runs_from_pll: NetId,
}

/// It has no registers, so the chip never maps an address to it.
impl MemoryMapped for Watch {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the watch of PA0 has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the watch of PA0 has no registers")
    }
}

impl Registers for Watch {}

async fn behaviour(cx: Cx<Watch>) {
    let Watch { pa0, runs_from_pll } = cx.regs(|watch| watch.clone());
    loop {
        while cx.level(runs_from_pll) != Level::High {
            cx.changed(runs_from_pll).await;
        }
        let mut last = cx.level(pa0);
        while cx.level(runs_from_pll) == Level::High {
            first([cx.changed(pa0), cx.changed(runs_from_pll)]).await;
            let level = cx.level(pa0);
            if matches!((last, level), (Level::Low, Level::High) | (Level::High, Level::Low)) {
                let by = "PA0 changing its level while the PLL is the system clock (AN1112 \
                          section 13)";
                cx.access(|_, bus| {
                    bus.report(Finding { net: Some(pa0), ..Finding::erratum(bus.time(), by) });
                });
                while cx.level(runs_from_pll) == Level::High {
                    cx.changed(runs_from_pll).await;
                }
            } else if matches!(level, Level::Low | Level::High) {
                last = level;
            }
        }
    }
}
