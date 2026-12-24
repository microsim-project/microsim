//! The clock outputs MCO1 and MCO2, as RCC_CFGR sets them up: RM0383 rev 4
//! sections 6.2.10 and 6.3.3.
//!
//! MCO1 carries the HSI, the LSE, the HSE or the PLL, and MCO2 SYSCLK, the HSE
//! or the PLL, each over 1 to 5: see [`crate::mco`]. Neither has a value for no
//! clock, so both carry one from reset on, the HSI and SYSCLK, for a port to
//! select. The manual does not say what an output of a clock that is off does,
//! and it is at a level nobody knows then.
// TODO: measure on hardware that level, and how an output changes from one
// clock to another: "Clock source selection may generate glitches" (section
// 6.3.3).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;

use super::{Rcc, refused};
use crate::Context;
use crate::mco::{Output, Source, Traits};

/// The signals of the outputs, as DS10314 rev 8 table 9 names them.
const SIGNALS: [&str; 2] = ["RCC_MCO_1", "RCC_MCO_2"];

/// The outputs, before RCC has been polled. RCC's other waits are 0 to 2.
pub(super) fn outputs(cx: &mut Context) -> Vec<Output> {
    let signals = SIGNALS.iter().zip(3..);
    signals.map(|(signal, wait)| Output::new(signal, wait, Traits::UNMEASURED, cx)).collect()
}

/// Refuse a clock that RCC_CFGR `cfgr` selects and that has no model.
pub(super) fn check(cfgr: u32) -> Result<(), PeripheralFault> {
    if cfgr >> 30 == 0b01 {
        return refused("the PLL of the I2S clock on MCO2 (RCC_CFGR MCO2)");
    }
    Ok(())
}

/// What a prescaler of RCC_CFGR, MCO1PRE or MCO2PRE, divides by.
fn divider(pre: u32) -> u64 {
    match pre & 0b111 {
        0..=0b011 => 1,
        pre => u64::from(pre - 0b010),
    }
}

impl Rcc {
    /// Have the outputs carry what RCC_CFGR asks for, as RCC is polled.
    pub(super) fn follow_outputs(&mut self, cx: &mut BusCx) {
        for (index, source) in [self.mco1(), self.mco2()].into_iter().enumerate() {
            if let Some(output) = self.outputs.get_mut(index) {
                output.follow(source, self.waker.as_ref(), cx);
            }
        }
    }

    /// The clock on MCO1, if it runs.
    fn mco1(&self) -> Option<Source> {
        let cfgr = self.tree.cfgr;
        let source = match cfgr >> 21 & 0b11 {
            0b00 => Some(Source::from_ready((self.hsi.rate, 1), self.hsi_ready_at?)),
            0b01 => {
                let lse = self.lse.as_ref()?;
                Some(Source::from_ready((lse.hz().into(), 1), lse.ready_at()?))
            }
            0b10 => self.hse_output(),
            _ => self.pll_out(),
        };
        Some(source?.divided_by(divider(cfgr >> 24)))
    }

    /// The clock on MCO2, if it runs.
    fn mco2(&self) -> Option<Source> {
        let cfgr = self.tree.cfgr;
        let source = match cfgr >> 30 {
            0b00 => Some(self.sysclk_output()),
            0b10 => self.hse_output(),
            _ => self.pll_out(),
        };
        Some(source?.divided_by(divider(cfgr >> 27)))
    }

    fn hse_output(&self) -> Option<Source> {
        let hse = self.hse.as_ref()?;
        Some(Source::from_ready((hse.hz().into(), 1), hse.ready_at()?))
    }

    fn pll_out(&self) -> Option<Source> {
        Some(Source::from_ready(self.pll_output(self.tree), self.pll_ready_at()?))
    }

    /// SYSCLK, with the edges of the chip's clock, or of the clock on OSC_IN if
    /// it is the bypassed HSE.
    fn sysclk_output(&self) -> Source {
        let rate = self.sysclk(self.tree);
        match self.hse_edges(self.tree) {
            Some(edge) => Source::from_ready(rate, edge),
            None => Source::sysclk(rate, self.sysclk_changes),
        }
    }
}
