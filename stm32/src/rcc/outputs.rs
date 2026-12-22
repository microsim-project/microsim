//! The clock outputs MCO and MCO2, as RCC_CFGR sets them up: RM0490 rev 6
//! sections 6.2.13 and 6.4.3, and RM0444 rev 6 sections 5.2.15 and 5.4.3.
//!
//! MCOSEL selects a clock and MCOPRE divides it, and MCO2SEL and MCO2PRE do
//! the same for MCO2: see [`crate::mco`]. SYSCLK has the edges of the chip's
//! clock, or of the clock on OSC_IN if it is the bypassed HSE. The other clocks
//! have edges from when they are ready, which the chip's need not be in step
//! with even while they are SYSCLK.
//!
//! An output of a clock that is off is a fault, also as the clock is switched
//! off, and so is PLLRCLK with PLLREN clear.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use super::{Rcc, SW_HSE, SW_LSE, SW_LSI, SW_PLLRCLK, Series, pll};
use crate::Shared;
use crate::mco::Source;

/// Where RCC_CFGR has the selection of output `index`, MCO or MCO2. The
/// prescaler is in the four bits above.
const SELECT: [u32; 2] = [24, 16];

impl Rcc {
    /// Whether RCC_CFGR has any output carry a clock.
    pub(super) fn outputs_on(&self) -> bool {
        SELECT.iter().any(|shift| self.cfgr >> shift & 0xF != 0)
    }

    /// Refuse the outputs that RCC_CFGR `cfgr` asks for if their clocks are
    /// reserved or off.
    pub(super) fn check_outputs(&self, cfgr: u32, shared: &Shared) -> Result<(), PeripheralFault> {
        (0..SELECT.len()).try_for_each(|index| self.output(index, cfgr, shared).map(|_| ()))
    }

    /// Have the outputs carry what RCC_CFGR asks for, as RCC is polled.
    pub(super) fn follow_outputs(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        for index in 0..self.outputs.len() {
            let source = self.output(index, self.cfgr, cx.shared::<Shared>())?;
            self.outputs[index].follow(source, self.waker.as_ref(), cx);
        }
        Ok(())
    }

    /// The clock that output `index` carries with RCC_CFGR `cfgr`, if one.
    fn output(
        &self,
        index: usize,
        cfgr: u32,
        shared: &Shared,
    ) -> Result<Option<Source>, PeripheralFault> {
        let field = cfgr >> SELECT[index];
        let of = |source| {
            let hz = self.sysclk(self.cr, source);
            Source::oscillator(hz, self.ready_at(source, shared))
        };
        let source = match (self.layout.series, field & 0xF) {
            // RM0444: "Other: no clock".
            (_, 0b0000) | (Series::G0, 0b1100..=0b1111) => return Ok(None),
            (_, 0b0001) => self.sysclk_output(),
            // HSI48 on the C0, HSI16 on the G0, before HSIDIV.
            (_, 0b0011) => Source::oscillator((self.layout.hsi, 1), self.hsi_ready_at)?,
            (_, 0b0100) => of(SW_HSE)?,
            (Series::G0, 0b0101) => {
                let on = self.pllcfgr & pll::PLLREN != 0;
                let ready = self.pll_ready_at().filter(|_| on);
                Source::oscillator(self.sysclk(self.cr, SW_PLLRCLK), ready)?
            }
            (_, 0b0110) => of(SW_LSI)?,
            (_, 0b0111) => of(SW_LSE)?,
            _ => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved clock of a clock output (RCC_CFGR MCOSEL or MCO2SEL)",
                });
            }
        };
        Ok(Some(source.divided_by(1 << (field >> 4 & 0b111))))
    }

    /// SYSCLK, as an output carries it.
    fn sysclk_output(&self) -> Source {
        let hz = self.sysclk(self.cr, self.sws);
        match self.hse_edges(self.sws) {
            Some(edge) => Source::oscillator(hz, Some(edge)).expect("it is on"),
            None => Source::sysclk(hz, self.sysclk_changes),
        }
    }

    /// An edge of the system clock `source` if it is the bypassed HSE, whose
    /// edges SYSCLK and HCLK then have.
    pub(super) fn hse_edges(&self, source: u32) -> Option<Time> {
        self.hse.as_ref().filter(|_| self.bypass.is_some() && source == SW_HSE)?.ready_at()
    }
}
