//! The clock output MCO, as RCC_CFGR sets it up, and the nets of the clocks
//! that TIM16 and TIM17 capture: PY32L090 Reference Manual (Chinese) V0.2
//! sections 6.3.4 and 6.4.3. See [`crate::rcc::outputs`].

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::{Rate, Time};
use microsim_stm32::Shared;
use microsim_stm32::gate::Kernel;
use microsim_stm32::mco::Source;
use microsim_stm32::rcc::RtcClock;

use super::super::{MCOPRE, MCOSEL};
use super::{
    HSE, HSERDYF, HSIRDYF, LSE, LSERDYF, LSIRDYF, MSIRDYF, PLLRDYF, Rcc, Tree, hpre, ppre, refused,
};

impl Rcc {
    /// The clock that MCO carries with RCC_CFGR `cfgr`, if one, or a refusal if
    /// it has no model or is off.
    pub(super) fn output(
        &self,
        cfgr: u32,
        shared: &Shared,
    ) -> Result<Option<Source>, PeripheralFault> {
        let of = |rate: Rate, flag| Source::oscillator((rate, 1), self.ready_at(flag, shared));
        let source = match (cfgr & MCOSEL) >> MCOSEL.trailing_zeros() {
            0b0001 => self.sysclk_output()?,
            0b0010 | 0b1011 => {
                return refused("the clock output MCO of the HSI10M (RCC_CFGR MCOSEL)");
            }
            // The HSI before HSIDIV and the MSI before MSIDIV, as figure 6-2
            // has them.
            0b0011 => of(self.hsi(self.tree.icscr)?, HSIRDYF)?,
            0b0100 => of(self.hse_hz().into(), HSERDYF)?,
            0b0101 => of(self.pll(self.tree.icscr)?, PLLRDYF)?,
            0b0110 => of(self.lsi_hz.into(), LSIRDYF)?,
            0b0111 => of(self.lse_hz().into(), LSERDYF)?,
            0b1000 => self.sysclk_output()?.divided_by(hpre(cfgr)),
            0b1001 => self.sysclk_output()?.divided_by(hpre(cfgr) * ppre(cfgr)),
            0b1010 => of(self.msi_rate, MSIRDYF)?,
            // 0000 is no clock too.
            _ => return Ok(None),
        };
        // 1000 is 2, and 1111 is 256.
        let shift = ((cfgr & MCOPRE) >> MCOPRE.trailing_zeros()).saturating_sub(7);
        Ok(Some(source.divided_by(1 << shift)))
    }

    /// Have MCO carry what RCC_CFGR asks for, as RCC is polled.
    pub(super) fn output_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let source = self.output(self.tree.cfgr, cx.shared::<Shared>())?;
        self.mco.follow(source, self.waker.as_ref(), cx);
        Ok(())
    }

    /// Have the nets of RTCCLK, HSE/32 and the LSI carry them while they run,
    /// as RCC is polled.
    pub(super) fn timer_clocks_follow(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        let of = |hz: u64, flag, divider| {
            let ready = self.ready_at(flag, shared)?;
            Some(Source::from_ready((hz.into(), divider), ready))
        };
        let rtc = Rcc::rtc_clock(self.bdcr).and_then(|clock| match clock {
            RtcClock::Lsi => of(self.lsi_hz, LSIRDYF, 1),
            RtcClock::Lse => of(self.lse_hz(), LSERDYF, 1),
            RtcClock::Hse => of(self.hse_hz(), HSERDYF, 32),
        });
        let sources = [rtc, of(self.hse_hz(), HSERDYF, 32), of(self.lsi_hz, LSIRDYF, 1)];
        for (output, source) in self.timer_clocks.iter_mut().zip(sources) {
            output.follow(source, self.waker.as_ref(), cx);
        }
    }

    /// SYSCLK, as MCO carries it.
    fn sysclk_output(&self) -> Result<Source, PeripheralFault> {
        let rate = self.sysclk(self.tree)?;
        match self.bypass_edges(self.tree) {
            Some(edge) => Source::oscillator(rate, Some(edge)),
            None => Ok(Source::sysclk(rate, self.sysclk_changes)),
        }
    }

    /// An edge of the system clock of `tree` if it is a bypassed oscillator,
    /// whose edges SYSCLK and HCLK then have.
    pub(super) fn bypass_edges(&self, tree: Tree) -> Option<Time> {
        match tree.sws {
            HSE => self.hse.as_ref().filter(|_| self.hse_bypass.is_some())?.ready_at(),
            LSE => self.lse.as_ref().filter(|_| self.lse_bypass.is_some())?.ready_at(),
            _ => None,
        }
    }

    /// The gates are closed, as in a reset, and the LPUARTs are on PCLK again.
    pub(super) fn kernels_reset(&self, cx: &mut BusCx) {
        for (domain, _) in cx.shared::<Shared>().gates.oscillators() {
            cx.oscillator_stop(domain);
        }
        let gates = &mut cx.shared_mut::<Shared>().gates;
        for lpuart in &self.lpuarts {
            if gates.kernel(lpuart.gate).is_some() {
                gates.kernel_set(lpuart.gate, Kernel::Pclk);
            }
        }
    }
}
