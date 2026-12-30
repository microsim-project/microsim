//! The clock output MCO, as RCC_CFGR sets it up: sections 8.4 and 8.6.3.
//!
//! MCOSEL selects a clock and MCOPRE divides it: see [`microsim_stm32::mco`],
//! which has what the output does as its clock changes. Section 8.4 has it that
//! "the MCO may generate glitches" then. SYSCLK has the edges of the chip's
//! clock, or of the clock on OSC_IN if it is the bypassed HSE. The other clocks
//! have edges from when they are ready.
//!
//! RTCCLK and the HSE over 32 are on nets of their own while they run, for
//! TIM14 to capture. RTCCLK runs with RTCEN set. The PY32F032 has the LSI on
//! one too, for TIM16 and TIM17.
//!
//! MCO of a clock that is off is a fault, also as the clock is switched off.
//! MCO of the HSI_10M is a fault too. It clocks the filter of NRST and the
//! flash's sleep time, and the documents give it a nominal 10 MHz only, without
//! a tolerance, a start-up time or a ready flag. NRST_FLTDIS switches it off,
//! and they do not say whether MCO keeps it on.
// TODO: measure the HSI_10M on hardware.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::{Rate, Time};
use microsim_stm32::mco::{self, Output, Source};
use microsim_stm32::{Context, Shared};

use super::{
    HSE, HSERDYF, HSIRDYF, LSE, LSERDYF, LSIRDYF, MCOPRE, MCOSEL, PLL, PLLRDYF, Rcc, RtcClock,
    Traits, Tree, hpre, ppre, refused,
};

/// The nets of the clocks that only the timers capture: RTCCLK, HSE/32 and, on
/// the PY32F032, the LSI. It has no CTC, which has RCC's waits from 6 on.
pub(super) fn timer_clocks(traits: &Traits, cx: &mut Context) -> Vec<Output> {
    let clocks = [(mco::RTCCLK, 4), (mco::HSE_32, 5), (mco::LSI, 6)];
    let clocks = clocks.into_iter().take(if traits.f032 { 3 } else { 2 });
    clocks.map(|(signal, wait)| Output::new(signal, wait, mco::Traits::UNMEASURED, cx)).collect()
}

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
            0b001 => self.sysclk_output()?,
            0b010 => return refused("the clock output MCO of the HSI_10M (RCC_CFGR MCOSEL)"),
            // The HSI before HSIDIV, as figure 8-1 has it.
            0b011 => of(self.hsi(self.tree.icscr)?, HSIRDYF)?,
            0b100 => of(self.hse_hz().into(), HSERDYF)?,
            0b101 => {
                let (rate, _) = self.sysclk(Tree { sws: PLL, ..self.tree })?;
                of(rate, PLLRDYF)?
            }
            0b110 => of(self.lsi_hz.into(), LSIRDYF)?,
            0b111 => of(self.lse_hz().into(), LSERDYF)?,
            // PY32F040 Reference Manual (Chinese) V0.4 section 8.5.3. V0.2 has
            // the bit and lists no clock above 0111.
            0b1000 => self.sysclk_output()?.divided_by(hpre(cfgr)),
            0b1001 => self.sysclk_output()?.divided_by(hpre(cfgr) * ppre(cfgr)),
            // The same section: for a peripheral that has woken in Stop mode.
            0b1010 | 0b1011 if self.traits.f032 => {
                return refused(
                    "the clock output MCO of the ungated HCLK or PCLK (RCC_CFGR MCOSEL)",
                );
            }
            // 0000 is no clock too.
            _ => return Ok(None),
        };
        let mcopre = (cfgr & MCOPRE) >> MCOPRE.trailing_zeros();
        // PY32F032 Reference Manual (Chinese) V0.3 section 8.7.3: 1000 is 2.
        let shift = if self.traits.f032 { mcopre.saturating_sub(7) } else { mcopre };
        Ok(Some(source.divided_by(1 << shift)))
    }

    /// Have MCO carry what RCC_CFGR asks for, as RCC is polled.
    pub(super) fn output_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let source = self.output(self.tree.cfgr, cx.shared::<Shared>())?;
        self.mco.follow(source, self.waker.as_ref(), cx);
        Ok(())
    }

    /// Have the nets of RTCCLK and HSE/32, which TIM14 can capture (section
    /// 19.4.11), carry them while they run, as RCC is polled.
    pub(super) fn timer_clocks_follow(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        let of = |hz: u64, flag, divider| {
            let ready = self.ready_at(flag, shared)?;
            Some(Source::from_ready((hz.into(), divider), ready))
        };
        let domain = self.rtc_domain();
        let rtc = domain.source.filter(|_| domain.enabled).and_then(|clock| match clock {
            RtcClock::Lsi => of(self.lsi_hz, LSIRDYF, 1),
            RtcClock::Lse => of(self.lse_hz(), LSERDYF, 1),
            // Section 8.6.18.
            RtcClock::Hse => of(self.hse_hz(), HSERDYF, 128),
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
            HSE => self.hse.as_ref().filter(|_| self.bypass.is_some())?.ready_at(),
            LSE => self.lse.as_ref().filter(|_| self.lse_bypass.is_some())?.ready_at(),
            _ => None,
        }
    }
}
