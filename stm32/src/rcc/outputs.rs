//! The clock outputs MCO and MCO2, as RCC_CFGR sets them up: RM0490 rev 6
//! sections 6.2.13 and 6.4.3, and RM0444 rev 6 sections 5.2.15 and 5.4.3.
//!
//! MCOSEL selects a clock and MCOPRE divides it, and MCO2SEL and MCO2PRE do
//! the same for MCO2: see [`crate::mco`]. SYSCLK has the edges of the chip's
//! clock, or of the clock on OSC_IN if it is the bypassed HSE. The other clocks
//! have edges from when they are ready, which the chip's need not be in step
//! with even while they are SYSCLK.
//!
//! The clocks that only the timers read are on nets of their own while they run
//! (RM0490 rev 6 section 6.2.14, RM0444 rev 6 section 5.2.16). RTCCLK runs with
//! RTCEN set.
//!
//! On the C0, an output of a clock that is off is a fault, also as the clock is
//! switched off. On the G0 it is low, as it is with PLLRCLK while PLLREN is
//! clear: a revision B STM32G071 on a NUCLEO-G071RB has MCO low with HSI16,
//! the HSE, the PLL, the LSI and the LSE off, and with PLLREN clear, and does
//! not start the LSI or the HSE that MCOSEL selects.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;

use super::{Rcc, RtcClock, SW_HSE, SW_LSE, SW_LSI, SW_PLLRCLK, Series, pll};
use crate::Shared;
use crate::mco::{HSE_32, LSE, LSI, RTCCLK, Source};

/// The signals of the clocks that RCC gives the timers to capture.
pub(super) const TIMER_CLOCKS: [&str; 4] = [RTCCLK, HSE_32, LSI, LSE];

/// Where RCC_CFGR has the selection of output `index`, MCO or MCO2. The
/// prescaler is in the four bits above.
const SELECT: [u32; 2] = [24, 16];

impl Rcc {
    /// Whether RCC_CFGR has an output carry a clock that Stop mode stops, or
    /// any clock, on a family whose outputs in Stop mode are not known.
    ///
    /// A revision B STM32G071 on a NUCLEO-G071RB has MCO on the LSI go on in
    /// Stop 0 and Stop 1, and MCO of SYSCLK not: the LSI and the LSE go on.
    pub(super) fn outputs_stop(&self) -> bool {
        SELECT.iter().any(|shift| {
            let select = self.cfgr >> shift & 0xF;
            let kept = self.layout.series == Series::G0
                && matches!(select, 0b0110 | 0b0111 | 0b1100..=0b1111);
            select != 0 && !kept
        })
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

    /// Have the nets of [`TIMER_CLOCKS`] carry the clocks that run, as RCC is
    /// polled. The independent watchdog also has it polled as it starts the
    /// LSI.
    pub(super) fn follow_timer_clocks(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        let of = |source| {
            let ready = self.ready_at(source, shared)?;
            Some(Source::from_ready(self.sysclk(self.cr, source), ready))
        };
        let [hse, lsi, lse] = [SW_HSE, SW_LSI, SW_LSE].map(of);
        let domain = self.rtc_domain();
        let rtc = match domain.source.filter(|_| domain.enabled) {
            Some(RtcClock::Lsi) => lsi,
            Some(RtcClock::Lse) => lse,
            _ => None,
        };
        let sources = [rtc, hse.map(|hse| hse.divided_by(32)), lsi, lse];
        for (output, source) in self.timer_clocks.iter_mut().zip(sources) {
            output.follow(source, self.waker.as_ref(), cx);
        }
    }

    /// The clock that output `index` carries with RCC_CFGR `cfgr`, if one.
    fn output(
        &self,
        index: usize,
        cfgr: u32,
        shared: &Shared,
    ) -> Result<Option<Source>, PeripheralFault> {
        let field = cfgr >> SELECT[index];
        let divider = 1 << (field >> 4 & 0b111);
        let of = |source| (self.sysclk(self.cr, source), self.ready_at(source, shared));
        let (rate, ready) = match (self.layout.series, field & 0xF) {
            // RM0444: "Other: no clock".
            (_, 0b0000) | (Series::G0, 0b1100..=0b1111) => return Ok(None),
            (_, 0b0001) => return Ok(Some(self.sysclk_output().divided_by(divider))),
            // HSI48 on the C0, HSI16 on the G0, before HSIDIV.
            (_, 0b0011) => ((self.hsi.rate, 1), self.hsi_ready_at),
            (_, 0b0100) => of(SW_HSE),
            (Series::G0, 0b0101) => {
                let on = self.pllcfgr & pll::PLLREN != 0;
                (self.sysclk(self.cr, SW_PLLRCLK), self.pll_ready_at().filter(|_| on))
            }
            (_, 0b0110) => of(SW_LSI),
            (_, 0b0111) => of(SW_LSE),
            _ => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved clock of a clock output (RCC_CFGR MCOSEL or MCO2SEL)",
                });
            }
        };
        if ready.is_none() && self.layout.output_traits.idle != Drive::Unknown {
            return Ok(None);
        }
        Ok(Some(Source::oscillator(rate, ready)?.divided_by(divider)))
    }

    /// SYSCLK, as an output carries it.
    fn sysclk_output(&self) -> Source {
        let rate = self.sysclk(self.cr, self.sws);
        match self.hse_edges(self.sws) {
            Some(edge) => Source::oscillator(rate, Some(edge)).expect("it is on"),
            None => Source::sysclk(rate, self.sysclk_changes),
        }
    }

    /// An edge of the system clock `source` if it is the bypassed HSE, whose
    /// edges SYSCLK and HCLK then have.
    pub(super) fn hse_edges(&self, source: u32) -> Option<Time> {
        self.hse.as_ref().filter(|_| self.bypass.is_some() && source == SW_HSE)?.ready_at()
    }
}
