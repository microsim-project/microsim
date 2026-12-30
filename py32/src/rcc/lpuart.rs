//! The clock of the PY32F032's LPUART1, which LPUART1SEL in RCC_CCIPR selects:
//! PY32F032 Reference Manual (Chinese) V0.3 section 8.7.17.
//!
//! The LPUART counts it in a clock domain of its own (see
//! [`microsim_stm32::gate`]), which runs while LPUART1EN is set. The manual has
//! the selection change only while that is clear, and the model refuses the
//! rest. LPUART1EN may be set once the selected clock is ready, and until it is
//! cleared that clock stays on.

use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::BusCx;
use microsim_stm32::Shared;
use microsim_stm32::gate::{Gate, Kernel};

use super::{Rcc, refused};

/// LPUART1SEL, and its values. At 0 the clock is PCLK.
pub(super) const LPUART1SEL: u32 = 0b11 << 11;
const SYSCLK: u32 = 0b01 << 11;
pub(super) const LSI: u32 = 0b10 << 11;
pub(super) const LSE: u32 = 0b11 << 11;

impl Rcc {
    /// Whether LPUART1 is clocked, with LPUART1SEL at `clock`.
    pub(super) fn clocks_lpuart(&self, clock: u32, cx: &BusCx) -> bool {
        self.ccipr & LPUART1SEL == clock
            && self.lpuart.is_some_and(|gate| cx.shared::<Shared>().gates.is_on(gate))
    }

    /// Refuse a change of LPUART1SEL to that of `ccipr` while the LPUART is
    /// clocked.
    pub(super) fn lpuart_check(&self, ccipr: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let old = self.ccipr & LPUART1SEL;
        if ccipr & LPUART1SEL != old && self.clocks_lpuart(old, cx) {
            return refused("a change of RCC_CCIPR's LPUART1SEL while LPUART1EN is set");
        }
        Ok(())
    }

    /// Give the LPUART the selected clock if `gates` has its gate, to be
    /// opened.
    pub(super) fn lpuart_open(
        &self,
        gates: &[(Gate, bool)],
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(gate) = self.lpuart.filter(|&gate| gates.contains(&(gate, true))) else {
            return Ok(());
        };
        let now = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared_mut::<Shared>();
        if shared.gates.is_on(gate) {
            return Ok(());
        }
        let oscillator = match self.ccipr & LPUART1SEL {
            LSI => Some(&shared.lsi),
            LSE => self.lse.as_ref(),
            selected => {
                let kernel = if selected == SYSCLK { Kernel::Sysclk } else { Kernel::Pclk };
                shared.gates.kernel_set(gate, kernel);
                return Ok(());
            }
        };
        let clock = oscillator.and_then(|clock| Some((clock.hz(), clock.ready_at()?)));
        let Some((hz, phase)) = clock.filter(|&(_, ready_at)| now >= ready_at) else {
            return refused(
                "setting LPUART1EN while the clock that LPUART1SEL selects is off or not ready",
            );
        };
        let source = OscillatorSource::Phased { hz, phase, lead: None };
        shared.gates.kernel_set(gate, Kernel::Own(source));
        Ok(())
    }

    /// The gates are closed, as in a reset, and the LPUART, TIM1 and TIM17 are
    /// on PCLK again.
    pub(super) fn kernels_reset(&self, cx: &mut BusCx) {
        for (domain, _) in cx.shared::<Shared>().gates.oscillators() {
            cx.oscillator_stop(domain);
        }
        let gates = &mut cx.shared_mut::<Shared>().gates;
        for gate in self.timers.into_iter().chain([self.lpuart]).flatten() {
            if gates.kernel(gate).is_some() {
                gates.kernel_set(gate, Kernel::Pclk);
            }
        }
    }
}

#[cfg(test)]
mod tests;
