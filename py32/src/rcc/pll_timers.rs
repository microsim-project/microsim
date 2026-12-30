//! The clocks of the PY32F032's TIM1 and TIM17, which TIM1SEL and TIM17SEL in
//! RCC_CCIPR select: PY32F032 Reference Manual (Chinese) V0.3 section 8.7.17.
//!
//! They run on the clock of the other timers, or on the PLL before PLLDIV, at
//! up to 144 MHz. The timers count that in a clock domain of their own (see
//! [`microsim_stm32::gate`]). With the PLL, PLLDIV has to be 1: "otherwise
//! reading and writing" the timer's registers "goes wrong", which is a fault.
//! So is another system clock than the PLL, as the manual does not say how the
//! two clocks then meet.
//!
//! The manual has other clocks change only with the peripheral's clock enable
//! clear, and says nothing here. The model takes the same of these.
// TODO: check on hardware whether the timers run on the PLL while SYSCLK does
// not, and whether TIM1SEL and TIM17SEL may change with the timers' clocks on.

use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::BusCx;
use microsim_stm32::Shared;
use microsim_stm32::gate::{Gate, Kernel};

use super::{PLL, PLLDIV, Rcc, Tree, refused};

/// TIM1SEL and TIM17SEL, by timer.
const SELECTS: [u32; 2] = [1 << 22, 1 << 23];
pub(super) const TIMERS: [&str; 2] = ["TIM1", "TIM17"];
pub(super) const TIMSELS: u32 = SELECTS[0] | SELECTS[1];

impl Rcc {
    /// The gates of the timers that `ccipr` has on the PLL.
    fn pll_timers(&self, ccipr: u32) -> impl Iterator<Item = Gate> {
        let gates = std::iter::zip(self.timers.into_iter().flatten(), SELECTS);
        gates.filter(move |(_, select)| ccipr & select != 0).map(|(gate, _)| gate)
    }

    /// Refuse a change of TIM1SEL or TIM17SEL to that of `ccipr` while its
    /// timer is clocked.
    pub(super) fn timsel_check(&self, ccipr: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let gates = &cx.shared::<Shared>().gates;
        if self.pll_timers(ccipr ^ self.ccipr).any(|gate| gates.is_on(gate)) {
            return refused(
                "a change of RCC_CCIPR's TIM1SEL or TIM17SEL while the timer's clock is enabled",
            );
        }
        Ok(())
    }

    /// Give the timers among `gates`, to be opened, the clocks that RCC_CCIPR
    /// selects.
    pub(super) fn timers_open(
        &self,
        gates: &[(Gate, bool)],
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        for gate in self.timers.into_iter().flatten() {
            if cx.shared::<Shared>().gates.is_on(gate) || !gates.contains(&(gate, true)) {
                continue;
            }
            let kernel = if self.pll_timers(self.ccipr).any(|on_pll| on_pll == gate) {
                Rcc::pll_timers_check(self.tree)?;
                let (rate, _) = self.sysclk(self.tree)?;
                // SYSCLK is every second edge of the PLL.
                let phase = cx.time();
                Kernel::Own(OscillatorSource::Phased { hz: rate.hz, phase, lead: None })
            } else {
                Kernel::Pclk
            };
            cx.shared_mut::<Shared>().gates.kernel_set(gate, kernel);
        }
        Ok(())
    }

    /// Refuse a system clock of `tree` with which a timer on the PLL does not
    /// work, while one runs.
    pub(super) fn timers_check(&self, tree: Tree, cx: &BusCx) -> Result<(), PeripheralFault> {
        let gates = &cx.shared::<Shared>().gates;
        if self.pll_timers(self.ccipr).any(|gate| gates.is_on(gate)) {
            Rcc::pll_timers_check(tree)?;
        }
        Ok(())
    }

    fn pll_timers_check(tree: Tree) -> Result<(), PeripheralFault> {
        if tree.cr & PLLDIV == 0 {
            return refused(
                "TIM1 or TIM17 on the PLL without RCC_CR's PLLDIV (RCC_CCIPR TIM1SEL, TIM17SEL)",
            );
        }
        if tree.sws != PLL {
            return refused(
                "TIM1 or TIM17 on the PLL while that does not clock SYSCLK (RCC_CCIPR TIM1SEL, \
                 TIM17SEL)",
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
