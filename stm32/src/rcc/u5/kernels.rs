//! The kernel clocks that RCC_CCIPR1 and RCC_CCIPR3 of the STM32U5 select for
//! the U(S)ARTs, LPUART1, the SPIs and the I2Cs: RM0456 rev 7 sections 11.8.46
//! and 11.8.48.
//!
//! Each runs from the PCLK of its APB, SYSCLK, the HSI16, and the LSE or MSIK.
//! A peripheral may be clocked in RCC only while the clock it is on is ready,
//! and while it is, that clock may not be switched off or change its frequency,
//! but for PCLK and SYSCLK, which the peripheral follows. Nor may its selection
//! change while its clock is enabled, or while the peripheral runs. The LSE
//! reaches peripherals with LSESYSEN set, once LSESYSRDY is (section 11.4.7).
// TODO: measure on hardware what a change of the selection does while the
// peripheral's clock is enabled, but the peripheral is off.

use microsim_core::PeripheralFault;
use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use super::{RESERVED, refused};
use crate::gate::{self, Gate};
use crate::oscillator::Oscillator;
use crate::{Context, Shared};

/// The values of RCC_CCIPR1 to RCC_CCIPR3.
pub type Ccipr = [u32; 3];

/// A clock that peripherals run from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Pclk,
    Sysclk,
    Hsi16,
    Lse,
    Msik,
}

/// The clocks of a peripheral, by the values of its field.
const WITH_LSE: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Lse];
const WITH_MSIK: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Msik];
const LPUART: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Lse, Source::Msik];

/// A peripheral whose kernel clock RCC selects.
#[derive(Debug)]
struct Selection {
    peripheral: &'static str,
    /// The index of the register in [`Ccipr`], and the field in it.
    register: usize,
    field: u32,
    clocks: &'static [Source],
}

const fn selection(
    peripheral: &'static str,
    register: usize,
    field: u32,
    clocks: &'static [Source],
) -> Selection {
    Selection { peripheral, register, field, clocks }
}

const SELECTIONS: &[Selection] = &[
    selection("USART1", 0, 0b11, WITH_LSE),
    selection("USART3", 0, 0b11 << 4, WITH_LSE),
    selection("UART4", 0, 0b11 << 6, WITH_LSE),
    selection("UART5", 0, 0b11 << 8, WITH_LSE),
    selection("I2C1", 0, 0b11 << 10, WITH_MSIK),
    selection("I2C2", 0, 0b11 << 12, WITH_MSIK),
    selection("I2C4", 0, 0b11 << 14, WITH_MSIK),
    selection("SPI2", 0, 0b11 << 16, WITH_MSIK),
    selection("SPI1", 0, 0b11 << 20, WITH_MSIK),
    selection("LPUART1", 2, 0b111, LPUART),
    selection("SPI3", 2, 0b11 << 3, WITH_MSIK),
    selection("I2C3", 2, 0b11 << 6, WITH_MSIK),
];

impl Selection {
    /// The clock that `ccipr` selects, or `None` for a reserved value.
    fn source(&self, ccipr: &Ccipr) -> Option<Source> {
        let value = (ccipr[self.register] & self.field) >> self.field.trailing_zeros();
        self.clocks.get(value as usize).copied()
    }
}

/// The clocks that are ready, but for PCLK and SYSCLK, which always are.
pub struct Ready<'a> {
    pub hsi16: Option<&'a Oscillator>,
    pub lse: Option<&'a Oscillator>,
    pub msik: Option<&'a Oscillator>,
}

impl Ready<'_> {
    /// `source` as the clock of a peripheral's domain, with its edges counted
    /// from its ready flag's rise. `None` if it is not ready.
    fn kernel(&self, source: Source) -> Option<gate::Kernel> {
        let clock = match source {
            Source::Pclk => return Some(gate::Kernel::Pclk),
            Source::Sysclk => return Some(gate::Kernel::Sysclk),
            Source::Hsi16 => self.hsi16?,
            Source::Lse => self.lse?,
            Source::Msik => self.msik?,
        };
        let (hz, phase) = (clock.hz(), clock.ready_at()?);
        Some(gate::Kernel::Own(OscillatorSource::Phased { hz, phase, lead: None }))
    }
}

/// `clock`, if it runs and is ready at `now`.
pub fn ready(clock: Option<&Oscillator>, now: Time) -> Option<&Oscillator> {
    clock.filter(|clock| clock.ready_at().is_some_and(|at| now >= at))
}

/// The peripherals whose kernel clocks RCC selects, by their gates.
pub struct Kernels(Vec<(Gate, &'static Selection)>);

impl Kernels {
    /// Those of the chip, whose gates then have an oscillator each.
    pub fn new(cx: &mut Context) -> Kernels {
        let gates = SELECTIONS.iter().map(|selection| (cx.gate(selection.peripheral), selection));
        let gates: Vec<_> = gates.filter(|&(gate, _)| gate != Gate::ALWAYS_ON).collect();
        cx.shared.selected.extend(gates.iter().map(|&(gate, _)| gate));
        Kernels(gates)
    }

    /// Whether a peripheral that `ccipr` puts on `source` is clocked in RCC.
    pub fn is_used(&self, source: Source, ccipr: &Ccipr, cx: &BusCx) -> bool {
        let gates = &cx.shared::<Shared>().gates;
        self.0
            .iter()
            .any(|(gate, selection)| gates.is_on(*gate) && selection.source(ccipr) == Some(source))
    }

    /// Check a change of the registers from `old` to `new`.
    pub fn check(&self, old: &Ccipr, new: &Ccipr, cx: &BusCx) -> Result<(), PeripheralFault> {
        let gates = &cx.shared::<Shared>().gates;
        for (gate, selection) in &self.0 {
            if selection.source(new).is_none() {
                return refused(RESERVED);
            }
            if gates.is_on(*gate) && selection.source(new) != selection.source(old) {
                return refused(
                    "a change of a kernel clock in RCC_CCIPR while the peripheral's clock is \
                     enabled in RCC",
                );
            }
        }
        Ok(())
    }

    /// Give the peripherals among `gates` that these open the clocks that
    /// `ccipr` selects. Refuses one that is not `ready`, and changes nothing.
    pub fn open(
        &self,
        gates: &[(Gate, bool)],
        ccipr: &Ccipr,
        ready: &Ready,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        let opens = |gate| gates.contains(&(gate, true)) && !shared.gates.is_on(gate);
        let mut opened = Vec::new();
        for (gate, selection) in self.0.iter().filter(|(gate, _)| opens(*gate)) {
            let source = selection.source(ccipr).expect("RCC refuses a reserved selection");
            let Some(kernel) = ready.kernel(source) else {
                return refused(
                    "the clock of a peripheral whose kernel clock (RCC_CCIPR) is off or not ready",
                );
            };
            opened.push((*gate, kernel));
        }
        for (gate, kernel) in opened {
            shared.gates.kernel_set(gate, kernel);
        }
        Ok(())
    }

    /// Have the oscillators stop, as the gates close in a reset.
    pub fn reset(cx: &mut BusCx) {
        for (domain, _) in cx.shared::<Shared>().gates.oscillators() {
            cx.oscillator_stop(domain);
        }
    }
}

#[cfg(test)]
pub mod tests;
