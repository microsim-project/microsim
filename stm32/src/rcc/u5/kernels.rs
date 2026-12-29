//! The kernel clocks that RCC_CCIPR1 and RCC_CCIPR3 of the STM32U5 select for
//! the U(S)ARTs, LPUART1, the SPIs, the I2Cs and the LPTIMs: RM0456 rev 7
//! sections 11.8.46 and 11.8.48.
//!
//! Each but the LPTIMs runs from the PCLK of its APB, SYSCLK, the HSI16, and
//! the LSE or MSIK.
//! A peripheral may be clocked in RCC only while the clock it is on is ready,
//! and while it is, that clock may not be switched off or change its frequency,
//! but for PCLK and SYSCLK, which the peripheral follows. Nor may its selection
//! change while its clock is enabled, or while the peripheral runs. In Stop
//! mode the HSI16 and MSIK go off, and a peripheral that was idle on one waits
//! after it until that clock is ready again, which may need the firmware to
//! switch it on. A write to the peripheral before that is refused. The LSE
//! reaches peripherals with LSESYSEN set, once LSESYSRDY is (section 11.4.7).
//!
//! An LPTIM runs from MSIK, or LPTIM2 from PCLK1, the LSI, the HSI16 or the
//! LSE. It counts the edges of its clock itself, as [`Counted`] has them, and
//! what holds for the others while they are clocked holds for it while it is
//! enabled.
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
    Lsi,
    Msik,
}

/// The clocks of a peripheral, by the values of its field.
const WITH_LSE: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Lse];
const WITH_MSIK: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Msik];
const LPTIM: &[Source] = &[Source::Msik, Source::Lsi, Source::Hsi16, Source::Lse];
const LPTIM_ON_PCLK: &[Source] = &[Source::Pclk, Source::Lsi, Source::Hsi16, Source::Lse];
const LPUART: &[Source] = &[Source::Pclk, Source::Sysclk, Source::Hsi16, Source::Lse, Source::Msik];

/// A peripheral whose kernel clock RCC selects.
#[derive(Debug)]
pub struct Selection {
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

const LPTIMS: &[Selection] = &[
    selection("LPTIM2", 0, 0b11 << 18, LPTIM_ON_PCLK),
    selection("LPTIM1", 2, 0b11 << 10, LPTIM),
    selection("LPTIM3", 2, 0b11 << 8, LPTIM),
    selection("LPTIM4", 2, 0b11 << 8, LPTIM),
];

/// The selection of the LPTIM `name`.
pub fn lptim(name: &str) -> &'static Selection {
    LPTIMS.iter().find(|selection| selection.peripheral == name).expect("RCC knows the LPTIMs")
}

/// The clocks whose edges the LPTIMs count, as RCC publishes them, and the
/// LPTIMs that do. The LSI is in [`Shared::lsi`].
#[derive(Clone, Debug, Default)]
pub struct Counted {
    pub ccipr: Ccipr,
    pub hsi16: Option<Oscillator>,
    pub msik: Option<Oscillator>,
    /// The LSE, and when LSESYSRDY is set.
    pub lse: Option<(Oscillator, Time)>,
    users: Vec<(Gate, Source)>,
}

impl Counted {
    /// The LPTIM behind `gate` counts the edges of `source` from now on.
    pub fn user_add(&mut self, gate: Gate, source: Source) {
        self.users.push((gate, source));
    }

    /// Whether an LPTIM counts the edges of `source`.
    pub fn has_user(&self, source: Source) -> bool {
        self.users.iter().any(|user| user.1 == source)
    }

    /// It no longer does.
    pub fn user_remove(&mut self, gate: Gate) {
        self.users.retain(|user| user.0 != gate);
    }
}

/// The oscillator `source`, if it is ready at `now` for an LPTIM to count.
pub fn counted(source: Source, now: Time, shared: &Shared) -> Option<&Oscillator> {
    let clocks = &shared.counted;
    match source {
        Source::Hsi16 => ready(clocks.hsi16.as_ref(), now),
        Source::Msik => ready(clocks.msik.as_ref(), now),
        Source::Lsi => ready(Some(&shared.lsi), now),
        Source::Lse => clocks.lse.as_ref().filter(|(_, at)| now >= *at).map(|(lse, _)| lse),
        Source::Pclk | Source::Sysclk => None,
    }
}

impl Selection {
    /// The clock that `ccipr` selects, or `None` for a reserved value.
    pub fn source(&self, ccipr: &Ccipr) -> Option<Source> {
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
            Source::Lsi => unreachable!("only LPTIMs run from the LSI"),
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
pub struct Kernels {
    /// Those with an oscillator each.
    clocked: Vec<(Gate, &'static Selection)>,
    lptims: Vec<(Gate, &'static Selection)>,
}

impl Kernels {
    /// Those of the chip. The gates of all but the LPTIMs then have an
    /// oscillator each.
    pub fn new(cx: &mut Context) -> Kernels {
        let gates_of = |selections: &'static [Selection]| -> Vec<_> {
            let gates =
                selections.iter().map(|selection| (cx.gate(selection.peripheral), selection));
            gates.filter(|&(gate, _)| gate != Gate::ALWAYS_ON).collect()
        };
        let (clocked, lptims) = (gates_of(SELECTIONS), gates_of(LPTIMS));
        cx.shared.selected.extend(clocked.iter().map(|&(gate, _)| gate));
        Kernels { clocked, lptims }
    }

    /// Whether a peripheral that `ccipr` puts on `source` is clocked in RCC, or
    /// an LPTIM counts its edges.
    pub fn is_used(&self, source: Source, ccipr: &Ccipr, cx: &BusCx) -> bool {
        let Shared { gates, counted, .. } = cx.shared::<Shared>();
        let is_on = |(gate, selection): &(Gate, &Selection)| {
            gates.is_on(*gate) && selection.source(ccipr) == Some(source)
        };
        self.clocked.iter().any(is_on) || counted.has_user(source)
    }

    /// Check a change of the registers from `old` to `new`.
    pub fn check(&self, old: &Ccipr, new: &Ccipr, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Shared { gates, counted, .. } = cx.shared::<Shared>();
        for (gate, selection) in &self.lptims {
            let is_enabled = counted.users.iter().any(|user| user.0 == *gate);
            if is_enabled && selection.source(new) != selection.source(old) {
                return refused(
                    "a change of an LPTIM's kernel clock in RCC_CCIPR while it is enabled",
                );
            }
        }
        for (gate, selection) in &self.clocked {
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
        for (gate, selection) in self.clocked.iter().filter(|(gate, _)| opens(*gate)) {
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

    /// Have the peripherals that are clocked in RCC follow the HSI16 and MSIK,
    /// which go off in Stop mode, with `clocks` those that run: each has its
    /// clock from when it is ready, and none while it is off.
    pub fn follow(&self, ccipr: &Ccipr, clocks: &Ready, cx: &mut BusCx) {
        for &(gate, selection) in &self.clocked {
            let source = selection.source(ccipr);
            let gates = &cx.shared::<Shared>().gates;
            let Some(source @ (Source::Hsi16 | Source::Msik)) = source else { continue };
            let kernel = clocks.kernel(source).unwrap_or(gate::Kernel::Off);
            if gates.is_on(gate) && gates.kernel(gate) != Some(kernel) {
                gate::select(gate, kernel, cx);
            }
        }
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
