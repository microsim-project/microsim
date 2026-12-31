//! FPSCR's cumulative exception flags, as the core outputs them to the chip.
//!
//! The Cortex-M4 has "six output pins, FPIXC, FPUFC, FPOFC, FPDZC, FPIDC, and
//! FPIOC, that each reflect the status of one of the cumulative exception
//! flags" (100166 0001-04 section 7.2.7), and so has the Cortex-M33 (100230
//! 0004-00 section B5.2.4). A chip may make an interrupt of
//! them, as the STM32F3's SYSCFG does with SYSCFG_CFGR1's FPU_IE. A chip has
//! one peripheral hear them with [`Layout::hears_core`]. It is told with a
//! [`Signal`] of number [`FP_FLAGS`] whenever they change, between two
//! instructions, with the flags in the first word of its data, at their bits
//! of FPSCR. A core without an FPU whose flags a peripheral can hear does not
//! build.
//!
//! [`Layout::hears_core`]: crate::mcu::Layout::hears_core

use microsim_core::chip::{Request, Step};
use microsim_core::peripheral::{PeripheralId, Signal};

use crate::mcu::Cortex;

/// The number of the [`Signal`] that tells a peripheral FPSCR's flags.
pub const FP_FLAGS: u32 = 0;

/// FPSCR.IOC, the invalid operation flag (DDI 0403E.e A2.5.3).
pub const IOC: u32 = 1 << 0;
/// FPSCR.DZC, the division by zero flag.
pub const DZC: u32 = 1 << 1;
/// FPSCR.OFC, the overflow flag.
pub const OFC: u32 = 1 << 2;
/// FPSCR.UFC, the underflow flag.
pub const UFC: u32 = 1 << 3;
/// FPSCR.IXC, the inexact flag.
pub const IXC: u32 = 1 << 4;
/// FPSCR.IDC, the input denormal flag.
pub const IDC: u32 = 1 << 7;
/// All of FPSCR's cumulative exception flags.
pub const FLAGS: u32 = IOC | DZC | OFC | UFC | IXC | IDC;

/// The peripheral that hears the flags, and what it was told.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FpOutput {
    to: PeripheralId,
    /// The flags the peripheral was told last, 0 as it starts.
    told: u32,
    /// The peripheral is being told, and the core waits for that.
    telling: bool,
}

impl FpOutput {
    pub(crate) fn new(to: PeripheralId) -> Self {
        FpOutput { to, told: 0, telling: false }
    }
}

/// Tell the peripheral that hears them FPSCR's flags, if they changed since:
/// the step that does it.
pub(crate) fn advance<C: Cortex>(core: &mut C) -> Option<Step> {
    let now = core.now();
    let (output, flags) = core.fp_output()?;
    if output.told == flags {
        return None;
    }
    output.told = flags;
    output.telling = true;
    let signal = Signal { number: FP_FLAGS, data: [flags, 0] };
    Some(Step::Waiting(now, Request::Signal(output.to, signal)))
}

/// Whether the answer the core waited for is that of [`advance`].
pub(crate) fn heard<C: Cortex>(core: &mut C) -> bool {
    core.fp_output().is_some_and(|(output, _)| std::mem::take(&mut output.telling))
}

#[cfg(all(test, feature = "armv6m", feature = "armv7m", feature = "armv8m"))]
mod tests;
