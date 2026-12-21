//! Peripheral clock gates, the bits of CLK_PCKENR1 and CLK_PCKENR2: RM0016
//! rev 14, section 9.5.
//!
//! CLK sets them, and the peripheral behind each one checks it. The chip
//! owns them, in what the peripherals share.
//!
//! Each gate that a peripheral has is a clock domain under fMASTER's, which
//! is under the chip's clock: see [`ClockDomains`]. CLK opens and closes
//! them, and fMASTER's too, which Halt and Active-halt mode stop.

use microsim_core::chip::DomainId;
use microsim_core::peripheral::BusCx;

use crate::shared::Shared;

/// A peripheral's clock gate: a bit of CLK_PCKENR1, register 0, or
/// CLK_PCKENR2, register 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate {
    pub register: usize,
    pub bit: u8,
}

impl Gate {
    pub(crate) fn mask(self) -> u8 {
        1 << self.bit
    }

    /// Whether the peripheral is clocked.
    pub fn is_on(self, cx: &BusCx) -> bool {
        cx.shared::<Shared>().gates[self.register] & self.mask() != 0
    }

    /// The peripheral starts or stops running. While it runs, its gate
    /// stays open: CLK refuses to close it, as the model would go on
    /// running without its clock.
    pub fn hold(self, cx: &mut BusCx, running: bool) {
        let held = &mut cx.shared_mut::<Shared>().held[self.register];
        *held = if running { *held | self.mask() } else { *held & !self.mask() };
    }
}

/// The clock domains of fMASTER and of the gates, which the chip has from
/// the moment it is built.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ClockDomains {
    /// fMASTER's, if the chip has a CLK to stop it.
    pub master: Option<DomainId>,
    /// Each gate's, by register and bit, if a peripheral has it.
    pub gates: [[Option<DomainId>; 8]; 2],
}

impl ClockDomains {
    /// The domain of `gate`, if a peripheral has it.
    pub fn of(&self, gate: Gate) -> Option<DomainId> {
        self.gates[gate.register][usize::from(gate.bit)]
    }
}
