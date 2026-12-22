//! Peripheral clock gates, the bits of CLK_PCKENR1 and CLK_PCKENR2: RM0016
//! rev 14, section 9.5.
//!
//! CLK sets them, and the peripheral behind each one checks it. The chip
//! owns them, in what the peripherals share.
//!
//! Each gate that a peripheral has is a clock domain under fMASTER's, which
//! is under the chip's clock: see [`ClockDomains`]. CLK opens and closes
//! them, and fMASTER's too, which Halt and Active-halt mode stop. A
//! peripheral behind a closed gate holds where it was, and each says what
//! that does to it with a [`Hold`].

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

    /// What stopping the peripheral's clock does to it from now on, until
    /// it says otherwise.
    pub fn hold(self, cx: &mut BusCx, hold: Hold) {
        let bit = usize::from(self.bit);
        // Borrowing what is shared to change it has every peripheral polled.
        if cx.shared::<Shared>().holds[self.register][bit] != hold {
            cx.shared_mut::<Shared>().holds[self.register][bit] = hold;
        }
    }
}

/// What stopping a peripheral's clock, by closing its gate or in Halt mode,
/// does to it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Hold {
    /// It is idle, and waits for its clock.
    #[default]
    Idle,
    /// It is at work, and freezes where it was until its clock runs again.
    /// RM0016 rev 14 section 9.5 has firmware "disable properly the
    /// peripheral using the appropriate bit, before stopping the
    /// corresponding clock", so closing its gate is a finding, which names
    /// the peripheral, such as "TIM4". Halt mode is not.
    Working(&'static str),
    /// It does something without its clock that the model does not cover,
    /// such as an input that a stopped clock would miss edges of. Stopping
    /// its clock faults, with what it does.
    Unstoppable(&'static str),
}

/// The clock domains of the LSI, of fMASTER and of the gates, which the chip
/// has from the moment it is built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClockDomains {
    /// The LSI's, an oscillator of its own. See [`crate::lsi`].
    pub lsi: DomainId,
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
