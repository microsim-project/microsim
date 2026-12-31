//! The power reduction registers, PRR or PRR0 and PRR1.
//!
//! They are in DS40002061B sections 10.9 and 10.11.3, DS40002065A sections 10.9
//! and 10.11.3, DS40002211A sections 11.8, 11.10.2 and 11.10.3, Atmel-7766J
//! sections 7.7, 7.9.2 and 7.9.3, and Atmel-7799E sections 9.8, 9.10.2 and
//! 9.10.3.
//!
//! Each bit stops the clock of one peripheral, which the description gives as
//! the peripheral's gate: "The current state of the peripheral is frozen and
//! the I/O registers can not be read or written." The timers, the USARTs and
//! the SPI each have a clock domain under clkI/O's, which the bit's gate stops
//! from the edge after the write and lets run from the edge after it is
//! cleared. They go on where they were. The prescaler that several timers
//! share is of none of them alone, and counts on (`timer.rs`).
//!
//! An access of the CPU to a register of a stopped peripheral faults, and so
//! does an interrupt that it requested before: what they do then, the
//! datasheets do not say. In Microchip's simulator core for the ATmega168P the
//! registers read as they were left, and a write is ignored. That is what a
//! debugger reads here too.
//!
//! "The peripheral should in most cases be disabled before stopping the
//! clock", and the USART, the SPI, the TWI and the USB "should be re
//! initialized to ensure proper operation" after. A peripheral hears of it
//! before its clock stops, and one that is enabled then answers so:
//! - A USART or the SPI as a master reports a
//!   [`ClockStopped`](microsim_core::FindingKind::ClockStopped), and freezes.
//! - The SPI as a slave, a timer that counts Tn, the TWI, the USB controller
//!   and the USI, unless only the software clocks it, fault, as they follow
//!   what others do.
//! - The ADC faults, as it "must be disabled before shut down", and so does the
//!   analog comparator with ACME set, as it "cannot use the ADC input MUX when
//!   the ADC is shut down".
//!
//! The ATtiny43U's PRR has PRE2:0 in bits 7 to 5 too, which read as 0.
//! Firmware stops its boost converter with a write of 110x_xxxx, one of
//! 10xx_xxxx within 3 cycles of it and one of 01xx_xxxx within 4 (doc8048C
//! section 8.5.1). It turns the control of the duty cycle off by the same start
//! (section 8.5.2), and has BS of ADCSRB show it by 11xx_xxxx and 10xx_xxxx
//! (section 8.11.1). The converter has no model, so that the second write is a
//! fault. A write of 111x_xxxx alone turns the control on again (section
//! 8.5.3), which it always is.
// TODO: measure on hardware what an access to a stopped peripheral does, and
// whether its interrupt is still taken.

use microsim_core::PeripheralFault;
use microsim_core::chip::DomainId;
use microsim_core::peripheral::{BusCx, Signal};

use crate::layout::ModelledRegister;

#[cfg(test)]
mod tests;

/// PRR, or PRR0 on a chip with two.
pub const PRR0: u16 = 0x64;
/// PRR1, on a chip with two.
pub const PRR1: u16 = 0x65;

/// The register of a chip with one.
pub(crate) const PRR_REGISTER: ModelledRegister =
    ModelledRegister { name: "PRR", bytes: &[PRR0], reset: Some(0) };
/// The registers of a chip with two.
pub(crate) const PRR_REGISTERS: [ModelledRegister; 2] = [
    ModelledRegister { name: "PRR0", bytes: &[PRR0], reset: Some(0) },
    ModelledRegister { name: "PRR1", bytes: &[PRR1], reset: Some(0) },
];

/// What the system registers tell a peripheral whose clock stops from the next
/// edge.
pub(crate) const STOP: Signal = Signal { number: 0, data: [0; 2] };
/// What they tell one whose clock runs again from the next edge.
pub(crate) const START: Signal = Signal { number: 1, data: [0; 2] };

/// What an access of the CPU to a register of a stopped peripheral faults
/// with.
pub(crate) const STOPPED_ACCESS: &str =
    "an access to its registers while its clock is stopped (PRR)";
/// What an interrupt of a stopped peripheral faults with.
pub(crate) const STOPPED_INTERRUPT: &str = "an interrupt of it while its clock is stopped (PRR)";

/// A bit of the power reduction registers, PRR0's from 0 and PRR1's from 8.
pub(crate) type Bit = u8;

/// The peripheral that a bit stops, where it has a model.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Gate {
    pub bit: Bit,
    /// One of its registers.
    pub register: u16,
    /// Its clock domain, if it has one of its own.
    pub domain: Option<DomainId>,
}

/// The power reduction registers.
#[derive(Clone, Debug, Default)]
pub(crate) struct Reduction {
    /// The bits that are set, PRR0's from 0 and PRR1's from 8.
    set: u16,
    /// The bits there are. The others "will always read as zero".
    bits: u16,
    gates: Vec<Gate>,
    /// Whether PRR has PRE, which control a boost converter.
    boost: bool,
    /// The last cycle in which a write of 10 to PRE2:1 goes on with a command
    /// to the boost converter.
    prepared_until: Option<u64>,
}

/// PRE2:1 of the ATtiny43U's PRR (doc8048C section 7.5.2), and what the first
/// two writes of a command to the boost converter have there.
const PRE2_1: u8 = 0b11 << 6;
const FIRST: u8 = 0b11 << 6;
const SECOND: u8 = 0b10 << 6;
/// How many cycles after the first the second may come (section 8.5.1).
const SECOND_WITHIN: u64 = 3;

impl Reduction {
    /// The registers with the bits `bits`, which stop the clocks of `gates`.
    pub fn new(bits: u16, gates: Vec<Gate>) -> Self {
        Reduction { set: 0, bits, gates, boost: false, prepared_until: None }
    }

    /// The registers with PRE, which control a boost converter, if `boost`.
    pub fn with_boost(self, boost: bool) -> Self {
        Reduction { boost, ..self }
    }

    /// The registers as after a reset. The chip opens the gates again.
    pub fn reset(self) -> Self {
        Reduction { set: 0, prepared_until: None, ..self }
    }

    /// Whether the clock that `bit` stops is stopped.
    pub fn stops(&self, bit: Bit) -> bool {
        self.set & 1 << bit != 0
    }

    pub fn read(&self, addr: u16) -> u8 {
        self.set.to_le_bytes()[usize::from(addr - PRR0)]
    }

    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.boost {
            let prepared = self.prepared_until.is_some_and(|until| cx.cycle <= until);
            if prepared && value & PRE2_1 == SECOND {
                return Err(PeripheralFault::Unmodelled {
                    what: "a command to the boost converter (PRR PRE)",
                });
            }
            let first = value & PRE2_1 == FIRST;
            self.prepared_until = first.then_some(cx.cycle + SECOND_WITHIN);
        }
        let mut set = self.set.to_le_bytes();
        set[usize::from(addr - PRR0)] = value;
        let set = u16::from_le_bytes(set) & self.bits;
        let changed = set ^ self.set;
        self.set = set;
        for gate in self.gates.iter().filter(|gate| changed & 1 << gate.bit != 0) {
            let stop = set & 1 << gate.bit != 0;
            cx.peripheral_signal(u32::from(gate.register), if stop { STOP } else { START });
            if let Some(domain) = gate.domain {
                cx.gate(domain, !stop);
            }
        }
        Ok(())
    }
}
