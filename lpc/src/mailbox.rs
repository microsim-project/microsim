//! The mailbox between the CPUs: UM11126 rev 2.8 chapter 51.
//!
//! It requests the interrupt of a CPU while any bit of its register is set,
//! IRQ0 for CPU1 and IRQ1 for CPU0. Each has a register that sets its bits and
//! one that clears them. MUTEX reads as 1 once, until something writes to it.
//!
//! Not modelled, and faults: a read of the registers that are only written.

use microsim_core::peripheral::{BusCx, Reset};

use crate::bus::{Block, Modelled, Refused};

/// The registers of CPU1. Those of CPU0 are [`STEP`] further on.
const IRQ: u32 = 0x0;
const IRQSET: u32 = 0x4;
const IRQCLR: u32 = 0x8;
const STEP: u32 = 0x10;
const MUTEX: u32 = 0xF8;

/// Table 1074.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "IRQ0", offset: IRQ, reset: Some(0) },
    Modelled { name: "IRQ0SET", offset: IRQSET, reset: None },
    Modelled { name: "IRQ0CLR", offset: IRQCLR, reset: None },
    Modelled { name: "IRQ1", offset: STEP + IRQ, reset: Some(0) },
    Modelled { name: "IRQ1SET", offset: STEP + IRQSET, reset: None },
    Modelled { name: "IRQ1CLR", offset: STEP + IRQCLR, reset: None },
    Modelled { name: "MUTEX", offset: MUTEX, reset: Some(1) },
];

/// Its lines are the one that interrupts CPU0, and this many further on the one
/// that interrupts CPU1.
pub(crate) struct Mailbox {
    apart: u32,
    /// IRQ0 and IRQ1.
    requests: [u32; 2],
    is_free: bool,
}

impl Mailbox {
    pub fn new(apart: u32) -> Mailbox {
        Mailbox { apart, requests: [0; 2], is_free: true }
    }

    /// Which of IRQ0 and IRQ1 the register at `offset` is for, and which of the
    /// three it is.
    fn register(offset: u32) -> Option<(usize, u32)> {
        let (number, register) = ((offset / STEP) as usize, offset % STEP);
        (number < 2 && register <= IRQCLR).then_some((number, register))
    }
}

impl Block for Mailbox {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        if offset == MUTEX {
            return Ok(std::mem::take(&mut self.is_free).into());
        }
        match Mailbox::register(offset).ok_or(Refused::NoModel)? {
            (number, IRQ) => Ok(self.requests[number]),
            _ => Err(Refused::Unmodelled("a read of a register that is only written")),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        if offset == MUTEX {
            self.is_free = true;
            return Ok(());
        }
        let (number, register) = Mailbox::register(offset).ok_or(Refused::NoModel)?;
        let requests = &mut self.requests[number];
        match register {
            IRQ => *requests = value,
            IRQSET => *requests |= value,
            _ => *requests &= !value,
        }
        Ok(())
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Mailbox::new(self.apart);
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.reset(Reset::Software, cx);
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        let [second, first] = self.requests.map(|requests| u64::from(requests != 0));
        first | second << self.apart
    }
}
