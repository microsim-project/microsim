//! The flash controller: UM11126 rev 2.8 chapter 5.
//!
//! Its commands are those of table 171, of which only CMD_SET_READ_MODE has a
//! model. That sets the wait states of the controller's own reads, of which
//! there are none here, and takes no time. DATAW0 to DATAW3 are undefined after
//! it. Here they keep what they had, as NXP's SDK writes back what it reads.
//!
//! FMCCR of SYSCON has the wait states of the reads through the bus, in
//! [`crate::clocks`].
//!
//! Not modelled, and faults: the other commands, with the addresses they take
//! and the events that abort them.
// TODO: the initialization after a reset sets DONE. The manual does not say
// whether the boot ROM clears it. Measure that.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused, Requests};
use crate::clocks::RESERVED;

const CMD: u32 = 0x00;
const DATAW0: u32 = 0x80;
const DATAW3: u32 = 0x8C;
const INT_CLR_ENABLE: u32 = 0xFD8;
const INT_SET_ENABLE: u32 = 0xFDC;
const INT_STATUS: u32 = 0xFE0;
const INT_ENABLE: u32 = 0xFE4;
const INT_CLR_STATUS: u32 = 0xFE8;
const INT_SET_STATUS: u32 = 0xFEC;
const MODULE_ID: u32 = 0xFFC;

const SET_READ_MODE: u32 = 2;

/// FAIL, ERR, DONE and ECC_ERR of the interrupt registers (table 166).
const INTERRUPTS: u32 = 0xF;
const DONE: u32 = 1 << 2;
/// Firmware can clear a fifth flag, which is not there: section 5.7.4 has
/// "INT_CLR_ENABLE = 0x1f; //clear all interrupt enables", and the SDK the same
/// for INT_CLR_STATUS.
const CLEARED: u32 = 0x1F;

/// Table 170.
const ID: u32 = 0xC40F_0800;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CMD", offset: CMD, reset: None },
    Modelled { name: "DATAW0", offset: DATAW0, reset: Some(0) },
    Modelled { name: "DATAW1", offset: 0x84, reset: Some(0) },
    Modelled { name: "DATAW2", offset: 0x88, reset: Some(0) },
    Modelled { name: "DATAW3", offset: DATAW3, reset: Some(0) },
    Modelled { name: "INT_CLR_ENABLE", offset: INT_CLR_ENABLE, reset: None },
    Modelled { name: "INT_SET_ENABLE", offset: INT_SET_ENABLE, reset: None },
    // DONE comes from the initialization.
    Modelled { name: "INT_STATUS", offset: INT_STATUS, reset: None },
    Modelled { name: "INT_ENABLE", offset: INT_ENABLE, reset: Some(0) },
    Modelled { name: "INT_CLR_STATUS", offset: INT_CLR_STATUS, reset: None },
    Modelled { name: "INT_SET_STATUS", offset: INT_SET_STATUS, reset: None },
    Modelled { name: "MODULE_ID", offset: MODULE_ID, reset: Some(ID) },
];

/// The registers of the flash controller.
pub(crate) struct Flash {
    irq: u32,
    data: [u32; 4],
    status: u32,
    enabled: u32,
    requests: Requests,
}

impl Flash {
    /// A controller that requests the interrupt `irq`.
    pub fn new(irq: u32) -> Flash {
        Flash { irq, data: [0; 4], status: DONE, enabled: 0, requests: Requests::default() }
    }
}

impl Block for Flash {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            DATAW0..=DATAW3 => Ok(self.data[(offset - DATAW0) as usize / 4]),
            INT_STATUS => Ok(self.status),
            INT_ENABLE => Ok(self.enabled),
            MODULE_ID => Ok(ID),
            CMD | INT_CLR_ENABLE | INT_SET_ENABLE | INT_CLR_STATUS | INT_SET_STATUS => {
                Err(Refused::Unmodelled("a read of a register that is only written"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let bits = |bits: u32| match value & !bits {
            0 => Ok(value),
            _ => Err(Refused::Unmodelled(RESERVED)),
        };
        match offset {
            // "Associated prefetches should be disabled before issuing any
            // Flash commands for CPU0."
            CMD if cx.shared::<Shared>().clocks.prefetches() => {
                return Err(Refused::Unmodelled("a flash command with PREFEN of FMCCR set"));
            }
            CMD if value == SET_READ_MODE => self.status |= DONE,
            CMD => {
                return Err(Refused::Unmodelled("a flash command other than CMD_SET_READ_MODE"));
            }
            DATAW0..=DATAW3 => self.data[(offset - DATAW0) as usize / 4] = value,
            INT_CLR_ENABLE => self.enabled &= !bits(CLEARED)?,
            INT_SET_ENABLE => self.enabled |= bits(INTERRUPTS)?,
            INT_CLR_STATUS => self.status &= !bits(CLEARED)?,
            INT_SET_STATUS => self.status |= bits(INTERRUPTS)?,
            // The table has them as read and written, the sections only as
            // set and cleared by the others.
            INT_STATUS | INT_ENABLE => {
                return Err(Refused::Unmodelled("a write of INT_STATUS or INT_ENABLE themselves"));
            }
            _ => return Err(Refused::NoModel),
        }
        self.requests.set(cx.cycle, (self.status & self.enabled != 0).into());
        Ok(())
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle)) << self.irq
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Flash::new(self.irq);
    }

    /// The core may run from the flash, which the manual does not say more
    /// about.
    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        Err("a reset of the flash controller alone")
    }
}
