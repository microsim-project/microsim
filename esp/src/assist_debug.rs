//! The debug assistant (ASSIST_DEBUG). TRM 1.4 chapter 17.
//!
//! What has a model is the PC that it keeps at a reset of the CPU (section
//! 17.3.3), which is part of the core, and the state of the CPU's debug mode.
//! No debugger reaches the CPU over JTAG here, so it is never in it.
//!
//! The monitors of the SP and of memory, and the bus access log, have none:
//! touching one of their registers is a fault.

use microsim_core::peripheral::BusCx;

use crate::block::{Model, READ_ONLY, Refused};

const CORE_0_DEBUG_MODE: u32 = 0x098;

#[derive(Clone)]
pub(crate) struct AssistDebug;

impl Model for AssistDebug {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CORE_0_DEBUG_MODE => Ok(0),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        Err(if offset == CORE_0_DEBUG_MODE { READ_ONLY } else { Refused::NoModel })
    }
}
