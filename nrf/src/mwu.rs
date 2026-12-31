//! MWU, the memory watch unit.
//!
//! 4413_417 v1.11 section 6.13. It watches nothing here: the regions can be
//! disabled, as Nordic's SoftDevice does around its work, but not enabled.
//! Doing so is a fault, as are the registers that say what to watch.

use crate::interface::{Io, Model, Refused};

const REGIONEN: u32 = 0x510;
const REGIONENSET: u32 = 0x514;
const REGIONENCLR: u32 = 0x518;

#[derive(Clone)]
pub(crate) struct Mwu;

impl Model for Mwu {
    fn task(&mut self, _: u32, _: &mut Io) -> Result<(), Refused> {
        unreachable!("the MWU has no tasks")
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        match offset {
            REGIONEN | REGIONENSET | REGIONENCLR => Ok(0),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut Io) -> Result<(), Refused> {
        match offset {
            REGIONENCLR => Ok(()),
            REGIONEN | REGIONENSET if value == 0 => Ok(()),
            _ => Err(Refused::NoModel),
        }
    }
}
