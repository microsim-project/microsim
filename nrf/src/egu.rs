//! EGU, the event generator units.
//!
//! 4413_417 v1.11 section 6.8: "EGU implements a set of tasks which can
//! individually be triggered to generate the corresponding event."

use crate::interface::{Io, Model, Refused};

/// EVENTS_TRIGGERED[0]. That of each task is as far from it as the task's
/// register is from TASKS_TRIGGER[0], which is the first.
const TRIGGERED: u32 = 0x100;

#[derive(Clone)]
pub(crate) struct Egu;

impl Model for Egu {
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        io.event(TRIGGERED + task);
        Ok(())
    }
}
