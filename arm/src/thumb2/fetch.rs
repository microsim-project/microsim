//! Fetching an instruction: one halfword, or two.

use super::Thumb2;
use crate::step::Cx;
use crate::{Answer, Bus};

/// An instruction: its first halfword, and the second if it has one.
pub(crate) type Instruction = (u16, Option<u16>);

/// Whether `op` is the first halfword of a 32-bit instruction (DDI 0403E.e
/// A5.1).
fn wide(op: u16) -> bool {
    op >> 11 >= 0b11101
}

/// Fetch the instruction to be executed.
///
/// `None` if the bus leaves a halfword of it to whoever runs the core.
/// Nothing has happened then.
#[inline]
pub(crate) fn at_once<C: Thumb2>(
    core: &C,
    bus: &mut impl Bus,
) -> Option<Result<Instruction, C::Trap>> {
    let fetch = |bus: &mut _, addr| {
        if let Err(trap) = core.check_fetch(addr) {
            return Some(Err(trap));
        }
        match Bus::fetch(bus, addr, &|| core.fetch_rights(addr)) {
            Ok(Answer::Now(half)) => Some(Ok(half)),
            Ok(Answer::Io(_)) => None,
            Err(fault) => Some(Err(C::Trap::from(fault))),
        }
    };
    let op = match fetch(bus, core.at())? {
        Ok(op) => op,
        Err(trap) => return Some(Err(trap)),
    };
    if !wide(op) {
        return Some(Ok((op, None)));
    }
    Some(fetch(bus, core.at().wrapping_add(2))?.map(|op2| (op, Some(op2))))
}

/// Fetch the instruction to be executed, waiting where the bus leaves a
/// halfword to whoever runs the core.
pub(crate) async fn slowly<C: Thumb2, Io>(cx: &Cx<C, Io>) -> Result<Instruction, C::Trap> {
    let at = cx.with(|core, _| core.check_fetch(core.at()).map(|()| core.at()))?;
    let op = cx.fetch_as(at, |core| core.fetch_rights(at)).await?;
    if !wide(op) {
        return Ok((op, None));
    }
    let second = at.wrapping_add(2);
    cx.with(|core, _| core.check_fetch(second))?;
    Ok((op, Some(cx.fetch_as(second, |core| core.fetch_rights(second)).await?)))
}
