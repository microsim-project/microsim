//! Tests of what the PY32F040-E's SPI interfaces have otherwise than the
//! PY32F040's.

use super::f040::{chip_of, drive, send, target_on};
use super::*;
use crate::py32f040_e;

/// PY32F040-E Reference Manual V0.2 section 30.5.3 has BSY set while the SPI is
/// "busy in communication". AN1034E V1.7 section 12, which has it clear early,
/// is not about this chip.
#[test]
fn bsy_stays_set_until_the_end_of_a_frame() {
    let mut b = chip_of(py32f040_e::device());
    drive(&mut b, "PA6", Drive::High);
    b.set(reg::CR1, CONTROLLER | SPE);
    let start = b.mcu.cycles() + 1;
    send(&mut b, Size::Byte, 1);
    for (cycle, busy) in [(16 * HALF - 1, true), (16 * HALF, false)] {
        assert_eq!(b.at(start + cycle).read(reg::SR) & BSY != 0, busy, "{cycle}");
    }
}

/// AN1034E V1.7 section 12, which asks for SPE toggled before each frame, is
/// not about this chip, and PY32F040-E Reference Manual V0.2 section 30.3 asks
/// for no such thing.
#[test]
fn a_target_sends_two_frames_without_spe_toggled() {
    let mut b = target_on(chip_of(py32f040_e::device()), 0, 4, 2);
    send(&mut b, Size::Byte, 1);
    b.at(290);
    send(&mut b, Size::Byte, 2);
    b.at(400);
    assert!(b.mcu.sim.findings().is_empty());
}
