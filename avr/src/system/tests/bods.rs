//! Turning the brown-out detector off in sleep with BODS and BODSE, from
//! DS40002061B sections 10.2 and 10.11.2. DS40002065A has the same sections.
//! What the detector does meanwhile is tested with it, and `mchp` runs the
//! sequence against Microchip's simulator core.

use super::*;
use crate::asm::Asm;
use crate::device::Device;
use crate::mega::Stop;
use crate::testing::{build_for, crystal_for, in_peripheral};
use crate::{atmega168p, atmega328p, atmega2560};

/// Writes of MCUCR in one cycle, from r16 to r19, with NOPs between them.
#[derive(Clone, Copy)]
enum Do {
    Neither,
    Both,
    Bods,
    Bodse,
    Nops(u32),
    /// Read MCUCR into r24.
    Read,
}
use Do::{Bods, Bodse, Both, Neither, Nops, Read};

/// `out MCUCR, rX` or `in r24, MCUCR`.
fn write(a: &mut Asm, step: Do) {
    match step {
        Neither => _ = a.word(0xBF05),
        Both => _ = a.word(0xBF15),
        Bods => _ = a.word(0xBF25),
        Bodse => _ = a.word(0xBF35),
        Read => _ = a.word(0xB785),
        Nops(count) => (0..count).for_each(|_| _ = a.nop()),
    }
}

/// What MCUCR reads as in the last [`Read`] of `steps` on `device`, or how the
/// run ends.
fn mcucr(device: &'static Device, steps: &[Do]) -> Result<u8, crate::ComponentFault> {
    let mut mcu = build_for(crystal_for(device, 16_000_000), |a| {
        a.ldi(16, 0).ldi(17, MCUCR_BODS | MCUCR_BODSE).ldi(18, MCUCR_BODS).ldi(19, MCUCR_BODSE);
        steps.iter().for_each(|&step| write(a, step));
        a.halt();
    });
    match mcu.run(100) {
        Ok(stop) => {
            assert_eq!(stop, Stop::Halted);
            Ok(mcu.cpu.r[24])
        }
        Err(Fault::Component { fault, .. }) => Err(fault),
        Err(fault) => panic!("{fault}"),
    }
}

fn on_each(steps: &[Do], expected: u8) {
    for device in [atmega328p::device(), atmega168p::device()] {
        assert_eq!(mcucr(device, steps), Ok(expected), "{}", device.name);
    }
}

/// "To disable BOD in relevant sleep modes, both BODS and BODSE must first be
/// set to one." That does not set BODS yet. BODSE clears after four cycles, as
/// in Microchip's core.
#[test]
fn writing_both_bits_sets_bodse_for_four_cycles() {
    on_each(&[Both, Read], MCUCR_BODSE);
    on_each(&[Both, Nops(3), Read], MCUCR_BODSE);
    on_each(&[Both, Nops(4), Read], 0);
}

/// "Then, to set the BODS bit, BODS must be set to one and BODSE must be set to
/// zero within four clock cycles."
#[test]
fn a_write_of_bods_within_four_cycles_sets_it() {
    on_each(&[Both, Bods, Read], MCUCR_BODS);
    on_each(&[Both, Nops(3), Bods, Read], MCUCR_BODS);
    on_each(&[Both, Nops(4), Bods, Read], 0);
}

/// Outside the timed sequence a write of BODS does nothing.
#[test]
fn a_write_of_bods_outside_the_sequence_does_nothing() {
    on_each(&[Bods, Read], 0);
    on_each(&[Both, Neither, Read], 0);
    on_each(&[Both, Neither, Bods, Read], 0);
}

/// "The BODS bit is automatically cleared after three clock cycles."
/// Microchip's core keeps it a cycle longer.
#[test]
fn bods_clears_after_three_cycles() {
    on_each(&[Both, Bods, Nops(2), Read], MCUCR_BODS);
    on_each(&[Both, Bods, Nops(3), Read], 0);
}

/// The datasheet does not say what these do.
#[test]
fn writes_that_the_sequence_does_not_have_fault() {
    let fault = |steps: &[Do], what| {
        let fault = in_peripheral("SYSTEM", PeripheralFault::Undefined { what });
        assert_eq!(mcucr(atmega328p::device(), steps), Err(fault));
    };
    fault(&[Bodse], "a write of BODSE without BODS (MCUCR)");
    fault(&[Both, Both], "a write of BODSE while it is set (MCUCR)");
    fault(&[Both, Bodse], "a write of BODSE while it is set (MCUCR)");
    for again in [Neither, Both, Bods, Bodse] {
        fault(&[Both, Bods, again], "a write of MCUCR while BODS is set");
    }
}

/// DS40002211A section 13.4.1 has both bits reserved on the ATmega2560,
/// read-only and 0.
#[test]
fn the_atmega2560_has_neither_bit() {
    assert_eq!(mcucr(atmega2560::device(), &[Both, Read]), Ok(0));
    assert_eq!(mcucr(atmega2560::device(), &[Both, Bods, Read]), Ok(0));
}
