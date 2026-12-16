//! The instructions on a bit of memory.

use microsim_asm::stm8_asm;

use super::{cycles, ram, run};
use crate::flag::C;

/// BSET sets a bit, BRES clears it, and BCPL complements it, all without
/// a flag. PM0044 rev 3, section 7.4, BSET, BRES and BCPL.
#[test]
fn bset_bres_and_bcpl_change_one_bit() {
    let machine = run(stm8_asm!(
        "mov 0x0100, #0x0F\n bset 0x0100, #7\n bres 0x0100, #0\n bcpl 0x0100, #1\n bcpl 0x0100, #4\n jra ."
    ));
    assert_eq!(ram(&machine, 0x100), 0x9C);
    assert_eq!(machine.cpu.registers().cc & C, 0);
}

/// BCCM copies C into a bit. PM0044 rev 3, section 7.4, BCCM.
#[test]
fn bccm_copies_carry() {
    let machine =
        run(stm8_asm!("mov 0x0100, #0x01\n scf\n bccm 0x0100, #3\n rcf\n bccm 0x0100, #0\n jra ."));
    assert_eq!(ram(&machine, 0x100), 0x08);
}

/// BTJT jumps if the bit is set, and BTJF if it is clear. Both copy the
/// bit to C. PM0044 rev 3, section 7.4, BTJT and BTJF.
#[test]
fn btjt_and_btjf_test_a_bit_into_carry() {
    let program = |hex| {
        let registers = run(hex).cpu.registers();
        (registers.a, registers.cc & C)
    };
    let hex = stm8_asm!(
        "mov 0x0100, #0x04\n btjt 0x0100, #2, set\n ld a, #1\n jra .\n set: ld a, #2\n jra ."
    );
    assert_eq!(program(hex), (2, C));
    let hex = stm8_asm!(
        "mov 0x0100, #0x04\n btjt 0x0100, #3, set\n ld a, #1\n jra .\n set: ld a, #2\n jra ."
    );
    assert_eq!(program(hex), (1, 0));
    let hex = stm8_asm!(
        "mov 0x0100, #0x04\n scf\n btjf 0x0100, #3, clear\n ld a, #1\n jra .\n clear: ld a, #2\n jra ."
    );
    assert_eq!(program(hex), (2, 0));
    let hex = stm8_asm!(
        "mov 0x0100, #0x04\n btjf 0x0100, #2, clear\n ld a, #1\n jra .\n clear: ld a, #2\n jra ."
    );
    assert_eq!(program(hex), (1, C));
}

/// BTJT takes 2 cycles, and 3 when it jumps. PM0044 rev 3, section 7.4,
/// BTJT.
#[test]
fn btjt_takes_a_cycle_more_to_jump() {
    let hex = stm8_asm!("btjt 0x8000, #0, next\n next: btjf 0x8000, #0, end\n end: jra .");
    // The first byte of the program is 0x72, with bit 0 clear.
    assert_eq!(cycles(hex), [2, 3]);
}
