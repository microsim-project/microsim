//! What stops a run: words that are no instruction, fetches that reset the
//! chip, and what SLAU144K leaves unpredictable or undefined.

use microsim_asm::msp430_asm;
use microsim_core::ComponentFault;

use super::{fault, machine};
use crate::bare::{Stepped, Stop};

/// Whether `fault` is one for something SLAU144K leaves unpredictable.
fn unpredictable(fault: &ComponentFault) -> bool {
    matches!(fault, ComponentFault::Unpredictable { .. })
}

/// The words outside the instruction map of SLAU144K figure 3-12 are no
/// instruction of the CPU, and the core leaves its registers as they were.
#[test]
fn a_word_outside_the_instruction_map_faults() {
    for word in [0x0000_u16, 0x0FFF, 0x10C5, 0x11C5, 0x12C5, 0x1301, 0x1380, 0x1400, 0x1FFF] {
        let mut m = machine(msp430_asm!(".word 0x4303\n jmp ."));
        let [lo, hi] = word.to_le_bytes();
        m.mem.poke(0xC000, lo);
        m.mem.poke(0xC001, hi);
        let before = m.cpu.registers();
        let fault = m.step().unwrap_err();
        assert_eq!(fault, ComponentFault::InvalidOpcode { pc: 0xC000, opcode: u32::from(word) });
        assert_eq!(m.cpu.registers(), before, "{word:#06x}");
    }
}

/// "A PUC is always generated when ... An instruction fetch is attempted
/// from the address range 0h to 01FFh". SLAU144K section 2.1.
#[test]
fn fetching_from_the_peripherals_resets() {
    let mut m = machine(msp430_asm!("br #0x01fe\n jmp ."));
    assert_eq!(m.step(), Ok(Stepped::Cycles(3)), "the BR");
    let before = m.cpu.registers();
    assert_eq!(m.step(), Ok(Stepped::FetchReset));
    assert_eq!(m.cpu.registers(), before);
    assert_eq!(m.run(10), Ok(Stop::FetchReset));
}

/// "When using word instructions, only even addresses may be used".
/// SLAU144K section 1.4.5.
#[test]
fn a_word_access_at_an_odd_address_faults() {
    assert!(unpredictable(&fault(msp430_asm!("mov &0x0301, r5\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!("mov r5, &0x0301\n jmp ."))));
}

/// A byte access at an odd address is fine.
#[test]
fn a_byte_access_at_an_odd_address_works() {
    let mut m = machine(msp430_asm!("mov.b #0x12, &0x0301\n jmp ."));
    assert_eq!(m.run(10), Ok(Stop::Halted));
    assert_eq!(m.mem.peek(0x0301), Some(0x12));
}

/// RRA, RRC, SWPB and SXT on an immediate "results in an unpredictable
/// program operation". SLAU144K section 3.4.4.2. The assembler refuses
/// them, so they are written as words: RRA @PC+ and SXT @PC+.
#[test]
fn a_shift_of_an_immediate_faults() {
    assert!(unpredictable(&fault(msp430_asm!(".word 0x1130, 0x1234\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!(".word 0x11b0, 0x1234\n jmp ."))));
}

/// The constant generators give constants, which RRA and the like have
/// nowhere to write: RRC R3 is as unpredictable as RRC #0.
#[test]
fn a_shift_of_a_constant_faults() {
    assert!(unpredictable(&fault(msp430_asm!(".word 0x1003\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!(".word 0x1022\n jmp ."))));
}

/// SR "can be used in the register mode only addressed with word
/// instructions". SLAU144K section 3.2.3.
#[test]
fn sr_as_a_byte_register_faults() {
    assert!(unpredictable(&fault(msp430_asm!("mov.b r5, sr\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!("mov.b sr, r5\n jmp ."))));
}

/// SP "is a word-aligned register", and the PC is word-aligned too, so
/// neither takes a byte. SLAU144K sections 3.2.1 and 3.4.6.22.
#[test]
fn sp_or_the_pc_as_a_byte_destination_faults() {
    assert!(unpredictable(&fault(msp430_asm!("mov.b #0x12, sp\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!("mov.b #0x12, pc\n jmp ."))));
}

/// An instruction that sets the status bits with SR as its destination
/// leaves open whether SR gets the result or the status bits, so it
/// faults. MOV, BIC and BIS set none, and work.
#[test]
fn a_flag_setting_instruction_writing_sr_faults() {
    assert!(unpredictable(&fault(msp430_asm!("add #0x10, sr\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!("xor #0x10, sr\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!("rra sr\n jmp ."))));
}

/// Table 3-2 of SLAU144K gives R3 with Ad=1 no meaning as a destination:
/// MOV R5,2(R3) faults.
#[test]
fn r3_as_an_indexed_destination_faults() {
    assert!(unpredictable(&fault(msp430_asm!(".word 0x4583, 0x0002\n jmp ."))));
}

/// PUSH of SP or of an operand that SP addresses leaves open whether the
/// operand is read before or after SP is decremented: SLAU144K section
/// 3.4.6.35 gives "SP - 2 → SP" first, and figure 3-5's PUSH SP does not
/// say which value is pushed.
#[test]
fn push_of_an_operand_that_sp_is_or_addresses_faults() {
    assert!(unpredictable(&fault(msp430_asm!("mov #0x0400, sp\n push sp\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!("mov #0x0400, sp\n push 2(sp)\n jmp ."))));
    assert!(unpredictable(&fault(msp430_asm!("mov #0x0400, sp\n push @sp\n jmp ."))));
}

/// JGE and JL test V, which DADD leaves undefined. SLAU144K section
/// 3.4.6.16.
/// SLAZ440K CPU4: "The single operand instruction PUSH cannot use the
/// internal constants (CG) 4 and 8", 1222h and 1232h, which compilers
/// avoid. "The other internal constants (0, 1, 2, -1) can be used."
#[test]
fn push_of_the_constant_generator_s_4_or_8_faults() {
    for word in [0x1222_u16, 0x1232] {
        let mut m = machine(msp430_asm!("mov #0x0400, sp\n .word 0x4303\n jmp ."));
        let [lo, hi] = word.to_le_bytes();
        m.mem.poke(0xC004, lo);
        m.mem.poke(0xC005, hi);
        assert_eq!(m.step(), Ok(Stepped::Cycles(2)), "the MOV");
        assert!(unpredictable(&m.step().unwrap_err()), "{word:#06x}");
    }
    let mut m = machine(msp430_asm!("mov #0x0400, sp\n push #1\n push #-1\n jmp ."));
    assert_eq!(m.run(10), Ok(Stop::Halted));
}

#[test]
fn jge_after_dadd_faults() {
    let fault = fault(msp430_asm!("clrc\n dadd #1, r5\n jge .+2\n jmp ."));
    assert!(matches!(fault, ComponentFault::Undefined { .. }), "{fault:?}");
}

/// The jumps that do not test V work after DADD: the overflow is the only
/// status bit it leaves undefined.
#[test]
fn jc_after_dadd_works() {
    let mut m = machine(msp430_asm!("clrc\n dadd #1, r5\n jc .+2\n jmp ."));
    assert_eq!(m.run(10), Ok(Stop::Halted));
}

/// A bare machine has no flash controller, so a write to flash faults.
#[test]
fn a_write_to_flash_faults() {
    assert_eq!(
        fault(msp430_asm!("mov #0, &0xc100\n jmp .")),
        ComponentFault::ReadOnly { addr: 0xC100 }
    );
}

/// A bare machine has nothing at the peripherals' addresses.
#[test]
fn a_read_outside_memory_faults() {
    assert_eq!(
        fault(msp430_asm!("mov &0x0120, r5\n jmp .")),
        ComponentFault::BadDataAddress { addr: 0x0120 }
    );
}
