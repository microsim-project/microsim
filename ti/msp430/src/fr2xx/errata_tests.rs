//! The MSP430FR2433's errata, SLAZ664S, at the core and the chip. Each test
//! quotes its advisory.
//!
//! The programs run from 0C400h. TA0CCTL0 at 0382h requests Timer0_A3's
//! interrupt with CCIE and CCIFG set, SLASE59F table 6-35, and SFRIFG1 at
//! 0102h holds VMAIFG in bit 3, table 6-25.

use microsim_asm::msp430_asm;
use microsim_core::ComponentFault;

use crate::fr2xx::chip::tests::{fault, r, run};

/// What the core found unpredictable in the program `elf`, which it faults
/// on.
fn unpredictable(elf: &[u8]) -> &'static str {
    match fault(elf) {
        ComponentFault::Unpredictable { what, .. } => what,
        other => panic!("{other:?}"),
    }
}

// ---- CPU ----

/// CPU21: "When an active interrupt service request is pending and the POPM
/// instruction is used to set the Status Register (SR) and initiate entry
/// into a low power mode, the device may hang up." Timer0_A3's request is
/// pending with GIE clear, and POPM sets CPUOFF.
#[test]
fn popm_of_sr_into_a_low_power_mode_while_an_interrupt_is_pending_faults() {
    let what = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x0011, &0x0382
         push #0x0010
         popm.w #1, r2
         jmp ."
    ));
    assert!(what.contains("CPU21"), "{what}");
}

/// Without a request, POPM of SR enters LPM0 as it should.
#[test]
fn popm_of_sr_into_a_low_power_mode_sleeps_without_a_request() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         push #0x0010
         popm.w #1, r2
         jmp ."
    ));
    assert_eq!(r(&mcu, 2), 0x0010);
}

/// CPU22: "When using the indirect addressing mode in an instruction with
/// the Program Counter (PC) as the source operand, the instruction that
/// follows immediately does not get executed", for MOV and MOVA alike.
#[test]
fn an_indirect_source_through_the_pc_faults() {
    let mov = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov @pc, r7
         add #1, r4
         jmp ."
    ));
    assert!(mov.contains("CPU22"), "{mov}");
    let mova = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mova @pc, r7
         add #1, r4
         jmp ."
    ));
    assert!(mova.contains("CPU22"), "{mova}");
}

/// CPU40: "If the value at the memory location immediately following a
/// jump/conditional jump instruction is 0X40h or 0X50h (where X = don't
/// care) ... the PC value is auto-incremented by 2 after the jump
/// instruction is executed", as with the advisory's 0140h after JNZ.
#[test]
fn a_jump_followed_by_0x40h_or_0x50h_faults() {
    let after_jnz = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #1, r6
         dec r6
         jnz skip
         .word 0x0140
     skip:
         jmp ."
    ));
    assert!(after_jnz.contains("CPU40"), "{after_jnz}");
    let after_jmp = unpredictable(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "jmp skip
         .word 0x0f50
     skip:
         jmp ."
    ));
    assert!(after_jmp.contains("CPU40"), "{after_jmp}");
}

/// Another word after a jump, 0141h, is no erratum.
#[test]
fn a_jump_followed_by_another_word_runs() {
    run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "jmp skip
         .word 0x0141
     skip:
         jmp ."
    ));
}

/// CPU46: "When the POPM assembly instruction is executed, the last Stack
/// Pointer increment is followed by an unintended read access to the
/// memory. If this read access is performed on vacant memory, the VMAIFG
/// will be set", as POPM up to the top of RAM, 3000h, does. POP does not.
#[test]
fn popm_up_to_the_top_of_ram_sets_vmaifg() {
    let popm = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x2ffe, sp
         mov #5, &0x2ffe
         popm.w #1, r5
         mov &0x0102, r6
         jmp ."
    ));
    assert_eq!((r(&popm, 5), r(&popm, 6) & 0x08), (5, 0x08));
    let pop = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x2ffe, sp
         mov #5, &0x2ffe
         pop r5
         mov &0x0102, r6
         jmp ."
    ));
    assert_eq!((r(&pop, 5), r(&pop, 6) & 0x08), (5, 0));
}
