//! Vacant memory, the system NMI and the JTAG mailbox of the MSP430FR2433,
//! through firmware. SLAU445I sections 1.3.1, 1.3.2, 1.9.2 and 1.10, and
//! SLASE59F table 6-9.
//!
//! SFRIE1 is at 0100h and SFRIFG1 at 0102h, with VMAIE and VMAIFG as bit 3,
//! JMBINIE and JMBINIFG as bit 6, and JMBOUTIE and JMBOUTIFG as bit 7.
//! SYSJMBC is at 0146h, SYSJMBI0 at 0148h, SYSJMBO0 at 014Ch and SYSJMBO1 at
//! 014Eh, and SYSSNIV at 015Ch. The system NMI's vector is 62, at 0FFFCh.
//! Nothing is between RAM's end at 3000h and the FRAM's start at 0C400h,
//! SLASE59F table 6-23: vacant memory. Each program first holds the
//! watchdog.

use microsim_asm::msp430_asm;
use microsim_core::sim::Stop;
use microsim_core::{ComponentFault, PeripheralFault};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{MAX_CYCLES, config, load, named, of_u1, r};

/// The chip after it ran `elf` for the tests' cycles.
fn ran(elf: &[u8]) -> Standalone {
    let mut mcu = load(config(), elf);
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    mcu
}

/// The fault that `elf` stops with.
fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(load(config(), elf).run(MAX_CYCLES).unwrap_err())
}

/// "Reads from vacant memory result in the value 3FFFh", SLAU445I section
/// 1.9.2, "driven on the data bus", table 1-6, note 2: a byte read gives
/// the byte its address selects. The read sets VMAIFG, which SFRIFG1 shows
/// with OFIFG and JMBOUTIFG, as after a reset.
#[test]
fn a_read_of_vacant_memory_gives_3fffh_and_sets_vmaifg() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x0102, r4
         mov &0x8000, r5
         mov.b &0x8000, r6
         mov.b &0x8001, r7
         mov &0x0102, r8
         jmp ."
    ));
    assert_eq!([4, 5, 6, 7, 8].map(|n| r(&mcu, n)), [0x0082, 0x3FFF, 0xFF, 0x3F, 0x008A]);
}

/// A write to vacant memory is an access to it too, and changes nothing.
#[test]
fn a_write_to_vacant_memory_sets_vmaifg() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x1234, &0x3000
         mov &0x0102, r5
         mov &0x3000, r6
         jmp ."
    ));
    assert_eq!((r(&mcu, 5) & 0x08, r(&mcu, 6)), (0x08, 0x3FFF));
}

/// "In the case of a fetch, this is taken as JMP $", SLAU445I section 1.9.2:
/// the core stays at the address. The fetch sets VMAIFG, and with VMAIE set
/// it requests the system NMI, whose handler finds 12h in SYSSNIV, SLASE59F
/// table 6-9, and returns to the address.
#[test]
fn a_fetch_from_vacant_memory_is_jmp_dollar_and_requests_the_system_nmi() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         bic.b #0x80, &0x0102
         bis.b #0x08, &0x0100
         br #0x8000
snmi:
         mov &0x015c, r6
         bic.b #0x08, &0x0100
         inc r7
         reti
         .section .vectors, \"a\"
         .space 2 * 62
         .word snmi
         "
    ));
    assert_eq!((r(&mcu, 6), r(&mcu, 7)), (0x12, 1));
    assert_eq!(mcu.cpu.cpu.registers().pc(), 0x8000);
}

/// "Fetch accesses from vacant peripheral space result in a PUC", SLAU445I
/// section 1.9.2: SYSRSTIV gives 1Eh, "Peripheral area fetch (PUC)".
#[test]
fn a_fetch_from_the_peripherals_addresses_causes_a_puc() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x02, r5
         jne done
         br #0x0800
done:
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x1E);
}

/// "When an NMI interrupt is accepted, other NMIs of that level are
/// automatically disabled", SLAU445I section 1.3.1: a vacant access in the
/// system NMI's handler waits for its RETI. "Consecutive SNMIs ... allow the
/// main program to execute one instruction after the SNMI handler is
/// finished with a RETI instruction, before the SNMI handler is executed
/// again", section 1.3.2: R10 counts the main program's instructions, and
/// the second run of the handler finds one in R11.
#[test]
fn one_instruction_runs_between_two_consecutive_system_nmis() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         bic.b #0x80, &0x0102
         bis.b #0x08, &0x0100
         mov &0x8000, r5
loop:
         inc r10
         jmp loop
snmi:
         inc r8
         mov &0x015c, r6
         cmp #1, r8
         jne second
         mov &0x8000, r9
         reti
second:
         mov r10, r11
         bic.b #0x08, &0x0100
         reti
         .section .vectors, \"a\"
         .space 2 * 62
         .word snmi
         "
    ));
    assert_eq!([5, 6, 8, 11].map(|n| r(&mcu, n)), [0x3FFF, 0x12, 2, 1]);
}

/// SYSSNIV gives VMAIFG, 12h, ahead of JMBOUTIFG, 16h, SLASE59F table 6-9,
/// each read clearing the flag it gives. JMBOUTIFG is set after a reset,
/// SLAU445I figure 1-19.
#[test]
fn sysniv_gives_vmaifg_ahead_of_jmboutifg() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         mov &0x8000, r5
         bis.b #0x88, &0x0100
         jmp .
snmi:
         mov &0x015c, r6
         mov &0x015c, r7
         mov &0x015c, r8
         bic.b #0x88, &0x0100
         reti
         .section .vectors, \"a\"
         .space 2 * 62
         .word snmi
         "
    ));
    assert_eq!([6, 7, 8].map(|n| r(&mcu, n)), [0x12, 0x16, 0x00]);
}

/// "Writing to this register clears all pending system NMI flags",
/// SLAU445I table 1-21.
#[test]
fn a_write_to_sysniv_clears_the_system_nmi_s_flags() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x8000, r5
         mov #0, &0x015c
         mov &0x0102, r6
         jmp ."
    ));
    assert_eq!(r(&mcu, 6) & 0xC8, 0);
}

/// SYSJMBC is 000Ch after reset, JMBOUT0FG and JMBOUT1FG set, SLAU445I
/// figure 1-23. A message written to SYSJMBO0 as a word clears JMBOUT0FG,
/// and in 16-bit mode JMBOUTIFG, section 1.10.4. No debugger reads it, so
/// both stay clear. SYSJMBI0 reads 0, as no debugger sends one.
#[test]
fn a_word_written_to_sysjmbo0_clears_jmbout0fg_and_jmboutifg() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x0146, r4
         mov #0x1234, &0x014c
         mov &0x0146, r5
         mov &0x0102, r6
         mov &0x014c, r7
         mov &0x0148, r8
         jmp ."
    ));
    assert_eq!([4, 5, 7, 8].map(|n| r(&mcu, n)), [0x000C, 0x0008, 0x1234, 0]);
    assert_eq!(r(&mcu, 6) & 0x80, 0);
}

/// JMBOUT0FG "is cleared automatically when a message is written to the
/// upper byte of SYSJMBO0 or as word access", SLAU445I table 1-15: a write
/// to the lower byte leaves it set.
#[test]
fn a_byte_written_to_the_lower_byte_of_sysjmbo0_sends_nothing() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0x34, &0x014c
         mov &0x0146, r5
         mov.b #0x12, &0x014d
         mov &0x0146, r6
         mov &0x014c, r7
         jmp ."
    ));
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x000C, 0x0008, 0x1234]);
}

/// "In 32-bit mode, JMBOUTIFG is cleared automatically when data is written
/// to both SYSJMBO0 and SYSJMBO1", SLAU445I section 1.10.4.
#[test]
fn in_32_bit_mode_jmboutifg_clears_once_both_messages_are_written() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis #0x10, &0x0146
         mov #1, &0x014c
         mov &0x0102, r5
         mov #2, &0x014e
         mov &0x0102, r6
         mov &0x0146, r7
         jmp ."
    ));
    assert_eq!((r(&mcu, 5) & 0x80, r(&mcu, 6) & 0x80, r(&mcu, 7)), (0x80, 0, 0x0010));
}

/// JMBOUTIFG is set after a reset, so JMBOUTIE requests the system NMI at
/// once, whose handler finds 16h in SYSSNIV, SLASE59F table 6-9.
#[test]
fn jmboutie_after_a_reset_requests_the_system_nmi() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x3000, sp
         bis.b #0x80, &0x0100
         jmp .
snmi:
         mov &0x015c, r6
         reti
         .section .vectors, \"a\"
         .space 2 * 62
         .word snmi
         "
    ));
    assert_eq!(r(&mcu, 6), 0x16);
}

/// SLAU445I figure 1-23 has JMBOUT0FG and JMBOUT1FG as `r-(1)`, read-only,
/// and table 1-15 as "RW": a write that changes them is undefined.
#[test]
fn a_write_that_changes_jmbout0fg_is_undefined() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #0x04, &0x0146
         jmp ."
    );
    let what = "a write that changes JMBOUT0FG or JMBOUT1FG, which SLAU445I figure 1-23 has \
                read-only and table 1-15 \"RW\"";
    assert_eq!(fault(elf), named("SYS", PeripheralFault::Undefined { what }));
}

/// JMBIN0FG is set when a debugger's message comes, SLAU445I table 1-15, and
/// the JTAG mailbox has none.
#[test]
fn setting_jmbin0fg_in_firmware_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis #0x01, &0x0146
         jmp ."
    );
    let what = "JMBIN0FG or JMBIN1FG set by firmware, as the JTAG mailbox has no debugger";
    assert_eq!(fault(elf), named("SYS", PeripheralFault::Unmodelled { what }));
}

/// JMBMODE is `-0`, reset by a PUC, and JMBOUT0FG `-(1)`, which only a POR
/// resets, SLAU445I figure 1-23. A wrong password to WDTCTL causes the PUC.
#[test]
fn a_puc_clears_jmbmode_and_keeps_jmbout0fg() {
    let mcu = ran(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         mov &0x0146, r6
         cmp #0x02, r5
         jne done
         bis #0x10, &0x0146
         mov #1, &0x014c
         mov #0, &0x01cc
done:
         jmp ."
    ));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x18, 0x0008));
}
