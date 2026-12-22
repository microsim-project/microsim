//! Self-programming on the ATmega16U2, from Atmel-7799E chapter 23: its pages
//! and sections, and what differs from the ATmega2560.

use microsim_asm::avr_asm;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::Segment;

use super::{PeripheralFault, T_SPM, T_SPM_CYCLES, step_to};
use crate::atmega16u2::{Standalone, device};
use crate::mega::Stop;
use crate::testing::{Board, elf_flash, in_peripheral, in_u1, run_to_halt};

/// The byte address of the boot loader section with BOOTSZ at 11, 256 words
/// (table 23-11).
const BOOT: u32 = 0x3E00;

/// The byte address of the first page of the NRWW section (table 23-12).
const NRWW: u32 = 0x3000;

/// The chip with the program of an ELF file in a boot loader section of 256
/// words, where it starts, and with the lock byte `lock`.
fn in_boot(elf: &[u8], lock: u8) -> Standalone {
    let mut mcu = Board::new(device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .fuse("BOOTSZ", 0b11)
        .program("BOOTRST")
        .skip_start_up()
        .param("tSPM", T_SPM)
        .unwrap()
        .build()
        .unwrap();
    let segments = [
        Segment { addr: BOOT, data: elf_flash(elf) },
        Segment { addr: 0x83_0000, data: vec![lock] },
    ];
    mcu.load(&segments).unwrap();
    mcu
}

/// Set Z to the byte address `z`.
fn set_z(mcu: &mut Standalone, z: u32) {
    [mcu.cpu.r[30], mcu.cpu.r[31]] = (z as u16).to_le_bytes();
}

/// Erase the page at Z, load the words 0x1234 and 0xABCD at the page's second
/// and last, write the page and enable the RWW section again. SPMCSR after the
/// erase started is in r20.
const PROGRAM_A_PAGE: &[u8] = avr_asm!(
    mcu = "atmega16u2",
    "
        ldi r24, 0x03           ; PGERS | SPMEN
        out SPMCSR, r24
        spm
        in r20, SPMCSR
        ldi r16, 0x34
        mov r0, r16
        ldi r16, 0x12
        mov r1, r16
        ldi r24, 0x01           ; SPMEN
        ori r30, 2
        rcall do_spm
        ldi r16, 0xCD
        mov r0, r16
        ldi r16, 0xAB
        mov r1, r16
        ori r30, 126
        rcall do_spm
        andi r30, 0x80
        ldi r24, 0x05           ; PGWRT | SPMEN
        rcall do_spm
        ldi r24, 0x11           ; RWWSRE | SPMEN
        rcall do_spm
    done:
        rjmp done
    do_spm:
        in r16, SPMCSR
        sbrc r16, 0             ; SPMEN
        rjmp do_spm
        out SPMCSR, r24
        spm
        ret
    "
);

/// Table 23-13: Z13:Z7 select the page and Z6:Z1 the word in it. The erase and
/// the write change the page's 64 words and none beside them, in the first
/// page, the RWW section's last and the NRWW section's first. Table 23-7: each
/// takes tSPM.
#[test]
fn a_page_of_64_words_is_erased_and_written() {
    for page in [0, 0x200, NRWW - 0x80, NRWW] {
        let mut mcu = in_boot(PROGRAM_A_PAGE, 0xFF);
        mcu.mem.load_flash(0, &[0; BOOT as usize]).unwrap();
        set_z(&mut mcu, page);
        let cycles = run_to_halt(&mut mcu);
        for word in 0..BOOT / 2 {
            let expected = match word.checked_sub(page / 2) {
                Some(1) => 0x1234,
                Some(63) => 0xABCD,
                Some(0..64) => 0xFFFF,
                _ => 0,
            };
            assert_eq!(mcu.mem.flash_word(word), Some(expected), "{page:#x}: word {word:#x}");
        }
        assert!((2 * T_SPM_CYCLES..2 * T_SPM_CYCLES + 200).contains(&cycles), "{cycles}");
    }
}

/// Table 23-1: the CPU runs on during an erase in the RWW section, whose last
/// page is at 0x2F80, and reads SPMEN and PGERS, and RWWSB, as set. It is
/// halted during one in the NRWW section, from 0x3000 (table 23-12).
#[test]
fn only_an_erase_in_the_nrww_section_halts_the_cpu() {
    for (page, spmcsr, halted) in [(NRWW - 0x80, 0x43, false), (NRWW, 0, true)] {
        let mut mcu = in_boot(PROGRAM_A_PAGE, 0xFF);
        set_z(&mut mcu, page);
        // The instruction after the IN that reads SPMCSR.
        let cycles = step_to(&mut mcu, BOOT / 2 + 4);
        assert_eq!(mcu.cpu.r[20], spmcsr, "{page:#x}");
        assert_eq!(cycles >= T_SPM_CYCLES, halted, "{page:#x} took {cycles} cycles");
    }
}

/// Do the SPM of SPMCSR = r24 at Z, and wait until it is over.
const SPM: &[u8] = avr_asm!(
    mcu = "atmega16u2",
    "
        mov r0, r16
        mov r1, r16
        out SPMCSR, r24
        spm
    wait:
        in r17, SPMCSR
        sbrc r17, 0
        rjmp wait
    done:
        rjmp done
    "
);

/// The outcome of [`SPM`] with `command`, `z` and the lock byte `lock`.
fn spm(command: u8, z: u32, lock: u8) -> (Standalone, Result<Stop, Fault>) {
    let mut mcu = in_boot(SPM, lock);
    mcu.cpu.r[24] = command;
    set_z(&mut mcu, z);
    let stop = mcu.run(1_000_000);
    (mcu, stop)
}

/// Section 23.8.3: "Other bits in the Z-pointer must be written to zero during
/// this operation": Z6:Z0, and Z15:Z14, beyond the flash. Section 23.8.1 has
/// them ignored in a page erase.
#[test]
fn a_page_write_faults_with_a_bit_of_z_set_outside_the_page_address() {
    let below = "a page write with Z not zero below the page";
    let beyond = "a page write with Z beyond the flash";
    for (z, what) in [(0x202, below), (0x240, below), (0x4200, beyond), (0x8200, beyond)] {
        let fault = in_peripheral("SPM", PeripheralFault::Undefined { what });
        assert_eq!(spm(0x05, z, 0xFF).1, Err(in_u1("ATmega16U2", fault)), "{z:#x}");
        assert_eq!(spm(0x03, z, 0xFF).1, Ok(Stop::Halted), "{z:#x}");
    }
}

/// Section 23.8.7: "The only accessible Lock bits are the Boot Lock bits", bits
/// 5 to 2 of R0. LB stays as it was with R0 all zeros.
#[test]
fn spm_with_blbset_programs_only_the_boot_lock_bits() {
    let mut mcu = in_boot(SET_LOCKS, 0xFF);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0xC3);
}

/// Program the lock bits with R0 = 0, then read them into r20.
const SET_LOCKS: &[u8] = avr_asm!(
    mcu = "atmega16u2",
    "
        ldi r31, 0
        ldi r30, 1
        clr r0
        ldi r24, 0x09           ; BLBSET | SPMEN
        out SPMCSR, r24
        spm
    wait:
        in r17, SPMCSR
        sbrc r17, 0
        rjmp wait
        out SPMCSR, r24
        lpm r20, Z
    done:
        rjmp done
    "
);

/// Table 25-1: the chip is shipped with BLB11 programmed, and table 23-3 has
/// SPM not write to the boot loader section then. The application section is
/// free.
#[test]
fn a_shipped_chip_does_not_write_its_boot_loader_section() {
    let shipped = 0xEC;
    let what = "an SPM erase or write of a section that the boot lock bits protect";
    let locked = in_u1("ATmega16U2", ComponentFault::Undefined { what });
    assert_eq!(spm(0x03, 0x3F80, shipped).1, Err(locked));
    assert_eq!(spm(0x03, 0x3D80, shipped).1, Ok(Stop::Halted));
}

/// Read the row that SPMCSR = r24 selects. With SIGRD, 0, 2 and 4 of it into
/// r16, r18 and r19. Otherwise 0 to 3 into r16 to r19.
const READ_ROW: &[u8] = avr_asm!(
    mcu = "atmega16u2",
    "
        clr r31
        clr r30
        out SPMCSR, r24
        lpm r16, Z
        ldi r30, 2
        out SPMCSR, r24
        lpm r18, Z
        ldi r30, 4
        cpi r24, 0x21
        breq third
        ldi r30, 1
        out SPMCSR, r24
        lpm r17, Z
        ldi r30, 3
    third:
        out SPMCSR, r24
        lpm r19, Z
    done:
        rjmp done
    "
);

/// Section 23.8.9: with BLBSET and SPMEN, LPM reads the low fuse byte at 0, the
/// lock bits at 1, the extended fuse byte at 2 and the high one at 3. They are
/// the board's: the low byte all unprogrammed, HWBE and BODLEVEL as shipped,
/// and SPIEN and BOOTRST programmed.
#[test]
fn lpm_reads_the_fuses_and_lock_bits_after_blbset() {
    let mut mcu = in_boot(READ_ROW, 0xEF);
    mcu.cpu.r[24] = 0x09;
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[16..20], [0xFF, 0xEF, 0xF4, 0xDE]);
}

/// Section 23.8.10 and tables 23-6 and 25-6: with SIGRD and SPMEN, LPM reads
/// the signature bytes 0x1E, 0x94 and 0x89 at 0, 2 and 4.
#[test]
fn lpm_reads_the_signature_after_sigrd() {
    let mut mcu = in_boot(READ_ROW, 0xFF);
    mcu.cpu.r[24] = 0x21;
    run_to_halt(&mut mcu);
    assert_eq!([mcu.cpu.r[16], mcu.cpu.r[18], mcu.cpu.r[19]], [0x1E, 0x94, 0x89]);
}

/// Read the signature row at Z.
const READ_SIGNATURE_ROW: &[u8] = avr_asm!(
    mcu = "atmega16u2",
    "
        ldi r24, 0x21           ; SIGRD | SPMEN
        out SPMCSR, r24
        lpm r20, Z
    done:
        rjmp done
    "
);

/// Table 23-6: the unique serial number is "From 0x000E to 0x0018", eleven
/// addresses, and section 23.8.10 gives it ten bytes. It has no model, so
/// reading it faults, and "All other addresses are reserved".
#[test]
fn reading_the_unique_serial_number_faults() {
    let serial = ComponentFault::Unmodelled {
        what: "a read of the unique serial number in the signature row",
    };
    let reserved = ComponentFault::Undefined {
        what: "a read of a reserved address of the fuses, lock bits or signature",
    };
    for (z, fault) in [(0x0D, &reserved), (0x0E, &serial), (0x18, &serial), (0x19, &reserved)] {
        let mut mcu = in_boot(READ_SIGNATURE_ROW, 0xFF);
        set_z(&mut mcu, z);
        assert_eq!(mcu.run(1000), Err(in_u1("ATmega16U2", fault.clone())), "{z:#x}");
    }
}
