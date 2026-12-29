//! Self-programming on the chips with pages of 64 words, from Atmel-7799E
//! chapter 23 for the ATmega16U2, and chapter 27 of Atmel-7766J for the
//! ATmega32U4, DS40002061B for the ATmega328P and DS40002065A for the
//! ATmega168P: their pages and sections, and what differs from the ATmega2560.
//!
//! The programs are assembled for the ATmega16U2 and run on all: they touch
//! only SPMCSR, which is at 0x37 of the I/O space on each.

use microsim_asm::avr_asm;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::Segment;

use super::{EEPROM_WRITE_WHILE_LOADING, PeripheralFault, T_SPM, T_SPM_CYCLES, step_to};
use crate::device::Device;
use crate::mega::{Config, Standalone, Stop, UNIQUE_ID};
use crate::testing::{Board, elf_flash, in_peripheral, in_u1, run_to_halt};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega328p};

/// A chip under test, with its addresses in bytes.
struct Chip {
    name: &'static str,
    device: fn() -> &'static Device,
    /// The BOOTSZ that makes the boot loader section 256 words.
    bootsz: u8,
    /// Where that section starts.
    boot: u32,
    /// The first page of the NRWW section.
    nrww: u32,
    signature: [u8; 3],
    /// The low, extended and high fuse bytes of [`in_boot`]'s board.
    fuses: [u8; 3],
    /// The lock byte once SPM has programmed all the lock bits it can.
    locked: u8,
}

/// Atmel-7799E tables 23-11, 23-12 and 25-6. The fuses are those of tables 25-3
/// to 25-5: the low byte all unprogrammed, HWBE and BODLEVEL as shipped, and
/// SPIEN and BOOTRST programmed.
const ATMEGA16U2: Chip = Chip {
    name: "ATmega16U2-AU",
    device: atmega16u2::device,
    bootsz: 0b11,
    boot: 0x3E00,
    nrww: 0x3000,
    signature: [0x1E, 0x94, 0x89],
    fuses: [0xFF, 0xF4, 0xDE],
    locked: 0xC3,
};

/// Atmel-7766J tables 27-8 and 27-9, and section 28.3. The fuses are those of
/// tables 28-3 to 28-5, as on the ATmega16U2 but with JTAGEN programmed.
const ATMEGA32U4: Chip = Chip {
    name: "ATmega32U4-AU",
    device: atmega32u4::device,
    bootsz: 0b11,
    boot: 0x7E00,
    nrww: 0x7000,
    signature: [0x1E, 0x95, 0x87],
    fuses: [0xFF, 0xF3, 0x9E],
    locked: 0xC3,
};

/// DS40002061B tables 27-13, 27-14 and 28-10. The fuses are those of tables
/// 28-6, 28-8 and 28-9: the low byte all unprogrammed, BODLEVEL as shipped,
/// and SPIEN and BOOTRST programmed.
const ATMEGA328P: Chip = Chip {
    name: "ATmega328P-AU",
    device: atmega328p::device,
    bootsz: 0b11,
    boot: 0x7E00,
    nrww: 0x7000,
    signature: [0x1E, 0x95, 0x0F],
    fuses: [0xFF, 0xFF, 0xDE],
    locked: 0xC0,
};

/// DS40002065A tables 27-10, 27-11, 28-8 and 28-5 to 28-7. The fuses are as on
/// the ATmega328P, but BOOTSZ and BOOTRST are in the extended byte, and
/// BODLEVEL in the high one.
const ATMEGA168P: Chip = Chip {
    name: "ATmega168P-20AU",
    device: atmega168p::device,
    bootsz: 0b10,
    boot: 0x3E00,
    nrww: 0x3800,
    signature: [0x1E, 0x94, 0x0B],
    fuses: [0xFF, 0xFC, 0xDF],
    locked: 0xC0,
};

const CHIPS: [Chip; 4] = [ATMEGA16U2, ATMEGA32U4, ATMEGA328P, ATMEGA168P];

/// The chip with the program of an ELF file in a boot loader section of 256
/// words, where it starts, and with the lock byte `lock`.
fn in_boot(chip: &Chip, elf: &[u8], lock: u8) -> Standalone {
    let mut mcu = Board::new((chip.device)())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .fuse("BOOTSZ", chip.bootsz)
        .program("BOOTRST")
        .skip_start_up()
        .param("tSPM", T_SPM)
        .unwrap()
        .build()
        .unwrap();
    let segments = [
        Segment { addr: chip.boot, data: elf_flash(elf) },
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

/// Atmel-7799E table 23-13, Atmel-7766J table 27-10, DS40002061B table 27-15
/// and DS40002065A table 27-12: Z from bit 7 selects the page and Z6:Z1 the
/// word in it. The erase and the write change the page's 64 words and none
/// beside them, in the first page, the RWW section's last and the NRWW
/// section's first. Tables 23-7, 27-7, 27-6 and 27-6: each takes tSPM.
///
/// Atmel-7766J's table has PAGEMSB as 6 and ZPAGEMSB as Z7, which would be 128
/// words, but its text, PCWORD, PCPAGE and table 28-11 all have 64.
#[test]
fn a_page_of_64_words_is_erased_and_written() {
    for chip in CHIPS {
        for page in [0, 0x200, chip.nrww - 0x80, chip.nrww] {
            let mut mcu = in_boot(&chip, PROGRAM_A_PAGE, 0xFF);
            mcu.mem.flash_load(0, &vec![0; chip.boot as usize]).unwrap();
            set_z(&mut mcu, page);
            let cycles = run_to_halt(&mut mcu);
            for word in 0..chip.boot / 2 {
                let expected = match word.checked_sub(page / 2) {
                    Some(1) => 0x1234,
                    Some(63) => 0xABCD,
                    Some(0..64) => 0xFFFF,
                    _ => 0,
                };
                let found = mcu.mem.flash_word(word);
                assert_eq!(found, Some(expected), "{}: {page:#x}: word {word:#x}", chip.name);
            }
            assert!((2 * T_SPM_CYCLES..2 * T_SPM_CYCLES + 200).contains(&cycles), "{cycles}");
        }
    }
}

/// Atmel-7799E table 23-1, and table 27-1 of the others: the CPU runs on during
/// an erase in the RWW section, here of its last page, and reads SPMEN and
/// PGERS, and RWWSB, as set. It is halted during one in the NRWW section, here
/// of its first page (Atmel-7799E table 23-12, Atmel-7766J table 27-9,
/// DS40002061B table 27-14 and DS40002065A table 27-11).
#[test]
fn only_an_erase_in_the_nrww_section_halts_the_cpu() {
    for chip in CHIPS {
        for (page, spmcsr, halted) in [(chip.nrww - 0x80, 0x43, false), (chip.nrww, 0, true)] {
            let mut mcu = in_boot(&chip, PROGRAM_A_PAGE, 0xFF);
            set_z(&mut mcu, page);
            // The instruction after the IN that reads SPMCSR.
            let cycles = step_to(&mut mcu, chip.boot / 2 + 4);
            assert_eq!(mcu.cpu.r[20], spmcsr, "{}: {page:#x}", chip.name);
            assert_eq!(cycles >= T_SPM_CYCLES, halted, "{}: {page:#x}", chip.name);
        }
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
fn spm(chip: &Chip, command: u8, z: u32, lock: u8) -> Result<Stop, Fault> {
    let mut mcu = in_boot(chip, SPM, lock);
    mcu.cpu.r[24] = command;
    set_z(&mut mcu, z);
    mcu.run(1_000_000)
}

/// Atmel-7799E section 23.8.3, Atmel-7766J section 27.7.3, and section 27.8.3
/// of DS40002061B and DS40002065A: "Other bits in the Z-pointer must be written
/// to zero during this operation": Z6:Z0, and those beyond the flash, Z15:Z14
/// on the ATmega16U2 and ATmega168P, and Z15 on the ATmega32U4 and ATmega328P.
/// Sections 23.8.1, 27.7.1 and 27.8.1 have them ignored in a page erase.
///
/// The note of DS40002061B table 27-15 has Z15 "always ignored", and that of
/// DS40002065A table 27-12 Z15:Z14. The page write faults there all the same,
/// as firmware that sets them breaks the rule of section 27.8.3.
#[test]
fn a_page_write_faults_with_a_bit_of_z_set_outside_the_page_address() {
    let below = "a page write with Z not zero below the page";
    let beyond = "a page write with Z beyond the flash";
    let cases = [
        (&ATMEGA16U2, 0x202, below),
        (&ATMEGA16U2, 0x240, below),
        (&ATMEGA16U2, 0x4200, beyond),
        (&ATMEGA16U2, 0x8200, beyond),
        (&ATMEGA32U4, 0x202, below),
        (&ATMEGA32U4, 0x240, below),
        (&ATMEGA32U4, 0x8200, beyond),
        (&ATMEGA328P, 0x202, below),
        (&ATMEGA328P, 0x240, below),
        (&ATMEGA328P, 0x8200, beyond),
        (&ATMEGA168P, 0x202, below),
        (&ATMEGA168P, 0x240, below),
        (&ATMEGA168P, 0x4200, beyond),
        (&ATMEGA168P, 0x8200, beyond),
    ];
    for (chip, z, what) in cases {
        let fault = in_peripheral("SPM", PeripheralFault::Undefined { what });
        let name = chip.name;
        assert_eq!(spm(chip, 0x05, z, 0xFF), Err(in_u1(name, fault)), "{name}: {z:#x}");
        assert_eq!(spm(chip, 0x03, z, 0xFF), Ok(Stop::Halted), "{name}: {z:#x}");
    }
    for chip in [ATMEGA32U4, ATMEGA328P] {
        assert_eq!(spm(&chip, 0x05, 0x4200, 0xFF), Ok(Stop::Halted), "{}", chip.name);
    }
}

/// Atmel-7799E section 23.8.7 and Atmel-7766J section 27.7.7: "The only
/// accessible Lock bits are the Boot Lock bits", bits 5 to 2 of R0. LB stays as
/// it was with R0 all zeros. Section 27.8.7 of DS40002061B and DS40002065A sets
/// "the Boot Loader Lock bits and general Lock Bits", bits 5 to 0.
#[test]
fn spm_with_blbset_programs_the_lock_bits_that_the_chip_lets_it() {
    for chip in CHIPS {
        let mut mcu = in_boot(&chip, SET_LOCKS, 0xFF);
        run_to_halt(&mut mcu);
        assert_eq!(mcu.cpu.r[20], chip.locked, "{}", chip.name);
    }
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

/// Atmel-7799E table 25-1 and Atmel-7766J table 28-1: the chips are shipped
/// with BLB11 programmed, and tables 23-3 and 27-3 have SPM not write to the
/// boot loader section then. The application section is free.
#[test]
fn a_shipped_chip_does_not_write_its_boot_loader_section() {
    let what = "an SPM erase or write of a section that the boot lock bits protect";
    for chip in [ATMEGA16U2, ATMEGA32U4] {
        let shipped = (chip.device)().locks[0].shipped;
        let locked = in_u1(chip.name, ComponentFault::Undefined { what });
        assert_eq!(spm(&chip, 0x03, chip.boot + 0x180, shipped), Err(locked));
        assert_eq!(spm(&chip, 0x03, chip.boot - 0x80, shipped), Ok(Stop::Halted));
    }
}

/// DS40002061B and DS40002065A table 28-1: the ATmega328P and ATmega168P are
/// shipped with all lock bits unprogrammed, and table 27-3 has "No restrictions
/// for SPM or LPM accessing the Boot Loader section" then.
#[test]
fn a_shipped_atmega328p_or_atmega168p_writes_its_boot_loader_section() {
    for chip in [ATMEGA328P, ATMEGA168P] {
        let shipped = (chip.device)().locks[0].shipped;
        for page in [chip.boot + 0x180, chip.boot - 0x80] {
            assert_eq!(spm(&chip, 0x03, page, shipped), Ok(Stop::Halted), "{}", chip.name);
        }
    }
}

/// Atmel-7799E section 23.8.2, Atmel-7766J section 27.7.2, and section 27.8.2
/// of DS40002061B and DS40002065A: "If the EEPROM is written in the middle of
/// an SPM Page Load operation, all data loaded will be lost", other than on the
/// ATmega2560. The page is then written with none of it.
#[test]
fn words_loaded_before_an_eeprom_write_are_lost() {
    for chip in CHIPS {
        let mut mcu = in_boot(&chip, EEPROM_WRITE_WHILE_LOADING, 0xFF);
        run_to_halt(&mut mcu);
        assert_eq!(mcu.mem.flash_word(0x100), Some(0xFFFF), "{}", chip.name);
    }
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

/// Atmel-7799E section 23.8.9, Atmel-7766J section 27.7.9, and section 27.8.9
/// of DS40002061B and DS40002065A: with BLBSET and SPMEN, LPM reads the low
/// fuse byte at 0, the lock bits at 1, the extended fuse byte at 2 and the high
/// one at 3.
#[test]
fn lpm_reads_the_fuses_and_lock_bits_after_blbset() {
    for chip in CHIPS {
        let mut mcu = in_boot(&chip, READ_ROW, 0xEF);
        mcu.cpu.r[24] = 0x09;
        run_to_halt(&mut mcu);
        let [low, extended, high] = chip.fuses;
        assert_eq!(mcu.cpu.r[16..20], [low, 0xEF, extended, high], "{}", chip.name);
    }
}

/// Atmel-7799E table 23-6, Atmel-7766J table 27-6, and table 27-5 of
/// DS40002061B and DS40002065A: with SIGRD and SPMEN, LPM reads the signature
/// bytes at 0, 2 and 4.
///
/// DS40002065A section 27.9.1 has bit 5 of SPMCSR, SIGRD, reserved on the
/// ATmega168P and "always read as zero". Its section 27.8.10 reads the
/// signature with it all the same, and the ATDF has the bit.
#[test]
fn lpm_reads_the_signature_after_sigrd() {
    for chip in CHIPS {
        let mut mcu = in_boot(&chip, READ_ROW, 0xFF);
        mcu.cpu.r[24] = 0x21;
        run_to_halt(&mut mcu);
        let read = [mcu.cpu.r[16], mcu.cpu.r[18], mcu.cpu.r[19]];
        assert_eq!(read, chip.signature, "{}", chip.name);
    }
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

/// What `chip` reads from `z` in the signature row.
fn signature_row(config: Config, z: u32) -> u8 {
    let mut mcu = Board::from(config).crystal(16_000_000).skip_start_up().build().unwrap();
    mcu.mem.flash_load(0, &elf_flash(READ_SIGNATURE_ROW)).unwrap();
    set_z(&mut mcu, z);
    mcu.run(1000).unwrap();
    mcu.cpu.r[20]
}

/// Atmel-7799E section 23.8.10: the ATmega16U2 "includes a unique 10 bytes
/// serial number located in the signature row", from 0x0E (table 23-6).
///
/// Atmel-7766J table 27-6 has these addresses "reserved for future use" on the
/// ATmega32U4, but one on a Pro Micro board has ten bytes there, between
/// addresses that read 0xFF. LUFA reads them as a serial number.
#[test]
fn the_unique_serial_number_is_the_one_the_chip_is_built_with() {
    let id = [0xF0, 0xE1, 0xD2, 0xC3, 0xB4, 0xA5, 0x96, 0x87, 0x78, 0x69];
    for chip in [&ATMEGA16U2, &ATMEGA32U4] {
        let config = Config::new((chip.device)()).unique_id(&id).unwrap();
        for (z, byte) in (0x0E..).zip(id) {
            assert_eq!(signature_row(config.clone(), z), byte, "{}, {z:#x}", chip.name);
        }
    }
}

#[test]
fn without_a_choice_the_unique_serial_number_is_the_same_in_every_run() {
    let config = Config::new((ATMEGA16U2.device)());
    for (z, byte) in (0x0E..).zip(UNIQUE_ID) {
        assert_eq!(signature_row(config.clone(), z), byte, "{z:#x}");
    }
}

#[test]
fn a_unique_serial_number_the_chip_cannot_have_is_refused() {
    let why = Config::new((ATMEGA16U2.device)()).unique_id(&[0; 11]).unwrap_err();
    assert_eq!(why.to_string(), "the unique ID of the ATmega16U2 has 10 bytes, not 11");
    let why = Config::new((ATMEGA328P.device)()).unique_id(&[0; 10]).unwrap_err();
    assert_eq!(why.to_string(), "the ATmega328P has no unique ID");
}

/// Atmel-7799E table 23-6: the ATmega16U2's unique serial number is "From
/// 0x000E to 0x0018", eleven addresses, and section 23.8.10 gives it ten bytes,
/// so the last address faults. "All other addresses are reserved", and table
/// 27-5 of DS40002061B and DS40002065A has no serial number on the ATmega328P
/// and ATmega168P.
#[test]
fn reading_the_signature_row_beyond_the_serial_number_faults() {
    let eleventh = ComponentFault::Unmodelled {
        what: "a read of the eleventh address of the unique serial number, which has ten bytes",
    };
    let reserved = ComponentFault::Undefined {
        what: "a read of a reserved address of the fuses, lock bits or signature",
    };
    let cases = [
        (&ATMEGA16U2, 0x0D, &reserved),
        (&ATMEGA16U2, 0x18, &eleventh),
        (&ATMEGA16U2, 0x19, &reserved),
        (&ATMEGA32U4, 0x0D, &reserved),
        (&ATMEGA32U4, 0x18, &reserved),
        (&ATMEGA328P, 0x0E, &reserved),
        (&ATMEGA168P, 0x0E, &reserved),
    ];
    for (chip, z, fault) in cases {
        let mut mcu = in_boot(chip, READ_SIGNATURE_ROW, 0xFF);
        set_z(&mut mcu, z);
        assert_eq!(mcu.run(1000), Err(in_u1(chip.name, fault.clone())), "{z:#x}");
    }
}
