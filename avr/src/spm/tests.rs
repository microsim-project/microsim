//! Self-programming on the ATmega2560, from DS40002211A chapter 29. The
//! programs run from the boot loader section, as BOOTRST programmed has the
//! chip start there.

use microsim_asm::avr_asm;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_AVR, Segment, elf_parse};

use super::*;
use crate::atmega2560::device;
use crate::chip::{Avr, Image, Standalone, Stop};
use crate::testing::{Board, elf_flash, elf_load_for, in_peripheral, in_u1, run_to_halt};

mod attiny13;
mod one_section;
mod pages_of_64_words;

/// The byte address of the boot loader section with BOOTSZ at its default,
/// 4096 words (table 29-13).
const BOOT: u32 = 0x3E000;

/// The time that the tests pin tSPM to, and it in cycles of 16 MHz.
const T_SPM: Time = Time::from_ms(4);
const T_SPM_CYCLES: u64 = 64_000;

/// An ATmega2560 on a 16 MHz crystal, undivided, that starts in the boot
/// loader section, with tSPM pinned.
fn board() -> Board {
    Board::new(device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .program("BOOTRST")
        .skip_start_up()
        .param("tSPM", T_SPM)
        .unwrap()
}

/// The chip of [`board`] with the program of an ELF file in the boot loader
/// section.
fn in_boot(elf: &[u8]) -> Standalone {
    let mut mcu = board().build().unwrap();
    mcu.mem.flash_load(BOOT, &elf_flash(elf)).unwrap();
    mcu
}

/// Step until the program counter is at the word address `pc`, and return
/// the cycles then. A step may end with an instruction still waiting for the
/// chip, as an SPM does while the CPU is halted.
fn step_to(mcu: &mut Standalone, pc: u32) -> u64 {
    while mcu.cpu.pc != pc {
        mcu.step().unwrap();
    }
    mcu.cycles()
}

fn in_spm(fault: PeripheralFault) -> Fault {
    in_u1("ATmega2560-16AU", in_peripheral("SPM", fault))
}

/// Erase the page at byte 0x200, fill two words of the buffer, write the page
/// and enable the RWW section again, each with the routine of section 29.8.1,
/// which waits for SPMEN to clear first. Then read the page's first byte.
const PROGRAM_A_PAGE: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        ldi r30, lo8(0x200)
        ldi r31, hi8(0x200)
        ldi r24, 0x03           ; PGERS | SPMEN
        rcall do_spm
        ldi r16, 0x34
        mov r0, r16
        ldi r16, 0x12
        mov r1, r16
        ldi r24, 0x01           ; SPMEN
        rcall do_spm
        adiw r30, 2
        ldi r16, 0xCD
        mov r0, r16
        ldi r16, 0xAB
        mov r1, r16
        rcall do_spm
        sbiw r30, 2
        ldi r24, 0x05           ; PGWRT | SPMEN
        rcall do_spm
        ldi r24, 0x11           ; RWWSRE | SPMEN
        rcall do_spm
        lpm r20, Z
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

/// Sections 29.6.1 to 29.6.3: a page erase sets the page to 0xFFFF, the
/// words loaded into the temporary page buffer are written to it, and the
/// words that were not loaded stay erased.
#[test]
fn a_page_is_erased_and_written_from_the_temporary_page_buffer() {
    let mut mcu = in_boot(PROGRAM_A_PAGE);
    let page = 0x200 / 2;
    for word in 0..128 {
        mcu.mem.flash_load((page + word) * 2, &[0, 0]).unwrap();
    }
    run_to_halt(&mut mcu);
    let words: Vec<_> = (page..page + 4).map(|word| mcu.mem.flash_word(word).unwrap()).collect();
    assert_eq!(words, [0x1234, 0xABCD, 0xFFFF, 0xFFFF]);
    assert_eq!(mcu.mem.flash_word(page + 127), Some(0xFFFF));
    assert_eq!(mcu.cpu.r[20], 0x34);
}

/// Section 29.6.12: a page erase and a page write each take tSPM, which the
/// run draws between table 29-16's limits and the test pins.
#[test]
fn a_page_erase_and_a_page_write_each_take_tspm() {
    let mut mcu = in_boot(PROGRAM_A_PAGE);
    let cycles = run_to_halt(&mut mcu);
    assert!((2 * T_SPM_CYCLES..2 * T_SPM_CYCLES + 200).contains(&cycles), "{cycles}");
}

/// Section 29.7.1: RWWSB is set by a page erase or write, and section
/// 29.3.1: the RWW section cannot be read while it is busy. A read of it
/// faults, as "the software might end up in an unknown state".
#[test]
fn the_rww_section_cannot_be_read_while_rwwsb_is_set() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x03       ; PGERS | SPMEN
            out SPMCSR, r24
            spm
            in r20, SPMCSR
        wait:
            in r16, SPMCSR
            sbrc r16, 0
            rjmp wait
            in r21, SPMCSR
            lpm r22, Z
        done:
            rjmp done
        "
    ));
    let fault = ComponentFault::Undefined {
        what: "a read of the Read-While-Write section while RWWSB is set",
    };
    assert_eq!(mcu.run(1_000_000), Err(in_u1("ATmega2560-16AU", fault)));
    // SPMEN and PGERS while the erase is under way, and RWWSB after it.
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x43, 0x40));
}

/// Section 29.7.1: RWWSB is cleared by writing RWWSRE and SPMEN, after
/// which the RWW section reads again, and by a page load.
#[test]
fn rwwsb_is_cleared_by_rwwsre_or_a_page_load() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x03       ; PGERS | SPMEN
            rcall do_spm
            ldi r24, 0x11       ; RWWSRE | SPMEN
            rcall do_spm
            in r20, SPMCSR
            ldi r24, 0x03
            rcall do_spm
            ldi r24, 0x01       ; SPMEN
            rcall do_spm
            in r21, SPMCSR
        done:
            rjmp done
        do_spm:
            in r16, SPMCSR
            sbrc r16, 0
            rjmp do_spm
            out SPMCSR, r24
            spm
            ret
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, 0));
}

/// Section 29.7.1: "The RWW section cannot be re-enabled while the Flash is
/// busy with a page erase or a page write".
#[test]
fn rwwsre_does_nothing_while_the_flash_is_busy() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x03       ; PGERS | SPMEN
            out SPMCSR, r24
            spm
            ldi r24, 0x11       ; RWWSRE | SPMEN
            out SPMCSR, r24
            spm
        wait:
            in r16, SPMCSR
            sbrc r16, 0
            rjmp wait
            in r20, SPMCSR
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0x40);
}

/// Section 29.6.1: SPM must be executed "within four clock cycles after
/// writing SPMCSR". OUT writes at the end of its cycle, so three NOPs
/// between OUT and SPM are the most, as in Microchip's simulator core.
#[test]
fn spm_acts_within_four_cycles_of_the_write_of_spmcsr() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x03
            out SPMCSR, r24
            nop
            nop
            nop
            spm
            in r20, SPMCSR
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0x43, "three NOPs");
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x03
            out SPMCSR, r24
            nop
            nop
            nop
            nop
            spm
            in r20, SPMCSR
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0, "four NOPs");
}

/// Section 29.7.1: SPMEN and the command's bit clear "if no SPM
/// instruction is executed within four clock cycles". They read as set in
/// the four cycles after OUT.
#[test]
fn spmcsr_clears_four_cycles_after_its_write() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r24, 0x03
            out SPMCSR, r24
            in r20, SPMCSR
            nop
            nop
            in r21, SPMCSR
            in r22, SPMCSR
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]), (0x03, 0x03, 0));
}

/// Section 29.7.1: any other combination of the lower five bits "will have
/// no effect". SPMIE is kept.
#[test]
fn a_write_of_spmcsr_that_is_no_command_does_nothing() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x07       ; PGWRT | PGERS | SPMEN
            out SPMCSR, r24
            spm
            in r20, SPMCSR
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0);
    assert_eq!(mcu.mem.flash_word(0x100), Some(0xFFFF));
}

/// Section 29.2.1: SPM "can only be executed from the Boot Loader Section".
/// From the application section it does nothing.
#[test]
fn spm_from_the_application_section_does_nothing() {
    let mut mcu = board().unprogram("BOOTRST").build().unwrap();
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x03
            out SPMCSR, r24
            spm
            in r20, SPMCSR
        done:
            rjmp done
        "
    );
    mcu.mem.flash_load(0, &elf_flash(program)).unwrap();
    mcu.mem.flash_load(0x200, &[0, 0]).unwrap();
    run_to_halt(&mut mcu);
    assert_eq!(mcu.mem.flash_word(0x100), Some(0));
    assert_eq!(mcu.cpu.r[20], 0, "RWWSB");
}

/// DS40002198B section 6.112 does not give SPM's cycles. As in Microchip's
/// simulator core, it takes four, and six when it acts.
#[test]
fn spm_takes_four_cycles_and_six_when_it_acts() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            spm
            ldi r24, 0x01
            out SPMCSR, r24
            spm
        done:
            rjmp done
        "
    ));
    let cycles: Vec<_> = (0..6)
        .map(|_| {
            let before = mcu.cycles();
            mcu.step().unwrap();
            mcu.cycles() - before
        })
        .collect();
    assert_eq!((cycles[2], cycles[5]), (4, 6), "doing nothing, and loading a word: {cycles:?}");
}

/// Section 29.6.2: "it is not possible to write more than one time to each
/// address" of the temporary page buffer. What a second write does is not
/// said, so it faults.
#[test]
fn a_second_write_of_a_word_of_the_buffer_faults() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x202)
            ldi r31, hi8(0x202)
            ldi r24, 0x01
            out SPMCSR, r24
            spm
            ldi r30, lo8(0x402)     ; the same word of another page
            ldi r31, hi8(0x402)
            out SPMCSR, r24
            spm
        done:
            rjmp done
        "
    ));
    let fault = PeripheralFault::Undefined {
        what: "a second write of a word of the temporary page buffer",
    };
    assert_eq!(mcu.run(1000), Err(in_spm(fault)));
}

/// Section 29.6: before a page write "the page must be erased". A write of
/// a page that is not faults.
#[test]
fn a_page_write_of_a_page_that_is_not_erased_faults() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x05       ; PGWRT | SPMEN
            out SPMCSR, r24
            spm
        done:
            rjmp done
        "
    ));
    mcu.mem.flash_load(0x204, &[0x12, 0x34]).unwrap();
    let fault = ComponentFault::Undefined { what: "a page write to flash that is not erased" };
    assert_eq!(mcu.run(1_000_000), Err(in_u1("ATmega2560-16AU", fault)));
}

/// Section 29.6.3: for a page write "the rest of the bits in the Z-pointer
/// must be written to zero". Otherwise it faults.
#[test]
fn a_page_write_with_z_inside_the_page_faults() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x202)
            ldi r31, hi8(0x202)
            ldi r24, 0x05
            out SPMCSR, r24
            spm
        done:
            rjmp done
        "
    ));
    let fault = PeripheralFault::Undefined { what: "a page write with Z not zero below the page" };
    assert_eq!(mcu.run(1000), Err(in_spm(fault)));
}

/// Section 29.6: "only one SPM instruction should be active at any time".
/// An erase while another is under way faults.
#[test]
fn an_spm_while_the_flash_is_busy_faults() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x03
            out SPMCSR, r24
            spm
            out SPMCSR, r24
            spm
        done:
            rjmp done
        "
    ));
    let fault =
        PeripheralFault::Undefined { what: "an SPM while a page erase or write is under way" };
    assert_eq!(mcu.run(1000), Err(in_spm(fault)));
}

/// Section 29.7.1 does not say what a write of SPMCSR does while a command
/// waits for its SPM, so it faults.
#[test]
fn a_write_of_spmcsr_while_a_command_waits_faults() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r24, 0x03
            out SPMCSR, r24
            out SPMCSR, r24
        done:
            rjmp done
        "
    ));
    let fault =
        PeripheralFault::Undefined { what: "a write of SPMCSR while a command waits for its SPM" };
    assert_eq!(mcu.run(1000), Err(in_spm(fault)));
}

/// The byte address of the last page of the NRWW section, which the tests'
/// programs do not run from.
const LAST_PAGE: u32 = 0x3FF00;

/// Section 29.3.2: "When the Boot Loader code updates the NRWW section, the
/// CPU is halted during the entire Page Erase or Page Write operation". The
/// SPM takes tSPM longer, and after it SPMEN is clear. RWWSB is not set, as
/// only an operation in the RWW section sets it (section 29.7.1).
#[test]
fn a_page_erase_in_the_nrww_section_halts_the_cpu_until_it_is_over() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 3              ; byte 0x3FF00
            out RAMPZ, r16
            ldi r30, lo8(0xFF00)
            ldi r31, hi8(0xFF00)
            ldi r24, 0x03           ; PGERS | SPMEN
            out SPMCSR, r24
            spm
            in r20, SPMCSR
        done:
            rjmp done
        "
    ));
    mcu.mem.flash_load(LAST_PAGE + 2, &[0, 0]).unwrap();
    let spm_at = BOOT / 2 + 6;
    let before = step_to(&mut mcu, spm_at);
    let spm = step_to(&mut mcu, spm_at + 1) - before;
    assert!((T_SPM_CYCLES..T_SPM_CYCLES + 10).contains(&spm), "{spm}");
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0);
    assert_eq!(mcu.mem.flash_word(LAST_PAGE / 2 + 1), Some(0xFFFF));
}

/// Sections 29.3.2 and 29.6.3: a page write in the NRWW section writes the
/// temporary page buffer there, and as it leaves RWWSB clear the RWW section
/// can be read straight after.
#[test]
fn a_page_write_in_the_nrww_section_leaves_the_rww_section_readable() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 3
            out RAMPZ, r16
            ldi r30, lo8(0xFF00)
            ldi r31, hi8(0xFF00)
            ldi r16, 0x34
            mov r0, r16
            ldi r16, 0x12
            mov r1, r16
            ldi r24, 0x01           ; SPMEN
            out SPMCSR, r24
            spm
            ldi r24, 0x05           ; PGWRT | SPMEN
            out SPMCSR, r24
            spm
            ldi r16, 0
            out RAMPZ, r16
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            elpm r20, Z
        done:
            rjmp done
        "
    ));
    mcu.mem.flash_load(0x200, &[0x5A]).unwrap();
    let cycles = run_to_halt(&mut mcu);
    assert!((T_SPM_CYCLES..T_SPM_CYCLES + 100).contains(&cycles), "{cycles}");
    assert_eq!(mcu.mem.flash_word(LAST_PAGE / 2), Some(0x1234));
    assert_eq!(mcu.mem.flash_word(LAST_PAGE / 2 + 1), Some(0xFFFF));
    assert_eq!(mcu.cpu.r[20], 0x5A);
}

/// Section 29.3.2: while the CPU is halted it takes no interrupt. SPM Ready,
/// requested as the erase ends, is taken once the CPU runs again: SPMEN reads
/// as clear in the handler. Its vector in the RWW section can be read, as
/// RWWSB stays clear.
#[test]
fn spm_ready_after_an_nrww_erase_comes_once_the_cpu_runs_again() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            rjmp main
        handler:
            in r20, SPMCSR
            ldi r16, 0
            out SPMCSR, r16
            inc r21
            reti
        main:
            sei
            ldi r16, 3
            out RAMPZ, r16
            ldi r30, lo8(0xFF00)
            ldi r31, hi8(0xFF00)
            ldi r24, 0x83           ; SPMIE | PGERS | SPMEN
            out SPMCSR, r24
            spm
        busy:
            tst r21
            breq busy
        done:
            rjmp done
        "
    ));
    let vector = avr_asm!(mcu = "atmega2560", "jmp 0x3E002");
    mcu.mem.flash_load(0x50 * 2, &elf_flash(vector)).unwrap();
    let cycles = run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x80, 1), "SPMIE in the handler");
    assert!((T_SPM_CYCLES..T_SPM_CYCLES + 100).contains(&cycles), "{cycles}");
}

/// Section 29.6.4: the SPM Ready interrupt is requested while SPMIE is set
/// and SPMEN clear, here once an RWWSRE after an erase is over. Table 14-1
/// has its vector at word 0x50, in the RWW section, which can be read again,
/// and it jumps to a handler in the boot loader section.
#[test]
fn spm_ready_is_requested_once_spmen_clears() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            rjmp main
        handler:
            in r20, SPMCSR
            ldi r16, 0          ; SPMIE off
            out SPMCSR, r16
            inc r21
            reti
        main:
            sei
            ldi r30, lo8(0x200)
            ldi r31, hi8(0x200)
            ldi r24, 0x03       ; PGERS | SPMEN
            out SPMCSR, r24
            spm
        wait:
            in r16, SPMCSR
            sbrc r16, 0
            rjmp wait
            mov r22, r16
            ldi r24, 0x91       ; SPMIE | RWWSRE | SPMEN
            out SPMCSR, r24
            spm
        busy:
            tst r21
            breq busy
        done:
            rjmp done
        "
    ));
    let vector = avr_asm!(mcu = "atmega2560", "jmp 0x3E002");
    mcu.mem.flash_load(0x50 * 2, &elf_flash(vector)).unwrap();
    let cycles = run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[21], 1);
    assert_eq!(mcu.cpu.r[22], 0x40, "RWWSB once the erase is over");
    assert_eq!(mcu.cpu.r[20], 0x80, "SPMIE in the handler");
    assert!((T_SPM_CYCLES..T_SPM_CYCLES + 100).contains(&cycles), "{cycles}");
}

/// Section 29.6.4: with SPMIE set and SPMEN clear the interrupt is
/// requested at once.
#[test]
fn spm_ready_is_requested_while_spmen_is_clear() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            rjmp main
        handler:
            ldi r16, 0
            out SPMCSR, r16
            inc r21
            reti
        main:
            ldi r16, 0x80       ; SPMIE
            out SPMCSR, r16
            sei
            nop
        done:
            rjmp done
        "
    ));
    let vector = avr_asm!(mcu = "atmega2560", "jmp 0x3E002");
    mcu.mem.flash_load(0x50 * 2, &elf_flash(vector)).unwrap();
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21], 1);
}

/// The chip of [`board`], but starting in the application section, with the
/// program of an ELF file there.
fn in_application(elf: &[u8]) -> Standalone {
    elf_load_for(board().unprogram("BOOTRST"), elf)
}

/// Read the low fuse byte, the lock bits, the extended and the high fuse
/// byte, with Z from 0 to 3, into r20 to r23.
const READ_FUSES: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        ldi r31, 0
        ldi r24, 0x09           ; BLBSET | SPMEN
        ldi r30, 0
        out SPMCSR, r24
        lpm r20, Z
        ldi r30, 1
        out SPMCSR, r24
        lpm r21, Z
        ldi r30, 2
        out SPMCSR, r24
        lpm r22, Z
        ldi r30, 3
        out SPMCSR, r24
        lpm r23, Z
    done:
        rjmp done
    "
);

/// Section 29.6.9: with BLBSET and SPMEN set, LPM reads the low fuse byte at
/// Z = 0, the lock bits at 1, the extended fuse byte at 2 and the high fuse
/// byte at 3. "Fuse and Lock bits that are programmed, will be read as
/// zero." Here the board's fuses: the low byte all unprogrammed, and in the
/// high byte SPIEN, BOOTSZ and BOOTRST programmed, table 30-4.
#[test]
fn lpm_reads_the_fuses_and_lock_bits_after_blbset() {
    let mut mcu = in_boot(READ_FUSES);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20..24], [0xFF, 0xFF, 0xFF, 0xD8]);
}

/// Reading the fuses works from the application section too: section
/// 29.6.9 confines only SPM to the boot loader section.
#[test]
fn the_fuses_can_be_read_from_the_application_section() {
    let mut mcu = in_application(READ_FUSES);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20..24], [0xFF, 0xFF, 0xFF, 0xD9]);
}

/// Section 29.6.9: the lock bits read as the program left them, LB here,
/// which a programmer writes from the ELF file's `.lock` section.
#[test]
fn lpm_reads_the_lock_bits_that_the_program_set() {
    let elf = avr_asm!(
        mcu = "atmega2560",
        "
            .section .lock, \"a\", @progbits
            .byte 0xFC
            .text
            ldi r31, 0
            ldi r30, 1
            ldi r24, 0x09
            out SPMCSR, r24
            lpm r20, Z
        done:
            rjmp done
        "
    );
    let mut mcu = in_application(elf);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0xFC);
    let image = Image::new(device(), &elf_parse(elf, EM_AVR).unwrap()).unwrap();
    let mut mcu = board().unprogram("BOOTRST").build().unwrap();
    mcu.image_load(&image).unwrap();
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0xFC, "from an image");
}

/// Section 29.6.10 and table 29-5: with SIGRD and SPMEN set, LPM reads the
/// signature bytes at Z = 0, 2 and 4. Table 30-6: 0x1E, 0x98 and 0x01.
#[test]
fn lpm_reads_the_signature_after_sigrd() {
    let mut mcu = in_application(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r31, 0
            ldi r24, 0x21           ; SIGRD | SPMEN
            ldi r30, 0
            out SPMCSR, r24
            lpm r20, Z
            ldi r30, 2
            out SPMCSR, r24
            lpm r21, Z
            ldi r30, 4
            out SPMCSR, r24
            lpm r22, Z
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20..23], [0x1E, 0x98, 0x01]);
}

/// Section 29.6.9: BLBSET and SPMEN "auto-clear upon completion of reading",
/// and section 29.6.10 says the same of SIGRD.
#[test]
fn spmcsr_clears_once_lpm_has_read_the_fuses() {
    let mut mcu = in_application(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r31, 0
            ldi r30, 0
            ldi r24, 0x09
            out SPMCSR, r24
            lpm r20, Z
            in r21, SPMCSR
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[21], 0);
}

/// Section 29.6.9: LPM reads the fuses "within three CPU cycles after the
/// BLBSET and SPMEN bits are set", which would be two NOPs between OUT and
/// LPM. An ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/timing.c`)
/// still reads them with four.
#[test]
fn lpm_reads_the_fuses_with_four_nops_after_the_write_of_spmcsr() {
    let mut mcu = in_application(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r31, 0
            ldi r30, 3
            ldi r24, 0x09
            out SPMCSR, r24
            nop
            nop
            nop
            nop
            lpm r20, Z
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0xD9);
}

/// Where the window ends is not measured: with five NOPs, the LPM faults.
#[test]
fn lpm_just_past_the_measured_window_faults() {
    let mut mcu = in_application(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r31, 0
            ldi r30, 3
            ldi r24, 0x09
            out SPMCSR, r24
            .rept 5
            nop
            .endr
            lpm r20, Z
        done:
            rjmp done
        "
    ));
    let fault = ComponentFault::Undefined { what: UNMEASURED_READ };
    assert_eq!(mcu.run(1000), Err(in_u1("ATmega2560-16AU", fault)));
}

/// Section 29.6.9: BLBSET and SPMEN auto-clear "if no (E)LPM instruction is
/// executed within three CPU cycles", so an LPM long after reads the flash.
#[test]
fn lpm_long_after_the_write_of_spmcsr_reads_the_flash() {
    let mut mcu = in_application(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r31, 0
            ldi r30, 3
            ldi r24, 0x09
            out SPMCSR, r24
            .rept 9
            nop
            .endr
            lpm r20, Z
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    let flash = mcu.mem.flash_word(1).unwrap().to_le_bytes()[1];
    assert_eq!(mcu.cpu.r[20], flash);
}

/// Table 29-5: the RC oscillator's calibration byte is at Z = 1 of the
/// signature row. Each chip has its own: one given reads as it, and without
/// one the read faults.
#[test]
fn the_calibration_byte_reads_as_the_chips_own() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r31, 0
            ldi r30, 1
            ldi r24, 0x21
            out SPMCSR, r24
            lpm r20, Z
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(board().unprogram("BOOTRST").calibration(0x83), program);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0x83);
    let mut mcu = in_application(program);
    let fault = ComponentFault::Unmodelled { what: crate::system::NO_CALIBRATION };
    assert_eq!(mcu.run(1000), Err(in_u1("ATmega2560-16AU", fault)));
}

/// Table 29-5: "All other addresses are reserved for future use", and
/// section 29.6.9 names only Z = 0 to 3. A read of another faults.
#[test]
fn a_read_of_a_reserved_address_of_the_rows_faults() {
    let mut mcu = in_application(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r31, 0
            ldi r30, 4
            ldi r24, 0x09
            out SPMCSR, r24
            lpm r20, Z
        done:
            rjmp done
        "
    ));
    let what = "a read of a reserved address of the fuses, lock bits or signature";
    assert_eq!(mcu.run(1000), Err(in_u1("ATmega2560-16AU", ComponentFault::Undefined { what })));
}

/// The chip of [`board`] with the program of an ELF file in the boot loader
/// section, and the lock byte `lock`, as a programmer writes them.
fn in_boot_locked(elf: &[u8], lock: u8) -> Standalone {
    let mut mcu = board().build().unwrap();
    let segments = [
        Segment { addr: BOOT, data: elf_flash(elf) },
        Segment { addr: 0x83_0000, data: vec![lock] },
    ];
    mcu.load(&segments).unwrap();
    mcu
}

/// Program the lock bits with R0 = `r16`, then read them into r20, with
/// SPMCSR during the write in r21.
const SET_LOCKS: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        ldi r31, 0
        ldi r30, 1
        mov r0, r16
        ldi r24, 0x09           ; BLBSET | SPMEN
        out SPMCSR, r24
        spm
        in r21, SPMCSR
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

/// Section 29.6.7: with BLBSET and SPMEN, SPM programs the lock bits that
/// are clear in R0, here BLB11. Table 29-6: that takes tSPM, with SPMEN and
/// BLBSET set and RWWSB clear meanwhile.
#[test]
fn spm_with_blbset_programs_the_lock_bits() {
    let mut mcu = in_boot(SET_LOCKS);
    mcu.cpu.r[16] = 0xEF;
    let cycles = run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0xEF, 0x09));
    assert!((T_SPM_CYCLES..T_SPM_CYCLES + 100).contains(&cycles), "{cycles}");
}

/// Section 29.4: the boot lock bits "can be cleared by a Chip Erase command
/// only". A one in R0 leaves a programmed bit programmed.
#[test]
fn spm_with_blbset_does_not_unprogram_a_lock_bit() {
    let mut mcu = in_boot_locked(SET_LOCKS, 0xEF);
    mcu.cpu.r[16] = 0xFB;
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 0xEB);
}

/// Section 29.6.7: "When programming the Lock bits the entire Flash can be
/// read during the operation", the RWW section too.
#[test]
fn the_flash_can_be_read_while_the_lock_bits_are_written() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0xFF
            mov r0, r16
            ldi r24, 0x09
            out SPMCSR, r24
            spm
            ldi r31, hi8(0x200)
            ldi r30, lo8(0x200)
            lpm r20, Z
            in r21, SPMCSR
        done:
            rjmp done
        "
    ));
    mcu.mem.flash_load(0x200, &[0x5A]).unwrap();
    run_to_halt(&mut mcu);
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x5A, 0x09));
}

/// Erase the page at RAMPZ:Z = r18:r31:r30.
const ERASE: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        out RAMPZ, r18
        ldi r24, 0x03
        out SPMCSR, r24
        spm
    done:
        rjmp done
    "
);

/// An SPM erase of `addr`, a byte address, from the boot loader section with
/// the lock byte `lock`.
fn erase_locked(addr: u32, lock: u8) -> Result<Stop, Fault> {
    let mut mcu = in_boot_locked(ERASE, lock);
    let [z_low, z_high, rampz, _] = addr.to_le_bytes();
    (mcu.cpu.r[30], mcu.cpu.r[31], mcu.cpu.r[18]) = (z_low, z_high, rampz);
    mcu.run(1_000_000)
}

/// Table 29-2: in BLB0 modes 2 and 3, "SPM is not allowed to write to the
/// Application section", and table 29-3 says the same of BLB1 and the boot
/// loader section. What it does instead is not said, so it faults. In mode 4
/// and in the other section, SPM writes.
#[test]
fn spm_does_not_write_a_section_that_the_boot_lock_bits_protect() {
    let what = "an SPM erase or write of a section that the boot lock bits protect";
    let locked = Err(in_u1("ATmega2560-16AU", ComponentFault::Undefined { what }));
    for blb0 in [0b10, 0b00] {
        assert_eq!(erase_locked(0x200, 0xF3 | blb0 << 2), locked, "BLB0 = {blb0:02b}");
    }
    assert_eq!(erase_locked(0x200, 0xF7), Ok(Stop::Halted), "BLB0 = 01");
    assert_eq!(erase_locked(LAST_PAGE, 0xF3), Ok(Stop::Halted), "the boot loader section");
    for blb1 in [0b10, 0b00] {
        assert_eq!(erase_locked(LAST_PAGE, 0xCF | blb1 << 4), locked, "BLB1 = {blb1:02b}");
    }
}

/// Read the byte at 0x200, in the application section, into r20.
const READ_APPLICATION: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        ldi r31, hi8(0x200)
        ldi r30, lo8(0x200)
        lpm r20, Z
    done:
        rjmp done
    "
);

/// Table 29-2: in BLB0 modes 3 and 4, "(E)LPM executing from the Boot Loader
/// section is not allowed to read from the Application section". What it
/// reads is not said, so it faults. From the application section it reads.
#[test]
fn lpm_from_the_boot_loader_section_does_not_read_a_protected_application_section() {
    let what = "an (E)LPM of a section that the boot lock bits protect";
    let locked = Err(in_u1("ATmega2560-16AU", ComponentFault::Undefined { what }));
    for lock in [0xF3, 0xF7] {
        assert_eq!(in_boot_locked(READ_APPLICATION, lock).run(1000), locked, "{lock:#04x}");
    }
    let mut mcu = in_boot_locked(READ_APPLICATION, 0xFB);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted), "mode 2");
    let mut mcu = board().unprogram("BOOTRST").build().unwrap();
    let segments = [
        Segment { addr: 0, data: elf_flash(READ_APPLICATION) },
        Segment { addr: 0x83_0000, data: vec![0xF3] },
    ];
    mcu.load(&segments).unwrap();
    assert_eq!(mcu.run(1000), Ok(Stop::Halted), "from the application section");
}

/// Table 29-3: in BLB1 modes 3 and 4, "(E)LPM executing from the Application
/// section is not allowed to read from the Boot Loader section".
#[test]
fn lpm_from_the_application_section_does_not_read_a_protected_boot_loader_section() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 3
            out RAMPZ, r16
            ldi r31, 0xE0
            ldi r30, 0
            elpm r20, Z
        done:
            rjmp done
        "
    );
    let read = |lock: u8| {
        let mut mcu = board().unprogram("BOOTRST").build().unwrap();
        let segments = [
            Segment { addr: 0, data: elf_flash(program) },
            Segment { addr: 0x83_0000, data: vec![lock] },
        ];
        mcu.load(&segments).unwrap();
        mcu.run(1000)
    };
    let what = "an (E)LPM of a section that the boot lock bits protect";
    let locked = Err(in_u1("ATmega2560-16AU", ComponentFault::Undefined { what }));
    assert_eq!(read(0xCF), locked, "mode 3");
    assert_eq!(read(0xDF), locked, "mode 4");
    assert_eq!(read(0xEF), Ok(Stop::Halted), "mode 2");
}

/// Table 29-3: in BLB1 modes 3 and 4, "If Interrupt Vectors are placed in
/// the Application section, interrupts are disabled while executing from
/// the Boot Loader section". They are there with IVSEL clear. SPM Ready,
/// requested at once, waits until the program jumps to the application
/// section.
#[test]
fn the_boot_lock_bits_disable_interrupts_in_the_boot_loader_section() {
    let mut mcu = in_boot_locked(
        avr_asm!(
            mcu = "atmega2560",
            "
                rjmp main
            handler:
                ldi r16, 0
                out SPMCSR, r16
                inc r21
                reti
            main:
                ldi r16, 0x80       ; SPMIE
                out SPMCSR, r16
                sei
                nop
                nop
                mov r22, r21
                jmp 0x200
            "
        ),
        0xDF,
    );
    let vector = avr_asm!(mcu = "atmega2560", "jmp 0x3E002");
    mcu.mem.flash_load(0x50 * 2, &elf_flash(vector)).unwrap();
    let application = avr_asm!(mcu = "atmega2560", "nop\n nop\n done: rjmp done");
    mcu.mem.flash_load(0x200, &elf_flash(application)).unwrap();
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[22], mcu.cpu.r[21]), (0, 1));
}

/// Section 29.6.6: "During Self-Programming the Interrupt Vector table should
/// be moved to the BLS", as the vectors in the Read-While-Write section cannot
/// be read then. Moved, they serve Timer/Counter0's overflow every 256 cycles
/// of a page erase. Table 14-1: its vector is 0x2E.
#[test]
fn interrupts_with_their_vectors_in_the_boot_loader_section_come_during_a_page_erase() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            rjmp main
        handler:
            adiw r26, 1
            reti
            .org 0x5C
            rjmp handler
            .org 0x80
        main:
            ldi r16, 1 << IVCE
            out MCUCR, r16
            ldi r16, 1 << IVSEL
            out MCUCR, r16
            ldi r16, 1 << TOIE0
            sts TIMSK0, r16
            ldi r16, 1 << CS00
            out TCCR0B, r16
            ldi r26, 0
            ldi r27, 0
            sei
            ldi r30, 0
            ldi r31, 0
            ldi r24, 0x03           ; PGERS | SPMEN
            out SPMCSR, r24
            spm
        busy:
            in r24, SPMCSR
            sbrc r24, 0             ; SPMEN
            rjmp busy
            cli
        done:
            rjmp done
        "
    ));
    run_to_halt(&mut mcu);
    let taken = u64::from(u16::from_le_bytes([mcu.cpu.r[26], mcu.cpu.r[27]]));
    assert!((T_SPM_CYCLES / 256..=T_SPM_CYCLES / 256 + 1).contains(&taken), "{taken}");
}

/// Table 29-3 does not say whether an interrupt wakes the chip from sleep
/// while the boot lock bits disable interrupts. It faults.
#[test]
fn an_interrupt_in_sleep_in_a_locked_boot_loader_section_faults() {
    let mut mcu = in_boot_locked(
        avr_asm!(
            mcu = "atmega2560",
            "
                ldi r16, 0x80       ; SPMIE
                out SPMCSR, r16
                sei
                ldi r16, 1          ; SE, idle
                out SMCR, r16
                sleep
            done:
                rjmp done
            "
        ),
        0xDF,
    );
    let what = "an interrupt in sleep while the boot lock bits disable interrupts";
    assert_eq!(mcu.run(1000), Err(in_u1("ATmega2560-16AU", ComponentFault::Undefined { what })));
}

/// Erase the page at 0x200, load 0x1234 into its first word of the temporary
/// page buffer, erase a byte of the EEPROM, and write the page.
const EEPROM_WRITE_WHILE_LOADING: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        ldi r30, lo8(0x200)
        ldi r31, hi8(0x200)
        ldi r24, 0x03           ; PGERS | SPMEN
        rcall do_spm
        ldi r16, 0x34
        mov r0, r16
        ldi r16, 0x12
        mov r1, r16
        ldi r24, 0x01           ; SPMEN
        rcall do_spm
        ldi r16, 0
        out EEARH, r16
        out EEARL, r16
        ldi r16, 1 << EEPM0
        out EECR, r16
        sbi EECR, EEMPE
        sbi EECR, EEPE
    eeprom:
        sbic EECR, EEPE
        rjmp eeprom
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

/// Section 29.6.2: "If the EEPROM is written in the middle of an SPM Page Load
/// operation, all data loaded is still buffered."
#[test]
fn words_loaded_before_an_eeprom_write_are_still_buffered() {
    let mut mcu = in_boot(EEPROM_WRITE_WHILE_LOADING);
    run_to_halt(&mut mcu);
    assert_eq!(mcu.mem.flash_word(0x100), Some(0x1234));
}

/// Section 29.6.8: "an EEPROM write operation will block all software
/// programming to Flash", and "EEPROM Write Prevents Writing to SPMCSR".
/// "Reading the Fuses and Lock bits from software will also be prevented", so
/// the LPM reads the flash. Microchip's core for the ATmega168P takes SPMIE.
#[test]
fn an_eeprom_write_prevents_writing_to_spmcsr() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, 0
            ldi r31, 2
            ldi r16, 0
            out EEARH, r16
            out EEARL, r16
            sbi EECR, EEMPE
            sbi EECR, EEPE
            ldi r24, 0x83           ; SPMIE | PGERS | SPMEN
            out SPMCSR, r24
            in r20, SPMCSR
            spm
            ldi r24, 0x09           ; BLBSET | SPMEN
            out SPMCSR, r24
            lpm r21, Z
            in r22, SPMCSR
        done:
            rjmp done
        "
    ));
    mcu.mem.flash_load(0x200, &[0x12, 0x34]).unwrap();
    mcu.run(1000).unwrap();
    assert_eq!(mcu.cpu.r[20..23], [SPMIE, 0x12, 0]);
    assert_eq!(mcu.mem.flash_word(0x100), Some(0x3412));
}

/// Section 9.2.1.3: "The EEPROM can not be programmed during a CPU write to the
/// Flash memory." It does not say what a try does.
#[test]
fn an_eeprom_write_while_the_flash_is_busy_faults() {
    let mut mcu = in_boot(avr_asm!(
        mcu = "atmega2560",
        "
            ldi r30, 0
            ldi r31, 2
            ldi r16, 0
            out EEARH, r16
            out EEARL, r16
            ldi r24, 0x03           ; PGERS | SPMEN
            out SPMCSR, r24
            spm
            sbi EECR, EEMPE
            sbi EECR, EEPE
        done:
            rjmp done
        "
    ));
    let what = "an EEPROM write while SPM programs the flash";
    let fault = in_peripheral("EEPROM", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(1000), Err(in_u1("ATmega2560-16AU", fault)));
}

/// DS40002061B section 8.6.3: the EEPROM Ready interrupt "will not be generated
/// during EEPROM write or SPM". The latter has no model, so enabling the
/// interrupt faults while the lock bits are written, before or after the SPM.
/// The rest of an SPM halts the CPU or closes the section with the vectors.
#[test]
fn the_eeprom_ready_interrupt_faults_while_the_lock_bits_are_written() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            out EECR, r17
            ldi r24, 0x09           ; BLBSET | SPMEN
            mov r0, r18
            out SPMCSR, r24
            spm
            out EECR, r18
        done:
            rjmp done
        "
    );
    let what = "a write of the lock bits with the EEPROM Ready interrupt enabled";
    let before = in_spm(PeripheralFault::Unmodelled { what });
    let what = "enabling the EEPROM Ready interrupt while SPM programs the flash";
    let after = in_peripheral("EEPROM", PeripheralFault::Unmodelled { what });
    for (r17, r18, fault) in [(8, 0, before), (0, 8, in_u1("ATmega2560-16AU", after))] {
        let mut mcu = in_boot(program);
        (mcu.cpu.r[17], mcu.cpu.r[18]) = (r17, r18);
        assert_eq!(mcu.run(1000), Err(fault));
    }
}
