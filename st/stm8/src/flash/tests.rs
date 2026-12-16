//! The FLASH on an STM8S103F3, without read-while-write, and an STM8S105,
//! with it, at the 2 MHz of reset. The programs run from 0x8000, where
//! reset goes, without a vector table. Where a program marks a moment, it
//! drives PD3, which it makes a push-pull output.

use microsim_asm::stm8_asm;
use microsim_core::Fault;
use microsim_core::chip::StartUp;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_loader::parse_ihex;

use crate::Description;
use crate::chip::{Config, Standalone};
use crate::{stm8s103, stm8s105};

/// The FLASH's registers. DS6120 rev 15 table 8.
const CR1: u32 = 0x505A;
const CR2: u32 = 0x505B;
const NCR2: u32 = 0x505C;
const FPR: u32 = 0x505D;
const NFPR: u32 = 0x505E;
const IAPSR: u32 = 0x505F;
const PUKR: u32 = 0x5062;
const DUKR: u32 = 0x5064;

/// The FLASH's interrupt, for EOP and WR_PG_DIS. DS6120 rev 15 table 10.
const IRQ: u32 = 24;

// FLASH_IAPSR's bits. RM0016 rev 14 section 4.8.8.
const HVOFF: u32 = 1 << 6;
const DUL: u32 = 1 << 3;
const EOP: u32 = 1 << 2;
const PUL: u32 = 1 << 1;
const WR_PG_DIS: u32 = 1 << 0;

/// tprog, and half of it, typical. DS6120 rev 15 table 37.
const TPROG: Time = Time::from_ms(6);
const HALF: Time = Time::from_ms(3);

/// The longest a program takes beside programming, between two moments it
/// marks: a few instructions at 0.5 µs a cycle.
const SLACK: Time = Time::from_us(5);

/// A chip of `device` running `hex`, starting at once.
fn chip_of(device: &'static Description, hex: &str) -> Standalone {
    let config = Config::new(device).start_up(StartUp::Skip);
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// Run `mcu` to `time`.
fn run(mcu: &mut Standalone, time: Time) {
    assert_eq!(mcu.run_to(time), Ok(Stop::Deadline));
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Byte).unwrap()
}

/// The times between the changes of PD3.
fn marks(mcu: &Standalone) -> Vec<Time> {
    let pd3 = mcu.pin("PD3").unwrap();
    let history = mcu.nets().history(pd3);
    let changes: Vec<_> = history.iter().filter(|&&(_, level)| level != Level::Floating).collect();
    changes.windows(2).map(|pair| pair[1].0 - pair[0].0).collect()
}

/// Whether `time` is `expected`, give or take the program's own time.
fn about(time: Time, expected: Time) -> bool {
    time >= expected && time <= expected + SLACK
}

/// Unlocks the data EEPROM, marks a moment, writes 0x55 to 0x4000, whose
/// word is erased, marks one, writes 0x66 to 0x4001, of the same word, now
/// not erased, and marks one.
const TWO_BYTES: &str = stm8_asm!(
    "
        mov 0x5011, #0x08   ; PD_DDR: PD3 an output
        mov 0x5012, #0x08   ; PD_CR1: push-pull
        mov 0x5064, #0xAE   ; FLASH_DUKR
        mov 0x5064, #0x56
        bset 0x500F, #3
        mov 0x4000, #0x55
        bres 0x500F, #3
        mov 0x4001, #0x66
        bset 0x500F, #3
    loop:
        jra loop
    "
);

/// RM0016 rev 14 section 4.5.2: the keys 0xAE and 0x56 in FLASH_DUKR unlock
/// the data EEPROM, and set DUL. Section 4.6.2: a byte is programmed by
/// writing it, which sets EOP, and without read-while-write the core stops
/// meanwhile. Programming takes half tprog, 3 ms, as the byte's word is
/// erased, and tprog, 6 ms, once it is not (section 4.8.1, FIX, and DS6120
/// rev 15 table 37).
#[test]
fn a_byte_takes_half_tprog_to_an_erased_word_and_tprog_otherwise() {
    let mut mcu = chip_of(stm8s103::device(), TWO_BYTES);
    run(&mut mcu, Time::from_ms(12));
    let marks = marks(&mcu);
    assert_eq!(marks.len(), 3, "{marks:?}");
    assert!(about(marks[1], HALF) && about(marks[2], TPROG), "{marks:?}");
    assert_eq!((mcu.mem.peek(0x4000), mcu.mem.peek(0x4001)), (Some(0x55), Some(0x66)));
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | DUL | EOP);
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | DUL, "reading cleared EOP");
}

/// RM0016 rev 14 section 4.8.1: with FIX set, "Programming time fixed at
/// tprog", even to an erased word.
#[test]
fn fix_takes_tprog_for_any_byte() {
    let mut mcu = chip_of(
        stm8s103::device(),
        stm8_asm!(
            "
            mov 0x5011, #0x08
            mov 0x5012, #0x08
            mov 0x505A, #0x01   ; FLASH_CR1: FIX
            mov 0x5064, #0xAE
            mov 0x5064, #0x56
            bset 0x500F, #3
            mov 0x4000, #0x55
            bres 0x500F, #3
        loop:
            jra loop
            "
        ),
    );
    run(&mut mcu, Time::from_ms(8));
    let marks = marks(&mcu);
    assert!(marks.len() == 2 && about(marks[1], TPROG), "{marks:?}");
}

/// RM0016 rev 14 section 4.6.3: with WPRG set and NWPRG clear, "the 4 bytes
/// of the word to be programmed must be loaded starting with the first
/// address. The programming cycle starts automatically when the 4 bytes
/// have been written", and takes tprog. WPRG is "cleared by hardware when
/// the operation is completed", and NWPRG set (sections 4.8.2 and 4.8.3).
#[test]
fn a_word_is_programmed_after_its_fourth_byte() {
    let mut mcu = chip_of(
        stm8s103::device(),
        stm8_asm!(
            "
            mov 0x5011, #0x08
            mov 0x5012, #0x08
            mov 0x5064, #0xAE
            mov 0x5064, #0x56
            mov 0x505B, #0x40   ; FLASH_CR2: WPRG
            mov 0x505C, #0xBF   ; FLASH_NCR2: NWPRG clear
            mov 0x4004, #0x11
            mov 0x4005, #0x22
            mov 0x4006, #0x33
            bset 0x500F, #3
            mov 0x4007, #0x44
            bres 0x500F, #3
        loop:
            jra loop
            "
        ),
    );
    run(&mut mcu, Time::from_ms(8));
    let marks = marks(&mcu);
    assert!(marks.len() == 2 && about(marks[1], TPROG), "{marks:?}");
    let word: Vec<_> = (0x4004..0x4008).map(|addr| mcu.mem.peek(addr).unwrap()).collect();
    assert_eq!(word, [0x11, 0x22, 0x33, 0x44]);
    assert_eq!((read(&mut mcu, CR2), read(&mut mcu, NCR2)), (0x00, 0xFF));
}

/// RM0016 rev 14 section 4.5.2: after reset the data EEPROM is write
/// protected, and section 4.6.2: "WR_PG_DIS is set when the software has
/// tried to write to a protected page. In this case, the write procedure is
/// not performed." A read of FLASH_IAPSR clears it (section 4.8.8). The
/// registers reset as table 7 gives, and the keys read 0x00.
#[test]
fn a_write_to_the_protected_eeprom_sets_wr_pg_dis() {
    let mut mcu = chip_of(stm8s103::device(), stm8_asm!("mov 0x4000, #0x55\n loop: jra loop"));
    let registers = [CR1, CR2, NCR2, FPR, NFPR, PUKR, DUKR].map(|addr| read(&mut mcu, addr));
    assert_eq!(registers, [0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00, 0x00]);
    assert_eq!(read(&mut mcu, IAPSR), HVOFF);
    run(&mut mcu, Time::from_us(100));
    assert_eq!(mcu.mem.peek(0x4000), Some(0x00));
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | WR_PG_DIS);
    assert_eq!(read(&mut mcu, IAPSR), HVOFF);
}

/// RM0016 rev 14 section 4.5.2: a wrong first key to FLASH_PUKR leaves it
/// "locked until the next reset. Any new write commands sent to this
/// address are discarded." A wrong first key to FLASH_DUKR does not: "the
/// application can re-enter two MASS keys". A wrong second key to it locks
/// it until reset.
#[test]
fn wrong_keys_lock_the_key_registers() {
    let mut mcu = chip_of(stm8s103::device(), stm8_asm!("loop: jra loop"));
    let mut write = |addr, value| mcu.write(addr, Size::Byte, value).unwrap();
    write(PUKR, 0xAE);
    write(PUKR, 0x56);
    write(PUKR, 0xAE);
    write(DUKR, 0x56);
    write(DUKR, 0xAE);
    write(DUKR, 0x56);
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | DUL, "PUKR locked, DUKR not");

    let mut mcu = chip_of(stm8s103::device(), stm8_asm!("loop: jra loop"));
    let mut write = |addr, value| mcu.write(addr, Size::Byte, value).unwrap();
    write(DUKR, 0xAE);
    write(DUKR, 0xAE);
    write(DUKR, 0xAE);
    write(DUKR, 0x56);
    assert_eq!(read(&mut mcu, IAPSR), HVOFF, "DUKR locked");
}

/// RM0016 rev 14 section 4.5.2: "The application can choose, at any time,
/// to disable again write access to the DATA area by clearing the DUL bit."
/// DUL is rc_w0 (section 4.8.8). The keys unlock it again.
#[test]
fn clearing_dul_protects_the_eeprom_again() {
    let mut mcu = chip_of(stm8s103::device(), stm8_asm!("loop: jra loop"));
    let mut write = |addr, value| mcu.write(addr, Size::Byte, value).unwrap();
    write(DUKR, 0xAE);
    write(DUKR, 0x56);
    write(IAPSR, 0xFF);
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | DUL, "writing 1 leaves it");
    mcu.write(IAPSR, Size::Byte, !DUL).unwrap();
    assert_eq!(read(&mut mcu, IAPSR), HVOFF);
    mcu.write(DUKR, Size::Byte, 0xAE).unwrap();
    mcu.write(DUKR, Size::Byte, 0x56).unwrap();
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | DUL);
}

/// RM0016 rev 14 section 4.8.1, IE: "An interrupt is generated if the EOP
/// or WR_PG_DIS flag in the FLASH_IAPSR register is set", IRQ 24, from the
/// cycle after. The core keeps interrupts masked, as after reset.
#[test]
fn eop_requests_the_interrupt_with_ie() {
    let mut mcu = chip_of(
        stm8s103::device(),
        stm8_asm!(
            "
            mov 0x505A, #0x02   ; FLASH_CR1: IE
            mov 0x5064, #0xAE
            mov 0x5064, #0x56
            mov 0x4000, #0x55
        loop:
            jra loop
            "
        ),
    );
    let requested = |mcu: &Standalone| mcu.chip.io.interrupts(mcu.cycles() + 1) & 1 << IRQ != 0;
    run(&mut mcu, Time::from_ms(2));
    assert!(!requested(&mcu));
    run(&mut mcu, Time::from_ms(4));
    assert!(requested(&mcu));
    read(&mut mcu, IAPSR);
    assert!(!requested(&mcu), "the read cleared EOP");
}

/// Unlocks the data EEPROM, marks a moment, writes 0x55 to 0x4000, marks
/// one, keeps FLASH_IAPSR at 0x0000, polls EOP, marks one, and keeps
/// FLASH_IAPSR at 0x0001 and the byte at 0x0002.
const READ_WHILE_WRITE: &str = stm8_asm!(
    "
        mov 0x5011, #0x08
        mov 0x5012, #0x08
        mov 0x5064, #0xAE
        mov 0x5064, #0x56
        bset 0x500F, #3
        mov 0x4000, #0x55
        bres 0x500F, #3
        ld a, 0x505F
        ld 0x0000, a
    wait:
        btjf 0x505F, #2, wait
        bset 0x500F, #3
        ld a, 0x505F
        ld 0x0001, a
        ld a, 0x4000
        ld 0x0002, a
    loop:
        jra loop
    "
);

/// RM0016 rev 14 section 4.6.2: on a chip with read-while-write, as the
/// STM8S105 is (DS5855 rev 16 section 4.5), "Program execution does not
/// stop" while a byte of the data EEPROM is programmed. HVOFF is clear
/// meanwhile, "start of actual programming" (section 4.8.8).
#[test]
fn the_core_runs_while_the_eeprom_is_programmed_with_rww() {
    let mut mcu = chip_of(stm8s105::device(), READ_WHILE_WRITE);
    run(&mut mcu, Time::from_ms(4));
    let marks = marks(&mcu);
    assert_eq!(marks.len(), 3, "{marks:?}");
    assert!(marks[1] < SLACK && about(marks[2], HALF), "{marks:?}");
    let ram: Vec<_> = (0..3).map(|addr| mcu.mem.peek(addr).unwrap()).collect();
    assert_eq!(ram, [DUL as u8, (HVOFF | DUL) as u8, 0x55]);
}

/// DS5855 rev 16 table 36 gives tprog in time, not in cycles of fMASTER:
/// switching fMASTER from 2 to 16 MHz with CLK_CKDIVR (RM0016 rev 14
/// section 9.9.6) while a byte is programmed leaves it at half tprog.
#[test]
fn programming_takes_its_time_whatever_the_clock() {
    let mut mcu = chip_of(
        stm8s105::device(),
        stm8_asm!(
            "
            mov 0x5011, #0x08
            mov 0x5012, #0x08
            mov 0x5064, #0xAE
            mov 0x5064, #0x56
            bset 0x500F, #3
            mov 0x4000, #0x55
            mov 0x50C6, #0x00   ; CLK_CKDIVR: fMASTER = fHSI
        wait:
            btjf 0x505F, #2, wait
            bres 0x500F, #3
        loop:
            jra loop
            "
        ),
    );
    run(&mut mcu, Time::from_ms(4));
    let marks = marks(&mcu);
    assert!(marks.len() == 2 && about(marks[1], HALF), "{marks:?}");
}

/// RM0016 rev 14 section 4.6.1: "Any access to Flash control registers
/// FLASH_CR1 and FLASH_CR2 while writing to the memory stalls the CPU".
#[test]
fn an_access_to_cr1_stalls_the_core_while_the_eeprom_is_programmed() {
    let mut mcu = chip_of(
        stm8s105::device(),
        stm8_asm!(
            "
            mov 0x5011, #0x08
            mov 0x5012, #0x08
            mov 0x5064, #0xAE
            mov 0x5064, #0x56
            mov 0x4000, #0x55
            bset 0x500F, #3
            ld a, 0x505A
            bres 0x500F, #3
        loop:
            jra loop
            "
        ),
    );
    run(&mut mcu, Time::from_ms(4));
    let marks = marks(&mcu);
    assert!(marks.len() == 2 && marks[1] <= HALF && marks[1] + SLACK > HALF, "{marks:?}");
}

/// RM0016 rev 14 section 4.6.1 lets the core read the program memory while
/// the data EEPROM is programmed, "The opposite operation is not allowed",
/// and says nothing of reading the data EEPROM then, which faults.
#[test]
fn reading_the_eeprom_while_it_is_programmed_faults() {
    let mut mcu = chip_of(
        stm8s105::device(),
        stm8_asm!(
            "
            mov 0x5064, #0xAE
            mov 0x5064, #0x56
            mov 0x4000, #0x55
            ld a, 0x4001
        loop:
            jra loop
            "
        ),
    );
    assert_eq!(
        mcu.run_to(Time::from_ms(1)),
        Err(Fault::Unmodelled { what: "a read of the data EEPROM while it is being programmed" })
    );
}

/// RM0016 rev 14 sections 4.5.2 and 4.6.2: the keys 0x56 and 0xAE in
/// FLASH_PUKR unlock the program memory, and set PUL. "In the main program
/// memory: The application stops for the duration of the byte program
/// operation", even with read-while-write.
#[test]
fn programming_the_program_memory_stalls_the_core() {
    let mut mcu = chip_of(
        stm8s105::device(),
        stm8_asm!(
            "
            mov 0x5011, #0x08
            mov 0x5012, #0x08
            mov 0x5062, #0x56   ; FLASH_PUKR
            mov 0x5062, #0xAE
            bset 0x500F, #3
            mov 0x9000, #0x55
            bres 0x500F, #3
        loop:
            jra loop
            "
        ),
    );
    run(&mut mcu, Time::from_ms(4));
    let marks = marks(&mcu);
    assert!(marks.len() == 2 && about(marks[1], HALF), "{marks:?}");
    assert_eq!(mcu.mem.peek(0x9000), Some(0x55));
    assert_eq!(read(&mut mcu, IAPSR), HVOFF | EOP | PUL);
}

/// What the model leaves out faults: block programming and erasing (RM0016
/// rev 14 section 4.6.4), FLASH_CR2 and FLASH_NCR2 not complementary, a
/// word out of order, and a write while a memory is programmed.
#[test]
fn what_is_not_modelled_faults() {
    let unmodelled = |what| Err(Fault::Unmodelled { what });
    for (hex, what) in [
        (
            stm8_asm!(
                "mov 0x5064, #0xAE\n mov 0x5064, #0x56\n mov 0x505B, #0x01\n mov 0x505C, #0xFE\n mov 0x4000, #0\n loop: jra loop"
            ),
            "block programming and erasing of the flash (PRG, FPRG and ERASE)",
        ),
        (
            stm8_asm!(
                "mov 0x5064, #0xAE\n mov 0x5064, #0x56\n mov 0x505B, #0x40\n mov 0x4000, #0\n loop: jra loop"
            ),
            "programming with FLASH_CR2 and FLASH_NCR2 not complementary",
        ),
        (
            stm8_asm!(
                "mov 0x5064, #0xAE\n mov 0x5064, #0x56\n mov 0x505B, #0x40\n mov 0x505C, #0xBF\n mov 0x4001, #0\n loop: jra loop"
            ),
            "a word of the flash written other than in order from its first byte",
        ),
    ] {
        let mut mcu = chip_of(stm8s103::device(), hex);
        assert_eq!(mcu.run_to(Time::from_ms(1)), unmodelled(what));
    }
    let mut mcu = chip_of(
        stm8s105::device(),
        stm8_asm!(
            "mov 0x5064, #0xAE\n mov 0x5064, #0x56\n mov 0x4000, #1\n mov 0x4010, #2\n loop: jra loop"
        ),
    );
    assert_eq!(
        mcu.run_to(Time::from_ms(1)),
        unmodelled("a write to the flash or data EEPROM while one is being programmed")
    );
    let mut mcu = chip_of(stm8s103::device(), stm8_asm!("loop: jra loop"));
    assert_eq!(
        mcu.write(CR1, Size::Byte, 0x10),
        Err(Fault::Unmodelled { what: "setting a reserved bit of the FLASH" })
    );
}

/// Unless 0x4000 holds 0x42, unlocks the data EEPROM, writes 0x42 there and
/// resets the chip with an illegal opcode (RM0016 rev 14 section 8.3.5).
/// If it does, drives PD3 high.
const STORE_AND_RESET: &str = stm8_asm!(
    "
        ld a, 0x4000
        cp a, #0x42
        jreq stored
        mov 0x5064, #0xAE
        mov 0x5064, #0x56
        mov 0x4000, #0x42
        .db 0x75            ; illegal: resets the chip
    stored:
        mov 0x5011, #0x08
        mov 0x5012, #0x08
        bset 0x500F, #3
    loop:
        jra loop
    "
);

/// Firmware writes the data EEPROM and reads it back after a reset: the
/// byte, to an erased word, takes half tprog, 3 ms (DS6120 rev 15 table
/// 37), and the reset keeps it.
#[test]
fn firmware_writes_the_eeprom_and_reads_it_back_after_a_reset() {
    let mut mcu = chip_of(stm8s103::device(), STORE_AND_RESET);
    run(&mut mcu, HALF);
    assert_eq!(mcu.nets().level(mcu.pin("PD3").unwrap()), Level::Floating);
    run(&mut mcu, HALF + Time::from_us(100));
    assert_eq!(mcu.nets().level(mcu.pin("PD3").unwrap()), Level::High);
    assert_eq!(mcu.mem.peek(0x4000), Some(0x42));
}
