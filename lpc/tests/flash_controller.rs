//! The flash controller, against the user manual, UM11126 rev 2.8 chapter 5.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use crate::bench::{ANACTRL, Bench, PMC, SYSCON};
use crate::dma::{DMA0, ENABLESET, ERRINT, NOW, TO, WORDS as DMA_WORDS, xfercfg};

const FMCCR: u32 = 0x4000_0400;
const FLASH: u32 = 0x4003_4000;
pub const CMD: u32 = FLASH;
const EVENT: u32 = FLASH + 0x4;
pub const STARTA: u32 = FLASH + 0x10;
pub const STOPA: u32 = FLASH + 0x14;
pub const DATAW0: u32 = FLASH + 0x80;
const INT_CLR_ENABLE: u32 = FLASH + 0xFD8;
const INT_SET_ENABLE: u32 = FLASH + 0xFDC;
pub const INT_STATUS: u32 = FLASH + 0xFE0;
const INT_ENABLE: u32 = FLASH + 0xFE4;
const INT_CLR_STATUS: u32 = FLASH + 0xFE8;
const INT_SET_STATUS: u32 = FLASH + 0xFEC;
pub const FAIL: u32 = 1 << 0;
const ERR: u32 = 1 << 1;
pub const DONE: u32 = 1 << 2;
const ECC_ERR: u32 = 1 << 3;

/// The commands of table 171.
pub const SET_READ_MODE: u32 = 2;
pub const READ_SINGLE_WORD: u32 = 3;
pub const ERASE_RANGE: u32 = 4;
pub const BLANK_CHECK: u32 = 5;
pub const MARGIN_CHECK: u32 = 6;
pub const WRITE: u32 = 8;
const WRITE_PROG: u32 = 10;
pub const PROGRAM: u32 = 12;
const REPORT_ECC: u32 = 13;

/// A clock of the 12 MHz after reset, or a little more.
const CLOCK: Time = Time::from_ns(84);
/// The words of 16 bytes in a page.
pub const WORDS: u32 = 32;
/// A page that the program of the bench is not in.
const PAGE: u32 = 0x100;

/// The first page of the protected flash region (table 272).
const CFPA: u32 = 0x9_DE00 / 512;

const ERASED: &str = "a read of an erased page of the flash, a hard fault";
const DAMAGED: &str = "whose erase or program was cut short";

/// Give `command`, with the flags clear.
fn start(b: &mut Bench, command: u32) {
    b.write(INT_CLR_STATUS, 0x1F);
    b.write(CMD, command);
}

/// The flags once `command` is over.
pub fn run(b: &mut Bench, command: u32) -> u32 {
    start(b, command);
    while b.read(INT_STATUS) & DONE == 0 {
        b.wait(Time::from_us(10)).unwrap();
    }
    b.read(INT_STATUS)
}

pub fn range(b: &mut Bench, from: u32, to: u32) {
    b.write(STARTA, from);
    b.write(STOPA, to);
}

fn data(b: &mut Bench) -> [u32; 4] {
    [0, 4, 8, 12].map(|offset| b.read(DATAW0 + offset))
}

pub fn data_write(b: &mut Bench, words: [u32; 4]) {
    for (n, word) in (0..).zip(words) {
        b.write(DATAW0 + 4 * n, word);
    }
}

/// What the tests program at the column `column`.
pub fn word(column: u32) -> [u32; 4] {
    [0, 1, 2, 3].map(|n| column << 8 | n)
}

/// Fill the page register.
fn columns_write(b: &mut Bench) {
    for column in 0..WORDS {
        b.write(STARTA, column);
        data_write(b, word(column));
        assert_eq!(run(b, WRITE), DONE);
    }
}

/// Program the page `page`.
pub fn page_program(b: &mut Bench, page: u32) {
    columns_write(b);
    b.write(STARTA, page * WORDS);
    assert_eq!(run(b, PROGRAM), DONE);
}

/// A chip that counts the interrupts of the flash controller at 0x20000000. The
/// handler clears the flags.
fn counting() -> Bench {
    Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .word handler
            .thumb_func
        main:
            ldr r0, =0xE000E100
            movs r1, #1
            str r1, [r0]
            b .
            .thumb_func
        handler:
            ldr r0, =0x20000000
            ldr r1, [r0]
            adds r1, #1
            str r1, [r0]
            ldr r0, =0x40034FE8
            movs r1, #0xF
            str r1, [r0]
            dsb
            bx lr
        "
    ))
}

/// A chip that runs the ELF file `program` from SRAM X, so that the core does
/// not wait for the flash to fetch.
fn in_ram(program: &[u8]) -> Bench {
    let mut b = Bench::new();
    let start = [0x2001_0000, 0x0400_0001_u32].iter().flat_map(|word| word.to_le_bytes());
    b.0.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    b.0.load(&[Segment { addr: 0, data: start.collect() }]).unwrap();
    b
}

/// What a read of the flash stops the run with.
pub fn read_fault(b: &mut Bench, addr: u32) -> String {
    b.0.read(addr, Size::Word).unwrap_err().to_string()
}

/// What the run stops with after `command`.
pub fn command_fault(b: &mut Bench, command: u32) -> String {
    start(b, command);
    b.wait(Time::from_ms(3)).unwrap_err().to_string()
}

/// Section 5.6.2: "When any command completes execution, it sets the DONE bit",
/// and table 171: CMD_SET_READ_MODE is 2, with the wait states in DATAW0.
#[test]
fn setting_the_read_mode_sets_done() {
    let mut b = Bench::new();
    // CMD_INIT is "automatically triggered when exiting from Reset".
    assert_eq!(b.read(INT_STATUS), DONE);
    b.write(INT_CLR_STATUS, 0x1F);
    assert_eq!(b.read(INT_STATUS), 0);
    b.write(DATAW0, 8);
    b.write(CMD, SET_READ_MODE);
    assert_eq!(b.read(INT_STATUS), 0);
    b.wait(CLOCK * 2).unwrap();
    assert_eq!((b.read(INT_STATUS), b.read(DATAW0)), (DONE, 8));
}

/// Table 172: bits 31 to 4 are reserved.
#[test]
fn a_read_mode_with_reserved_bits_is_a_fault() {
    let mut b = Bench::new();
    b.write(DATAW0, 0x10);
    let fault = command_fault(&mut b, SET_READ_MODE);
    assert!(fault.contains("reserved"), "{fault}");
}

/// Table 171: the commands without a model, and the numbers that it does not
/// have. Section 5.6.1.1: prefetching should be off for a command.
#[test]
fn another_command_or_one_while_prefetching_is_a_fault() {
    for (command, what) in [
        (0, "CMD_INIT"),
        (1, "CMD_POWERDOWN"),
        (7, "CMD_CHECKSUM"),
        (9, "does not list"),
        (11, "does not list"),
        (14, "does not list"),
    ] {
        let fault = Bench::new().refusal(CMD, command);
        assert!(fault.contains(what), "{command}: {fault}");
    }
    let mut b = Bench::new();
    b.write(FMCCR, 0x3A);
    let fault = b.refusal(CMD, 2);
    assert!(fault.contains("PREFEN"), "{fault}");
}

/// Section 5.7.10 has the sequence: erase, write the 32 words of the page
/// register, program. Section 5.6.2: the addresses count words of 128 bits.
#[test]
fn a_page_is_erased_written_and_programmed() {
    let mut b = Bench::new();
    b.0.load(&[Segment { addr: PAGE * 512, data: vec![0x5A; 1536] }]).unwrap();
    range(&mut b, PAGE * WORDS, PAGE * WORDS);
    assert_eq!(run(&mut b, ERASE_RANGE), DONE);
    // "Column address bits are don't-care" (section 5.7.9).
    columns_write(&mut b);
    b.write(STARTA, PAGE * WORDS + 5);
    assert_eq!(run(&mut b, PROGRAM), DONE);
    for column in 0..WORDS {
        for (n, value) in (0..).zip(word(column)) {
            assert_eq!(b.read(PAGE * 512 + 16 * column + 4 * n), value);
        }
    }
    // By its Secure address too, and the next page is as it was.
    assert_eq!(b.read(0x1000_0000 + PAGE * 512 + 0x14), 0x101);
    assert_eq!(b.read(PAGE * 512 + 512), 0x5A5A_5A5A);
}

/// Data sheet, LPC55S6x rev 2.5 table 26: ter is 2.0 ms for "1 page or multiple
/// pages", and tprog 1.09 ms.
#[test]
fn an_erase_takes_2_ms_and_a_program_1_09_ms() {
    let mut b = Bench::new();
    columns_write(&mut b);
    for (pages, command, us) in [(1, ERASE_RANGE, 2000), (9, ERASE_RANGE, 2000), (1, PROGRAM, 1090)]
    {
        range(&mut b, PAGE * WORDS, (PAGE + pages) * WORDS - 1);
        start(&mut b, command);
        b.wait(Time::from_us(us - 1)).unwrap();
        assert_eq!(b.read(INT_STATUS), 0, "{command}");
        b.wait(Time::from_us(1) + CLOCK).unwrap();
        assert_eq!(b.read(INT_STATUS), DONE, "{command}");
    }
}

/// The manual has no time for the other commands. They take the least that the
/// reads of the controller can, with the wait states of table 172: a page has
/// 33 words, with the DMACC word (section 5.7.7).
#[test]
fn a_check_takes_the_reads_of_its_pages() {
    let mut b = Bench::new();
    for (wait_states, pages, clocks) in [(0, 1, 34), (0, 3, 100), (3, 1, 133)] {
        b.write(DATAW0, wait_states);
        run(&mut b, SET_READ_MODE);
        range(&mut b, PAGE * WORDS, (PAGE + pages) * WORDS - 1);
        start(&mut b, BLANK_CHECK);
        b.wait(Time::from_ps(83_333 * (clocks - 1))).unwrap();
        assert_eq!(b.read(INT_STATUS), 0);
        b.wait(CLOCK * 2).unwrap();
        assert_eq!(b.read(INT_STATUS), DONE);
    }
}

/// Table 171: "The range from the page containing the STARTA address to the
/// page containing STOPA (included) is erased." The example of section 5.7.10
/// has STOPA a page further, "end address", and erases one page by its comment.
#[test]
fn an_erase_includes_the_pages_of_both_addresses() {
    let mut b = Bench::new();
    b.0.load(&[Segment { addr: PAGE * 512, data: vec![0x5A; 5 * 512] }]).unwrap();
    range(&mut b, (PAGE + 1) * WORDS + 31, (PAGE + 3) * WORDS);
    assert_eq!(run(&mut b, ERASE_RANGE), DONE);
    for (page, erased) in [(0, false), (1, true), (2, true), (3, true), (4, false)] {
        for offset in [0, 508] {
            let read = b.0.read((PAGE + page) * 512 + offset, Size::Word);
            assert_eq!(read.is_err(), erased, "{page}");
        }
    }
}

/// Table 171: "If STARTA points to a page following the one pointed by STOPA,
/// no page is erased and the ERR flag is set", and the same for the checks.
/// Section 5.6.2: a command that sets ERR "will not modify the FAIL bits and
/// the result registers".
#[test]
fn a_reversed_range_is_an_error() {
    let mut b = Bench::new();
    b.0.load(&[Segment { addr: PAGE * 512, data: vec![0x5A; 1024] }]).unwrap();
    data_write(&mut b, [1, 2, 3, 4]);
    range(&mut b, (PAGE + 1) * WORDS, PAGE * WORDS + 31);
    for command in [ERASE_RANGE, BLANK_CHECK, MARGIN_CHECK] {
        assert_eq!(run(&mut b, command), DONE | ERR, "{command}");
        assert_eq!(data(&mut b), [1, 2, 3, 4]);
    }
    assert_eq!(b.read(PAGE * 512), 0x5A5A_5A5A);
    // The same page is a range.
    range(&mut b, PAGE * WORDS + 9, PAGE * WORDS);
    assert_eq!(run(&mut b, MARGIN_CHECK), DONE);
}

/// Section 5.3: "When performing AHB reads of the flash memory content at the
/// just erased locations, a hardware fault will occur". A chip comes erased.
#[test]
fn a_read_of_an_erased_page_is_a_fault() {
    let mut b = Bench::new();
    assert!(read_fault(&mut b, PAGE * 512).contains(ERASED));
    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x20000
            ldr r1, [r0]
            b .
        "
    ));
    let fault = b.wait(Time::from_us(10)).unwrap_err().to_string();
    assert!(fault.contains(ERASED), "{fault}");
}

/// Table 171: "The selected pages are checked for the erased condition". "If a
/// page is found which is not correctly erased, the FAIL flag is set, the page
/// is reported on DATAW0 and processing stops." Section 5.7.10 on
/// CMD_MARGIN_CHECK: it fails if "erase was performed without a subsequent
/// programming".
#[test]
fn a_check_gives_the_first_page_that_fails() {
    let mut b = Bench::new();
    page_program(&mut b, PAGE + 2);
    page_program(&mut b, PAGE + 3);
    let mut check = |command, from: u32, to: u32| {
        range(&mut b, (PAGE + from) * WORDS, (PAGE + to) * WORDS + 31);
        let status = run(&mut b, command);
        (status, (status != DONE).then(|| b.read(DATAW0) / WORDS))
    };
    assert_eq!(check(BLANK_CHECK, 0, 1), (DONE, None));
    assert_eq!(check(BLANK_CHECK, 0, 5), (DONE | FAIL, Some(PAGE + 2)));
    assert_eq!(check(MARGIN_CHECK, 2, 3), (DONE, None));
    assert_eq!(check(MARGIN_CHECK, 2, 5), (DONE | FAIL, Some(PAGE + 4)));
}

/// Section 5.6.2: "If no specific result is listed for any of these registers,
/// its content after command execution is undefined."
#[test]
fn a_command_leaves_the_data_registers_without_a_result_undefined() {
    let mut b = Bench::new();
    range(&mut b, PAGE * WORDS, PAGE * WORDS);
    assert_eq!(run(&mut b, MARGIN_CHECK), DONE | FAIL);
    assert_eq!(b.read(DATAW0), PAGE * WORDS);
    for offset in [4, 8, 12] {
        let fault = read_fault(&mut b, DATAW0 + offset);
        assert!(fault.contains("left undefined"), "{fault}");
    }
    assert_eq!(run(&mut b, BLANK_CHECK), DONE);
    let fault = command_fault(&mut b, WRITE);
    assert!(fault.contains("was not written"), "{fault}");
}

/// Table 171: CMD_READ_SINGLE_WORD gives the word at STARTA. Table 173: bit 15
/// has it read the DMACC word, which section 5.7.12 has as "all_0 for an erased
/// page, all_1 for a programmed page".
#[test]
fn a_single_word_is_read_with_its_dmacc_word() {
    let mut b = Bench::new();
    page_program(&mut b, PAGE);
    let mut read = |address, mode| {
        b.write(STARTA, address);
        b.write(DATAW0, mode);
        assert_eq!(run(&mut b, READ_SINGLE_WORD), DONE);
        data(&mut b)
    };
    // Normal, against the margins, and without the ECC.
    for mode in [0, 1 << 10, 2 << 10, 1 << 2] {
        assert_eq!(read(PAGE * WORDS + 7, mode), word(7), "{mode:#x}");
    }
    assert_eq!(read(PAGE * WORDS + 7, 0x8004), [!0; 4]);
    assert_eq!(read((PAGE + 1) * WORDS + 7, 0x8004), [0; 4]);
    assert_eq!(read((PAGE + 1) * WORDS + 7, 0x8000), [0; 4]);
    assert_eq!(read((PAGE + 1) * WORDS + 7, 4), [0; 4]);
}

/// Table 173: bits 11 and 10 set are an "illegal bit combination", for which
/// table 171 has ERR. The other bits are reserved.
#[test]
fn an_illegal_read_mode_is_an_error() {
    let mut b = Bench::new();
    data_write(&mut b, [3 << 10, 2, 3, 4]);
    assert_eq!(run(&mut b, READ_SINGLE_WORD), DONE | ERR);
    assert_eq!(data(&mut b), [3 << 10, 2, 3, 4]);
    for mode in [1, 2, 8, 0x200, 0x1000, 0x4000, 0x1_0000] {
        let mut b = Bench::new();
        b.write(DATAW0, mode);
        let fault = command_fault(&mut b, READ_SINGLE_WORD);
        assert!(fault.contains("reserved"), "{mode:#x}: {fault}");
    }
}

/// Table 171: CMD_REPORT_ECC gives the "address of first word with ECC event"
/// and the "number of uncorrectable errors found", "and then clears the log".
/// "ECC errors are not logged" for the DMACC word. As a side effect of
/// CMD_BLANK_CHECK "the ECC log is cleared".
#[test]
fn the_ecc_log_has_the_reads_of_erased_words() {
    let mut b = Bench::new();
    let read = |b: &mut Bench, address, mode| {
        b.write(STARTA, address);
        b.write(DATAW0, mode);
        run(b, READ_SINGLE_WORD)
    };
    assert_eq!(read(&mut b, 0x2003, 0), DONE | ECC_ERR);
    assert_eq!(data(&mut b), [0; 4]);
    assert_eq!(read(&mut b, 0x2001, 0), DONE | ECC_ERR);
    assert_eq!(read(&mut b, 0x2000, 1 << 2), DONE);
    assert_eq!(read(&mut b, 0x2000, 1 << 15), DONE);
    assert_eq!(run(&mut b, REPORT_ECC), DONE);
    assert_eq!([0, 4, 8].map(|offset| b.read(DATAW0 + offset)), [0x2003, 2, 0]);
    assert_eq!(run(&mut b, REPORT_ECC), DONE);
    assert_eq!([4, 8].map(|offset| b.read(DATAW0 + offset)), [0, 0]);
    read(&mut b, 0x2001, 0);
    range(&mut b, 0x2000, 0x2000);
    assert_eq!(run(&mut b, BLANK_CHECK), DONE);
    assert_eq!(run(&mut b, REPORT_ECC), DONE);
    assert_eq!(b.read(DATAW0 + 4), 0);
}

/// Table 166: ECC_ERR is set by "a user-requested read" too. The DMA's gives
/// the DMA an error, and `during` a command it waits for its end.
#[test]
fn a_dma_that_reads_an_erased_page_gets_an_error() {
    for during in [false, true] {
        let mut b = counting();
        b.dma_on();
        b.write(INT_SET_ENABLE, ECC_ERR);
        b.descriptor_set(6, PAGE * 512 + 0x20, TO, 0);
        b.write(DMA0 + ENABLESET, 1 << 6);
        range(&mut b, (PAGE + 1) * WORDS, (PAGE + 1) * WORDS);
        if during {
            b.write(CMD, ERASE_RANGE);
        }
        b.write(DMA0 + xfercfg(6), NOW | DMA_WORDS);
        b.wait(Time::from_ms(1)).unwrap();
        assert_eq!(b.read(DMA0 + ERRINT), u32::from(!during) << 6);
        b.wait(Time::from_ms(2)).unwrap();
        assert_eq!(b.read(DMA0 + ERRINT), 1 << 6);
        assert_eq!(b.read(0x2000_0000), 1);
        assert_eq!(run(&mut b, REPORT_ECC), DONE);
        assert_eq!([0, 4].map(|offset| b.read(DATAW0 + offset)), [PAGE * WORDS + 2, 1]);
    }
}

/// Section 5.6.1.3.1: DONE can request the interrupt at the end of a command.
#[test]
fn the_end_of_a_command_requests_the_interrupt() {
    let mut b = counting();
    b.write(INT_CLR_STATUS, 0xF);
    b.write(INT_SET_ENABLE, DONE);
    range(&mut b, PAGE * WORDS, PAGE * WORDS);
    b.write(CMD, ERASE_RANGE);
    b.wait(Time::from_us(1990)).unwrap();
    assert_eq!(b.read(0x2000_0000), 0);
    b.wait(Time::from_us(20)).unwrap();
    assert_eq!(b.read(0x2000_0000), 1);
}

/// Table 171: CMD_WRITE_PROG "first performs a write word command, then, if the
/// written word was the last of a page, it performs a program page command".
#[test]
fn writing_the_last_word_programs_the_page() {
    let mut b = Bench::new();
    for column in 0..WORDS {
        assert!(read_fault(&mut b, PAGE * 512).contains(ERASED));
        b.write(STARTA, PAGE * WORDS + column);
        data_write(&mut b, word(column));
        assert_eq!(run(&mut b, WRITE_PROG), DONE);
    }
    assert_eq!(b.read(PAGE * 512 + 16 * 31 + 4), 0x1F01);
    // The page register is used up.
    b.write(STARTA, (PAGE + 1) * WORDS);
    let fault = command_fault(&mut b, PROGRAM);
    assert!(fault.contains("without all 32 words"), "{fault}");
}

/// Section 5.3: a word is programmed once after an erase, for its ECC.
#[test]
fn a_program_of_a_page_that_is_not_erased_is_a_fault() {
    let mut b = Bench::new();
    page_program(&mut b, PAGE);
    columns_write(&mut b);
    b.write(STARTA, PAGE * WORDS);
    let fault = command_fault(&mut b, PROGRAM);
    assert!(fault.contains("that is not erased"), "{fault}");
}

/// Section 5.7.11: "An aborted command flags unsuccessful completion by setting
/// the FAIL bit", and the command "has to be retried, even if the memory
/// content appears to be OK". Table 171: CMD_MARGIN_CHECK fails if "programming
/// was interrupted".
#[test]
fn an_aborted_command_fails_and_leaves_its_pages_undefined() {
    for command in [ERASE_RANGE, PROGRAM] {
        let mut b = Bench::new();
        columns_write(&mut b);
        range(&mut b, PAGE * WORDS, PAGE * WORDS);
        start(&mut b, command);
        b.wait(Time::from_us(500)).unwrap();
        // The others events do nothing.
        b.write(EVENT, 1 << 1);
        b.wait(CLOCK).unwrap();
        assert_eq!(b.read(INT_STATUS), 0);
        b.write(EVENT, 1 << 2);
        b.wait(CLOCK).unwrap();
        assert_eq!(b.read(INT_STATUS), DONE | FAIL);
        let fault = read_fault(&mut b, PAGE * 512);
        assert!(fault.contains(DAMAGED), "{fault}");
        assert_eq!(run(&mut b, MARGIN_CHECK), DONE | FAIL);
        assert_eq!(b.read(DATAW0), PAGE * WORDS);
        assert_eq!(run(&mut b, ERASE_RANGE), DONE);
        assert_eq!(run(&mut b, BLANK_CHECK), DONE);
        page_program(&mut b, PAGE);
        assert_eq!(b.read(PAGE * 512), 0);
    }
}

/// The same page, whose contents a check, a read or a program would find
/// undefined. An abort without a command to abort does nothing.
#[test]
fn a_page_whose_erase_was_aborted_can_only_be_erased() {
    for command in [BLANK_CHECK, READ_SINGLE_WORD, PROGRAM] {
        let mut b = Bench::new();
        columns_write(&mut b);
        range(&mut b, PAGE * WORDS, PAGE * WORDS);
        b.write(EVENT, 1 << 2);
        start(&mut b, ERASE_RANGE);
        b.wait(Time::from_us(500)).unwrap();
        assert_eq!(b.read(INT_STATUS), 0);
        b.write(EVENT, 1 << 2);
        b.wait(CLOCK * 2).unwrap();
        b.write(DATAW0, 0);
        let fault = command_fault(&mut b, command);
        let what = if command == PROGRAM { "that is not erased" } else { DAMAGED };
        assert!(fault.contains(what), "{command}: {fault}");
    }
}

/// An erase makes its own pages good again, and no others.
#[test]
fn an_erase_leaves_the_other_undefined_pages_as_they_are() {
    let mut b = Bench::new();
    for page in [PAGE, PAGE + 1] {
        range(&mut b, page * WORDS, page * WORDS);
        start(&mut b, ERASE_RANGE);
        b.wait(Time::from_us(500)).unwrap();
        b.write(EVENT, 1 << 2);
        b.wait(CLOCK).unwrap();
    }
    assert_eq!(run(&mut b, ERASE_RANGE), DONE);
    assert!(read_fault(&mut b, PAGE * 512).contains(DAMAGED));
    assert!(read_fault(&mut b, (PAGE + 1) * 512).contains(ERASED));
}

/// Section 5.7.3: at a reset "any command [...] in progress is interrupted as
/// well, with no regards for data integrity".
#[test]
fn a_reset_during_an_erase_leaves_the_pages_undefined() {
    let mut b = Bench::new();
    b.0.load(&[Segment { addr: PAGE * 512, data: vec![0x5A; 1024] }]).unwrap();
    range(&mut b, PAGE * WORDS, PAGE * WORDS);
    start(&mut b, ERASE_RANGE);
    b.wait(Time::from_us(500)).unwrap();
    // SWRRESETENABLE of the PMC's RESETCTRL, and SWR_RESET of SYSCON.
    b.write(PMC + 0x8, 1 << 3);
    b.write(SYSCON + 0x160, 0x5A00_0001);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.read(INT_STATUS), b.read(STARTA)), (DONE, 0));
    let fault = read_fault(&mut b, PAGE * 512);
    assert!(fault.contains(DAMAGED), "{fault}");
    assert_eq!(b.read(PAGE * 512 + 512), 0x5A5A_5A5A);
}

/// Section 5.7.9: "During command execution, controller is busy, and access to
/// some registers (CMD, STARTA, STOPA, DATAWx) is stalled. Other registers
/// remain accessible". Section 5.6.1 has all but EVENT stall. Section 5.7.7:
/// "Reading is not possible if the controller is executing a command", and
/// table 171 has it stall.
///
/// The program runs from the flash or from SRAM X. It starts an erase, and
/// notes INT_STATUS, STARTA and INT_STATUS again.
#[test]
fn the_core_waits_for_the_end_of_a_command() {
    let program = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r5, =0x20000000
            ldr r0, =0x40034000
            ldr r1, =0x2000
            str r1, [r0, #0x10]
            str r1, [r0, #0x14]
            movs r1, #0x1F
            ldr r2, =0xFE8
            str r1, [r0, r2]
            ldr r3, =0xFE0
            movs r4, #4
            ldr r1, [r5, #12]
            cbz r1, erase
            @ Copy the rest to SRAM X, and go on there.
            adr r1, erase
            ldr r6, =0x04000000
            movs r7, #8
        copy:
            ldr r2, [r1], #4
            str r2, [r6], #4
            subs r7, #1
            bne copy
            ldr r6, =0x04000001
            bx r6
            .align 2
        erase:
            str r4, [r0]
            dsb
            ldr r1, [r0, r3]
            str r1, [r5]
            ldr r1, [r0, #0x10]
            str r1, [r5, #4]
            ldr r1, [r0, r3]
            str r1, [r5, #8]
            b .
        "
    );
    for (from_ram, first) in [(0, DONE), (1, 0)] {
        let mut b = Bench::running(program);
        b.write(0x2000_000C, from_ram);
        b.wait(Time::from_ms(1)).unwrap();
        assert_eq!(b.read(0x2000_0004), 0, "it waits");
        b.wait(Time::from_ms(2)).unwrap();
        let noted = [0, 4, 8].map(|offset| b.read(0x2000_0000 + offset));
        assert_eq!(noted, [first, 0x2000, DONE]);
    }
}

/// The same of a DMA, which gets an error, while the core runs on.
#[test]
fn a_dma_waits_for_the_end_of_an_erase() {
    let mut b = in_ram(thumb_asm!(cpu = "cortex-m33", base = "0x04000000", "b ."));
    b.dma_on();
    b.descriptor_set(6, PAGE * 512 + 0x20, TO, 0);
    b.write(DMA0 + ENABLESET, 1 << 6);
    range(&mut b, PAGE * WORDS, PAGE * WORDS);
    start(&mut b, ERASE_RANGE);
    b.write(DMA0 + xfercfg(6), NOW | DMA_WORDS);
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.read(DMA0 + ERRINT), 0);
    b.wait(Time::from_ms(2)).unwrap();
    assert_eq!(b.read(DMA0 + ERRINT), 1 << 6);
    assert_eq!(b.read(INT_STATUS), DONE | ECC_ERR);
}

/// The flash and the protected flash region have one controller: a read of
/// either waits for a command on the other.
#[test]
fn a_read_waits_for_a_command_on_the_other_memory() {
    for (erased, read) in [(CFPA, PAGE), (PAGE, CFPA)] {
        let mut b = in_ram(thumb_asm!(cpu = "cortex-m33", base = "0x04000000", "b ."));
        // The boot looks at the region too.
        b.wait(CLOCK * 2).unwrap();
        b.0.load(&[Segment { addr: read * 512, data: vec![7; 512] }]).unwrap();
        b.dma_on();
        b.descriptor_set(6, read * 512 + 0x20, TO, 0);
        b.write(DMA0 + ENABLESET, 1 << 6);
        range(&mut b, erased * WORDS, erased * WORDS);
        start(&mut b, ERASE_RANGE);
        b.write(DMA0 + xfercfg(6), NOW | DMA_WORDS);
        b.wait(Time::from_ms(1)).unwrap();
        assert_ne!(b.read(TO), 0x0707_0707);
        b.wait(Time::from_ms(2)).unwrap();
        assert_eq!((b.read(TO), b.read(INT_STATUS)), (0x0707_0707, DONE));
    }
}

/// The core reads the page that it erases, and waits for the fault.
#[test]
fn a_read_that_waited_for_an_erase_is_a_fault() {
    let mut b = in_ram(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x04000000",
        "
            ldr r0, =0x40034000
            ldr r1, =0x2000
            str r1, [r0, #0x10]
            str r1, [r0, #0x14]
            movs r2, #4
            str r2, [r0]
            lsls r1, #4
            ldr r1, [r1]
            b .
        "
    ));
    b.wait(Time::from_ms(1)).unwrap();
    let fault = b.wait(Time::from_ms(2)).unwrap_err().to_string();
    assert!(fault.contains(ERASED), "{fault}");
}

/// Section 5.7.8 and table 171, as firmware in the flash can use them: a write
/// of a register waits for the command before it, so that CMD can be written
/// without polling DONE.
#[test]
fn a_write_of_a_command_register_waits_too() {
    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .thumb_func
        main:
            ldr r0, =0x40034000
            movs r1, #0
            movs r2, #8
            ldr r3, =0x2000
        next:
            str r1, [r0, #0x10]
            str r1, [r0, #0x80]
            str r1, [r0, #0x84]
            str r1, [r0, #0x88]
            str r1, [r0, #0x8C]
            str r2, [r0]
            adds r1, #1
            cmp r1, #32
            bne next
            str r3, [r0, #0x10]
            movs r2, #12
            str r2, [r0]
            lsls r3, #4
            ldr r1, [r3, #0x34]
            ldr r0, =0x20000000
            str r1, [r0]
            b .
        "
    ));
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.read(0x2000_0000), 0);
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.read(0x2000_0000), 3);
}

/// An access from outside the chip cannot wait for the end of a command.
#[test]
fn a_test_cannot_reach_the_flash_during_a_command() {
    let mut b = Bench::new();
    range(&mut b, PAGE * WORDS, PAGE * WORDS);
    start(&mut b, ERASE_RANGE);
    b.wait(CLOCK).unwrap();
    for addr in [STARTA, DATAW0, PAGE * 512] {
        let fault = read_fault(&mut b, addr);
        assert!(fault.contains("during a flash command"), "{fault}");
    }
}

/// Table 171: "The clock frequency should be kept constant while a controller
/// command is being executed."
#[test]
fn an_erase_with_a_clock_that_changes_is_a_fault() {
    let mut b = Bench::new();
    // ANACTRL gets its clock, and the 96 MHz FRO starts.
    b.write(SYSCON + 0x228, 1 << 27);
    b.write(ANACTRL + 0x10, 0x4080_D01A);
    b.write(FMCCR, 8 << 12 | 0x1A);
    range(&mut b, PAGE * WORDS, PAGE * WORDS);
    start(&mut b, ERASE_RANGE);
    b.wait(Time::from_us(500)).unwrap();
    b.write(SYSCON + 0x280, 3);
    let fault = b.wait(Time::from_us(500)).unwrap_err().to_string();
    assert!(fault.contains("a change of the system clock during a flash command"), "{fault}");
}

/// Table 272: the pages of the CFPA and the CMPA, up to 0x9EBFF.
#[test]
fn the_pages_of_the_customer_are_erased_and_programmed_as_the_flash_is() {
    for page in [CFPA, CFPA + 6] {
        let mut b = Bench::new();
        range(&mut b, page * WORDS, page * WORDS);
        start(&mut b, ERASE_RANGE);
        b.wait(Time::from_ms(2) + CLOCK * 2).unwrap();
        assert_eq!(b.read(INT_STATUS), DONE);
        assert!(read_fault(&mut b, page * 512).contains(ERASED));
        page_program(&mut b, page);
        assert_eq!(b.read(page * 512 + 0x14), 0x101);
        b.write(STARTA, page * WORDS + 2);
        b.write(DATAW0, 0);
        assert_eq!(run(&mut b, READ_SINGLE_WORD), DONE);
        assert_eq!(data(&mut b), word(2));
    }
}

/// Section 9.3.3: "FFR write and flash erase commands to FFR regions are
/// inhibited if a region has a SHA256 hash digest field programmed into the
/// last 32 bytes". Table 274: "CFPA updates are available through the
/// scratchpad mechanism" then. The table has the CMPA open in "Tier 1
/// development", where table 273 has it closed.
#[test]
fn a_change_of_a_page_that_a_digest_seals_is_a_fault() {
    let sealed = |digest: u32, page: u32| {
        let mut b = Bench::new();
        // The boot does not start with it.
        b.wait(CLOCK * 2).unwrap();
        b.0.load(&[Segment { addr: (CFPA + digest) * 512 + 508, data: vec![0, 0, 0, 1] }]).unwrap();
        range(&mut b, (CFPA + page) * WORDS, (CFPA + page) * WORDS);
        start(&mut b, ERASE_RANGE);
        match b.wait(Time::from_ms(3)) {
            Ok(_) => false,
            Err(fault) => {
                let fault = fault.to_string();
                assert!(fault.contains("that a digest seals"), "{fault}");
                true
            }
        }
    };
    // The page with the digest: 1 and 2 are the ping and the pong page, and 3
    // the CMPA page.
    for (digest, pages) in [
        (0, [0; 7]),
        (1, [0, 1, 0, 0, 0, 0, 0]),
        (2, [0, 0, 1, 0, 0, 0, 0]),
        (3, [0, 1, 1, 1, 1, 1, 1]),
        (6, [0; 7]),
    ] {
        for (page, is_sealed) in (0..).zip(pages) {
            assert_eq!(sealed(digest, page), is_sealed == 1, "{digest} {page}");
        }
    }
    // A page that was erased before.
    let mut b = Bench::new();
    range(&mut b, (CFPA + 1) * WORDS, (CFPA + 1) * WORDS);
    assert_eq!(run(&mut b, ERASE_RANGE), DONE);
    b.0.load(&[Segment { addr: (CFPA + 3) * 512 + 480, data: vec![1] }]).unwrap();
    columns_write(&mut b);
    b.write(STARTA, (CFPA + 1) * WORDS);
    let fault = command_fault(&mut b, PROGRAM);
    assert!(fault.contains("that a digest seals"), "{fault}");
}

/// Table 272: 0x9EC00 is the first address of the NMPA. The manual does not say
/// what is between the 630 kB of flash of table 4 and the CFPA.
#[test]
fn a_command_on_the_end_of_the_flash_is_a_fault() {
    const END: u32 = 0x9_D800 / 16;
    const NMPA: u32 = 0x9_EC00 / 16;
    for (command, from, to) in [
        (ERASE_RANGE, PAGE * WORDS, END),
        (BLANK_CHECK, END, END),
        (MARGIN_CHECK, END - 1, END),
        (READ_SINGLE_WORD, END, 0),
        (PROGRAM, END, 0),
        (ERASE_RANGE, PAGE * WORDS, CFPA * WORDS),
        (BLANK_CHECK, CFPA * WORDS - 1, CFPA * WORDS),
        (ERASE_RANGE, NMPA - 1, NMPA),
        (READ_SINGLE_WORD, NMPA, 0),
        (PROGRAM, NMPA, 0),
    ] {
        let mut b = Bench::new();
        range(&mut b, from, to);
        let fault = command_fault(&mut b, command);
        assert!(fault.contains("the protected flash region"), "{command}: {fault}");
    }
    let mut b = Bench::new();
    range(&mut b, END - 1, END - 1);
    assert_eq!(run(&mut b, ERASE_RANGE), DONE);
}

/// Table 163: RST resets "the controller and flash". Section 5.7.3: "all
/// controller registers will be initialized", and after that comes the
/// initialization. `lpc55-hal` waits for DONE then, "seems immediate".
#[test]
fn rst_of_event_resets_the_registers_and_ends_with_done() {
    let mut b = Bench::new();
    page_program(&mut b, PAGE);
    b.write(INT_SET_ENABLE, 0xF);
    b.write(DATAW0, 5);
    b.write(INT_CLR_STATUS, 0xF);
    b.write(EVENT, 1);
    let registers = [STARTA, STOPA, DATAW0, INT_ENABLE, INT_STATUS];
    assert_eq!(registers.map(|register| b.read(register)), [0, 0, 0, 0, DONE]);
    // The flash is as it was.
    assert_eq!(b.read(PAGE * 512), 0);
    assert!(read_fault(&mut b, (PAGE + 1) * 512).contains(ERASED));
    // It works as before.
    page_program(&mut b, PAGE + 1);
    assert_eq!(b.read((PAGE + 1) * 512), 0);
}

/// Section 5.7.3: a command in progress "is interrupted as well, with no
/// regards for data integrity".
#[test]
fn rst_of_event_during_a_command_is_a_fault() {
    let mut b = Bench::new();
    range(&mut b, PAGE * WORDS, PAGE * WORDS);
    start(&mut b, ERASE_RANGE);
    b.wait(Time::from_us(500)).unwrap();
    assert!(b.refusal(EVENT, 1).contains("during a command"));
}

/// Table 163, and tables 160 and 161: reserved bits.
#[test]
fn a_reserved_bit_is_a_fault() {
    for (register, value, what) in
        [(EVENT, 1 << 3, "reserved"), (STARTA, 1 << 18, "reserved"), (STOPA, 1 << 18, "reserved")]
    {
        let fault = Bench::new().refusal(register, value);
        assert!(fault.contains(what), "{fault}");
    }
    let fault = Bench::new().refusal(0x2_0000, 0);
    assert!(fault.contains("a write to the flash itself"), "{fault}");
}

/// Tables 164 to 169: the interrupts and their enables are set and cleared by
/// registers of their own.
#[test]
fn flags_and_enables_are_set_and_cleared_by_ones() {
    let mut b = Bench::new();
    b.write(INT_CLR_STATUS, 0xF);
    for (set, clear, register) in
        [(INT_SET_STATUS, INT_CLR_STATUS, INT_STATUS), (INT_SET_ENABLE, INT_CLR_ENABLE, INT_ENABLE)]
    {
        assert_eq!(b.read(register), 0);
        b.write(set, 0b0101);
        b.write(set, 0b1000);
        assert_eq!(b.read(register), 0b1101);
        b.write(clear, 0b0100);
        assert_eq!(b.read(register), 0b1001);
        Bench::new().refusal(set, 1 << 4);
    }
}

/// Section 5.6.1.3.1: "The interrupt line output is asserted when the bit-wise
/// AND of INT_STATUS and INT_ENABLE is nonzero." It is number 0 (table 8).
#[test]
fn an_enabled_flag_requests_the_interrupt() {
    let mut b = counting();
    let count = |b: &mut Bench| {
        b.wait(Time::from_us(10)).unwrap();
        b.read(0x2000_0000)
    };
    b.write(INT_CLR_STATUS, 0xF);
    b.write(INT_SET_ENABLE, 1);
    assert_eq!(count(&mut b), 0);
    b.write(INT_SET_STATUS, 0b1110);
    assert_eq!(count(&mut b), 0);
    b.write(INT_SET_STATUS, 1);
    assert_eq!(count(&mut b), 1);
    b.write(INT_CLR_ENABLE, 1);
    b.write(INT_SET_STATUS, 1);
    assert_eq!(count(&mut b), 1);
}

/// Table 170.
#[test]
fn the_module_has_an_identification() {
    assert_eq!(Bench::new().read(FLASH + 0xFFC), 0xC40F_0800);
}
