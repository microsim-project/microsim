//! Tests of the flash memory interface of the STM32U545.
//!
//! RM is RM0456 rev 7, DS is DS14216 rev 5. The parameters are typical (DS
//! table 88): programming a quad-word takes 118 µs, and 48 µs in a burst,
//! erasing a page 1.5 ms, a bank 49 ms and both 98 ms. HCLK is 4 MHz.

use microsim_asm::thumb_asm;
use microsim_core::Lines;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::stm32u545::{Config, Param, Standalone, device};

mod large;
mod options;
mod otp;
mod power_down;
mod secure;

const FLASH: u32 = 0x0800_0000;
const BANK_2: u32 = 0x0804_0000;
const BASE: u32 = 0x4002_2000;
/// Page 8 of bank 1, which the program is not in.
const TARGET: u32 = FLASH + 8 * PAGE;
/// FLASH's interrupt line: RM table 186.
const IRQ: u32 = 6;

/// The stubs, each followed by `b .`: `str r1, [r0]`, `strh r1, [r0]`, `ldr r2,
/// [r0]`, `stmia r0!, {r1-r4}` as often as `r5` says, `msr control, r1`, and
/// `cpsid i`, `wfi` and `movs r2, #1`.
const STUBS: [&[u16]; 6] = [
    &[0x6001],
    &[0x8001],
    &[0x6802],
    &[0xC01E, 0x3D01, 0xD1FC],
    &[0xF381, 0x8814],
    &[0xB672, 0xBF30, 0x2201],
];
const STORE: usize = 0;
const STORE_HALF: usize = 1;
const LOAD: usize = 2;
const PROGRAM: usize = 3;
const CONTROL: usize = 4;
const SLEEP: usize = 5;
const LOOP: u16 = 0xE7FE;
/// Where the stubs are in the RAM and in the flash.
const IN_RAM: u32 = 0x2000_0800;
const IN_FLASH: u32 = FLASH + 0x800;

const QUAD_WORD: [u32; 4] = [0x1122_3344, 0x5566_7788, 0x99AA_BBCC, 0xDDEE_FF00];
const ERASED: [u32; 4] = [u32::MAX; 4];

/// An STM32U545 whose core loops in the RAM. The test accesses the registers
/// as a debugger would, and has the core access the flash with a stub.
struct Bench {
    mcu: Standalone,
    starts: Vec<u32>,
}

/// A chip with FLASH_NSCR unlocked, and `cr` in it.
fn bench(cr: u32) -> Bench {
    let mut b = Bench::locked();
    b.unlock();
    b.set(reg::NSCR, cr);
    b
}

impl Bench {
    /// A chip out of reset.
    fn locked() -> Self {
        Bench::of(Config::new(device()))
    }

    /// The same of the chip `config`.
    fn of(config: Config) -> Self {
        let elf = thumb_asm!(
            "
                .word 0x20001000, main
                .thumb_func
            main:
                b .
            "
        );
        let config = config.params(Param::Typical).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        let (mut halves, mut starts) = (Vec::new(), Vec::new());
        for stub in STUBS {
            starts.push(2 * halves.len() as u32);
            halves.extend_from_slice(stub);
            halves.push(LOOP);
        }
        let data: Vec<u8> = halves.iter().flat_map(|half| half.to_le_bytes()).collect();
        mcu.load(&[Segment { addr: IN_FLASH, data }]).unwrap();
        for (address, &half) in (IN_RAM..).step_by(2).zip(&halves) {
            mcu.write(address, Size::Half, half.into()).unwrap();
        }
        let mut b = Bench { mcu, starts };
        b.pass_us(1);
        // The loop after the first stub.
        b.mcu.cpu.pc = IN_RAM + 2;
        b
    }

    fn unlock(&mut self) {
        for key in KEYS {
            self.set(reg::NSKEYR, key);
        }
    }

    /// Write a register, and give it a few cycles.
    #[track_caller]
    fn set(&mut self, register: u32, value: u32) -> &mut Self {
        self.mcu.write(BASE + register, Size::Word, value).unwrap();
        self.pass_us(2)
    }

    fn get(&mut self, register: u32) -> u32 {
        self.mcu.read(BASE + register, Size::Word).unwrap()
    }

    fn sr(&mut self) -> u32 {
        self.get(reg::NSSR)
    }

    /// What a write of a register is refused with.
    #[track_caller]
    fn refusal(&mut self, register: u32, value: u32) -> String {
        self.mcu.write(BASE + register, Size::Word, value).unwrap_err().to_string()
    }

    fn try_for_us(&mut self, us: u64) -> Result<(), String> {
        let later = self.mcu.now() + Time::from_us(us);
        self.mcu.advance_to(later).map(|_| ()).map_err(|fault| fault.to_string())
    }

    #[track_caller]
    fn pass_us(&mut self, us: u64) -> &mut Self {
        self.try_for_us(us).unwrap();
        self
    }

    /// Have the core run stub `stub` at `stubs`, with `r0` and `r1`.
    fn go(&mut self, stubs: u32, stub: usize, r0: u32, r1: u32) -> &mut Self {
        let cpu = &mut self.mcu.cpu;
        (cpu.pc, cpu.r[0], cpu.r[1], cpu.r[2]) = (stubs + self.starts[stub], r0, r1, 0);
        self
    }

    /// Have the core write to `address` from the RAM, and wait 3 µs.
    #[track_caller]
    fn store(&mut self, address: u32, value: u32) -> &mut Self {
        self.go(IN_RAM, STORE, address, value).pass_us(3)
    }

    /// Have the core at `stubs` write `words` `times` times from `address` on.
    fn program_from(&mut self, stubs: u32, address: u32, words: [u32; 4], times: u32) -> &mut Self {
        self.go(stubs, PROGRAM, address, words[0]);
        self.mcu.cpu.r[2..5].copy_from_slice(&words[1..]);
        self.mcu.cpu.r[5] = times;
        self
    }

    /// Have the core program `words` at `address`, and wait for 5 µs, after
    /// which it is under way.
    #[track_caller]
    fn program(&mut self, address: u32, words: [u32; 4]) -> &mut Self {
        self.program_from(IN_RAM, address, words, 1).pass_us(5)
    }

    fn word(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    fn quad(&mut self, address: u32) -> [u32; 4] {
        [0, 4, 8, 12].map(|offset| self.word(address + offset))
    }

    /// Write FLASH_NSCR with `cr` and STRT, and return the time until BSY
    /// clears.
    #[track_caller]
    fn erase(&mut self, cr: u32) -> Time {
        let start = self.mcu.now();
        self.mcu.write(BASE + reg::NSCR, Size::Word, cr | STRT).unwrap();
        self.pass_us(1);
        assert_eq!(self.sr(), BSY);
        while self.sr() & BSY != 0 {
            self.pass_us(20);
        }
        self.mcu.now() - start
    }

    fn requests(&self) -> bool {
        *self.mcu.chip.io.interrupts(self.mcu.cycles()) == Lines::line(IRQ)
    }
}

/// Whether `time` is `us` at a resolution of 25 µs.
fn is_about(time: Time, us: u64) -> bool {
    time >= Time::from_us(us) && time < Time::from_us(us + 25)
}

// ---- the lock ----

/// RM sections 7.3.5 and 7.9.9: FLASH_NSCR resets to 0xC000_0000, locked, and
/// KEY1 and KEY2 unlock it until LOCK is set. A locked one takes no write.
/// OPTLOCK "is set only".
#[test]
fn two_keys_unlock_nscr_and_lock_locks_it() {
    let mut b = Bench::locked();
    assert_eq!(b.get(reg::NSCR), LOCK | OPTLOCK);
    b.set(reg::NSCR, PG).set(reg::NSKEYR, KEYS[0]);
    assert_eq!(b.get(reg::NSCR), LOCK | OPTLOCK, "after one key");
    b.set(reg::NSKEYR, KEYS[1]).set(reg::NSCR, PG);
    assert_eq!(b.get(reg::NSCR), PG | OPTLOCK);
    b.set(reg::NSCR, LOCK).set(reg::NSCR, PG);
    assert_eq!(b.get(reg::NSCR), LOCK | OPTLOCK);
    b.unlock();
    assert_eq!(b.get(reg::NSCR), OPTLOCK);
    assert_eq!(b.get(reg::NSKEYR), 0, "write-only");
}

/// RM section 7.3.5: "In the case of a wrong key sequence, a bus error is
/// detected and a HardFault interrupt is generated." Section 7.9.2: "word
/// access".
#[test]
fn a_wrong_key_is_a_fault() {
    let mut b = Bench::locked();
    assert!(b.refusal(reg::NSKEYR, KEYS[1]).contains("a wrong key"));
    let mut b = Bench::locked();
    b.set(reg::NSKEYR, KEYS[0]);
    assert!(b.refusal(reg::NSKEYR, KEYS[0]).contains("a wrong key"));
    assert!(bench(0).refusal(reg::NSKEYR, KEYS[0]).contains("while FLASH_NSCR is not locked"));
    let text = b.mcu.write(BASE + reg::NSKEYR, Size::Half, 0x89AB).unwrap_err().to_string();
    assert!(text.contains("that is not a word"), "{text}");
}

/// RM section 7.9.9: FLASH_NSCR takes "word, half-word, and byte access".
#[test]
fn nscr_takes_bytes_and_half_words() {
    let mut b = bench(PG);
    b.mcu.write(BASE + reg::NSCR + 3, Size::Byte, 3).unwrap();
    b.mcu.write(BASE + reg::NSCR, Size::Half, PNB | PER).unwrap();
    assert_eq!(b.get(reg::NSCR), OPTLOCK | EOPIE | ERRIE | PNB | PER);
    assert_eq!(b.mcu.read(BASE + reg::NSCR, Size::Half), Ok(PNB | PER));
}

// ---- programming ----

/// RM section 7.3.7: with PG set, a word at an address aligned to a quad-word
/// sets WDW, and the fourth word of the quad-word starts programming: "The BSY
/// bit gets set. WDW is reset automatically." DS table 88: tprog is 118 µs.
#[test]
fn four_words_program_a_quad_word_in_tprog() {
    let mut b = bench(PG);
    for (index, &word) in QUAD_WORD[..3].iter().enumerate() {
        b.store(TARGET + 4 * index as u32, word);
        assert_eq!((b.sr(), b.quad(TARGET)), (WDW, ERASED), "after word {index}");
    }
    b.store(TARGET + 12, QUAD_WORD[3]);
    assert_eq!(b.sr(), BSY, "under way");
    b.pass_us(112);
    assert_eq!(b.sr(), BSY, "after 115 µs");
    b.pass_us(4);
    assert_eq!((b.sr(), b.quad(TARGET)), (0, QUAD_WORD));
    assert_eq!(b.quad(TARGET + 16), ERASED);
}

/// RM section 7.3.7: with BWR set, 32 consecutive words from an address aligned
/// to 0x80 program 8 quad-words. DS table 88: tprog is 48 µs for each.
#[test]
fn a_burst_programs_eight_quad_words() {
    let mut b = bench(PG | BWR);
    b.program_from(IN_RAM, TARGET, QUAD_WORD, 7).pass_us(40);
    assert_eq!(b.sr(), WDW, "after 28 words");
    b.program(TARGET + 7 * QUAD, QUAD_WORD);
    assert_eq!(b.sr(), BSY);
    b.pass_us(375);
    assert_eq!(b.sr(), BSY, "after 380 µs");
    b.pass_us(8);
    assert_eq!(b.sr(), 0);
    for quad in 0..8 {
        assert_eq!(b.quad(TARGET + quad * QUAD), QUAD_WORD, "{quad}");
    }
    assert_eq!(b.quad(TARGET + BURST), ERASED);
}

/// RM table 78 and section 7.9.7: EOP "is set only if the nonsecure end of
/// operation interrupts are enabled", and requests the interrupt with EOPIE.
/// Writing 1 clears it.
#[test]
fn with_eopie_the_end_sets_eop_and_requests_the_interrupt() {
    let mut b = bench(PG | EOPIE);
    b.program(TARGET, QUAD_WORD).pass_us(120);
    assert_eq!(b.sr(), EOP);
    assert!(b.requests());
    assert_eq!(b.set(reg::NSSR, EOP).sr(), 0);
    assert!(!b.requests());
}

/// RM section 7.9.7: PROGERR is set when a quad-word "contains a value
/// different from all 1 before programming, except if the data to write is all
/// 0".
#[test]
fn a_quad_word_that_is_not_erased_takes_only_0() {
    let mut b = bench(PG);
    let almost_erased = [u32::MAX, 0xFFFF_FFFE, u32::MAX, u32::MAX];
    b.program(TARGET, almost_erased).pass_us(120);
    b.program(TARGET, QUAD_WORD);
    assert_eq!((b.sr(), b.quad(TARGET)), (PROGERR, almost_erased));
    b.set(reg::NSSR, PROGERR).program(TARGET, [0; 4]).pass_us(120);
    assert_eq!((b.sr(), b.quad(TARGET)), (0, [0; 4]));
}

/// A burst whose first quad-word is not erased does nothing. The manual does
/// not say how much of it is programmed if a later one is not.
#[test]
fn a_burst_to_flash_that_is_not_erased_fails() {
    let mut b = bench(PG);
    b.program(TARGET, QUAD_WORD).pass_us(120).program(TARGET + BURST + QUAD, QUAD_WORD);
    b.pass_us(120).set(reg::NSCR, PG | BWR);
    b.program_from(IN_RAM, TARGET, QUAD_WORD, 8).pass_us(50);
    assert_eq!((b.sr(), b.quad(TARGET + QUAD)), (PROGERR, ERASED));
    b.set(reg::NSSR, PROGERR).program_from(IN_RAM, TARGET + BURST, QUAD_WORD, 8);
    let text = b.try_for_us(50).unwrap_err();
    assert!(text.contains("a burst to the flash whose first quad-word is erased"), "{text}");
}

/// RM section 7.3.9: SIZERR for a byte or a half-word, PGAERR for a first word
/// not aligned to a quad-word, or to 8 for a burst, and PGSERR for a write
/// without PG, or with PER, MER1 or MER2 set.
#[test]
fn a_write_that_breaks_the_sequence_sets_an_error_and_programs_nothing() {
    for (cr, offset, stub, flag) in [
        (PG, 0, STORE_HALF, SIZERR),
        (PG, 4, STORE, PGAERR),
        (PG | BWR, QUAD, STORE, PGAERR),
        (0, 0, STORE, PGSERR),
        (PG | PER, 0, STORE, PGSERR),
        (PG | MER1, 0, STORE, PGSERR),
        (PG | MER2, 0, STORE, PGSERR),
    ] {
        let mut b = bench(cr);
        b.go(IN_RAM, stub, TARGET + offset, 0).pass_us(3);
        assert_eq!((b.sr(), b.word(TARGET + offset)), (flag, u32::MAX), "{cr:#x} {offset}");
        assert_eq!(b.set(reg::NSSR, flag).sr(), 0);
    }
    let mut b = Bench::locked();
    assert_eq!(b.store(TARGET, 0).sr(), PGSERR, "while FLASH_NSCR is locked");
}

/// RM section 7.3.9: PGAERR also if a next word "does not belong to the same
/// quad-word address", and in a burst if words "are not done at consecutive
/// 32-bit addresses". "Any programming error flushes the write buffer."
#[test]
fn an_error_in_the_middle_of_a_quad_word_empties_the_buffer() {
    for (cr, next) in [(PG, QUAD), (PG, 0x1000), (PG | BWR, 8), (PG | BWR, 0)] {
        let mut b = bench(cr);
        b.store(TARGET, 0).store(TARGET + next, 0);
        assert_eq!(b.sr(), PGAERR, "{cr:#x} {next:#x}");
        b.set(reg::NSSR, PGAERR).set(reg::NSCR, PG).program(TARGET, QUAD_WORD).pass_us(120);
        assert_eq!((b.sr(), b.quad(TARGET)), (0, QUAD_WORD));
    }
}

/// RM section 7.3.9: "A nonsecure PGSERR is set if PROGERR, SIZERR, PGAERR,
/// WRPERR, PGSERR, or OPTWERR is already set due to a previous programming
/// error." With ERRIE an error sets OPERR, which requests the interrupt (RM
/// table 78).
#[test]
fn an_error_left_set_keeps_the_next_operation_from_starting() {
    let mut b = bench(PG | ERRIE);
    b.go(IN_RAM, STORE_HALF, TARGET, 0).pass_us(3);
    assert_eq!(b.sr(), SIZERR | OPERR);
    assert!(b.requests());
    b.program(TARGET, QUAD_WORD);
    assert_eq!((b.sr(), b.quad(TARGET)), (SIZERR | PGSERR | OPERR, ERASED));
    b.set(reg::NSSR, PGSERR | OPERR).set(reg::NSCR, PER | 8 << 3 | STRT);
    assert_eq!((b.sr(), b.get(reg::NSCR) & STRT), (SIZERR | PGSERR, 0), "no erase");
}

// ---- reading meanwhile ----

/// RM section 7.3.5: "any attempt to read the same flash memory bank stalls the
/// bus. The read operation proceeds correctly once the program/erase operation
/// has been completed." Section 7.3.10: the other bank reads on.
#[test]
fn a_read_of_the_bank_that_is_programmed_waits() {
    for (target, other) in [(TARGET, BANK_2), (BANK_2 + 0x100, FLASH)] {
        let mut b = bench(PG);
        b.program(target, QUAD_WORD);
        let there = b.word(other);
        b.go(IN_RAM, LOAD, other, 0).pass_us(3);
        assert_eq!((b.sr(), b.mcu.cpu.r[2]), (BSY, there), "the other bank");
        b.go(IN_RAM, LOAD, target, 0).pass_us(20);
        assert_eq!(b.mcu.cpu.r[2], 0, "the read waits");
        b.pass_us(100);
        assert_eq!((b.sr(), b.mcu.cpu.r[2]), (0, QUAD_WORD[0]));
    }
}

/// A word that is half in the bank that is programmed waits too.
#[test]
fn a_read_across_the_banks_waits() {
    for target in [BANK_2 - QUAD, BANK_2] {
        let mut b = bench(PG);
        b.program(target, [0; 4]).go(IN_RAM, LOAD, BANK_2 - 2, 0).pass_us(20);
        assert_eq!((b.sr(), b.mcu.cpu.r[2]), (BSY, 0), "the read waits");
        b.pass_us(100);
        let expected = if target == BANK_2 { 0x0000_FFFF } else { 0xFFFF_0000 };
        assert_eq!((b.sr(), b.mcu.cpu.r[2]), (0, expected));
    }
}

/// The same for the code that programs from bank 1: it runs on while bank 2 is
/// programmed, and waits while bank 1 is.
#[test]
fn code_in_the_other_bank_runs_on() {
    for (target, count) in [(TARGET, 1), (BANK_2, 0)] {
        let mut b = bench(PG);
        b.program_from(IN_FLASH, target, QUAD_WORD, 1).pass_us(50);
        assert_eq!((b.sr(), b.mcu.cpu.r[5]), (BSY, count), "{target:#x}");
        b.pass_us(80);
        assert_eq!((b.sr(), b.mcu.cpu.r[5]), (0, 0));
        assert_eq!(b.quad(target), QUAD_WORD);
    }
}

/// RM section 7.3.10: "the user software must ensure to not stall C-Bus with
/// multiple consecutive writes." A next quad-word waits for the first, in
/// either bank.
#[test]
fn a_write_while_the_flash_is_busy_waits() {
    let mut b = bench(PG);
    b.program_from(IN_RAM, TARGET, QUAD_WORD, 2).pass_us(50);
    assert_eq!((b.sr(), b.mcu.cpu.r[5]), (BSY, 1));
    b.pass_us(80);
    assert_eq!((b.sr(), b.mcu.cpu.r[5]), (BSY, 0), "the second");
    b.pass_us(118);
    assert_eq!((b.sr(), b.quad(TARGET), b.quad(TARGET + QUAD)), (0, QUAD_WORD, QUAD_WORD));
}

/// RM section 7.9.9: FLASH_NSCR "can only be written when BSY [...] is reset.
/// Otherwise, the write access is stalled until BSY bits are reset."
#[test]
fn a_write_of_nscr_waits_until_the_flash_is_ready() {
    let mut b = bench(PG);
    b.program(TARGET, QUAD_WORD).go(IN_RAM, STORE, BASE + reg::NSCR, LOCK).pass_us(50);
    assert_eq!(b.sr(), BSY);
    let reads_later = b.mcu.read(BASE + reg::NSCR, Size::Word).unwrap_err().to_string();
    assert!(reads_later.contains("answered later"), "{reads_later}");
    b.pass_us(80);
    assert_eq!((b.get(reg::NSCR), b.quad(TARGET)), (LOCK | OPTLOCK, QUAD_WORD));
}

// ---- erasing ----

/// RM section 7.3.6: PER, PNB, BKER and STRT erase a page of 8 KB, and no
/// other. DS table 88: that takes 1.5 ms. STRT clears at the end (RM section
/// 7.9.9).
#[test]
fn a_page_erase_erases_page_pnb_of_bank_bker_in_terase() {
    for (bker, bank) in [(0, FLASH), (BKER, BANK_2)] {
        let page = |index| bank + index * PAGE;
        let mut b = bench(PG);
        let addresses = [page(31) - QUAD, page(31), page(32) - QUAD];
        let other = FLASH + BANK_2 - bank + 31 * PAGE;
        for address in addresses.into_iter().chain([other]) {
            b.program(address, [0; 4]).pass_us(120);
        }
        let took = b.erase(PER | bker | 31 << 3);
        assert!(is_about(took, 1_500), "{took:?}");
        assert_eq!(b.get(reg::NSCR), OPTLOCK | PER | bker | 31 << 3);
        assert_eq!(addresses.map(|at| b.quad(at)), [[0; 4], ERASED, ERASED]);
        assert_eq!(b.quad(other), [0; 4], "the other bank");
    }
}

/// RM section 7.3.6: MER1 or MER2 with STRT erases a bank, and both erase the
/// flash. DS table 88: that takes 49 ms and 98 ms.
#[test]
fn a_mass_erase_erases_the_banks_it_selects_in_tme() {
    let last = [BANK_2 - QUAD, BANK_2 + 0x4_0000 - QUAD];
    for (cr, us, left) in [
        (MER1, 49_000, [ERASED, [0; 4]]),
        (MER2, 49_000, [[0; 4], ERASED]),
        (MER1 | MER2, 98_000, [ERASED; 2]),
    ] {
        let mut b = bench(PG);
        for address in last.into_iter().chain([BANK_2]) {
            b.program(address, [0; 4]).pass_us(120);
        }
        let took = b.erase(cr);
        assert!(is_about(took, us), "{took:?}");
        assert_eq!(last.map(|at| b.quad(at)), left, "{cr:#x}");
        assert_eq!(b.word(FLASH) == u32::MAX, cr & MER1 != 0);
        assert_eq!(b.word(BANK_2) == u32::MAX, cr & MER2 != 0);
    }
}

/// RM section 7.3.9: PGSERR if PG is set while PER, MER1 or MER2 is, if PER is
/// set with MER1 or MER2, and if STRT is set without any.
#[test]
fn an_erase_that_breaks_the_sequence_sets_pgserr() {
    for cr in [PG | MER1, PG | MER2, PG | PER, PER | MER1, PER | MER2, PG, 0] {
        let mut b = bench(0);
        b.set(reg::NSCR, cr | STRT);
        assert_eq!((b.sr(), b.get(reg::NSCR) & STRT), (PGSERR, 0), "{cr:#x}");
    }
}

/// RM section 7.9.9: a write of FLASH_NSCR while BSY is set "is stalled until
/// BSY bits are reset". The EOPIE that it sets comes too late for EOP.
#[test]
fn a_write_of_nscr_waits_for_the_operation() {
    let mut b = bench(PG);
    b.program(TARGET, QUAD_WORD).go(IN_RAM, STORE, BASE + reg::NSCR, EOPIE).pass_us(120);
    assert_eq!((b.sr(), b.get(reg::NSCR)), (0, OPTLOCK | EOPIE));
}

/// A flag requests the interrupt from the cycle after it rose.
#[test]
fn an_error_requests_the_interrupt_a_cycle_later() {
    let mut b = bench(ERRIE);
    b.mcu.write(BASE + reg::NSCR, Size::Word, ERRIE | STRT).unwrap();
    assert!(!b.requests());
    assert_eq!(b.sr(), PGSERR | OPERR);
    b.pass_us(1);
    assert!(b.requests());
}

/// ES0587 rev 6 section 2.2.4: with STRT set while WDW is, "the PGSERR flag is
/// set", but "the WDW bit remains set and the flash programming operation
/// remains stuck, waiting for the second word". Writing that starts "the
/// programming (if the programming sequence is correct)" or raises "a new
/// error, which resets the WDW flag".
#[test]
fn an_erase_in_the_middle_of_a_quad_word_leaves_wdw_set() {
    let mut b = bench(PG);
    b.store(TARGET, QUAD_WORD[0]).set(reg::NSCR, PER | STRT);
    assert_eq!(b.sr(), PGSERR | WDW);
    b.store(TARGET + 4, 0);
    assert_eq!(b.sr(), PGSERR, "the error is still set");

    let mut b = bench(PG);
    b.store(TARGET, QUAD_WORD[0]).set(reg::NSCR, PER | STRT);
    b.set(reg::NSSR, PGSERR).set(reg::NSCR, PG);
    for (index, &word) in QUAD_WORD.iter().enumerate().skip(1) {
        b.store(TARGET + 4 * index as u32, word);
    }
    b.pass_us(120);
    assert_eq!((b.sr(), b.quad(TARGET)), (0, QUAD_WORD));
}

// ---- resets ----

/// RM section 7.3.12: "The contents of the flash memory currently being
/// accessed are not guaranteed if a reset occurs during a flash memory program
/// or erase operation."
#[test]
fn a_reset_during_an_operation_is_a_fault() {
    let mut b = bench(0);
    b.set(reg::NSCR, MER2 | STRT);
    b.mcu.reset(Reset::External).unwrap();
    assert!(b.try_for_us(100).unwrap_err().contains("after a reset during a program"));
}

/// What the flash holds survives a reset, which locks FLASH_NSCR and empties
/// the write buffer. RM section 7.9.12: CODE_OP is 0 with "No flash operation
/// interrupted by previous reset".
#[test]
fn a_programmed_quad_word_survives_a_reset() {
    let mut b = bench(PG);
    b.program(TARGET, QUAD_WORD).pass_us(120).store(TARGET + QUAD, 0);
    assert_eq!(b.sr(), WDW);
    b.mcu.reset(Reset::External).unwrap();
    b.pass_us(2_000);
    assert_eq!((b.get(reg::NSCR), b.sr(), b.get(reg::OPSR)), (LOCK | OPTLOCK, 0, 0));
    assert_eq!(b.quad(TARGET), QUAD_WORD);
}

// ---- faults ----

/// What the model does not have, or the documents leave open, is a fault.
///
/// RM section 7.9.9: page 31 is the "upper page for STM32U535/545". Bits 13:12,
/// 23:18, 26, 28 and 29 are reserved.
#[test]
fn what_the_model_does_not_have_is_a_fault() {
    for (register, value, what) in [
        (reg::NSCR, PER | 32 << 3 | STRT, "a page beyond the bank"),
        (reg::NSCR, 1 << 12, "a reserved bit of FLASH_NSCR"),
        (reg::NSCR, 1 << 26, "a reserved bit of FLASH_NSCR"),
        (reg::ACR, SLEEP_PD, "in Sleep mode (FLASH_ACR SLEEP_PD)"),
        (reg::NSSR, 1 << 2, "a reserved bit of FLASH_NSSR"),
        (reg::OPSR, 0, "read-only"),
    ] {
        let text = bench(0).refusal(register, value);
        assert!(text.contains(what), "{text}");
    }
    let mut b = bench(PG);
    let text = b.mcu.write(TARGET, Size::Word, 0).unwrap_err().to_string();
    assert!(text.contains("by a debugger"), "{text}");
    b.store(TARGET, 0).go(IN_RAM, STORE, TARGET + 8, 0);
    assert!(b.try_for_us(3).unwrap_err().contains("out of order"));
    let mut b = bench(PG);
    b.store(TARGET, 0).set(reg::NSCR, PG | BWR).go(IN_RAM, STORE, TARGET + 4, 0);
    assert!(b.try_for_us(3).unwrap_err().contains("a change of FLASH_NSCR's BWR"));
}

/// The flash has no ECC errors: FLASH_ECCR keeps ECCIE and reads 0 besides, and
/// firmware may clear its flags.
///
/// RM0456 rev 7 section 7.9.11: ECCD and ECCC are cleared "by writing 1".
#[test]
fn eccr_has_no_errors() {
    let mut b = bench(0);
    b.set(reg::ECCR, 0b11 << 30 | ECCIE);
    assert_eq!(b.get(reg::ECCR), ECCIE);
    b.set(reg::ECCR, 0b11 << 30);
    assert_eq!(b.get(reg::ECCR), 0);
    for bit in [23, 25, 29] {
        assert!(bench(0).refusal(reg::ECCR, 1 << bit).contains("a reserved bit"));
    }
}

/// The chip `part`, with the flash unlocked, and the size of its banks.
fn small(part: &str) -> (Bench, u32) {
    let part: &'static Description = Box::leak(Box::new(crate::stm32u535::part(part).unwrap()));
    let mut b = Bench::of(Config::new(part));
    b.unlock();
    (b, part.flash.1 / 2)
}

/// The parts of the STM32U535 with less flash than the STM32U545.
const SMALL: [&str; 2] = ["STM32U535RBTQ", "STM32U535RCTQ"];

/// RM section 7.3.1, table 51: with 128 or 256 Kbytes the flash has two banks
/// of 8 or 16 pages, with DUALBANK set as it is shipped. Bank 2 starts at
/// 0x0801_0000 or 0x0802_0000 (note 1).
#[test]
fn a_smaller_flash_has_two_smaller_banks() {
    for (part, second) in SMALL.into_iter().zip([0x0801_0000, 0x0802_0000]) {
        let (mut b, bank) = small(part);
        assert_eq!(FLASH + bank, second);
        let last = bank / PAGE - 1;
        let addresses = [FLASH + last * PAGE, second, second + last * PAGE];
        for address in addresses {
            b.set(reg::NSCR, PG).program(address, QUAD_WORD).pass_us(120);
            assert_eq!(b.quad(address), QUAD_WORD, "{address:#x} of the {part}");
        }
        b.erase(PER | BKER | last << 3);
        assert_eq!(addresses.map(|at| b.quad(at)), [QUAD_WORD, QUAD_WORD, ERASED]);
        b.erase(MER2);
        assert_eq!(addresses.map(|at| b.quad(at)), [QUAD_WORD, ERASED, ERASED]);
        assert!(b.mcu.read(second + bank, Size::Word).is_err(), "the end of the {part}");
    }
}

/// Nothing says what the erase of a page that the bank does not have does.
#[test]
fn the_erase_of_a_page_beyond_the_bank_is_a_fault() {
    for part in SMALL {
        let (mut b, bank) = small(part);
        let text = b.refusal(reg::NSCR, PER | (bank / PAGE) << 3 | STRT);
        assert!(text.contains("page"), "{text}");
    }
}
