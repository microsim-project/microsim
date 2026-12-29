//! Tests of the flash memory interface of the STM32C031 and STM32G071.
//!
//! RM is RM0490 rev 6, DS is DS13867 rev 4. The parameters are typical:
//! programming a double word takes 85 µs, erasing a page 22 ms and the main
//! flash 22.1 ms (DS table 43). HCLK is 12 MHz.

use microsim_asm::thumb_asm;
use microsim_core::Lines;
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::clocks::TOO_FAST;
use crate::stm32c031::{Config, Standalone, device};
use crate::stm32g071;

const FLASH: u32 = 0x0800_0000;
const BASE: u32 = 0x4002_2000;
const RCC_CR: u32 = 0x4002_1000;
/// Page 8, which the program is not in.
const TARGET: u32 = FLASH + 8 * PAGE;
/// FLASH's interrupt line: RM table 56.
const IRQ: u32 = 3;

/// The stubs, each followed by `b .`: `str r1, [r0]`, `strh r1, [r0]`, `ldr r2,
/// [r0]`, and `str r1, [r0]` with `str r3, [r0, #4]`, which programs a double
/// word.
const STUBS: [&[u16]; 4] = [&[0x6001], &[0x8001], &[0x6802], &[0x6001, 0x6043]];
const LOOP: u16 = 0xE7FE;
/// Where the stubs are in the RAM and in the flash.
const IN_RAM: u32 = 0x2000_0800;
const IN_FLASH: u32 = FLASH + 0x800;

/// The halves of the stubs, each followed by a loop, and where each starts.
fn stubs() -> (Vec<u16>, Vec<u32>) {
    let (mut halves, mut starts) = (Vec::new(), Vec::new());
    for stub in STUBS {
        starts.push(2 * halves.len() as u32);
        halves.extend_from_slice(stub);
        halves.push(LOOP);
    }
    (halves, starts)
}

/// An STM32C031 whose core loops in the RAM. The test accesses the registers
/// as a debugger would, and has the core access the flash with a stub.
struct Bench {
    mcu: Standalone,
    starts: Vec<u32>,
}

/// A chip with FLASH_CR unlocked, and `cr` in it.
fn bench(cr: u32) -> Bench {
    let mut b = Bench::locked();
    b.unlock();
    b.set(reg::CR, cr);
    b
}

impl Bench {
    /// A chip out of reset.
    fn locked() -> Self {
        Bench::of(Config::new(device()))
    }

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
        let (halves, starts) = stubs();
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
            self.set(reg::KEYR, key);
        }
    }

    /// Write a register, and give it a few cycles.
    #[track_caller]
    fn set(&mut self, register: u32, value: u32) -> &mut Self {
        self.mcu.write(BASE + register, Size::Word, value).unwrap();
        self.pass_us(1)
    }

    fn get(&mut self, register: u32) -> u32 {
        self.mcu.read(BASE + register, Size::Word).unwrap()
    }

    fn sr(&mut self) -> u32 {
        self.get(reg::SR)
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

    /// Have the core run stub `stub` at `stubs`, with `r0`, `r1` and `r3`.
    fn go(&mut self, stubs: u32, stub: usize, r0: u32, r1: u32, r3: u32) {
        let cpu = &mut self.mcu.cpu;
        (cpu.pc, cpu.r[0], cpu.r[1], cpu.r[3]) = (stubs + self.starts[stub], r0, r1, r3);
    }

    /// Have the core write to `address` from the RAM, and wait 2 µs.
    fn try_store(&mut self, address: u32, size: Size, value: u32) -> Result<(), String> {
        let stub = if size == Size::Word { 0 } else { 1 };
        self.go(IN_RAM, stub, address, value, 0);
        self.try_for_us(2)
    }

    #[track_caller]
    fn store(&mut self, address: u32, size: Size, value: u32) -> &mut Self {
        self.try_store(address, size, value).unwrap();
        self
    }

    /// Have the core program the double word `value` at `address`, and wait 2
    /// µs.
    #[track_caller]
    fn program(&mut self, address: u32, value: u64) -> &mut Self {
        self.go(IN_RAM, 3, address, value as u32, (value >> 32) as u32);
        self.pass_us(2)
    }

    fn word(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    fn double(&mut self, address: u32) -> u64 {
        u64::from(self.word(address + 4)) << 32 | u64::from(self.word(address))
    }

    /// Write FLASH_CR with `cr` and STRT, and return the time until BSY1
    /// clears.
    #[track_caller]
    fn erase(&mut self, cr: u32) -> Time {
        let start = self.mcu.now();
        self.mcu.write(BASE + reg::CR, Size::Word, cr | STRT).unwrap();
        self.pass_us(1);
        assert_eq!(self.sr(), BSY1 | CFGBSY);
        self.until_ready(start)
    }

    /// The time from `start` until BSY1 clears, by steps of 100 µs.
    #[track_caller]
    fn until_ready(&mut self, start: Time) -> Time {
        while self.sr() & BSY1 != 0 {
            self.pass_us(100);
        }
        self.mcu.now() - start
    }

    fn requests(&self) -> bool {
        *self.mcu.chip.io.interrupts(self.mcu.cycles()) == Lines::line(IRQ)
    }
}

// ---- FLASH_ACR ----

/// RM section 4.7.1: FLASH_ACR resets to 0x0004_0600.
#[test]
fn acr_starts_with_its_reset_value() {
    let mut b = Bench::locked();
    assert_eq!(b.get(reg::ACR), 0x0004_0600);
    assert_eq!(b.mcu.read(BASE + 1, Size::Byte), Ok(0x06));
}

/// RM section 4.7.1: FLASH_ACR's reset value holds for every reset.
#[test]
fn a_reset_puts_acr_back() {
    let mut b = Bench::locked();
    b.set(reg::ACR, 0x0004_0501); // PRFTEN, a wait state, cache off
    b.mcu.reset(Reset::External).unwrap();
    b.pass_us(100);
    assert_eq!(b.get(reg::ACR), 0x0004_0600);
}

/// LATENCY sets the flash wait states the clock tree checks HCLK against.
///
/// RM section 4.7.1 and table 14: one wait state is needed above 24 MHz, so
/// LATENCY cannot drop to 0 while HCLK is 48 MHz. RM section 6.4.1: HSIDIV 0
/// gives the HSI48 undivided, and 1 halves it.
#[test]
fn latency_is_shared_with_the_clock_tree() {
    let mut b = Bench::locked();
    b.mcu.write(BASE, Size::Byte, 1).unwrap();
    assert_eq!(b.get(reg::ACR), 0x0004_0601);
    b.mcu.write(RCC_CR, Size::Word, 0x0000_0540).unwrap();
    b.pass_us(1);
    assert!(b.refusal(reg::ACR, 0x0004_0600).contains(TOO_FAST));
    assert_eq!(b.get(reg::ACR), 0x0004_0601, "a refused write changes nothing");
    b.mcu.write(RCC_CR, Size::Word, 0x0000_0D40).unwrap();
    b.pass_us(1);
    b.set(reg::ACR, 0x0004_0600);
    assert_eq!(b.mcu.chip.shared::<Shared>().clocks.flash_latency(), 0);
}

/// PRFTEN, ICEN and ICRST read back as written.
///
/// RM section 4.7.1: the three bits are read/write. Prefetch and the cache
/// change only timing, which the model does not count.
#[test]
fn prefetch_and_cache_bits_are_kept() {
    let mut b = Bench::locked();
    b.set(reg::ACR, 0x0004_0500).set(reg::ACR, 0x0004_0D00);
    assert_eq!(b.get(reg::ACR), 0x0004_0D00);
}

/// Reserved latencies, a cache reset while the cache is on, reserved bits, the
/// option bytes and the registers without a model are refused.
///
/// RM section 4.7.1: LATENCY values other than 000 and 001 are reserved, and
/// ICRST "can be written only when the instruction cache is disabled".
#[test]
fn unmodelled_writes_are_refused() {
    let mut b = Bench::locked();
    let cases = [
        (reg::ACR, 0x0004_0602, "a reserved FLASH_ACR LATENCY value"),
        (reg::ACR, 0x0004_0E00, "resetting the instruction cache while it is enabled"),
        (reg::ACR, 0x0004_0200, "changing a reserved bit of FLASH_ACR"),
        (reg::OPTKEYR, 0x0819_2A3B, "the option bytes (FLASH_OPTKEYR)"),
    ];
    for (register, value, what) in cases {
        let text = b.refusal(register, value);
        assert!(text.contains(what), "{text}");
    }
    assert!(b.mcu.read(BASE + 0x20, Size::Word).is_err(), "FLASH_OPTR");
    assert_eq!(b.get(reg::ACR), 0x0004_0600);
}

// ---- the lock ----

/// RM sections 4.3.4 and 4.7.5: FLASH_CR resets to 0xC000_0000, locked, and
/// KEY1 and KEY2 unlock it until LOCK is set. A locked one takes no write.
/// OPTLOCK can only be set.
#[test]
fn two_keys_unlock_cr_and_lock_locks_it() {
    let mut b = Bench::locked();
    assert_eq!(b.get(reg::CR), LOCK | OPTLOCK);
    b.set(reg::CR, PG).set(reg::KEYR, KEYS[0]);
    assert_eq!(b.get(reg::CR), LOCK | OPTLOCK, "after one key");
    b.set(reg::KEYR, KEYS[1]).set(reg::CR, PG);
    assert_eq!(b.get(reg::CR), PG | OPTLOCK);
    b.set(reg::CR, LOCK).set(reg::CR, PG);
    assert_eq!(b.get(reg::CR), LOCK | OPTLOCK);
    b.unlock();
    assert_eq!(b.get(reg::CR), OPTLOCK);
}

/// RM section 4.3.4: "In the case of a wrong key sequence, a bus error is
/// detected and a Hard Fault interrupt is generated."
#[test]
fn a_wrong_key_is_a_fault() {
    let mut b = Bench::locked();
    assert!(b.refusal(reg::KEYR, KEYS[1]).contains("a wrong key"));
    let mut b = Bench::locked();
    b.set(reg::KEYR, KEYS[0]);
    assert!(b.refusal(reg::KEYR, KEYS[0]).contains("a wrong key"));
    assert!(bench(0).refusal(reg::KEYR, KEYS[0]).contains("while FLASH_CR is not locked"));
}

// ---- programming ----

/// RM section 4.3.6: with PG set, a word at an address aligned to a double word
/// and the one after it program the double word. RM section 4.7.4: CFGBSY is
/// set "when the first word is sent", and BSY1 "at the beginning of the flash
/// memory operation". DS table 43: tprog is 85 µs, typically.
#[test]
fn two_words_program_a_double_word_in_tprog() {
    let mut b = bench(PG);
    b.store(TARGET, Size::Word, 0x1122_3344);
    assert_eq!((b.sr(), b.word(TARGET)), (CFGBSY, u32::MAX), "after the first word");
    b.store(TARGET + 4, Size::Word, 0x5566_7788);
    assert_eq!(b.sr(), BSY1 | CFGBSY, "under way");
    b.pass_us(80);
    assert_eq!(b.sr(), BSY1 | CFGBSY, "after 82 µs");
    b.pass_us(5);
    assert_eq!((b.sr(), b.double(TARGET)), (0, 0x5566_7788_1122_3344));
}

/// RM table 25: EOP "is set only if EOPIE is set", and requests the interrupt
/// with it. Writing 1 clears it.
#[test]
fn with_eopie_the_end_sets_eop_and_requests_the_interrupt() {
    let mut b = bench(PG | EOPIE);
    b.program(TARGET, 0).pass_us(90);
    assert_eq!(b.sr(), EOP);
    assert!(b.requests());
    assert_eq!(b.set(reg::SR, EOP).sr(), 0);
    assert!(!b.requests());
}

/// RM section 4.3.4: "During a program/erase operation to the flash memory, any
/// attempt to read the flash memory stalls the bus. The read operation proceeds
/// correctly once the program/erase operation has completed."
#[test]
fn a_read_of_the_flash_waits_until_it_is_programmed() {
    let mut b = bench(PG);
    b.program(TARGET, 0x1234_5678);
    b.go(IN_RAM, 2, TARGET, 0, 0);
    b.pass_us(5);
    assert_eq!(b.mcu.cpu.r[2], 0, "the read waits");
    b.pass_us(90);
    assert_eq!(b.mcu.cpu.r[2], 0x1234_5678);
}

/// The same for the code that programs from the flash.
#[test]
fn code_in_the_flash_waits_until_the_flash_is_programmed() {
    let mut b = bench(PG);
    b.go(IN_FLASH, 3, TARGET, 0x1234_5678, 0);
    b.pass_us(50);
    assert_eq!(b.sr(), BSY1 | CFGBSY);
    b.pass_us(50);
    assert_eq!((b.sr(), b.double(TARGET)), (0, 0x1234_5678));
}

/// RM section 4.7.4: PROGERR is set "when a double-word address to be
/// programmed contains a value different from '0xFFFF FFFF' before
/// programming, except if the data to write is '0x0000 0000'".
#[test]
fn a_double_word_that_is_not_erased_takes_only_0() {
    let mut b = bench(PG);
    b.program(TARGET, 0xFFFF_FFFF_0F0F_0F0F).pass_us(90);
    b.program(TARGET, 0x0F0F_0F0F_0F0F_0F0F);
    assert_eq!((b.sr(), b.double(TARGET)), (PROGERR, 0xFFFF_FFFF_0F0F_0F0F));
    b.set(reg::SR, PROGERR).program(TARGET, 0).pass_us(90);
    assert_eq!((b.sr(), b.double(TARGET)), (0, 0));
}

/// RM section 4.3.6: SIZERR for a byte or a half-word, PGAERR for a first word
/// not aligned to a double word or a second one that "doesn’t belong to the
/// same double word address", and PGSERR for a write without PG, or with PER
/// or MER1 set. Section 4.7.4: "Cleared by writing 1."
#[test]
fn a_write_that_breaks_the_sequence_sets_an_error_and_programs_nothing() {
    for (cr, address, size, flag) in [
        (PG, TARGET, Size::Half, SIZERR),
        (PG, TARGET + 4, Size::Word, PGAERR),
        (0, TARGET, Size::Word, PGSERR),
        (PG | PER, TARGET, Size::Word, PGSERR),
        (PG | MER1, TARGET, Size::Word, PGSERR),
    ] {
        let mut b = bench(cr);
        b.store(address, size, 0);
        assert_eq!((b.sr(), b.word(TARGET)), (flag, u32::MAX), "{cr:#x} {size:?}");
        assert_eq!(b.set(reg::SR, flag).sr(), 0);
    }
    let mut b = bench(PG);
    b.store(TARGET, Size::Word, 0).store(TARGET + 12, Size::Word, 0);
    assert_eq!((b.sr(), b.double(TARGET)), (PGAERR, u64::MAX), "a second word elsewhere");
    let mut b = Bench::locked();
    b.store(TARGET, Size::Word, 0);
    assert_eq!(b.sr(), PGSERR, "while FLASH_CR is locked");
}

/// RM section 4.3.6: PGSERR is "set also if PROGERR, SIZERR, PGAERR, WRPERR,
/// MISSERR, FASTERR or PGSERR is set due to a previous programming error".
/// With ERRIE an error sets OPERR, which requests the interrupt (RM table 25).
#[test]
fn an_error_left_set_keeps_the_next_operation_from_starting() {
    let mut b = bench(PG | ERRIE);
    b.store(TARGET, Size::Half, 0);
    assert_eq!(b.sr(), SIZERR | OPERR);
    assert!(b.requests());
    b.program(TARGET, 0);
    assert_eq!((b.sr(), b.double(TARGET)), (SIZERR | PGSERR | OPERR, u64::MAX));
    b.set(reg::CR, PER | 8 << 3 | ERRIE).set(reg::CR, PER | 8 << 3 | ERRIE | STRT);
    assert_eq!(b.get(reg::CR) & STRT, 0, "no erase");
}

// ---- erasing ----

/// RM section 4.3.5: PER, PNB and STRT erase a page of 2 KB, and no other. DS
/// table 43: that takes 22 ms. STRT clears at the end (RM section 4.7.5).
#[test]
fn a_page_erase_erases_page_pnb_in_terase() {
    let mut b = bench(PG);
    for address in [TARGET - 8, TARGET, TARGET + PAGE - 8, TARGET + PAGE] {
        b.program(address, 0).pass_us(90);
    }
    b.set(reg::CR, 0);
    let took = b.erase(PER | 8 << 3);
    assert!(took >= Time::from_us(22_000) && took < Time::from_us(22_200), "{took:?}");
    assert_eq!(b.get(reg::CR), OPTLOCK | PER | 8 << 3);
    let doubles = [TARGET - 8, TARGET, TARGET + PAGE - 8, TARGET + PAGE].map(|at| b.double(at));
    assert_eq!(doubles, [0, u64::MAX, u64::MAX, 0]);
}

/// RM section 4.3.5: MER1 and STRT erase all of the main flash, the program
/// too. DS table 43: that takes 22.1 ms.
#[test]
fn a_mass_erase_erases_the_main_flash_in_tme() {
    let mut b = bench(PG);
    b.program(TARGET, 0).pass_us(90).set(reg::CR, 0);
    let took = b.erase(MER1);
    assert!(took >= Time::from_us(22_100) && took < Time::from_us(22_300), "{took:?}");
    assert_eq!([FLASH, IN_FLASH, TARGET].map(|at| b.word(at)), [u32::MAX; 3]);
}

/// RM section 4.3.6: PGSERR "in the mass erase sequence: PG, FSTPG, and PER are
/// not cleared when MER1 is set", and in the page erase sequence when "PG,
/// FSTPG and MER1 are not cleared".
#[test]
fn an_erase_with_programming_selected_sets_pgserr() {
    for cr in [PG | MER1, PG | PER, PER | MER1] {
        let mut b = bench(0);
        b.set(reg::CR, cr | STRT);
        assert_eq!((b.sr(), b.get(reg::CR) & STRT), (PGSERR, 0), "{cr:#x}");
    }
}

// ---- faults ----

/// What the model does not have, or the documents leave open, is a fault.
///
/// RM section 4.7.5: FLASH_CR "must not be modified when CFGBSY [...] is set.
/// This would result in a HardFault exception." PNB: "Values corresponding to
/// addresses outside the main flash memory are not allowed."
#[test]
fn what_the_model_does_not_have_is_a_fault() {
    for (cr, what) in [
        (STRT, "STRT with neither PER nor MER1 set"),
        (PER | 16 << 3 | STRT, "a page beyond the main flash"),
        (FSTPG, "fast programming"),
        (OPTSTRT, "the option bytes"),
        (SEC_PROT, "the securable memory area"),
        (1 << 15, "setting a reserved bit of FLASH_CR"),
    ] {
        let text = bench(0).refusal(reg::CR, cr);
        assert!(text.contains(what), "{text}");
    }
    let mut b = bench(PG);
    b.store(TARGET, Size::Word, 0);
    assert!(b.refusal(reg::CR, 0).contains("while FLASH_SR's CFGBSY is set"));
    let mut b = bench(PG);
    let text = b.mcu.write(TARGET, Size::Word, 0).unwrap_err().to_string();
    assert!(text.contains("by a debugger"), "{text}");
    let text = b.try_store(8 * PAGE, Size::Word, 0).unwrap_err();
    assert!(text.contains("through its addresses from 0"), "{text}");
    let mut b = bench(PG);
    b.program(TARGET, 0);
    let text = b.try_store(TARGET + 8, Size::Word, 0).unwrap_err();
    assert!(text.contains("while FLASH_SR's BSY1 is set"), "{text}");
}

/// RM section 4.3.4: "The success of a data word programming operation and a
/// page/bank erase operation is not guaranteed if aborted due to device reset".
#[test]
fn a_reset_during_an_operation_is_a_fault() {
    let mut b = bench(0);
    b.set(reg::CR, MER1 | STRT);
    b.mcu.reset(Reset::External).unwrap();
    assert!(b.try_for_us(100).unwrap_err().contains("after a reset during a program"));
}

/// The STM32G071's flash interface programs as the STM32C031's: RM0444 rev 6
/// section 3.3.7, and DS12232 rev 5 table 44, with tprog at 85 µs.
#[test]
fn the_g071_programs_a_double_word_in_tprog() {
    let mut b = Bench::of(Config::new(stm32g071::device()));
    b.unlock();
    b.set(reg::CR, PG).program(TARGET, 0x0123_4567_89AB_CDEF).pass_us(80);
    assert_eq!(b.sr(), BSY1 | CFGBSY);
    b.pass_us(5);
    assert_eq!((b.sr(), b.double(TARGET)), (0, 0x0123_4567_89AB_CDEF));
}

/// What the flash holds survives a reset, which puts FLASH_CR back to locked.
///
/// RM section 4.7.5: FLASH_CR's "Reset value: 0xC000 0000".
#[test]
fn a_programmed_double_word_survives_a_reset() {
    let mut b = bench(PG);
    b.program(TARGET, 0x0123_4567_89AB_CDEF).pass_us(90);
    b.mcu.reset(Reset::External).unwrap();
    b.pass_us(100);
    assert_eq!((b.get(reg::CR), b.double(TARGET)), (LOCK | OPTLOCK, 0x0123_4567_89AB_CDEF));
}
