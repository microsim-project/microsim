//! Tests of the STM32F4's flash memory interface.
//!
//! RM is RM0383 rev 4, DS is DS10314 rev 8. The parameters are typical:
//! programming takes 16 µs (DS table 45). HCLK is the HSI's 16 MHz.

use microsim_asm::thumb_asm;
use microsim_core::Lines;
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, parse_elf};

use super::*;
use crate::clocks::TOO_FAST;
use crate::stm32f411::{Config, Standalone, device};

const FLASH: u32 = 0x0800_0000;
const BASE: u32 = 0x4002_3C00;
const RCC_CR: u32 = 0x4002_3800;
const RCC_CFGR: u32 = 0x4002_3808;
/// Sector 2, which the program is not in.
const TARGET: u32 = FLASH + 0x8000;
/// PSIZE for 16 and 32 bits.
const X16: u32 = 1 << 8;
const X32: u32 = 2 << 8;

/// `str`, `strh` and `strb` of `r1` to `[r0]`, and `ldr r2, [r0]`. Each is
/// followed by `b .`.
const STUBS: [u16; 4] = [0x6001, 0x8001, 0x7001, 0x6802];
const LOOP: u16 = 0xE7FE;
/// Where the stubs are in the RAM and in the flash.
const IN_RAM: u32 = 0x2000_0800;
const IN_FLASH: u32 = FLASH + 0x800;

/// An STM32F411 whose core loops in the RAM. The test accesses the registers
/// as a debugger would, and has the core access the flash with a stub.
struct Bench {
    mcu: Standalone,
}

/// A chip on 3.3 V with FLASH_CR unlocked, and `cr` in it.
fn bench(cr: u32) -> Bench {
    let mut b = Bench::locked();
    b.unlock();
    b.set(reg::CR, cr);
    b
}

fn sector_bits(number: u32) -> u32 {
    SER | number << 3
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
        mcu.set_volts(3.3);
        mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
        let halves: Vec<u16> = STUBS.iter().flat_map(|&stub| [stub, LOOP]).collect();
        // In the flash, a store and a move after it too.
        let data: Vec<u8> = halves
            .iter()
            .chain(&[0x6001, 0x000A, LOOP])
            .flat_map(|half| half.to_le_bytes())
            .collect();
        mcu.load(&[Segment { addr: IN_FLASH, data }]).unwrap();
        for (address, &half) in (IN_RAM..).step_by(2).zip(&halves) {
            mcu.write(address, Size::Half, half.into()).unwrap();
        }
        let mut b = Bench { mcu };
        b.pass_us(1);
        // The loop after a stub.
        b.mcu.cpu.pc = IN_RAM + 2;
        b
    }

    fn unlock(&mut self) {
        for key in KEYS {
            self.set(reg::KEYR, key);
        }
    }

    /// Unlock FLASH_OPTCR and write `options` to it.
    #[track_caller]
    fn choose(&mut self, options: u32) -> &mut Self {
        for key in OPTION_KEYS {
            self.set(reg::OPTKEYR, key);
        }
        self.set(reg::OPTCR, options)
    }

    /// Program the option bytes with `options`. The time that takes.
    #[track_caller]
    fn program_options(&mut self, options: u32) -> Time {
        let start = self.mcu.now();
        self.choose(options).set(reg::OPTCR, options | OPTSTRT);
        assert_eq!(self.sr() & BSY, BSY);
        self.until_ready(start)
    }

    /// Reset the chip, and wait until it runs.
    fn reset(&mut self) -> &mut Self {
        self.mcu.reset(Reset::External).unwrap();
        self.pass_us(100);
        self.mcu.cpu.pc = IN_RAM + 2;
        self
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

    /// Have the core run `stub`, one of [`STUBS`], at `stubs`.
    fn go(&mut self, stubs: u32, stub: u32, address: u32, value: u32) {
        let cpu = &mut self.mcu.cpu;
        (cpu.pc, cpu.r[0], cpu.r[1]) = (stubs + 4 * stub, address, value);
    }

    /// Have the core write to `address` from the RAM, and wait 2 µs.
    fn try_store(&mut self, address: u32, size: Size, value: u32) -> Result<(), String> {
        let stub = match size {
            Size::Word => 0,
            Size::Half => 1,
            Size::Byte => 2,
        };
        self.go(IN_RAM, stub, address, value);
        self.try_for_us(2)
    }

    #[track_caller]
    fn store(&mut self, address: u32, size: Size, value: u32) -> &mut Self {
        self.try_store(address, size, value).unwrap();
        self
    }

    fn word(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    /// Set STRT, and return the time until BSY clears.
    #[track_caller]
    fn erase(&mut self) -> Time {
        let cr = self.get(reg::CR);
        let start = self.mcu.now();
        self.mcu.write(BASE + reg::CR, Size::Word, cr | STRT).unwrap();
        self.pass_us(1);
        assert_eq!(self.sr() & BSY, BSY);
        self.until_ready(start)
    }

    /// The time from `start` until BSY clears, by steps of 1 ms.
    #[track_caller]
    fn until_ready(&mut self, start: Time) -> Time {
        while self.sr() & BSY != 0 {
            self.pass_us(1000);
        }
        self.mcu.now() - start
    }

    fn requests(&self) -> bool {
        *self.mcu.chip.io.interrupts(self.mcu.cycles()) == Lines::line(4)
    }
}

// ---- FLASH_ACR ----

/// RM section 3.8.1: FLASH_ACR resets to 0, and takes "word, half-word and byte
/// access". PRFTEN is bit 8, ICEN bit 9 and DCEN bit 10.
#[test]
fn acr_starts_at_0_and_takes_bytes_and_half_words() {
    let mut b = Bench::locked();
    assert_eq!(b.get(reg::ACR), 0);
    b.mcu.write(BASE, Size::Byte, 3).unwrap();
    b.mcu.write(BASE + 1, Size::Byte, 0b111).unwrap();
    assert_eq!((b.get(reg::ACR), b.mcu.read(BASE, Size::Half).unwrap()), (0x703, 0x703));
}

/// RM table 5: from 2.7 V, 100 MHz need 3 wait states. From 2.4 V they need 4,
/// from 2.1 V 5, and below 6. Each range begins at its lower voltage.
#[test]
fn the_supply_decides_the_wait_states_for_100_mhz() {
    for (volts, needed) in
        [(3.6, 3), (2.7, 3), (2.69, 4), (2.4, 4), (2.39, 5), (2.1, 5), (2.09, 6), (1.8, 6)]
    {
        let mut b = Bench::locked();
        b.mcu.set_volts(volts);
        b.set(reg::ACR, needed - 1);
        let clocks = |b: &Bench| b.mcu.chip.shared::<Shared>().clocks.clone();
        assert_eq!(clocks(&b).set_hclk(100_000_000), refused(TOO_FAST), "{volts} V");
        b.set(reg::ACR, needed);
        assert_eq!(clocks(&b).set_hclk(100_000_000), Ok(()), "{volts} V");
    }
}

/// RM table 5: 64 MHz need 1 wait state from 2.7 V. RM section 3.4.1 has the
/// firmware lower HCLK before LATENCY.
#[test]
fn latency_stays_at_what_hclk_needs() {
    let mut b = Bench::locked();
    b.set(reg::ACR, 1);
    // The HSI by 8, times 64 and by 2 (RM section 6.3.2), with PCLK1 at half
    // of HCLK.
    for (address, value) in [
        (RCC_CR + 4, 4 << 24 | 64 << 6 | 8),
        (RCC_CR, 1 << 24 | 0x83),
        (RCC_CFGR, 0b100 << 10 | 0b10),
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
        b.pass_us(400);
    }
    assert!(b.refusal(reg::ACR, 0).contains(TOO_FAST));
    assert_eq!(b.get(reg::ACR), 1, "a refused write changes nothing");
}

/// RM section 3.8.1: LATENCY goes up to 15 wait states.
#[test]
fn latency_takes_up_to_15_wait_states() {
    let mut b = Bench::locked();
    assert_eq!(b.set(reg::ACR, 15).get(reg::ACR), 15);
}

/// RM section 3.4.1: "The prefetch buffer must be disabled when the supply
/// voltage is below 2.1 V."
#[test]
fn the_prefetch_needs_a_supply_of_2_1_v() {
    let mut b = Bench::locked();
    b.mcu.set_volts(2.1);
    b.set(reg::ACR, PRFTEN).set(reg::ACR, 0).mcu.set_volts(2.0);
    assert!(b.refusal(reg::ACR, PRFTEN).contains("the flash prefetch at a supply below 2.1 V"));
}

/// RM section 3.8.1: ICRST and DCRST "can be written only when" the cache "is
/// disabled". ICRST is write-only.
#[test]
fn a_cache_is_reset_only_while_it_is_disabled() {
    let mut b = Bench::locked();
    assert_eq!(b.set(reg::ACR, ICRST | DCRST).get(reg::ACR), DCRST);
    b.set(reg::ACR, ICEN | DCEN);
    for reset in [ICRST, DCRST] {
        let text = b.refusal(reg::ACR, ICEN | DCEN | reset);
        assert!(text.contains("a reset of a flash cache that is enabled"), "{text}");
    }
}

// ---- the lock ----

/// RM sections 3.5.1 and 3.8.5: FLASH_CR resets to 0x8000_0000, locked, and
/// KEY1 and KEY2 unlock it until LOCK is set. A locked one takes no write.
#[test]
fn two_keys_unlock_cr_and_lock_locks_it() {
    let mut b = Bench::locked();
    assert_eq!(b.get(reg::CR), LOCK);
    b.set(reg::CR, PG).set(reg::KEYR, KEYS[0]);
    assert_eq!(b.get(reg::CR), LOCK, "after one key");
    b.set(reg::KEYR, KEYS[1]).set(reg::CR, PG | X32);
    assert_eq!(b.get(reg::CR), PG | X32);
    b.set(reg::CR, LOCK).set(reg::CR, PG);
    assert_eq!(b.get(reg::CR), LOCK);
    b.unlock();
    assert_eq!(b.get(reg::CR), 0);
}

/// RM section 3.5.1: "Any wrong sequence returns a bus error and lock up the
/// FLASH_CR register until the next reset."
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

/// RM section 3.5.4: with PG set, the core programs by bytes, half-words and
/// words, for x8, x16 and x32. DS table 45: each takes 16 µs, typically.
#[test]
fn a_write_programs_as_wide_as_psize_in_tprog() {
    for (size, psize, expected) in [
        (Size::Byte, 0, 0xFFFF_FF44),
        (Size::Half, X16, 0xFFFF_3344),
        (Size::Word, X32, 0x1122_3344),
    ] {
        let mut b = bench(PG | psize);
        b.store(TARGET, size, 0x1122_3344);
        assert_eq!((b.sr(), b.word(TARGET)), (BSY, u32::MAX), "{size:?} under way");
        b.pass_us(13);
        assert_eq!(b.sr(), BSY, "{size:?} after 15 µs");
        b.pass_us(2);
        assert_eq!((b.sr(), b.word(TARGET)), (0, expected), "{size:?}");
    }
}

/// RM section 3.5.4: "Successive write operations are possible without the need
/// of an erase operation when changing bits from '1' to '0'. Writing '1'
/// requires a flash memory erase operation."
#[test]
fn programming_clears_bits_and_a_1_over_a_0_is_a_fault() {
    let mut b = bench(PG | X32);
    for value in [0xFFFF_0F0F, 0x0F0F_0F0F, 0x0F0F_0F0F, 0] {
        b.store(TARGET, Size::Word, value).pass_us(20);
        assert_eq!(b.word(TARGET), value);
    }
    let text = b.try_store(TARGET, Size::Word, 1).unwrap_err();
    assert!(text.contains("programming a 1 where the flash has a 0"), "{text}");
}

/// RM section 3.5.4: an access of another size than PSIZE sets PGPERR, and one
/// without PG PGSERR. "The write operation is not performed."
#[test]
fn a_write_that_does_not_fit_cr_sets_an_error_and_programs_nothing() {
    for (cr, size, flag) in [
        (PG | X32, Size::Byte, PGPERR),
        (PG | X32, Size::Half, PGPERR),
        (PG | X16, Size::Word, PGPERR),
        (PG, Size::Word, PGPERR),
        (X32, Size::Word, PGSERR),
        (SER | X32, Size::Word, PGSERR),
    ] {
        let mut b = bench(cr);
        b.store(TARGET, size, 0);
        assert_eq!((b.sr(), b.word(TARGET)), (flag, u32::MAX), "{cr:#x} {size:?}");
        // Section 3.8.4: "Cleared by writing 1."
        assert_eq!(b.set(reg::SR, flag).sr(), 0);
    }
    let mut b = Bench::locked();
    b.store(TARGET, Size::Word, 0);
    assert_eq!(b.sr(), PGSERR, "while FLASH_CR is locked");
}

/// RM section 3.5: a read of the flash during an operation "causes the bus to
/// stall", and is "processed correctly once the program operation has
/// completed".
#[test]
fn a_read_of_the_flash_waits_until_it_is_programmed() {
    let mut b = bench(PG | X32);
    b.store(TARGET, Size::Word, 0x1234_5678);
    b.go(IN_RAM, 3, TARGET, 0);
    b.pass_us(5);
    assert_eq!(b.mcu.cpu.r[2], 0, "the read waits");
    b.pass_us(15);
    assert_eq!(b.mcu.cpu.r[2], 0x1234_5678);
}

/// The same for the code: "code or data fetches cannot be performed while a
/// write/erase operation is ongoing".
#[test]
fn code_in_the_flash_waits_until_the_flash_is_programmed() {
    let mut b = bench(PG | X32);
    b.go(IN_FLASH + 4 * STUBS.len() as u32, 0, TARGET, 0x1234_5678);
    b.pass_us(10);
    assert_eq!((b.sr(), b.mcu.cpu.r[2]), (BSY, 0));
    b.pass_us(10);
    assert_eq!((b.sr(), b.mcu.cpu.r[2], b.word(TARGET)), (0, 0x1234_5678, 0x1234_5678));
}

/// RM section 3.5.1: a write of FLASH_CR with BSY set "causes the AHB bus to
/// stall until the BSY bit is cleared".
#[test]
fn a_write_of_cr_waits_until_the_operation_is_over() {
    let mut b = bench(PG | X32);
    b.store(TARGET, Size::Word, 0).store(BASE + reg::CR, Size::Word, X16);
    assert_eq!(b.sr(), BSY);
    b.pass_us(20);
    assert_eq!((b.sr(), b.get(reg::CR), b.word(TARGET)), (0, X16, 0));
}

// ---- erasing ----

/// RM table 4: sectors of 16, 64 and 128 KB. RM section 3.5.3: SER, SNB and
/// STRT erase one, and no other. DS table 45: that takes 250, 550 and 1000 ms
/// with PSIZE x32, typically.
#[test]
fn a_sector_erase_erases_the_sector_snb_in_terase() {
    for (number, first, last, ms) in [
        (1, 0x4000, 0x7FFF, 250),
        (3, 0xC000, 0xFFFF, 250),
        (4, 0x1_0000, 0x1_FFFF, 550),
        (5, 0x2_0000, 0x3_FFFF, 1000),
        (7, 0x6_0000, 0x7_FFFF, 1000),
    ] {
        let mut b = bench(sector_bits(number) | X32);
        let around = [first - 4, first, last - 3, last + 1].map(|offset| FLASH + offset);
        let inside = |address| address < FLASH + 0x8_0000;
        for addr in around.into_iter().filter(|&address| inside(address)) {
            b.mcu.load(&[Segment { addr, data: vec![0; 4] }]).unwrap();
        }
        let took = b.erase().as_ps() / 1_000_000_000;
        assert_eq!((took, b.sr(), b.get(reg::CR) & STRT), (ms, 0, 0), "sector {number}");
        let [before, start, end, after] =
            around.map(|address| if inside(address) { b.word(address) } else { 0 });
        assert_eq!((before, start, end, after), (0, u32::MAX, u32::MAX, 0), "sector {number}");
    }
}

/// DS table 45: an erase takes longer with a lower PSIZE.
#[test]
fn the_time_of_an_erase_depends_on_psize() {
    for (cr, ms) in [
        (sector_bits(1), 400),
        (sector_bits(1) | X16, 300),
        (sector_bits(4), 1200),
        (sector_bits(4) | X16, 700),
        (sector_bits(5), 2000),
        (sector_bits(5) | X16, 1300),
        (MER, 8000),
        (MER | X16, 5500),
        (MER | X32, 4000),
    ] {
        assert_eq!(bench(cr).erase().as_ps() / 1_000_000_000, ms, "FLASH_CR {cr:#x}");
    }
}

/// RM section 3.5.3: MER erases the main flash. "Mass Erase does not affect the
/// OTP sector."
#[test]
fn a_mass_erase_erases_all_but_the_otp_area() {
    let mut b = bench(PG | X32);
    b.store(OTP, Size::Word, 0).pass_us(20).set(reg::CR, MER | X32).erase();
    assert_eq!([FLASH, IN_FLASH, FLASH + 0x7_FFFC].map(|at| b.word(at)), [u32::MAX; 3]);
    assert_eq!(b.word(OTP), 0);
}

/// RM section 3.6.4: WRPERR is set when "the Sector Number SNB field is not
/// valid". RM section 3.8.5: 8 to 15 are "not allowed".
#[test]
fn a_sector_that_does_not_exist_sets_wrperr() {
    for number in [8, 15] {
        let mut b = bench(sector_bits(number) | X32);
        b.set(reg::CR, sector_bits(number) | X32 | STRT);
        assert_eq!((b.sr(), b.get(reg::CR) & STRT), (WRPERR, 0));
    }
}

/// RM section 3.5.3 on neither SER nor MER, sections 3.5.3 and 3.6.4 on both,
/// and the procedures there, which set STRT in a write of its own.
#[test]
fn a_start_that_the_manual_leaves_open_is_a_fault() {
    for (cr, more, what) in [
        (X32, 0, "with neither SER nor MER"),
        (X32 | SER | MER, 0, "with both SER and MER"),
        (X32, SER, "in the write that selects the erase"),
        (X32 | SER, 1 << 3, "in the write that selects the erase"),
        (SER, X32, "in the write that selects the erase"),
    ] {
        let text = bench(cr).refusal(reg::CR, cr | more | STRT);
        assert!(text.contains(what), "{text}");
    }
}

// ---- the option bytes ----

/// FLASH_OPTCR as shipped, without OPTLOCK: RM section 3.8.6, whose reset value
/// is 0x0FFF_AAED.
const SHIPPED: u32 = 0x0FFF_AAEC;

/// RM section 3.8.6: the reset value has the option bytes and OPTLOCK. RM
/// tables 8 and 9: RDP and the user options are at 0x1FFF_C000, nWRP at
/// 0x1FFF_C008.
#[test]
fn optcr_and_the_option_bytes_are_as_shipped() {
    let mut b = Bench::locked();
    assert_eq!(b.get(reg::OPTCR), SHIPPED | OPTLOCK);
    let half = |b: &mut Bench, at| b.mcu.read(OPTION_BYTES + at, Size::Half).unwrap();
    assert_eq!((half(&mut b, 0), half(&mut b, 8)), (0xAAED, 0x0FFF));
    assert_eq!(b.mcu.read(OPTION_BYTES + 1, Size::Byte).unwrap(), 0xAA);
    let text = b.mcu.read(OPTION_BYTES + 2, Size::Half).unwrap_err().to_string();
    assert!(text.contains("a reserved part of the option bytes"), "{text}");
}

/// RM section 3.6.2: OPTKEY1 and OPTKEY2 unlock FLASH_OPTCR, and OPTLOCK locks
/// it. A locked one takes no write.
#[test]
fn two_keys_unlock_optcr_and_optlock_locks_it() {
    let mut b = Bench::locked();
    let changed = SHIPPED & !(1 << 16);
    b.set(reg::OPTCR, changed);
    assert_eq!(b.get(reg::OPTCR), SHIPPED | OPTLOCK);
    b.choose(changed);
    assert_eq!(b.get(reg::OPTCR), changed);
    b.set(reg::OPTCR, changed | OPTLOCK).set(reg::OPTCR, SHIPPED);
    assert_eq!(b.get(reg::OPTCR), changed | OPTLOCK);
    assert!(b.refusal(reg::OPTKEYR, OPTION_KEYS[1]).contains("a wrong key"));
}

/// RM section 3.6.2: OPTSTRT programs what FLASH_OPTCR holds, and a reset loads
/// it (section 3.8.6). Without OPTSTRT, a reset loads the option bytes as they
/// were.
#[test]
fn options_are_programmed_by_optstrt_and_loaded_by_a_reset() {
    let mut b = Bench::locked();
    let changed = SHIPPED & !(0b101 << 16);
    b.choose(changed).reset();
    assert_eq!(b.get(reg::OPTCR), SHIPPED | OPTLOCK);
    b.program_options(changed);
    assert_eq!(b.get(reg::OPTCR), changed, "OPTSTRT is cleared");
    let half = |at| b.mcu.read(OPTION_BYTES + at, Size::Half).unwrap();
    assert_eq!([0, 8].map(half), [0xAAED, 0x0FFA]);
    assert_eq!(b.reset().get(reg::OPTCR), changed | OPTLOCK);
}

/// RM section 3.6.4: a sector whose nWRP bit is low "cannot be erased or
/// programmed", and then "a mass erase cannot be performed". WRPERR is set.
#[test]
fn a_write_protected_sector_is_neither_programmed_nor_erased() {
    let config = Config::new(device()).option("nWRP", 0xFF & !(1 << 2 | 1 << 5));
    let mut b = Bench::of(config);
    b.unlock();
    // The last word of each sector around those protected, and the first.
    for (offset, is_protected) in [
        (0x7FFC, false),
        (0x8000, true),
        (0xBFFC, true),
        (0xC000, false),
        (0x1_FFFC, false),
        (0x2_0000, true),
        (0x3_FFFC, true),
        (0x4_0000, false),
    ] {
        b.set(reg::CR, PG | X32).store(FLASH + offset, Size::Word, 0).pass_us(20);
        let expected = if is_protected { (WRPERR, u32::MAX) } else { (0, 0) };
        assert_eq!((b.sr(), b.word(FLASH + offset)), expected, "{offset:#x}");
        b.set(reg::SR, WRPERR);
    }
    for cr in [sector_bits(2) | X32, sector_bits(5) | X32, MER | X32] {
        b.set(reg::CR, cr).set(reg::CR, cr | STRT);
        assert_eq!((b.sr(), b.get(reg::CR)), (WRPERR, cr));
        b.set(reg::SR, WRPERR);
    }
    b.set(reg::CR, sector_bits(3) | X32).erase();
    assert_eq!(b.word(FLASH + 0xC000), u32::MAX);
}

/// The same with a protection that firmware takes off: the sector can be
/// programmed as FLASH_OPTCR's bit is high.
#[test]
fn a_sector_is_programmed_after_its_protection_is_taken_off() {
    let mut b = Bench::of(Config::new(device()).option("nWRP", 0));
    b.unlock();
    b.program_options(SHIPPED);
    b.set(reg::CR, PG | X32).store(TARGET, Size::Word, 0).pass_us(20);
    assert_eq!((b.sr(), b.word(TARGET)), (0, 0));
}

/// RM section 3.8.6: "When changing the WDG mode from hardware to software or
/// from software to hardware, a system reset is required to make the change
/// effective." RM section 15.3.1: the hardware watchdog runs from the reset,
/// and so resets the chip after 512 ms (table 60, with the LSI at 32 kHz).
#[test]
fn the_hardware_watchdog_starts_with_the_reset_after_wdg_sw_is_programmed() {
    let mut b = Bench::locked();
    b.program_options(SHIPPED & !WDG_SW);
    let resets = |b: &Bench| b.mcu.chip.last_reset().map(|(cause, _)| cause);
    b.pass_us(1_000_000);
    assert_eq!(resets(&b), None);
    b.reset().pass_us(400_000);
    assert_eq!(resets(&b), Some(Reset::External));
    b.pass_us(200_000);
    assert_eq!(resets(&b), Some(Reset::Watchdog));
}

/// RM section 3.6.3: "When Level 1 is active, programming the protection option
/// byte (RDP) to Level 0 causes the flash memory to be mass-erased", and "when
/// the protection level is increased there is no mass erase".
#[test]
fn taking_back_the_read_protection_erases_the_main_flash() {
    let level = |rdp: u32| SHIPPED & !RDP | rdp << 8;
    let mut b = bench(PG | X32);
    for address in [TARGET, OTP] {
        b.store(address, Size::Word, 0x1234_5678).pass_us(20);
    }
    b.program_options(level(0x55));
    b.reset().unlock();
    b.set(reg::CR, X32);
    b.program_options(level(0x33));
    assert_eq!(b.word(TARGET), 0x1234_5678, "one level 1 for another");
    b.set(reg::OPTCR, level(0x33) | OPTLOCK);
    let took = b.program_options(level(0xAA));
    // DS table 45: 4 s for the mass erase.
    assert!(took >= Time::from_ms(4000), "{took}");
    assert_eq!([TARGET, FLASH, OTP].map(|at| b.word(at)), [u32::MAX, u32::MAX, 0x1234_5678]);
}

/// Options that the model leaves out, and changes that the manual does not
/// describe.
#[test]
fn other_changes_of_the_options_are_a_fault() {
    let config = || Config::new(device());
    for (config, options, what) in [
        (config(), SHIPPED | SPRMOD, "PCROP"),
        (config(), SHIPPED & !(1 << 24), "a reserved bit of FLASH_OPTCR"),
        (config(), SHIPPED | 1 << 4, "a reserved bit of FLASH_OPTCR"),
        (config(), SHIPPED & !(1 << 16) | OPTSTRT, "in the write that changes an option"),
    ] {
        let mut b = Bench::of(config);
        let text = b.choose(SHIPPED).refusal(reg::OPTCR, options);
        assert!(text.contains(what), "{text}");
    }
    for (config, options, what) in [
        (config(), SHIPPED & !(1 << 2), "the brown-out reset"),
        (config().option("RDP", 0xCC), 0x0FFF_CCEC, "at level 2 of the read protection"),
        (config().option("RDP", 0).option("nWRP", 0xFE), 0x0FFE_AAEC, "under write protection"),
    ] {
        let mut b = Bench::of(config);
        let text = b.choose(options).refusal(reg::OPTCR, options | OPTSTRT);
        assert!(text.contains(what), "{text}");
    }
    let mut b = Bench::locked();
    b.program_options(SHIPPED & !RDP);
    let text = b.set(reg::OPTCR, SHIPPED).refusal(reg::OPTCR, SHIPPED | OPTSTRT);
    assert!(text.contains("without a reset"), "{text}");
    let text = b.mcu.write(OPTION_BYTES, Size::Half, 0).unwrap_err().to_string();
    assert!(text.contains("other than through FLASH_OPTCR"), "{text}");
    // The config refuses what the model leaves out too.
    for (name, value) in [("BOR_LEV", 0), ("SPRMOD", 1)] {
        assert!(Standalone::new(config().option(name, value)).is_err(), "{name}");
    }
}

// ---- interrupts ----

/// RM section 3.5.5 and 3.8.4: EOP is set at the end of an operation if EOPIE
/// is, and requests the interrupt until 1 is written to it.
#[test]
fn the_end_of_an_operation_requests_an_interrupt_with_eopie() {
    let mut b = bench(PG | X32 | EOPIE);
    b.store(TARGET, Size::Word, 0);
    assert_eq!((b.sr(), b.requests()), (BSY, false));
    b.pass_us(20);
    assert_eq!((b.sr(), b.requests()), (EOP, true));
    b.set(reg::SR, EOP);
    assert_eq!((b.sr(), b.requests()), (0, false));
}

/// The same for errors: OPERR "is set only if error interrupts are enabled
/// (ERRIE = 1)", and requests the interrupt.
#[test]
fn an_error_sets_operr_and_requests_an_interrupt_with_errie() {
    let mut b = bench(X32 | ERRIE);
    b.store(TARGET, Size::Word, 0);
    assert_eq!((b.sr(), b.requests()), (PGSERR | OPERR, true));
    b.set(reg::SR, PGSERR);
    assert_eq!((b.sr(), b.requests()), (OPERR, true));
    b.set(reg::SR, OPERR);
    assert_eq!((b.sr(), b.requests()), (0, false));
}

// ---- the OTP area ----

/// RM section 3.7: 16 blocks of 32 bytes from 0x1FFF_7800 and their lock bytes
/// from 0x1FFF_7A00. A block is programmed "until the value 0x00 is programmed
/// in the corresponding OTP lock byte". RM section 3.6.4: then WRPERR is set.
#[test]
fn an_otp_block_is_programmed_until_its_lock_byte_is_0() {
    let mut b = bench(PG);
    let (block, lock) = (OTP + 3 * 32, OTP + 0x200 + 3);
    assert_eq!([block, OTP + 0x200].map(|at| b.word(at)), [u32::MAX; 2]);
    b.store(block, Size::Byte, 0x12).pass_us(20).store(lock, Size::Byte, 0).pass_us(20);
    assert_eq!([block, OTP + 0x200].map(|at| b.word(at)), [0xFFFF_FF12, 0x00FF_FFFF]);
    for address in [block, block + 31] {
        b.store(address, Size::Byte, 0);
        assert_eq!(b.sr(), WRPERR);
        b.set(reg::SR, WRPERR);
    }
    for address in [block - 1, block + 32] {
        b.store(address, Size::Byte, 0);
        assert_eq!(b.sr(), BSY, "the blocks around it are open");
        b.pass_us(20);
    }
}

/// RM section 3.7: "The lock bytes must only contain 0x00 and 0xFF values."
#[test]
fn an_otp_block_with_another_lock_byte_is_a_fault() {
    let mut b = bench(PG);
    b.store(OTP + 0x200, Size::Byte, 0xAA).pass_us(20);
    let text = b.try_store(OTP, Size::Byte, 0).unwrap_err();
    assert!(text.contains("neither 0x00 nor 0xFF"), "{text}");
}

// ---- what is a fault ----

/// RM table 6: x32 from 2.7 V, x16 from 2.1 V and x8 from 1.7 V. More "may lead
/// to unpredicted results". x64 needs the external VPP.
#[test]
fn psize_is_limited_by_the_supply() {
    for (volts, psize, size, fine) in [
        (2.7, X32, Size::Word, true),
        (2.69, X32, Size::Word, false),
        (2.1, X16, Size::Half, true),
        (2.09, X16, Size::Half, false),
        (1.8, 0, Size::Byte, true),
    ] {
        let mut b = bench(PG | psize);
        b.mcu.set_volts(volts);
        let result = b.try_store(TARGET, size, 0);
        assert_eq!(result.is_ok(), fine, "{volts} V {size:?}");
        if let Err(text) = result {
            assert!(text.contains("a PSIZE beyond what the supply voltage allows"), "{text}");
        }
    }
    let text = bench(PG | X16 | X32).try_store(TARGET, Size::Word, 0).unwrap_err();
    assert!(text.contains("external VPP"), "{text}");
}

/// RM section 3.5: "the CPU clock frequency (HCLK) must be at least 1 MHz".
#[test]
fn an_operation_needs_an_hclk_of_1_mhz() {
    // HPRE by 16, and by 64.
    for (hpre, fine) in [(0b1011, true), (0b1100, false)] {
        let mut b = bench(sector_bits(1) | X32);
        b.mcu.write(RCC_CFGR, Size::Word, hpre << 4).unwrap();
        b.pass_us(100);
        let result = b.mcu.write(BASE + reg::CR, Size::Word, sector_bits(1) | X32 | STRT);
        assert_eq!(result.is_ok(), fine);
        if let Err(fault) = result {
            assert!(fault.to_string().contains("with HCLK below 1 MHz"));
        }
    }
}

/// RM section 3.5: "The contents of the flash memory are not guaranteed if a
/// device reset occurs during a flash memory operation."
#[test]
fn a_reset_during_an_operation_is_a_fault() {
    let mut b = bench(PG | X32);
    b.store(TARGET, Size::Word, 0).mcu.reset(Reset::External).unwrap();
    let text = b.try_for_us(5000).unwrap_err();
    assert!(text.contains("after a reset during a program or erase operation"), "{text}");
}

/// A reset puts the registers back, and leaves the flash and the OTP area.
#[test]
fn a_reset_locks_cr_and_keeps_what_was_programmed() {
    let mut b = bench(PG | X32);
    b.set(reg::ACR, ICEN | 1);
    for address in [TARGET, OTP] {
        b.store(address, Size::Word, 0x1234_5678).pass_us(20);
    }
    b.store(TARGET + 1, Size::Byte, 0);
    assert_eq!(b.sr(), PGPERR);
    b.mcu.reset(Reset::External).unwrap();
    b.pass_us(5000);
    assert_eq!([reg::ACR, reg::SR, reg::CR].map(|register| b.get(register)), [0, 0, LOCK]);
    assert_eq!([TARGET, OTP].map(|address| b.word(address)), [0x1234_5678; 2]);
}

/// What the manual does not describe, or the model leaves out.
#[test]
fn other_writes_are_a_fault() {
    let mut b = bench(PG | X32);
    for (register, value, what) in [
        (reg::ACR, 1 << 4, "a reserved bit of FLASH_ACR"),
        (reg::ACR, 1 << 13, "a reserved bit of FLASH_ACR"),
        (reg::SR, 1 << 9, "a reserved bit of FLASH_SR"),
        (reg::CR, 1 << 7, "a reserved bit of FLASH_CR"),
    ] {
        let text = b.refusal(register, value);
        assert!(text.contains(what), "{text}");
    }
    let text = b.mcu.write(TARGET, Size::Word, 0).unwrap_err().to_string();
    assert!(text.contains("by a debugger or a DMA"), "{text}");
    for (address, cr, what) in [
        (0x8000, PG | X32, "its addresses from 0"),
        (TARGET, PG | SER | X32, "both PG and an erase"),
    ] {
        let text = bench(cr).try_store(address, Size::Word, 0).unwrap_err();
        assert!(text.contains(what), "{text}");
    }
    let mut b = bench(PG | X32);
    b.store(TARGET, Size::Word, 0);
    let text = b.try_store(TARGET + 4, Size::Word, 0).unwrap_err();
    assert!(text.contains("while FLASH_SR's BSY is set"), "{text}");
}
