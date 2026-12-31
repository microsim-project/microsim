//! Tests of the flash interface against the CH32V003 Reference Manual V1.9
//! ("RM") and the CH32V003 Datasheet V1.8 ("DS"), on a whole chip.
//!
//! The core runs from the RAM, but for the tests that say otherwise. The test
//! accesses the registers as a debugger would, and has the core write to the
//! flash. HCLK is 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_loader::Segment;

use super::*;
use crate::ch32v003::{Config, Standalone, device};
use crate::testing::{RCC_CTLR, read, set};

const FLASH: u32 = 0x0800_0000;
const BASE: u32 = 0x4002_2000;
/// Where the core runs.
const RAM: u32 = 0x2000_0000;
const IN_FLASH: u32 = FLASH + 0x100;
/// The 1 KB that the tests erase and program.
const TARGET: u32 = FLASH + 0x1000;
/// Longer than any operation: DS table 3-14.
const LONGEST: Time = Time::from_us(3_200);
const UNLOCKED: u32 = 0;

struct Bench {
    mcu: Standalone,
}

/// `li` of `value` to `register`, as LUI and ADDI.
fn li(register: u32, value: u32) -> [u32; 2] {
    let low = value & 0xFFF;
    let high = value.wrapping_add(0x800) & 0xFFFF_F000;
    [high | register << 7 | 0x37, low << 20 | register << 15 | register << 7 | 0x13]
}

/// A store of `size` of `value` to `address`, and a loop.
fn store_code(address: u32, size: Size, value: u32) -> Vec<u8> {
    let width = match size {
        Size::Byte => 0,
        Size::Half => 1,
        Size::Word => 2,
    };
    let ([a, b], [c, d]) = (li(10, address), li(11, value));
    let store = 11 << 20 | 10 << 15 | width << 12 | 0x23;
    [a, b, c, d, store, 0x6F].iter().flat_map(|word: &u32| word.to_le_bytes()).collect()
}

impl Bench {
    /// A chip out of reset, whose core loops in the RAM.
    fn locked(param: Param) -> Self {
        let config = Config::new(device()).params(param).skip_start_up();
        let mut b = Bench { mcu: Standalone::new(config).unwrap() };
        b.mcu.write(RAM, Size::Word, 0x6F).unwrap();
        b.mcu.cpu.pc = RAM;
        b.pass(Time::from_us(1))
    }

    /// The same with FLASH_CTLR and the fast modes unlocked.
    fn new() -> Self {
        let mut b = Bench::locked(Param::Minimum);
        for register in [reg::KEYR, reg::MODEKEYR] {
            KEYS.iter().for_each(|&key| b.set(register, key));
        }
        b
    }

    #[track_caller]
    fn set(&mut self, register: u32, value: u32) {
        set(&mut self.mcu, BASE + register, value);
    }

    #[track_caller]
    fn get(&mut self, register: u32) -> u32 {
        read(&mut self.mcu, BASE + register)
    }

    /// EOP and BSY.
    fn status(&mut self) -> u32 {
        self.get(reg::STATR) & !(1 << 15)
    }

    #[track_caller]
    fn refuses(&mut self, register: u32, value: u32, text: &str) {
        let fault = self.mcu.write(BASE + register, Size::Word, value).unwrap_err().to_string();
        assert!(fault.contains(text), "{fault}");
    }

    fn try_pass(&mut self, time: Time) -> Result<(), String> {
        let until = self.mcu.now() + time;
        self.mcu.advance_to(until).map(|_| ()).map_err(|fault| fault.to_string())
    }

    #[track_caller]
    fn pass(mut self, time: Time) -> Self {
        self.try_pass(time).unwrap();
        self
    }

    #[track_caller]
    fn wait(&mut self, time: Time) {
        self.try_pass(time).unwrap();
    }

    /// Have the core write to `address` from the RAM, and give it 5 us.
    fn try_store(&mut self, address: u32, size: Size, value: u32) -> Result<(), String> {
        self.try_run(&store_code(address, size, value))
    }

    /// Have the core run `code` from the RAM, and give it 5 us.
    fn try_run(&mut self, code: &[u8]) -> Result<(), String> {
        for (at, word) in (RAM..).step_by(4).zip(code.chunks(4)) {
            let word = u32::from_le_bytes(word.try_into().unwrap());
            self.mcu.write(at, Size::Word, word).unwrap();
        }
        self.mcu.cpu.pc = RAM;
        self.try_pass(Time::from_us(5))
    }

    /// The interrupts from line 0 that the PFIC has pending, which the core
    /// reads: PFIC_IPR1, RM section 6.5.2.
    fn pending(&mut self) -> u32 {
        let [a, b] = li(10, 0xE000_E020);
        // lw a2, 0(a0), and a loop.
        let code = [a, b, 0x0005_2603, 0x6F].map(u32::to_le_bytes).concat();
        self.try_run(&code).unwrap();
        self.mcu.cpu.x(12)
    }

    #[track_caller]
    fn store(&mut self, address: u32, size: Size, value: u32) {
        self.try_store(address, size, value).unwrap();
    }

    #[track_caller]
    fn store_refused(&mut self, address: u32, size: Size, text: &str) {
        let fault = self.try_store(address, size, 0x1234).unwrap_err();
        assert!(fault.contains(text), "{fault}");
    }

    /// Wait for the end of an operation, and clear EOP.
    #[track_caller]
    fn finish(&mut self) {
        self.wait(LONGEST);
        assert_eq!(self.status(), EOP);
        self.set(reg::STATR, EOP);
    }

    /// Program words as half-words, from `address`.
    fn fill(&mut self, addresses: &[u32]) {
        self.set(reg::CTLR, PG);
        for &address in addresses {
            self.store(address, Size::Half, 0x5AA5);
            self.finish();
        }
        self.set(reg::CTLR, UNLOCKED);
    }

    /// Whether each of `addresses` is erased.
    fn erased(&mut self, addresses: &[u32]) -> Vec<bool> {
        addresses.iter().map(|&at| self.mcu.read(at, Size::Half) == Ok(0xFFFF)).collect()
    }

    /// Load 16 words, which count up from `first`, for the page at `page`.
    fn buffer_fill(&mut self, page: u32, first: u32) {
        self.set(reg::CTLR, FTPG);
        self.set(reg::CTLR, FTPG | BUFRST);
        self.wait(Time::from_us(2));
        for n in 0..16 {
            self.store(page + 4 * n, Size::Word, first + n);
            self.set(reg::CTLR, FTPG | BUFLOAD);
            self.wait(Time::from_us(2));
        }
        self.set(reg::STATR, EOP);
    }
}

/// RM table 16-2.
#[test]
fn registers_read_their_reset_values() {
    let mut b = Bench::locked(Param::Typical);
    for register in REGISTERS {
        let read = b.mcu.read(BASE + register.offset, Size::Word).ok();
        assert_eq!(read, register.reset, "{}", register.name);
    }
}

/// RM section 16.4.2, and 16.3.5: with LOCK set, FLASH_CTLR is "unwritable".
#[test]
fn the_two_keys_unlock_the_control_register_until_lock_is_set() {
    let mut b = Bench::locked(Param::Typical);
    b.set(reg::CTLR, PG);
    assert_eq!(b.get(reg::CTLR), LOCK | FLOCK);
    b.set(reg::KEYR, KEYS[0]);
    assert_eq!(b.get(reg::CTLR), LOCK | FLOCK);
    b.set(reg::KEYR, KEYS[1]);
    assert_eq!(b.get(reg::CTLR), FLOCK);
    b.set(reg::CTLR, PG);
    assert_eq!(b.get(reg::CTLR), PG | FLOCK, "software can only set FLOCK");
    b.set(reg::CTLR, LOCK);
    b.set(reg::CTLR, PG);
    assert_eq!(b.get(reg::CTLR), LOCK | FLOCK);
}

/// RM section 16.4.5.
#[test]
fn the_fast_modes_have_a_lock_of_their_own() {
    let mut b = Bench::locked(Param::Typical);
    KEYS.iter().for_each(|&key| b.set(reg::KEYR, key));
    KEYS.iter().for_each(|&key| b.set(reg::MODEKEYR, key));
    assert_eq!(b.get(reg::CTLR), 0);
    b.set(reg::CTLR, FTPG);
    assert_eq!(b.get(reg::CTLR), FTPG);
    b.set(reg::CTLR, FLOCK);
    assert_eq!(b.get(reg::CTLR), FLOCK);
    b.refuses(reg::CTLR, FTER, "FLOCK");
}

/// RM section 16.4.2: other keys "generate bus errors until the next system
/// reset".
#[test]
fn a_wrong_key_is_refused() {
    for register in [reg::KEYR, reg::MODEKEYR] {
        Bench::locked(Param::Typical).refuses(register, KEYS[1], "a wrong key");
        let mut b = Bench::locked(Param::Typical);
        b.set(register, KEYS[0]);
        b.refuses(register, KEYS[0], "a wrong key");
    }
}

/// RM section 16.4.3. DS table 3-14: tprog is 2.4 ms to 3.1 ms.
#[test]
fn a_half_word_written_with_pg_set_is_programmed_in_tprog() {
    for (param, us) in [(Param::Minimum, 2_400), (Param::Maximum, 3_100)] {
        let mut b = Bench::locked(param);
        KEYS.iter().for_each(|&key| b.set(reg::KEYR, key));
        b.set(reg::CTLR, PG);
        b.store(TARGET + 2, Size::Half, 0x1234);
        assert_eq!(b.status(), BSY);
        b.wait(Time::from_us(us - 10));
        assert_eq!(b.status(), BSY, "{param:?}");
        b.wait(Time::from_us(10));
        assert_eq!(b.status(), EOP, "{param:?}");
        assert_eq!(read(&mut b.mcu, TARGET), 0x1234_FFFF);
        assert_eq!(read(&mut b.mcu, TARGET - FLASH), 0x1234_FFFF, "at its address from 0");
    }
}

/// RM section 16.3.4: "write 1 clears 0".
#[test]
fn writing_1_clears_eop() {
    let mut b = Bench::new();
    b.set(reg::CTLR, PG);
    b.store(TARGET, Size::Half, 0);
    b.wait(LONGEST);
    b.set(reg::STATR, 0);
    assert_eq!(b.status(), EOP);
    b.set(reg::STATR, EOP);
    assert_eq!(b.status(), 0);
}

/// RM section 16.4.3: "writing any non-half-word data will cause the FPEC to
/// generate a bus error".
#[test]
fn programming_other_than_a_half_word_is_refused() {
    for size in [Size::Byte, Size::Word] {
        let mut b = Bench::new();
        b.set(reg::CTLR, PG);
        b.store_refused(TARGET, size, "other than a half-word");
    }
}

/// RM section 16.3.5: PER erases 1 KB, FTER 64 bytes and MER "the entire user
/// area".
#[test]
fn an_erase_takes_the_size_of_its_mode() {
    let at = [FLASH, TARGET - 2, TARGET, TARGET + 62, TARGET + 64, TARGET + 1022, TARGET + 1024];
    let kept = |erased: [u8; 7]| erased.map(|bit| bit == 1).to_vec();
    for (mode, erased) in
        [(FTER, [0, 0, 1, 1, 0, 0, 0]), (PER, [0, 0, 1, 1, 1, 1, 0]), (MER, [1, 1, 1, 1, 1, 1, 1])]
    {
        let mut b = Bench::new();
        b.fill(&at);
        assert_eq!(b.erased(&at), kept([0; 7]));
        b.set(reg::ADDR, TARGET);
        b.set(reg::CTLR, mode);
        b.set(reg::CTLR, mode | STRT);
        assert_eq!((b.status(), b.get(reg::CTLR)), (BSY, mode | STRT));
        b.wait(Time::from_us(2_390));
        assert_eq!(b.status(), BSY, "DS table 3-14: 2.4 ms at least");
        b.finish();
        assert_eq!(b.get(reg::CTLR), mode, "hardware clears STRT");
        assert_eq!(b.erased(&at), kept(erased), "{mode:#x}");
    }
}

/// RM section 16.4.6. DS table 3-14: the "page (64 bytes) programming time" is
/// 2.4 ms at least.
#[test]
fn a_page_is_programmed_from_the_buffer() {
    let mut b = Bench::new();
    b.buffer_fill(TARGET, 0x1111_0000);
    assert_eq!(read(&mut b.mcu, TARGET), u32::MAX);
    b.set(reg::ADDR, TARGET);
    b.set(reg::CTLR, FTPG | STRT);
    b.wait(Time::from_us(2_390));
    assert_eq!(b.status(), BSY);
    b.finish();
    for n in 0..16 {
        assert_eq!(read(&mut b.mcu, TARGET + 4 * n), 0x1111_0000 + n);
    }
    assert_eq!(read(&mut b.mcu, TARGET + 64), u32::MAX);
}

/// RM section 16.4.6, steps 5 to 8. ch32fun's flashtest: "it takes about 6
/// clock cycles".
#[test]
fn a_reset_of_the_buffer_sets_bsy_for_6_cycles_and_then_eop() {
    let mut b = Bench::new();
    b.set(reg::CTLR, FTPG | BUFRST);
    assert_eq!(b.status(), BSY);
    b.wait(Time::from_ns(500));
    assert_eq!(b.status(), BSY);
    b.wait(Time::from_ns(500));
    assert_eq!((b.status(), b.get(reg::CTLR)), (EOP, FTPG));
}

/// RM section 16.4.6: 16 words, whose "addresses should be consecutive", and
/// FLASH_ADDR has "the first address of the fast programming page".
#[test]
fn a_page_whose_buffer_is_not_loaded_in_order_is_refused() {
    let mut b = Bench::new();
    b.set(reg::ADDR, TARGET);
    b.set(reg::CTLR, FTPG);
    b.refuses(reg::CTLR, FTPG | BUFLOAD, "without a word");
    let mut b = Bench::new();
    b.set(reg::CTLR, FTPG);
    b.store(TARGET, Size::Word, 1);
    b.refuses(reg::CTLR, FTPG | BUFLOAD, "without a BUFRST");
    let mut b = Bench::new();
    b.set(reg::CTLR, FTPG | BUFRST);
    b.wait(Time::from_us(2));
    b.store(TARGET, Size::Word, 1);
    b.set(reg::CTLR, FTPG | BUFLOAD);
    b.wait(Time::from_us(2));
    b.set(reg::ADDR, TARGET);
    b.refuses(reg::CTLR, FTPG | STRT, "were not loaded");
    let mut b = Bench::new();
    b.set(reg::CTLR, FTPG | BUFRST);
    b.wait(Time::from_us(2));
    b.store(TARGET, Size::Word, 1);
    b.set(reg::CTLR, FTPG | BUFLOAD);
    b.wait(Time::from_us(2));
    b.store(TARGET + 8, Size::Word, 1);
    b.refuses(reg::CTLR, FTPG | BUFLOAD, "consecutive");
    let mut b = Bench::new();
    b.buffer_fill(TARGET, 0);
    b.set(reg::ADDR, TARGET + 64);
    b.refuses(reg::CTLR, FTPG | STRT, "were not loaded");
}

/// The manual says nothing of it.
#[test]
fn programming_flash_that_is_not_erased_is_refused() {
    let mut b = Bench::new();
    b.fill(&[TARGET]);
    b.set(reg::CTLR, PG);
    b.store(TARGET + 2, Size::Half, 0);
    b.finish();
    b.store_refused(TARGET, Size::Half, "not erased");
    let mut b = Bench::new();
    b.fill(&[TARGET + 62]);
    b.buffer_fill(TARGET, 0);
    b.set(reg::ADDR, TARGET);
    b.set(reg::CTLR, FTPG | STRT);
    assert!(b.try_pass(LONGEST).unwrap_err().contains("not erased"));
}

/// RM section 16.4.3: BSY prohibits a "write operation to any register".
#[test]
fn the_registers_take_no_write_during_an_operation() {
    let mut b = Bench::new();
    b.set(reg::CTLR, MER | STRT);
    for register in [reg::ACTLR, reg::STATR, reg::CTLR, reg::ADDR] {
        b.refuses(register, 0, "while FLASH_STATR's BSY is set");
    }
    b.store_refused(TARGET, Size::Half, "while FLASH_STATR's BSY is set");
}

/// RM section 16.3.5 has a mode for each operation, and section 16.4 the
/// address of the first byte.
#[test]
fn an_operation_without_one_mode_and_its_address_is_refused() {
    for (addr, ctlr, text) in [
        (TARGET, STRT, "none or several"),
        (TARGET, PG | STRT, "none or several"),
        (TARGET, PER | FTER | STRT, "none or several"),
        (TARGET + 64, PER | STRT, "not at the start"),
        (TARGET + 4, FTER | STRT, "not at the start"),
        (0x1000, FTER | STRT, "not at the start"),
        (FLASH + 0x4000, FTER | STRT, "not at the start"),
        (TARGET, BUFRST, "without FTPG"),
        (TARGET, FTPG | BUFRST | STRT, "more than one"),
        (TARGET, MER | STRT | LOCK, "that locks"),
    ] {
        let mut b = Bench::new();
        b.set(reg::ADDR, addr);
        b.refuses(reg::CTLR, ctlr, text);
    }
    Bench::new().refuses(reg::CTLR, FTER | STRT, "not at the start");
}

/// The manual says nothing of these.
#[test]
fn a_write_to_the_flash_in_another_way_is_refused() {
    Bench::new().store_refused(TARGET, Size::Half, "neither PG nor FTPG");
    let mut b = Bench::new();
    b.set(reg::CTLR, PG);
    let fault = b.mcu.write(TARGET, Size::Half, 0).unwrap_err().to_string();
    assert!(fault.contains("by a debugger"), "{fault}");
    b.store_refused(TARGET - FLASH, Size::Half, "from 0");
}

/// RM sections 16.3 and 16.5.
#[test]
fn what_has_no_model_in_flash_is_refused_by_name() {
    let mut b = Bench::new();
    for (register, value, text) in [
        (reg::CTLR, OBPG, "the option bytes"),
        (reg::CTLR, OBER, "the option bytes"),
        (reg::CTLR, 1 << 3, "reserved bit in FLASH_CTLR"),
        (reg::STATR, MODE, "boot loader"),
        (reg::STATR, 1 << 6, "reserved bit in FLASH_STATR"),
        (reg::KEYR, KEYS[0], "not locked"),
        (reg::MODEKEYR, KEYS[0], "not locked"),
        (0x08, KEYS[0], "OBKEYR"),
        (0x28, KEYS[0], "BOOT_MODEKEYR"),
    ] {
        b.refuses(register, value, text);
    }
    assert!(b.mcu.write(BASE + reg::CTLR, Size::Half, 0).is_err());
}

/// DS table 3-14: the programming voltage is 2.8 V at least. RM section 16.2.2:
/// "the internal RC oscillator (HSI) must be turned on".
#[test]
fn an_operation_needs_2_8_v_and_the_hsi() {
    let mut b = Bench::new();
    b.mcu.volts_set(2.75);
    b.refuses(reg::CTLR, MER | STRT, "below 2.8 V");
    let mut b = Bench::new();
    b.set(reg::CTLR, MER | STRT);
    b.mcu.volts_set(2.75);
    assert!(b.try_pass(LONGEST).unwrap_err().contains("below 2.8 V"));

    // SYSCLK from the crystal, and the HSI off.
    let mut b = Bench::new();
    crate::testing::crystal_add(&mut b.mcu, 24_000_000);
    set(&mut b.mcu, crate::testing::RCC_APB2PCENR, 1);
    set(&mut b.mcu, crate::testing::AFIO_PCFR1, 1 << 15);
    set(&mut b.mcu, RCC_CTLR, 0x1_0081);
    b.wait(Time::from_ms(10));
    set(&mut b.mcu, crate::testing::RCC_CFGR0, 0x21);
    b.wait(Time::from_us(10));
    set(&mut b.mcu, RCC_CTLR, 0x1_0080);
    b.refuses(reg::CTLR, MER | STRT, "without the HSI");
}

/// ch32fun's flashtest: waiting for BSY is "only needed if running from RAM".
#[test]
fn a_core_that_runs_from_the_flash_waits_for_the_operation() {
    let mut b = Bench::new();
    // The store, and a loop that counts in a2.
    let mut data = store_code(TARGET, Size::Half, 0x1234);
    data.truncate(data.len() - 4);
    data.extend([0x0016_0613_u32, 0xFFDF_F06F].iter().flat_map(|word| word.to_le_bytes()));
    b.mcu.load(&[Segment { addr: IN_FLASH, data }]).unwrap();
    b.mcu.cpu.pc = RAM;
    b.set(reg::CTLR, PG);
    b.mcu.cpu.pc = IN_FLASH;
    b.wait(Time::from_us(2_390));
    assert_eq!((b.status(), b.mcu.cpu.x(12)), (BSY, 0));
    b.wait(Time::from_us(20));
    assert_eq!((b.status(), read(&mut b.mcu, TARGET)), (EOP, 0xFFFF_1234));
    assert!(b.mcu.cpu.x(12) > 0);
}

/// RM section 16.3.5: EOPIE. RM table 6-1: the interrupt has number 18.
#[test]
fn the_end_of_an_operation_requests_interrupt_18_with_eopie_set() {
    for (enabled, pending) in [(0, 0), (EOPIE, 1 << 18)] {
        let mut b = Bench::new();
        b.set(reg::CTLR, MER | enabled);
        b.set(reg::CTLR, MER | enabled | STRT);
        assert_eq!(b.pending(), 0);
        b.wait(LONGEST);
        assert_eq!(b.pending(), pending);
    }
}

/// The manual says nothing of it.
#[test]
fn a_reset_during_an_operation_is_a_fault() {
    let mut b = Bench::new();
    b.set(reg::CTLR, MER | STRT);
    let reset = b.mcu.reset(Reset::Software).map_err(|fault| fault.to_string());
    let fault = reset.and_then(|_| b.try_pass(Time::from_ms(1))).unwrap_err();
    assert!(fault.contains("after a reset during"), "{fault}");
}
