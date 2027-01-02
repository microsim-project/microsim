//! Tests of the flash interface against the CH32V003 Reference Manual V1.9
//! ("RM") and the CH32V003 Datasheet V1.8 ("DS"), on a whole chip.
//!
//! The core runs from the RAM, but for the tests that say otherwise. The test
//! accesses the registers as a debugger would, and has the core write to the
//! flash. HCLK is 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;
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
        Bench::of(config)
    }

    fn of(config: Config) -> Self {
        let mut b = Bench { mcu: Standalone::new(config).unwrap() };
        b.loops();
        b
    }

    /// The same with FLASH_CTLR and the fast modes unlocked.
    fn new() -> Self {
        Bench::locked(Param::Minimum).unlocked()
    }

    /// The same as [`Bench::new`] with an option of `value`.
    fn with_option(name: &str, value: u32) -> Self {
        let config = Config::new(device()).params(Param::Minimum).skip_start_up();
        Bench::of(config.option(name, value)).unlocked()
    }

    fn unlocked(mut self) -> Self {
        self.unlock(&[reg::KEYR, reg::MODEKEYR]);
        self
    }

    /// Write the two keys to each of `registers`.
    #[track_caller]
    fn unlock(&mut self, registers: &[u32]) {
        for &register in registers {
            KEYS.iter().for_each(|&key| self.set(register, key));
        }
    }

    /// Reset the chip, whose core then loops in the RAM again.
    fn reset(&mut self, cause: Reset) {
        self.mcu.reset(cause).unwrap();
        self.loops();
    }

    /// Have the core loop in the RAM.
    fn loops(&mut self) {
        self.mcu.write(RAM, Size::Word, 0x6F).unwrap();
        self.mcu.cpu.pc = RAM;
        self.wait(Time::from_us(1));
    }

    /// Erase the option bytes.
    #[track_caller]
    fn options_erase(&mut self) {
        self.unlock(&[reg::OBKEYR]);
        self.set(reg::CTLR, OBWRE | OBER);
        self.set(reg::CTLR, OBWRE | OBER | STRT);
        self.finish();
    }

    /// Erase the option bytes and program `options`, each a half-word's offset
    /// and value.
    #[track_caller]
    fn options_program(&mut self, options: &[(u32, u32)]) {
        self.options_erase();
        self.set(reg::CTLR, OBWRE | OBPG);
        for &(offset, value) in options {
            self.store(OPTION_BYTES + offset, Size::Half, value);
            self.wait(LONGEST);
            self.finish();
        }
        self.set(reg::CTLR, UNLOCKED);
    }

    #[track_caller]
    fn set(&mut self, register: u32, value: u32) {
        set(&mut self.mcu, BASE + register, value);
    }

    #[track_caller]
    fn get(&mut self, register: u32) -> u32 {
        read(&mut self.mcu, BASE + register)
    }

    /// EOP, WRPRTERR and BSY.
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

    /// Whether an erase of the first page fails, as it does under read
    /// protection.
    fn is_protected(&mut self) -> bool {
        if self.get(reg::CTLR) & LOCK != 0 {
            self.unlock(&[reg::KEYR, reg::MODEKEYR]);
        }
        self.set(reg::ADDR, FLASH);
        self.set(reg::CTLR, FTER | STRT);
        let status = self.status();
        self.wait(LONGEST);
        self.set(reg::STATR, EOP | WRPRTERR);
        status == WRPRTERR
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
        let expected = match register.name {
            // Of the options as shipped, table 16-4: 0xF7 is USER.
            "OBR" => Some(0xFFFF << 10 | 0xF7 << 2),
            "WPR" => Some(u32::MAX),
            _ => register.reset,
        };
        assert_eq!(read, expected, "{}", register.name);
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

/// twiboot writes them again before it starts the user's program.
#[test]
fn the_two_keys_again_leave_the_control_register_unlocked() {
    let mut b = Bench::new();
    b.unlock(&[reg::KEYR]);
    assert_eq!(b.get(reg::CTLR), UNLOCKED);
    b.refuses(reg::KEYR, KEYS[1], "a wrong key");
}

/// RM section 16.4.5 does not say so. PicoRVD, which programs real chips,
/// writes the keys before each erase and each page, and sets FLOCK in none of
/// them.
#[test]
fn the_two_keys_again_leave_the_fast_modes_unlocked() {
    let mut b = Bench::new();
    b.unlock(&[reg::MODEKEYR]);
    assert_eq!(b.get(reg::CTLR), UNLOCKED);
    b.refuses(reg::MODEKEYR, KEYS[1], "a wrong key");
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
    for register in [reg::KEYR, reg::OBKEYR, reg::MODEKEYR, reg::BOOT_MODEKEYR] {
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

/// RM section 16.3.6: "When the BSY bit in FLASH_STATR register is '1', this
/// register cannot be written."
#[test]
fn the_address_register_keeps_its_value_during_an_operation() {
    let mut b = Bench::new();
    b.fill(&[TARGET, TARGET + PAGE]);
    b.set(reg::CTLR, FTER);
    b.set(reg::ADDR, TARGET);
    b.set(reg::CTLR, FTER | STRT);
    b.set(reg::ADDR, TARGET + PAGE);
    b.finish();
    b.set(reg::CTLR, FTER | STRT);
    b.finish();
    assert_eq!(b.erased(&[TARGET, TARGET + PAGE]), [true, false]);
}

/// RM section 16.4.3: BSY prohibits a "write operation to any register".
#[test]
fn the_registers_take_no_write_during_an_operation() {
    let mut b = Bench::new();
    b.set(reg::CTLR, MER | STRT);
    for register in [reg::ACTLR, reg::STATR, reg::CTLR] {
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
    let mut b = Bench::new();
    b.set(reg::CTLR, PG | LOCK);
    b.store_refused(TARGET, Size::Half, "while that is locked");
}

/// RM sections 16.3 and 16.5.
#[test]
fn what_has_no_model_in_flash_is_refused_by_name() {
    let mut b = Bench::new();
    for (register, value, text) in [
        (reg::CTLR, 1 << 3, "reserved bit in FLASH_CTLR"),
        (reg::STATR, 1 << 6, "reserved bit in FLASH_STATR"),
        (reg::OBR, 0, "read-only"),
        (reg::WPR, 0, "read-only"),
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

/// RM table 16-4, with USER as shipped: "reset value".
#[test]
fn the_option_bytes_read_with_their_inverses() {
    let mut b = Bench::locked(Param::Typical);
    let words = [0x08F7_5AA5, 0x00FF_00FF, 0x00FF_00FF];
    for (address, word) in (OPTION_BYTES..).step_by(4).zip(words) {
        assert_eq!(read(&mut b.mcu, address), word);
    }
    assert_eq!(b.mcu.read(OPTION_BYTES + 2, Size::Half), Ok(0x08F7));
    assert_eq!(b.mcu.read(OPTION_BYTES + 3, Size::Byte), Ok(0x08));
    let fault = b.mcu.read(OPTION_BYTES + 12, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("reserved part"), "{fault}");
}

/// RM section 16.3.7.
#[test]
fn obr_shows_the_options() {
    for (option, value, obr) in [
        ("DATA0", 0, 0x03FF_FFFC & !(0xFF << 10) & !(1 << 5)),
        ("DATA1", 0, 0x03FF_FFFC & !(0xFF << 18) & !(1 << 5)),
        ("IWDGSW", 0, 0x03FF_FFFC & !(1 << 2) & !(1 << 5)),
        ("STANDYRST", 0, 0x03FF_FFFC & !(1 << 4) & !(1 << 5)),
        ("RST_MODE", 0b01, 0x03FF_FFFC & !(1 << 6)),
        ("START_MODE", 0, 0x03FF_FFFC & !(1 << 7) & !(1 << 5)),
        ("RDP", 0xFF, 0x03FF_FFFE & !(1 << 5)),
    ] {
        let mut b = Bench::with_option(option, value);
        assert_eq!(b.get(reg::OBR), obr, "{option}");
    }
}

/// RM section 16.5.1.
#[test]
fn the_keys_in_obkeyr_set_obwre_until_software_clears_it() {
    let mut b = Bench::new();
    b.set(reg::CTLR, OBWRE);
    assert_eq!(b.get(reg::CTLR), 0, "only the keys set it");
    b.unlock(&[reg::OBKEYR]);
    assert_eq!(b.get(reg::CTLR), OBWRE);
    b.set(reg::CTLR, OBWRE | OBPG);
    assert_eq!(b.get(reg::CTLR), OBWRE | OBPG);
    b.set(reg::CTLR, OBPG);
    assert_eq!(b.get(reg::CTLR), OBPG);
    b.store_refused(OPTION_BYTES + 4, Size::Half, "without OBWRE");
    let mut b = Bench::new();
    b.refuses(reg::CTLR, OBER | STRT, "while OBWRE is 0");
}

/// ch32fun's optionbytes writes the keys while LOCK is set, and again after it
/// is not. No document says what the first ones do.
#[test]
fn keys_in_obkeyr_while_ctlr_is_locked_count_for_nothing_known() {
    let mut b = Bench::locked(Param::Typical);
    b.unlock(&[reg::OBKEYR]);
    assert_eq!(b.get(reg::CTLR), LOCK | FLOCK);
    b.unlock(&[reg::KEYR]);
    assert!(b.mcu.read(BASE + reg::CTLR, Size::Word).is_err());
    b.refuses(reg::CTLR, 0, "OBWRE after keys");
    b.unlock(&[reg::OBKEYR]);
    assert_eq!(b.get(reg::CTLR), FLOCK | OBWRE);
}

/// RM section 16.5.3, and DS table 3-14: 2.4 ms at least.
#[test]
fn ober_erases_the_option_bytes() {
    let mut b = Bench::new();
    b.unlock(&[reg::OBKEYR]);
    b.set(reg::CTLR, OBWRE | OBER | STRT);
    b.wait(Time::from_us(2_390));
    assert_eq!((b.status(), read(&mut b.mcu, OPTION_BYTES)), (BSY, 0x08F7_5AA5));
    b.finish();
    assert_eq!(b.get(reg::CTLR), OBWRE | OBER);
    for offset in [0, 4, 8] {
        assert_eq!(read(&mut b.mcu, OPTION_BYTES + offset), u32::MAX);
    }
}

/// RM section 16.5.2: "FPEC uses only the low byte in the half-word and
/// automatically calculates the high byte". DS table 3-14: tprog is 2.4 ms at
/// least.
#[test]
fn an_option_byte_is_programmed_with_its_inverse() {
    let mut b = Bench::new();
    b.options_erase();
    b.set(reg::CTLR, OBWRE | OBPG);
    b.store(OPTION_BYTES + 4, Size::Half, 0x1234);
    b.wait(Time::from_us(2_390));
    assert_eq!((b.status(), read(&mut b.mcu, OPTION_BYTES + 4)), (BSY, u32::MAX));
    b.finish();
    assert_eq!(read(&mut b.mcu, OPTION_BYTES + 4), 0xFFFF_CB34);
}

/// RM section 16.5: "will be reloaded into the corresponding register after
/// system reset".
#[test]
fn programmed_options_take_effect_at_the_next_reset() {
    for cause in [Reset::Software, Reset::PowerOn] {
        let mut b = Bench::new();
        let before = b.get(reg::OBR);
        b.options_program(&[(0, 0xA5), (2, 0xEF), (4, 0x12), (6, 0x34), (8, 0xFE), (10, 0x7F)]);
        assert_eq!((b.get(reg::OBR), b.get(reg::WPR)), (before, u32::MAX));
        b.reset(cause);
        assert_eq!(b.get(reg::OBR), 0x34 << 18 | 0x12 << 10 | 0xEF << 2);
        assert_eq!(b.get(reg::WPR), 0xFFFF_7FFE);
        b.reset(cause);
        assert_eq!(b.get(reg::WPR), 0xFFFF_7FFE, "they stay");
    }
}

/// RM table 16-4: IWDGSW 0 has the hardware turn on the watchdog, and RST_MODE
/// 11 makes PD7 an I/O pin.
#[test]
fn the_watchdog_and_the_reset_pin_go_by_the_loaded_options() {
    let mut b = Bench::new();
    b.options_program(&[(0, 0xA5), (2, 0xFE)]);
    b.reset(Reset::Software);
    let pin = crate::testing::bench(&mut b.mcu, "PD7");
    b.mcu.drive(pin, Drive::Low);
    // DS table 3-4: the reset takes 300 us.
    b.wait(Time::from_us(400));
    assert!(!b.mcu.chip.held_in_reset());
    // RCC_RSTSCKR's IWDGRSTF, RM section 3.4.9.
    assert_eq!(read(&mut b.mcu, 0x4002_1024) & 1 << 29, 0);
    // The reset has the core run from the flash, which is erased.
    let _ = b.try_pass(Time::from_ms(1_000));
    assert_ne!(read(&mut b.mcu, 0x4002_1024) & 1 << 29, 0, "the watchdog's reset");
}

/// The manual does not say what these do. Of STRT its sections 16.3.4 and
/// 16.5.2 disagree.
#[test]
fn programming_an_option_byte_in_another_way_is_refused() {
    let mut b = Bench::new();
    b.unlock(&[reg::OBKEYR]);
    b.set(reg::CTLR, OBWRE | OBPG);
    b.store_refused(OPTION_BYTES, Size::Half, "not erased");
    let erased = || {
        let mut b = Bench::new();
        b.options_erase();
        b.set(reg::CTLR, OBWRE | OBPG);
        b
    };
    erased().refuses(reg::CTLR, OBWRE | OBPG | STRT, "STRT with OBPG");
    erased().store_refused(OPTION_BYTES, Size::Word, "other than a half-word");
    erased().store_refused(OPTION_BYTES + 12, Size::Half, "reserved part");
    // 0x1234 has USER's reserved bits clear.
    erased().store_refused(OPTION_BYTES + 2, Size::Half, "reserved bit");
}

/// RM section 16.3.7 has OBERR say that a byte and its inverse "do not match",
/// which those of an erased one do not. No document says whether it counts.
#[test]
fn obr_is_refused_with_an_erased_option_byte_loaded() {
    let mut b = Bench::new();
    b.options_program(&[(0, 0xA5)]);
    b.reset(Reset::Software);
    let fault = b.mcu.read(BASE + reg::OBR, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("OBERR"), "{fault}");
}

/// RM sections 16.3.4 and 16.3.8: a bit for each sector of 1 KB.
#[test]
fn a_write_protected_sector_is_neither_programmed_nor_erased() {
    let second = TARGET + 0x1400;
    // Sectors 4 and 9.
    for (option, protected, free) in [("WRPR0", TARGET, second), ("WRPR1", second, TARGET)] {
        let value = if option == "WRPR0" { !(1 << 4) } else { !(1 << 1) };
        let mut b = Bench::with_option(option, value & 0xFF);
        b.set(reg::CTLR, PG);
        b.store(protected + 1022, Size::Half, 0);
        assert_eq!(b.status(), WRPRTERR, "{option}");
        b.set(reg::STATR, EOP);
        assert_eq!(b.status(), WRPRTERR);
        b.set(reg::STATR, WRPRTERR);
        assert_eq!(b.status(), 0);
        assert_eq!(b.erased(&[protected + 1022]), [true]);
        for mode in [PER, FTER] {
            b.set(reg::ADDR, protected);
            b.set(reg::CTLR, mode | STRT);
            assert_eq!((b.status(), b.get(reg::CTLR)), (WRPRTERR, mode));
            b.set(reg::STATR, WRPRTERR);
        }
        b.buffer_fill(protected, 1);
        b.set(reg::ADDR, protected);
        b.set(reg::CTLR, FTPG | STRT);
        assert_eq!(b.status(), WRPRTERR);
        b.set(reg::STATR, WRPRTERR);
        b.fill(&[protected - 2, protected + 1024, free]);
        b.refuses(reg::CTLR, MER | STRT, "sector write-protected");
    }
}

/// RM section 16.3.5: ERRIE.
#[test]
fn a_write_protection_error_requests_interrupt_18_with_errie_set() {
    for (enabled, pending) in [(EOPIE, 0), (ERRIE, 1 << 18)] {
        let mut b = Bench::with_option("WRPR0", 0xEF);
        b.set(reg::ADDR, TARGET);
        b.set(reg::CTLR, PER | enabled | STRT);
        assert_eq!((b.status(), b.pending()), (WRPRTERR, pending));
    }
}

/// Code for the flash that programs the half-word at `address`, and loops.
fn program_from_flash(b: &mut Bench, address: u32) -> Result<(), String> {
    b.mcu.load(&[Segment { addr: IN_FLASH, data: store_code(address, Size::Half, 0) }]).unwrap();
    b.set(reg::CTLR, PG);
    b.mcu.cpu.pc = IN_FLASH;
    b.try_pass(LONGEST)
}

/// RM section 16.2.2, item 1: "pages 0-31 (2K bytes) are automatically
/// write-protected".
#[test]
fn read_protection_keeps_the_first_2_kb_from_changes() {
    for (address, status) in
        [(FLASH + 0x7FE, WRPRTERR), (FLASH + 0x800, EOP), (FLASH + 0x3FFE, EOP)]
    {
        let mut b = Bench::with_option("RDP", 0);
        program_from_flash(&mut b, address).unwrap();
        assert_eq!(b.status(), status, "{address:#x}");
        assert_eq!(b.erased(&[address]), [status == WRPRTERR]);
    }
}

/// RM section 16.2.2, item 2: code in the RAM does not program the main flash
/// under read protection, "except for whole chip erasure".
#[test]
fn read_protection_refuses_code_in_the_ram_all_but_a_mass_erase() {
    let mut b = Bench::with_option("RDP", 0);
    b.set(reg::CTLR, PG);
    b.store(TARGET, Size::Half, 0);
    assert!(b.try_pass(LONGEST).unwrap_err().contains("from the RAM"));
    let mut b = Bench::with_option("RDP", 0);
    program_from_flash(&mut b, TARGET).unwrap();
    b.loops();
    b.set(reg::STATR, EOP);
    b.set(reg::CTLR, MER | STRT);
    b.finish();
    assert_eq!(b.erased(&[TARGET, IN_FLASH]), [true, true]);
}

/// RM section 16.5.4: to program 0xA5 "will first cause the system to
/// automatically perform an entire erase", and a reset lifts the protection.
#[test]
fn lifting_the_read_protection_erases_the_flash() {
    let mut b = Bench::with_option("RDP", 0);
    program_from_flash(&mut b, TARGET).unwrap();
    b.loops();
    b.set(reg::STATR, EOP);
    b.options_erase();
    assert_eq!(b.erased(&[TARGET]), [false], "not yet");
    b.set(reg::CTLR, OBWRE | OBPG);
    b.store(OPTION_BYTES, Size::Half, 0xA5);
    b.wait(LONGEST);
    b.finish();
    assert_eq!(b.erased(&[TARGET, IN_FLASH]), [true, true]);
    assert!(b.is_protected(), "until a reset");
    b.reset(Reset::Software);
    assert!(!b.is_protected());
}

/// ch32fun's optionbytes does this on a chip that is not protected, whose
/// program runs on.
#[test]
fn programming_rdpr_as_it_was_keeps_the_flash() {
    let mut b = Bench::new();
    b.fill(&[TARGET]);
    b.options_program(&[(0, 0xA5)]);
    assert_eq!(b.erased(&[TARGET]), [false]);
}

/// RM section 16.5.4: an erased RDPR is not 0xA5, so that the "read protection
/// remains in effect".
#[test]
fn erased_options_leave_the_flash_read_protected() {
    let mut b = Bench::new();
    b.options_erase();
    b.reset(Reset::Software);
    assert!(b.is_protected());
}

/// RM sections 16.3.4 and 16.3.10.
#[test]
fn the_keys_in_boot_modekeyr_unlock_mode_until_lock_is_set() {
    let mut b = Bench::locked(Param::Typical);
    b.set(reg::STATR, MODE);
    assert_eq!(b.get(reg::STATR), BOOT_LOCK);
    b.unlock(&[reg::BOOT_MODEKEYR]);
    assert_eq!(b.get(reg::STATR), 0);
    b.set(reg::STATR, MODE);
    assert_eq!(b.get(reg::STATR), MODE);
    b.set(reg::STATR, MODE | BOOT_LOCK);
    b.set(reg::STATR, 0);
    assert_eq!(b.get(reg::STATR), MODE | BOOT_LOCK);
}

/// RM section 16.3.4: "after software reset, you can switch to the BOOT area",
/// whose program has no model.
#[test]
fn a_software_reset_with_mode_set_and_no_boot_loader_is_a_fault() {
    for (mode, starts) in [(0, true), (MODE, false)] {
        let mut b = Bench::locked(Param::Typical);
        b.unlock(&[reg::BOOT_MODEKEYR]);
        b.set(reg::STATR, mode);
        let reset = b.mcu.reset(Reset::Software).map_err(|fault| fault.to_string());
        let result = reset.and_then(|_| b.try_pass(Time::from_ps(100)));
        assert_eq!(result.is_ok(), starts, "{result:?}");
        assert!(starts || result.unwrap_err().contains("boot loader"));
    }
}

// ---- the boot loader ----

const LOADER: u32 = 0x1FFF_F000;

/// A loop, as the word at `addr`, after `x10 = mark`.
fn marks(addr: u32, mark: u32) -> Segment {
    let code = [mark << 20 | 10 << 7 | 0x13, 0x6F];
    Segment { addr, data: code.iter().flat_map(|word: &u32| word.to_le_bytes()).collect() }
}

/// The chip as shipped but for `options`, with a boot loader that sets x10 to 1
/// and a program that sets it to 2.
fn booted(options: &[(&str, u32)]) -> Standalone {
    let config = Config::new(device()).params(Param::Typical);
    let config = options.iter().fold(config, |config, &(name, value)| config.option(name, value));
    let mut mcu = Standalone::new(config.boot_loader(&[marks(0, 1)]).unwrap()).unwrap();
    mcu.load(&[marks(FLASH, 2)]).unwrap();
    passes(&mut mcu).unwrap();
    mcu
}

/// Let the chip run for longer than a reset takes: DS table 3-4 has 2.5 ms at
/// most.
fn passes(mcu: &mut Standalone) -> Result<(), String> {
    let end = mcu.now() + Time::from_ms(4);
    mcu.run_until(end).map(|_| ()).map_err(|fault| fault.to_string())
}

/// Write `mode` to MODE and reset the chip.
fn resets(mcu: &mut Standalone, mode: u32, cause: Reset) -> Result<(), String> {
    for key in KEYS {
        mcu.write(BASE + reg::BOOT_MODEKEYR, Size::Word, key).unwrap();
    }
    mcu.write(BASE + reg::STATR, Size::Word, mode).unwrap();
    mcu.reset(cause).map_err(|fault| fault.to_string())?;
    passes(mcu)
}

/// RM table 16-4, START_MODE, which is 1 as shipped.
#[test]
fn start_mode_has_the_chip_start_the_boot_loader_or_the_users_program() {
    for (options, mark) in [(&[][..], 1), (&[("START_MODE", 1)], 1), (&[("START_MODE", 0)], 2)] {
        assert_eq!(booted(options).cpu.x(10), mark, "{options:?}");
    }
}

/// The same for a chip that does not take its time at power-on.
#[test]
fn the_boot_loader_runs_first_without_the_start_up_time_too() {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config.boot_loader(&[marks(LOADER, 1)]).unwrap()).unwrap();
    mcu.load(&[marks(FLASH, 2)]).unwrap();
    passes(&mut mcu).unwrap();
    assert_eq!(mcu.cpu.x(10), 1);
}

/// RM figure 1-2: the addresses from 0 are "aliased to Flash or system memory
/// depending on software configuration".
#[test]
fn what_the_chip_started_shows_at_address_0() {
    let mut mcu = booted(&[]);
    let words = |mcu: &mut Standalone| [0, LOADER, FLASH].map(|at| mcu.read(at, Size::Word));
    let [shown, loader, flash] = words(&mut mcu).map(Result::unwrap);
    assert_eq!((shown, shown == flash), (loader, false));
    resets(&mut mcu, 0, Reset::Software).unwrap();
    assert_eq!(words(&mut mcu).map(Result::unwrap), [flash, loader, flash]);
}

/// RM section 16.3.4: "after software reset, you can switch to the BOOT area",
/// and with MODE at 0 "to the user area".
#[test]
fn a_software_reset_starts_what_mode_says() {
    let mut mcu = booted(&[]);
    for (mode, mark) in [(0, 2), (MODE, 1), (MODE, 1), (0, 2), (0, 2)] {
        resets(&mut mcu, mode, Reset::Software).unwrap();
        assert_eq!(mcu.cpu.x(10), mark);
        let statr = mcu.read(BASE + reg::STATR, Size::Word).unwrap();
        assert_eq!(statr, BOOT_LOCK, "its reset value");
    }
}

/// RM section 16.3.4 has MODE only for a software reset, and table 16-4 has
/// START_MODE only for the power-on.
#[test]
fn another_reset_starts_the_users_program_again() {
    let mut mcu = booted(&[("START_MODE", 1)]);
    resets(&mut mcu, 0, Reset::Software).unwrap();
    for cause in [Reset::External, Reset::Watchdog, Reset::Software] {
        mcu.reset(cause).unwrap();
        passes(&mut mcu).unwrap();
        assert_eq!(mcu.cpu.x(10), 2, "{cause:?}");
    }
    mcu.reset(Reset::PowerOn).unwrap();
    passes(&mut mcu).unwrap();
    assert_eq!(mcu.cpu.x(10), 1);
}

/// No document says what these start.
#[test]
fn a_reset_that_mode_does_not_clearly_decide_is_a_fault() {
    let mut mcu = booted(&[]);
    mcu.reset(Reset::Software).unwrap();
    let fault = passes(&mut mcu).unwrap_err();
    assert!(fault.contains("before a write to MODE"), "{fault}");
    let fault = resets(&mut booted(&[]), MODE, Reset::External).unwrap_err();
    assert!(fault.contains("other than by software"), "{fault}");
}

/// RM figure 1-2 has 1920 bytes there.
#[test]
fn a_boot_loader_has_to_fit_the_system_memory() {
    let fits = |addr, len| {
        let program = [Segment { addr, data: vec![0; len] }];
        Config::new(device()).boot_loader(&program).is_ok()
    };
    assert!(fits(0, 1920) && fits(LOADER, 1920) && fits(LOADER + 1919, 1));
    assert!(!fits(0, 1921) && !fits(LOADER + 1, 1920) && !fits(LOADER - 1, 1) && !fits(FLASH, 4));
}

/// The factory's boot loader is not there, and the addresses from 0 end with
/// the system memory while that shows.
#[test]
fn the_system_memory_is_a_fault_where_it_has_no_model() {
    let fault =
        |mcu: &mut Standalone, addr| mcu.read(addr, Size::Word).map_err(|fault| fault.to_string());
    let mut without = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    without.load(&[marks(FLASH, 2)]).unwrap();
    passes(&mut without).unwrap();
    assert!(fault(&mut without, LOADER).unwrap_err().contains("the boot loader"));
    let mut mcu = booted(&[]);
    assert_eq!(fault(&mut mcu, 1916), Ok(u32::MAX));
    assert!(fault(&mut mcu, 1920).unwrap_err().contains("after the end"));
    assert!(mcu.write(LOADER, Size::Word, 0).is_err());
}

/// A boot loader that runs from the system memory waits for an operation on the
/// main flash, as a program in that does.
#[test]
fn the_boot_loader_waits_while_it_erases_the_flash() {
    let store = |addr, value| {
        let ([a, b], [c, d]) = (li(10, addr), li(11, value));
        [a, b, c, d, 11 << 20 | 10 << 15 | 2 << 12 | 0x23]
    };
    let keys = [reg::KEYR, reg::MODEKEYR];
    let keys = keys.iter().flat_map(|at| KEYS.map(|key| store(BASE + at, key)));
    let erase = [(reg::CTLR, FTER), (reg::ADDR, TARGET), (reg::CTLR, FTER | STRT)];
    let erase = erase.iter().map(|&(at, value)| store(BASE + at, value));
    // Then x12 is 1, in a loop.
    let code = keys.chain(erase).flatten().chain([1 << 20 | 12 << 7 | 0x13, 0x6F]);
    let program = [Segment { addr: 0, data: code.flat_map(u32::to_le_bytes).collect() }];
    for (rdp, is_allowed) in [(0xA5, true), (0, false)] {
        let config = Config::new(device()).params(Param::Typical).skip_start_up();
        let config = config.option("RDP", rdp).boot_loader(&program).unwrap();
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&[marks(TARGET, 2)]).unwrap();
        mcu.run_until(Time::from_ms(1)).unwrap();
        assert_eq!(mcu.cpu.x(12), 0, "it waits");
        let result = passes(&mut mcu);
        if is_allowed {
            result.unwrap();
            assert_eq!(mcu.cpu.x(12), 1);
            assert_eq!(mcu.read(TARGET, Size::Word).unwrap(), u32::MAX);
        } else {
            // RM section 16.2.2, 2.
            assert!(result.unwrap_err().contains("the system memory under read protection"));
        }
    }
}
