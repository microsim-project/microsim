//! Tests of the PY32F032's flash memory interface.
//!
//! RM is the PY32F032 Reference Manual (Chinese) V0.3, DS the PY32F032
//! Datasheet V0.11. The parameters are typical: programming takes 1 ms and
//! erasing 3.5 ms (DS table 5-21).

use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::py32f032::{Config, Standalone, device};

const FLASH: u32 = 0x0800_0000;
const BASE: u32 = 0x4002_2000;
const RCC_CR: u32 = 0x4002_1000;
/// A page and a sector that the program is not in.
const TARGET: u32 = FLASH + 0x3000;
/// The interrupt's bit, RM section 12.1.3.
const IRQ: u64 = 1 << 3;
/// FLASH_OPTR as shipped, RM section 4.3.1.
const USER_RESET: u32 = 0x0002_E0AA;
/// An erase and a program operation, and some more, in microseconds.
const OPTIONS_TIME: u64 = 4_600;

/// Writes the value at `r4 + 4` to the address at `r4`, once that is not 0, and
/// clears the address.
const WRITER: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r4, =0x20000100
        movs r5, #0
    1:  ldr r2, [r4]
        cmp r2, #0
        beq 1b
        ldr r3, [r4, #4]
        str r3, [r2]
        str r5, [r4]
        b 1b
    "
);
const MAILBOX: u32 = 0x2000_0100;

/// A chip whose core runs [`WRITER`] from its flash. The test accesses the
/// registers as a debugger would, and has the core write to the flash.
struct Rig {
    mcu: Standalone,
}

fn with(config: Config) -> Rig {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(WRITER, EM_ARM).unwrap()).unwrap();
    Rig { mcu }
}

/// A chip just out of reset.
fn locked() -> Rig {
    with(Config::new(device()))
}

/// A chip whose FLASH_CR is unlocked.
fn unlocked() -> Rig {
    let mut rig = locked();
    rig.unlock();
    rig
}

impl Rig {
    #[track_caller]
    fn word(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    #[track_caller]
    fn get(&mut self, offset: u32) -> u32 {
        self.word(BASE + offset)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) {
        self.mcu.write(BASE + offset, Size::Word, value).unwrap();
    }

    /// The fault that a write to a register raises.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(BASE + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn unlock(&mut self) {
        KEYS.into_iter().for_each(|key| self.set(reg::KEYR, key));
    }

    fn options_unlock(&mut self) {
        OPTION_KEYS.into_iter().for_each(|key| self.set(reg::OPTKEYR, key));
    }

    fn wait_us(&mut self, us: u64) -> Result<(), String> {
        let later = self.mcu.now() + Time::from_us(us);
        let stop = self.mcu.advance_to(later).map_err(|error| error.to_string())?;
        assert_eq!(stop, Stop::Deadline);
        Ok(())
    }

    /// Have the core write `value` to `address`, which it does within 10 us.
    fn poke(&mut self, address: u32, value: u32) -> Result<(), String> {
        self.mcu.write(MAILBOX + 4, Size::Word, value).unwrap();
        self.mcu.write(MAILBOX, Size::Word, address).unwrap();
        self.wait_us(10)
    }

    /// Have the core write 32 words from `first` on to `page`, with `mode` in
    /// FLASH_CR and `start` before the last, as RM section 4.2.3.3 has it.
    #[track_caller]
    fn page_write(&mut self, page: u32, first: u32, mode: u32, start: u32) {
        self.set(reg::CR, mode);
        for word in 0..32 {
            if word == 31 {
                self.set(reg::CR, mode | start);
            }
            self.poke(page + 4 * word, first + word).unwrap();
        }
    }

    /// Program a page of the main flash.
    #[track_caller]
    fn program(&mut self, page: u32, first: u32) {
        self.page_write(page, first, PG, PGSTRT);
        self.wait_us(1_000).unwrap();
        assert_eq!(self.get(reg::SR), EOP);
        self.set(reg::SR, EOP);
        self.set(reg::CR, 0);
    }

    /// Program the option bytes with `value` for the register at `offset`, as
    /// RM section 4.3.2.1 has it.
    fn options_program(&mut self, offset: u32, value: u32, us: u64) {
        self.options_unlock();
        self.set(offset, value);
        self.set(reg::CR, OPTSTRT);
        self.poke(OPTIONS, 0xFF).unwrap();
        self.wait_us(us).unwrap();
    }

    /// Load the option bytes: RM section 4.3.2.2.
    fn launch(&mut self) -> Result<(), String> {
        self.set(reg::CR, OBL_LAUNCH);
        self.wait_us(20)
    }

    /// Program them, load them, and unlock FLASH_CR again.
    fn relaunch(&mut self, offset: u32, value: u32) {
        self.options_program(offset, value, OPTIONS_TIME);
        assert_eq!(self.get(reg::SR) & !USERLOCK, EOP);
        self.launch().unwrap();
        self.unlock();
    }

    fn requests(&self) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() & IRQ != 0
    }
}

/// RM sections 4.7.1 to 4.7.19 give the reset values, and section 4.3.1.1 and
/// 4.3.1.2 the production values of the user options.
#[test]
fn the_registers_start_with_their_reset_values() {
    let mut rig = locked();
    assert_eq!((rig.get(reg::ACR), rig.get(reg::SR), rig.get(reg::CR)), (0, 0, 0xC000_0000));
    assert_eq!((rig.get(reg::OPTR), rig.get(reg::LPCR)), (USER_RESET, 0x2800));
    let timing: Vec<_> = (0..9).map(|index| rig.get(reg::TS0 + 4 * index)).collect();
    assert_eq!(timing, [0x1E, 0x48, 0x1E, 0x120, 0x1E, 0x36B0, 0xFA0, 0x320, 0xD]);
}

/// RM section 4.2.3.1: KEY1 and KEY2 unlock FLASH_CR, and setting LOCK locks it
/// again. Section 4.7.5: a write while it is locked is ignored.
#[test]
fn the_keys_unlock_flash_cr() {
    let mut rig = locked();
    rig.set(reg::CR, PG);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
    rig.unlock();
    rig.set(reg::CR, PG);
    assert_eq!(rig.get(reg::CR), OPTLOCK | PG);
    rig.set(reg::CR, LOCK);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
    assert!(rig.mcu.write(BASE + reg::KEYR, Size::Word, 1).is_err(), "a wrong key");
}

/// RM section 4.3.2: OPTKEY1 and OPTKEY2 unlock the option bytes. "If software
/// sets FLASH_CR.LOCK, OPTLOCK is set too."
#[test]
fn the_option_keys_unlock_the_option_bytes() {
    let mut rig = unlocked();
    rig.set(reg::WRPR, 0x7FFF);
    assert_eq!(rig.get(reg::WRPR), 0xFFFF);
    rig.options_unlock();
    assert_eq!(rig.get(reg::CR), 0);
    rig.set(reg::WRPR, 0x7FFF);
    assert_eq!(rig.get(reg::WRPR), 0x7FFF);
    rig.set(reg::CR, LOCK);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
}

/// RM section 4.2.3.3: 32 words make a page. DS table 5-21: tprog is 1 ms. RM
/// section 4.7.4: EOP is set at the end, without EOPIE too.
#[test]
fn a_page_is_programmed_in_1_ms() {
    let mut rig = unlocked();
    rig.page_write(TARGET, 0x1234_0000, PG, PGSTRT);
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(980).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(20).unwrap();
    assert_eq!(rig.get(reg::SR), EOP);
    assert_eq!((rig.word(TARGET), rig.word(TARGET + 124)), (0x1234_0000, 0x1234_001F));
    assert_eq!(rig.get(reg::CR), OPTLOCK | PG, "the hardware clears PGSTRT");
    rig.set(reg::SR, EOP);
    assert_eq!(rig.get(reg::SR), 0);
}

/// RM section 4.2.3.2: PER erases a page, SER a sector of 4 KB and MER all of
/// the main flash. DS table 5-21: tERASE is 3.5 ms for any.
#[test]
fn an_erase_takes_3_5_ms_and_reaches_a_page_a_sector_or_everything() {
    // The last of the page, the next page, and the next sector.
    let places = [TARGET, TARGET + 128, TARGET + 4096];
    for (mode, left) in [(PER, [false, true, true]), (SER, [false, false, true])] {
        let mut rig = unlocked();
        places.into_iter().for_each(|place| rig.program(place, 1));
        rig.set(reg::CR, mode);
        rig.poke(TARGET + 64, 0).unwrap();
        rig.wait_us(3_480).unwrap();
        assert_eq!(rig.get(reg::SR), BSY);
        rig.wait_us(20).unwrap();
        assert_eq!(rig.get(reg::SR), EOP);
        assert_eq!(places.map(|place| rig.word(place) == 1), left);
    }
    let mut rig = unlocked();
    rig.program(TARGET, 1);
    rig.set(reg::CR, MER);
    rig.poke(TARGET, 0).unwrap();
    // The program that ran is gone too.
    let _ = rig.wait_us(3_600);
    assert_eq!((rig.word(TARGET), rig.word(FLASH)), (u32::MAX, u32::MAX));
}

/// RM section 4.6, table 4-7: EOP requests the interrupt with EOPIE.
#[test]
fn eop_requests_the_interrupt_with_eopie() {
    for (enable, requests) in [(0, false), (EOPIE, true)] {
        let mut rig = unlocked();
        rig.set(reg::CR, PER | enable);
        rig.poke(TARGET, 0).unwrap();
        assert!(!rig.requests());
        rig.wait_us(3_500).unwrap();
        assert_eq!(rig.requests(), requests);
    }
}

/// RM section 4.5.2: a bit of FLASH_WRPR for each sector of 4 KB. A program or
/// erase operation there sets WRPERR in place, and so does a mass erase with
/// any sector protected.
#[test]
fn a_protected_sector_is_neither_programmed_nor_erased() {
    let mut rig = unlocked();
    rig.relaunch(reg::WRPR, 0xFFFF & !(1 << 3));
    assert_eq!(rig.get(reg::WRPR), 0xFFF7);
    rig.page_write(TARGET, 1, PG, PGSTRT);
    assert_eq!((rig.get(reg::SR), rig.word(TARGET)), (WRPERR, u32::MAX));
    for mode in [PER, SER, MER] {
        rig.set(reg::SR, WRPERR);
        rig.set(reg::CR, mode);
        rig.poke(TARGET, 0).unwrap();
        assert_eq!(rig.get(reg::SR), WRPERR, "{mode:#x}");
    }
    rig.set(reg::SR, WRPERR);
    rig.program(TARGET + 0x1000, 5);
}

/// RM section 4.4.2: UPG and UPGSTRT program the page of user data at
/// 0x1FFF_0E00, and UPER erases it. Section 4.7.4: with 0xAA55 in its first
/// half word, USERLOCK is set by the next power reset, and the page is
/// protected.
#[test]
fn the_user_data_locks_itself_with_0xaa55() {
    let mut rig = unlocked();
    for first in [7, 0x0000_AA55] {
        rig.page_write(USER_DATA, first, UPG, UPGSTRT);
        rig.wait_us(1_000).unwrap();
        assert_eq!((rig.get(reg::SR), rig.word(USER_DATA)), (EOP, first));
        if first == 7 {
            rig.set(reg::CR, UPER);
            rig.poke(USER_DATA, 0).unwrap();
            rig.wait_us(3_500).unwrap();
            assert_eq!((rig.get(reg::SR), rig.word(USER_DATA)), (EOP, u32::MAX));
        }
        rig.set(reg::SR, EOP);
    }
    rig.mcu.reset(Reset::PowerOn).unwrap();
    rig.wait_us(100).unwrap();
    rig.unlock();
    assert_eq!(rig.get(reg::SR), USERLOCK);
    rig.set(reg::CR, UPER);
    rig.poke(USER_DATA, 0).unwrap();
    assert_eq!((rig.get(reg::SR), rig.word(USER_DATA)), (USERLOCK | WRPERR, 0xAA55));
}

/// RM table 4-3: the words of the option bytes, each with its complement above
/// it. Section 4.3.2.2: the registers show those loaded last until OBL_LAUNCH.
#[test]
fn new_options_count_once_they_are_loaded() {
    let mut rig = unlocked();
    assert_eq!([0, 4].map(|at| rig.word(OPTIONS + at)), [0x1F55_E0AA, 0xFFFD_0002]);
    rig.options_program(reg::OPTR, USER_RESET & !IWDG_SW, OPTIONS_TIME);
    assert_eq!((rig.word(OPTIONS), rig.get(reg::OPTR)), (0x5F55_A0AA, USER_RESET));
    rig.launch().unwrap();
    assert_eq!(rig.get(reg::OPTR), USER_RESET & !IWDG_SW);
    // Section 8.7.19: IWDG_SW at 0 has the watchdog run, and the LSI with it,
    // which LSIRDY shows.
    rig.wait_us(200).unwrap();
    assert_ne!(rig.word(0x4002_1060) & 1 << 1, 0);
    let mut rig = unlocked();
    assert!(rig.mcu.read(OPTIONS + 8, Size::Word).is_err(), "a reserved word");
}

/// RM section 4.5.1: with RDP neither 0xAA nor 0xCC the protection is at level
/// 1, which leaves the flash to the program in it. Back to level 0 erases the
/// main flash.
#[test]
fn taking_back_the_read_protection_erases_the_flash() {
    let mut rig = unlocked();
    rig.program(TARGET, 1);
    rig.relaunch(reg::OPTR, USER_RESET & !RDP | 0xBB);
    assert_eq!(rig.get(reg::OPTR), 0x0002_E0BB);
    rig.program(TARGET + 128, 1);
    rig.options_unlock();
    rig.set(reg::OPTR, USER_RESET);
    rig.set(reg::CR, OPTSTRT);
    rig.poke(OPTIONS, 0).unwrap();
    let _ = rig.wait_us(OPTIONS_TIME + 3_500);
    assert_eq!((rig.word(TARGET), rig.word(FLASH)), (u32::MAX, u32::MAX));
}

/// RM section 4.5.1: at level 2 a change of the option bytes sets WRPERR.
#[test]
fn level_2_is_final() {
    let mut rig = unlocked();
    rig.relaunch(reg::OPTR, USER_RESET & !RDP | LEVEL_2);
    rig.options_program(reg::OPTR, USER_RESET, 10);
    assert_eq!(rig.get(reg::SR), WRPERR);
    assert_eq!(rig.word(OPTIONS), 0x1F33_E0CC);
}

/// RM section 4.5.3.3: BOOT_LOCK can be cleared at level 0, or together with
/// going there.
#[test]
fn boot_lock_stays_at_level_1() {
    let mut rig = unlocked();
    rig.relaunch(reg::OPTR, USER_RESET | BOOT_LOCK);
    rig.relaunch(reg::OPTR, USER_RESET);
    rig.relaunch(reg::OPTR, USER_RESET & !RDP | BOOT_LOCK);
    rig.options_unlock();
    rig.set(reg::OPTR, USER_RESET & !RDP);
    rig.set(reg::CR, OPTSTRT);
    let text = rig.poke(OPTIONS, 0).unwrap_err();
    assert!(text.contains("BOOT_LOCK"), "{text}");
}

/// RM section 4.7.9: FLASH_SECR changes at level 0 alone.
#[test]
fn the_secure_area_is_set_at_level_0() {
    let mut rig = unlocked();
    rig.options_unlock();
    rig.set(reg::SECR, 5);
    assert_eq!(rig.get(reg::SECR), 5);
    let mut rig = unlocked();
    rig.relaunch(reg::OPTR, USER_RESET & !RDP);
    rig.options_unlock();
    rig.set(reg::SECR, 5);
    assert_eq!(rig.get(reg::SECR), 0);
}

/// RM section 4.5.3.2: SECPROT closes the secure area until the next power
/// reset. The model has none to close, and refuses it with one.
#[test]
fn secprot_stays_set_through_a_system_reset() {
    let mut rig = unlocked();
    rig.set(reg::CR, SECPROT);
    rig.set(reg::CR, 0);
    assert_eq!(rig.get(reg::CR), OPTLOCK | SECPROT);
    rig.mcu.reset(Reset::Software).unwrap();
    rig.wait_us(100).unwrap();
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK | SECPROT);
    rig.mcu.reset(Reset::PowerOn).unwrap();
    rig.wait_us(100).unwrap();
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
    let mut rig = unlocked();
    rig.relaunch(reg::SECR, 1);
    assert!(rig.refused(reg::CR, SECPROT).contains("SECPROT"));
}

/// What the model does not have faults as the option bytes are loaded: a PCROP
/// area (RM section 4.5.3.1), a hardware window watchdog and other SWD pins.
#[test]
fn options_that_are_not_modelled_fault_once_loaded() {
    for (offset, value, what) in [
        (reg::PCROPR, 0x0010_0008, "PCROP"),
        (reg::OPTR, USER_RESET & !WWDG_SW, "WWDG_SW"),
        (reg::OPTR, USER_RESET | 0b01 << 25, "SWD_MODE"),
    ] {
        let mut rig = unlocked();
        rig.options_program(offset, value, OPTIONS_TIME);
        let text = rig.launch().unwrap_err();
        assert!(text.contains(what), "{text}");
    }
}

/// RM sections 4.7.11 to 4.7.19: the registers of the timing ignore writes
/// while LOCK is set. Their values are for a clock that does not depend on
/// RCC_ICSCR.
#[test]
fn another_timing_is_refused_once_it_is_used() {
    let mut rig = locked();
    rig.set(reg::TS0, 0x20);
    assert_eq!(rig.get(reg::TS0), 0x1E);
    rig.unlock();
    rig.set(reg::TS0, 0x20);
    assert_eq!(rig.get(reg::TS0), 0x20);
    rig.set(reg::CR, PER);
    let text = rig.poke(TARGET, 0).unwrap_err();
    assert!(text.contains("FLASH_TS0"), "{text}");
}

/// RM section 4.2.3: the flash "only supports writing 0", so a page is erased
/// before it is programmed, and the HSI has to be on. Section 4.2.3.3: a write
/// selects its operation in FLASH_CR.
#[test]
fn what_the_manual_rules_out_is_refused() {
    let mut rig = unlocked();
    assert!(rig.poke(TARGET, 0).unwrap_err().contains("no operation selected"));
    let mut rig = unlocked();
    rig.program(TARGET, 1);
    rig.set(reg::CR, PG);
    (0..31).for_each(|word| rig.poke(TARGET + 4 * word, 0).unwrap());
    rig.set(reg::CR, PG | PGSTRT);
    assert!(rig.poke(TARGET + 124, 0).unwrap_err().contains("not erased"));
    let mut rig = unlocked();
    rig.set(0, 0);
    // RCC_CSR's LSION, RCC_CFGR's SW at the LSI, and RCC_CR's HSION off.
    rig.mcu.write(0x4002_1060, Size::Word, 1).unwrap();
    rig.wait_us(200).unwrap();
    rig.mcu.write(0x4002_1008, Size::Word, 0b011).unwrap();
    rig.wait_us(200).unwrap();
    rig.mcu.write(RCC_CR, Size::Word, 0).unwrap();
    rig.set(reg::CR, PER);
    rig.mcu.write(MAILBOX, Size::Word, TARGET).unwrap();
    assert!(rig.wait_us(5_000).unwrap_err().contains("HSI off"));
}

/// RM section 4.7.1: LATENCY is two bits, for up to 24, 48 and 72 MHz.
#[test]
fn latency_goes_up_to_3() {
    let mut rig = locked();
    for latency in [1, 2, 3, 0] {
        rig.set(reg::ACR, latency);
        assert_eq!(rig.get(reg::ACR), latency);
    }
    assert!(rig.refused(reg::ACR, 4).contains("reserved"));
}

/// RM section 4.7.10: SLEEP_EN puts the flash to sleep, which the model does
/// not have. The times for low-power run mode read back, if they are those
/// after reset: 0x2800 for the register, and 6 for the fields.
#[test]
fn the_flashs_sleep_is_refused() {
    let mut rig = unlocked();
    rig.set(reg::LPCR, 0x0066_2800);
    assert_eq!(rig.get(reg::LPCR), 0x0066_2800);
    assert!(rig.refused(reg::LPCR, 0x0012_2800).contains("LPRUN_ENTERT"));
    assert!(rig.refused(reg::LPCR, 0x2801).contains("SLEEP_EN"));
}

/// RM section 4.3.2.2: OBL_LAUNCH works with the option bytes unlocked.
#[test]
fn obl_launch_needs_the_option_keys() {
    assert!(unlocked().refused(reg::CR, OBL_LAUNCH).contains("OPTLOCK"));
}
