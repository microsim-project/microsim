//! Tests of the PY32L090's flash memory interface.
//!
//! RM is the PY32L090 Reference Manual (Chinese) V0.2, T090 RM the PY32T090
//! Reference Manual V0.3 and DS the PY32L090 Datasheet V1.4. The parameters are
//! typical: programming takes 1 ms and erasing 3.5 ms (DS table 5-26).

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::py32l090::{Config, Standalone, device};

const FLASH: u32 = 0x0800_0000;
const BASE: u32 = 0x4002_2000;
/// A page and a sector of each bank that the program is not in.
const TARGET: u32 = FLASH + 0x6000;
const OTHER: u32 = TARGET + BANK;
/// The interrupt's bit, RM table 10-2.
const IRQ: u64 = 1 << 3;
/// FLASH_OPTR as shipped, T090 RM sections 4.5.2 and 4.5.3.
const USER_RESET: u32 = 0x0212_BFAA;
/// An erase and a program operation, and some more, in microseconds.
const OPTIONS_TIME: u64 = 4_600;
/// FLASH_SR's BSY0 and BSY1.
const BUSY: [u32; 2] = [1 << 16, 1 << 17];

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

    /// Have the core write 64 words from `first` on to `page`, with `mode` in
    /// FLASH_CR and `start` before the last, as RM section 4.2.4 has it.
    #[track_caller]
    fn page_write(&mut self, page: u32, first: u32, mode: u32, start: u32) {
        self.set(reg::CR, mode);
        for word in 0..64 {
            if word == 63 {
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
    /// RM section 4.3.10.1 has it.
    fn options_program(&mut self, offset: u32, value: u32, us: u64) {
        self.options_unlock();
        self.set(offset, value);
        self.set(reg::CR, OPTSTRT);
        self.poke(OPTIONS, 0xFF).unwrap();
        self.wait_us(us).unwrap();
    }

    /// Load the option bytes: RM section 4.3.10.2.
    fn launch(&mut self) -> Result<(), String> {
        self.set(reg::CR, OBL_LAUNCH);
        self.wait_us(20)
    }

    /// Program them, load them, and unlock FLASH_CR again.
    fn relaunch(&mut self, offset: u32, value: u32) {
        self.options_program(offset, value, OPTIONS_TIME);
        assert_eq!(self.get(reg::SR) & !USRLOCK, EOP);
        self.launch().unwrap();
        self.unlock();
    }

    fn requests(&self) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() & IRQ != 0
    }
}

/// RM sections 4.9.1 to 4.9.21 give the reset values, and T090 RM sections
/// 4.5.2 to 4.5.9 the production values of the options.
#[test]
fn the_registers_start_with_their_reset_values() {
    let mut rig = locked();
    assert_eq!((rig.get(reg::ACR), rig.get(reg::SR), rig.get(reg::CR)), (0x700, 0, 0xC000_0000));
    assert_eq!((rig.get(reg::ECCR), rig.get(reg::LPCR)), (0, 0x2800));
    assert_eq!((rig.get(reg::OPTR), rig.get(reg::WRPR)), (USER_RESET, u32::MAX));
    assert_eq!([reg::PCROPR0, reg::PCROPR1].map(|at| rig.get(at)), [0x1FF; 2]);
    let timing: Vec<_> = (0..10).map(|index| rig.get(reg::TS0 + 4 * index)).collect();
    assert_eq!(timing, [0xF, 0x24, 0xF, 0x90, 0xF, 0x1B58, 0x1B58, 0x7D0, 0x190, 0x6]);
}

/// RM section 4.9.1: LATENCY is two bits, of which 11 is reserved, and PRFTEN,
/// ICEN and DCEN are bits 8 to 10.
#[test]
fn flash_acr_has_the_latency_and_three_switches() {
    let mut rig = locked();
    for value in [1, 2, 0x100, 0x200, 0x400, 0x702, 0] {
        rig.set(reg::ACR, value);
        assert_eq!(rig.get(reg::ACR), value);
    }
    assert!(rig.refused(reg::ACR, 4).contains("reserved"));
}

/// RM section 4.2.4.1: the keys unlock FLASH_CR, and setting LOCK locks it
/// again. Section 4.9.5: a write while it is locked is ignored.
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

/// RM section 4.3.10: two keys unlock the option bytes, and LOCK locks them
/// too.
#[test]
fn the_option_keys_unlock_the_option_bytes() {
    let mut rig = unlocked();
    rig.set(reg::WRPR, 0x7FFF);
    assert_eq!(rig.get(reg::WRPR), u32::MAX);
    rig.options_unlock();
    assert_eq!(rig.get(reg::CR), 0);
    rig.set(reg::WRPR, 0x7FFF);
    assert_eq!(rig.get(reg::WRPR), 0x7FFF);
    rig.set(reg::CR, LOCK);
    assert_eq!(rig.get(reg::CR), LOCK | OPTLOCK);
    assert!(unlocked().refused(reg::CR, OBL_LAUNCH).contains("OPTLOCK"));
}

/// RM section 4.1: a page has 256 bytes. DS table 5-26: tprog is 1 ms. RM
/// section 4.9.4: BSY0 is for bank 0 and BSY1 for bank 1, and EOP is set at the
/// end.
#[test]
fn a_page_is_programmed_in_1_ms() {
    for (page, busy) in [TARGET, OTHER].into_iter().zip(BUSY) {
        let mut rig = unlocked();
        rig.page_write(page, 0x1234_0000, PG, PGSTRT);
        assert_eq!(rig.get(reg::SR), busy);
        rig.wait_us(980).unwrap();
        assert_eq!(rig.get(reg::SR), busy);
        rig.wait_us(20).unwrap();
        assert_eq!(rig.get(reg::SR), EOP);
        assert_eq!((rig.word(page), rig.word(page + 252)), (0x1234_0000, 0x1234_003F));
        assert_eq!(rig.get(reg::CR), OPTLOCK | PG, "the hardware clears PGSTRT");
        rig.set(reg::SR, EOP);
        assert_eq!(rig.get(reg::SR), 0);
    }
}

/// RM section 4.2.4: PER erases a page, SER a sector of 8 KB, and MER0 and MER1
/// a bank of 128 KB each. DS table 5-26: tERASE is 3.5 ms for any.
#[test]
fn an_erase_takes_3_5_ms_and_reaches_a_page_a_sector_or_a_bank() {
    // The last of the page, the next page, the next sector and the other bank.
    let places = [OTHER, OTHER + 256, OTHER + 8192, TARGET];
    for (mode, left) in [
        (PER, [false, true, true, true]),
        (SER, [false, false, true, true]),
        (MER1, [false, false, false, true]),
    ] {
        let mut rig = unlocked();
        places.into_iter().for_each(|place| rig.program(place, 1));
        rig.set(reg::CR, mode);
        rig.poke(OTHER + 64, 0).unwrap();
        rig.wait_us(3_480).unwrap();
        assert_eq!(rig.get(reg::SR), BUSY[1]);
        rig.wait_us(20).unwrap();
        assert_eq!(rig.get(reg::SR), EOP);
        assert_eq!(places.map(|place| rig.word(place) == 1), left);
    }
    let mut rig = unlocked();
    [TARGET, OTHER].into_iter().for_each(|place| rig.program(place, 1));
    rig.set(reg::CR, MER0);
    rig.poke(TARGET, 0).unwrap();
    // The program that ran is gone too.
    let _ = rig.wait_us(3_600);
    assert_eq!([TARGET, FLASH, OTHER].map(|at| rig.word(at)), [u32::MAX, u32::MAX, 1]);
}

/// RM section 4.1: while one bank is programmed or erased, the other can be
/// read. The core runs on from bank 0 during an operation in bank 1, and stands
/// still during one in its own.
#[test]
fn the_core_runs_on_from_the_bank_that_is_not_busy() {
    for (target, runs) in [(OTHER, true), (TARGET, false)] {
        let mut rig = unlocked();
        rig.set(reg::CR, PER);
        rig.poke(target, 0).unwrap();
        assert_ne!(rig.get(reg::SR), 0);
        // The program clears the mailbox after the write.
        assert_eq!(rig.word(MAILBOX) == 0, runs);
        rig.wait_us(3_500).unwrap();
        assert_eq!(rig.word(MAILBOX), 0);
    }
}

/// RM section 4.9.4: FLASH_SR's flags request the interrupt with their enables:
/// EOP with EOPIE and WRPERR with ERRIE.
#[test]
fn eop_requests_the_interrupt_with_eopie() {
    for (enable, requests) in [(0, false), (EOPIE, true), (ERRIE, false)] {
        let mut rig = unlocked();
        rig.set(reg::CR, PER | enable);
        rig.poke(TARGET, 0).unwrap();
        assert!(!rig.requests());
        rig.wait_us(3_500).unwrap();
        assert_eq!(rig.requests(), requests);
    }
}

/// RM section 4.7.3: FLASH_WRPR has a bit for each sector, from bit 16 on for
/// bank 1. A program or erase operation in one that is protected sets WRPERR in
/// its place, and so does the erase of its bank.
#[test]
fn a_protected_sector_is_neither_programmed_nor_erased() {
    for (target, sector, mass) in [(TARGET, 3, MER0), (OTHER, 19, MER1)] {
        let mut rig = unlocked();
        rig.relaunch(reg::WRPR, !(1 << sector));
        rig.page_write(target, 1, PG, PGSTRT);
        assert_eq!((rig.get(reg::SR), rig.word(target)), (WRPERR, u32::MAX));
        for mode in [PER, SER, mass] {
            rig.set(reg::SR, WRPERR);
            rig.set(reg::CR, mode | ERRIE);
            rig.poke(target, 0).unwrap();
            assert_eq!((rig.get(reg::SR), rig.requests()), (WRPERR, true), "{mode:#x}");
        }
        rig.set(reg::SR, WRPERR);
        rig.program(target + SECTOR, 5);
    }
}

/// RM section 4.7.3 can be read either way for the erase of a bank with a
/// protected sector in the other alone.
#[test]
fn the_erase_of_a_bank_with_a_protected_sector_in_the_other_is_refused() {
    let mut rig = unlocked();
    rig.relaunch(reg::WRPR, !(1 << 3));
    rig.set(reg::CR, MER1);
    let text = rig.poke(OTHER, 0).unwrap_err();
    assert!(text.contains("in the other"), "{text}");
}

/// RM section 4.2.1: the user data is at 0x1FFF_1A00. Section 4.9.4: with
/// 0xAA55 in its first half word, USRLOCK is set by the next power reset, and
/// the page is protected.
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
    assert_eq!(rig.get(reg::SR), USRLOCK);
    rig.set(reg::CR, UPER);
    rig.poke(USER_DATA, 0).unwrap();
    assert_eq!((rig.get(reg::SR), rig.word(USER_DATA)), (USRLOCK | WRPERR, 0xAA55));
}

/// RM table 4-3: the words of the option bytes, each with its complement above
/// it. Section 4.3.10.2: the registers show those loaded last until OBL_LAUNCH.
#[test]
fn new_options_count_once_they_are_loaded() {
    let mut rig = unlocked();
    let words = [0x00, 0x04, 0x10, 0x14, 0x18, 0x1C, 0x20, 0x24].map(|at| rig.word(OPTIONS + at));
    let area = [0xFE00_01FF, 0xFFFF_0000];
    assert_eq!(words[..4], [0x4055_BFAA, 0xFDED_0212, 0x0000_FFFF, 0x0000_FFFF]);
    assert_eq!(words[4..], [area, area].concat());
    rig.options_program(reg::OPTR, USER_RESET & !IWDG_SW, OPTIONS_TIME);
    assert_eq!((rig.word(OPTIONS), rig.get(reg::OPTR)), (0x5055_AFAA, USER_RESET));
    rig.launch().unwrap();
    assert_eq!(rig.get(reg::OPTR), USER_RESET & !IWDG_SW);
    // Section 6.4.18: IWDG_SW at 0 has the hardware set LSION in RCC_BDCR.
    assert_eq!(rig.word(0x4002_105C) >> 26 & 1, 1);
    let mut rig = unlocked();
    assert!(rig.mcu.read(OPTIONS + 8, Size::Word).is_err(), "a reserved word");
}

/// RM section 4.7.2: RDP at anything but 0xAA is level 1, which leaves the
/// flash to the program in it. Back to level 0 erases both banks, and by
/// section 28.3.4.1 the backup registers.
#[test]
fn taking_back_the_read_protection_erases_both_banks() {
    let mut rig = unlocked();
    // RCC_APBENR1's PWREN, PWR_CR1's DBP and TAMP_BKP7R.
    let backup = 0x4000_B11C;
    for (register, value) in [(0x4002_103C, 1 << 28), (0x4000_7000, 1 << 8), (backup, 1)] {
        let value = rig.word(register) | value;
        rig.mcu.write(register, Size::Word, value).unwrap();
    }
    rig.program(TARGET, 1);
    rig.relaunch(reg::OPTR, USER_RESET & !RDP | 0xCC);
    assert_eq!(rig.get(reg::OPTR), USER_RESET & !RDP | 0xCC);
    rig.program(OTHER, 1);
    assert_eq!(rig.word(backup), 1);
    rig.options_unlock();
    rig.set(reg::OPTR, USER_RESET);
    rig.set(reg::CR, OPTSTRT);
    rig.poke(OPTIONS, 0).unwrap();
    assert_eq!(rig.get(reg::SR), BUSY[0] | BUSY[1]);
    let _ = rig.wait_us(OPTIONS_TIME + 7_000);
    assert_eq!([TARGET, FLASH, OTHER].map(|at| rig.word(at)), [u32::MAX; 3]);
    assert_eq!(rig.word(backup), 0);
}

/// RM section 4.7.1: FLASH_PCROPR0 and FLASH_PCROPR1 have the first and the
/// last page of an area that is not programmed or erased, which sets WRPERR,
/// and that the core reads no data from. Once loaded, it only grows.
#[test]
fn a_pcrop_area_is_neither_read_nor_written() {
    for (target, register) in [(TARGET, reg::PCROPR0), (OTHER, reg::PCROPR1)] {
        let mut rig = unlocked();
        rig.program(target, 1);
        rig.relaunch(register, 0x61 << 16 | 0x60);
        rig.set(reg::CR, PER);
        for page in [0, 1] {
            rig.poke(target + 256 * page, 0).unwrap();
            assert_eq!(rig.get(reg::SR), WRPERR, "page {page}");
            rig.set(reg::SR, WRPERR);
        }
        rig.poke(target + 512, 0).unwrap();
        rig.wait_us(3_500).unwrap();
        assert_eq!(rig.get(reg::SR), EOP);
        rig.set(reg::SR, EOP);
        rig.relaunch(register, 0x60 << 16 | 0x62);
        assert_eq!(rig.get(register), 0x61 << 16 | 0x60);
        // `ldr r0, =target`, `ldr r1, [r0]` and `b .`. The model refuses it, as
        // no document says what it gives.
        let words = [0x2000_1000, FLASH + 9, 0x6801_4801, 0xBF00_E7FE, target];
        let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        rig.mcu.load(&[microsim_loader::Segment { addr: FLASH, data }]).unwrap();
        rig.mcu.reset(Reset::Software).unwrap();
        let text = rig.wait_us(1_000).unwrap_err();
        assert!(text.contains("PCROP"), "{text}");
    }
}

/// RM sections 4.9.7 and 4.4: what the model does not have faults as the option
/// bytes are loaded: a boot from bank 1, a hardware window watchdog and other
/// SWD pins.
#[test]
fn options_that_are_not_modelled_fault_once_loaded() {
    for (value, what) in [
        (USER_RESET | BFB, "BFB"),
        (USER_RESET ^ WWDG_SW, "WWDG_SW"),
        (USER_RESET ^ 0b01 << 21, "SWD_MODE"),
    ] {
        let mut rig = unlocked();
        rig.options_program(reg::OPTR, value, OPTIONS_TIME);
        let text = rig.launch().unwrap_err();
        assert!(text.contains(what), "{text}");
    }
}

/// RM sections 4.9.12 to 4.9.21: the registers of the timing ignore writes
/// while LOCK is set. The model has the times of their reset values alone.
#[test]
fn another_timing_is_refused_once_it_is_used() {
    let mut rig = locked();
    rig.set(reg::TS0, 0x20);
    assert_eq!(rig.get(reg::TS0), 0xF);
    rig.unlock();
    rig.set(reg::TS0, 0x20);
    assert_eq!(rig.get(reg::TS0), 0x20);
    rig.set(reg::CR, PER);
    let text = rig.poke(TARGET, 0).unwrap_err();
    assert!(text.contains("FLASH_TS0"), "{text}");
}

/// RM section 4.2.4: a page is erased before it is programmed, and a write
/// selects its operation in FLASH_CR.
#[test]
fn what_the_manual_rules_out_is_refused() {
    let mut rig = unlocked();
    assert!(rig.poke(TARGET, 0).unwrap_err().contains("no operation selected"));
    let mut rig = unlocked();
    rig.program(TARGET, 1);
    rig.set(reg::CR, PG);
    (0..63).for_each(|word| rig.poke(TARGET + 4 * word, 0).unwrap());
    rig.set(reg::CR, PG | PGSTRT);
    assert!(rig.poke(TARGET + 252, 0).unwrap_err().contains("not erased"));
    let mut rig = unlocked();
    rig.set(reg::CR, MER0);
    assert!(rig.poke(OTHER, 0).unwrap_err().contains("MER0, MER1"));
}

/// RM section 4.9.6: ECCCIE is bit 24 of FLASH_ECCR. The flags are cleared by a
/// 1, and none is ever set, as the model's flash has no bit errors.
#[test]
fn flash_eccr_keeps_its_enable_alone() {
    let mut rig = unlocked();
    rig.set(reg::ECCR, ECCCIE | 0b11 << 30);
    assert_eq!(rig.get(reg::ECCR), ECCCIE);
    assert!(rig.refused(reg::ECCR, 1 << 23).contains("reserved"));
}

/// RM section 4.9.11: SLEEP_EN puts the flash to sleep, which the model does
/// not have. The times for low-power run mode read back, if they are those
/// after reset.
#[test]
fn the_flashs_sleep_is_refused() {
    let mut rig = unlocked();
    rig.set(reg::LPCR, 0x0066_2800);
    assert_eq!(rig.get(reg::LPCR), 0x0066_2800);
    assert!(rig.refused(reg::LPCR, 0x0012_2800).contains("LPRUN_ENTERT"));
    assert!(rig.refused(reg::LPCR, 0x2801).contains("SLEEP_EN"));
}

/// AN1112 V1.1 section 9: BOR_EN needs BOR_LEV at level 1 or above.
#[test]
fn the_brown_out_reset_at_its_lowest_level_is_a_finding() {
    for (level, expected) in [(0, 1), (1, 0)] {
        let mut rig = unlocked();
        rig.mcu.sim.allow(FindingKind::Erratum);
        let value = USER_RESET & !(0b111 << BOR_LEV) | BOR_EN | level << BOR_LEV;
        rig.options_program(reg::OPTR, value, OPTIONS_TIME);
        rig.launch().unwrap();
        rig.wait_us(1000).unwrap();
        assert_eq!(rig.mcu.sim.findings().len(), expected, "level {level}");
    }
}
