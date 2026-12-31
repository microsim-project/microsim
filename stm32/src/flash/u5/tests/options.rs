//! The option bytes: RM section 7.4.

use super::*;
use crate::stm32u545::PART;

const OPTR: u32 = reg::OPTR;
const NSBOOTADD0R: u32 = 0x44;
const NSBOOTADD1R: u32 = 0x48;
const WRP: [[u32; 2]; 2] = [[0x58, 0x5C], [0x68, 0x6C]];
/// The registers for secure code: FLASH_SECBOOTADD0R, FLASH_SECWM1R1,
/// FLASH_SECWM1R2, FLASH_SECWM2R1 and FLASH_SECWM2R2.
const SECURE: [u32; 5] = [0x4C, 0x50, 0x54, 0x60, 0x64];

/// The "ST production value" of FLASH_OPTR and of the WRP registers, RM
/// sections 7.9.13 and 7.9.19.
const SHIPPED: u32 = 0x1FEF_F8AA;
const NO_AREA: u32 = 0xFFE0_FFFF;
const IWDG_SW: u32 = 1 << 16;
const UNLOCK: u32 = 1 << 31;
const RCC_CSR: u32 = 0x4602_0CF4;

/// FLASH_OPTR as shipped but for RDP.
const fn rdp(value: u32) -> u32 {
    SHIPPED & !0xFF | value
}

/// A WRP register with its area from page `first` to page `last`.
const fn area(first: u32, last: u32) -> u32 {
    NO_AREA & !0x001F_001F | last << 16 | first
}

impl Bench {
    /// Unlock the options, with FLASH_NSCR unlocked.
    fn options_unlock(&mut self) -> &mut Self {
        for key in OPTION_KEYS {
            self.set(reg::OPTKEYR, key);
        }
        self
    }

    /// Program the option bytes with `value` in `register`, and wait for the
    /// end.
    #[track_caller]
    fn options_program(&mut self, register: u32, value: u32) -> &mut Self {
        self.set(register, value).set(reg::NSCR, OPTSTRT);
        assert_eq!(self.sr() & !PDS, BSY);
        self.pass_us(1_620)
    }

    /// Have the chip load the option bytes, and unlock them again.
    fn options_launch(&mut self) -> &mut Self {
        self.set(reg::NSCR, OBL_LAUNCH).pass_us(2_000);
        self.mcu.cpu.pc = IN_RAM + 2;
        self.unlock();
        self.options_unlock()
    }

    /// Program the option bytes with `value` in `register`, and load them.
    #[track_caller]
    fn choose(&mut self, register: u32, value: u32) -> &mut Self {
        self.options_program(register, value).options_launch()
    }
}

const PDS: u32 = PD1 | PD1 << 1;

/// A chip with the options unlocked.
fn unlocked() -> Bench {
    let mut b = bench(0);
    b.options_unlock();
    b
}

/// RM section 7.4.2: the two keys in FLASH_OPTKEYR clear OPTLOCK, once
/// FLASH_NSCR is unlocked. "If LOCK in FLASH_NSCR is set by software, OPTLOCK
/// is automatically set too." Setting OPTLOCK locks the options alone.
#[test]
fn two_keys_unlock_the_options_and_either_lock_locks_them() {
    let mut b = bench(0);
    b.set(reg::OPTKEYR, OPTION_KEYS[0]);
    assert_eq!(b.get(reg::NSCR), OPTLOCK, "after one key");
    b.set(reg::OPTKEYR, OPTION_KEYS[1]);
    assert_eq!((b.get(reg::NSCR), b.get(reg::OPTKEYR)), (0, 0));
    assert_eq!(b.set(reg::NSCR, OPTLOCK).get(reg::NSCR), OPTLOCK);
    assert_eq!(b.options_unlock().get(reg::NSCR), 0);
    assert_eq!(b.set(reg::NSCR, LOCK).get(reg::NSCR), LOCK | OPTLOCK);
}

/// RM sections 7.4.2 and 7.9.14: the option registers "can not be written if
/// OPTLOCK bit is set", nor can OPTSTRT and OBL_LAUNCH.
#[test]
fn locked_options_take_no_write() {
    let mut b = bench(0);
    b.set(OPTR, rdp(0xBB)).set(WRP[0][0], area(1, 2)).set(NSBOOTADD0R, 0);
    assert_eq!([OPTR, WRP[0][0], NSBOOTADD0R].map(|at| b.get(at)), [SHIPPED, NO_AREA, 0x0800_007F]);
    b.set(reg::NSCR, OPTSTRT).set(reg::NSCR, OBL_LAUNCH);
    assert_eq!((b.sr(), b.get(reg::NSCR)), (0, OPTLOCK));
    assert_eq!(b.mcu.chip.last_reset(), None);
}

/// RM sections 7.9.13 to 7.9.24: the "ST production value" of each register.
/// Section 7.5.1: with TrustZone off, "all secure registers are RAZ/WI".
#[test]
fn the_registers_show_the_options_as_shipped_and_the_secure_ones_read_0() {
    let mut b = unlocked();
    assert_eq!((b.get(OPTR), b.get(NSBOOTADD0R)), (SHIPPED, 0x0800_007F));
    assert_eq!(b.get(NSBOOTADD1R), 0x0BF9_007F);
    assert_eq!(WRP.as_flattened().iter().map(|&at| b.get(at)).collect::<Vec<_>>(), [NO_AREA; 4]);
    for register in SECURE {
        assert_eq!(b.get(register), 0, "{register:#x}");
        assert_eq!(b.set(register, u32::MAX).get(register), 0);
    }
    b.options_program(OPTR, SHIPPED);
    assert_eq!(b.sr(), 0, "they changed nothing");
}

/// RM section 7.9.19: the pages have "5 bits for STM32U535/545", and "Reserved
/// bits are read as 1". ST's HAL writes them as 0. The registers take
/// "word, half-word, and byte access".
#[test]
fn reserved_bits_of_the_option_registers_stay_as_they_are() {
    let mut b = unlocked();
    assert_eq!(b.set(WRP[0][0], UNLOCK | 9 << 16 | 3).get(WRP[0][0]), area(3, 9));
    assert_eq!(b.set(OPTR, 0).get(OPTR), 1 << 11);
    assert_eq!(b.set(NSBOOTADD0R, 0).get(NSBOOTADD0R), 0x7F);
    b.mcu.write(BASE + WRP[0][0] + 2, Size::Byte, 0x1E).unwrap();
    assert_eq!(b.get(WRP[0][0]), area(3, 30));
    assert_eq!(b.mcu.read(BASE + WRP[0][0] + 2, Size::Half), Ok(0xFFFE));
}

/// RM section 7.4.2: OPTSTRT programs what the registers hold, while BSY is
/// set, and OPTSTRT clears with it. The new options "are not applied to the
/// system. They affect the system when they are loaded." After a system reset,
/// the registers show those in force. OBL_LAUNCH loads the new ones, with a
/// reset that sets OBLRSTF, bit 25 of RCC_CSR (section 11.8.52).
#[test]
fn new_options_are_programmed_by_optstrt_and_loaded_by_obl_launch() {
    let mut b = unlocked();
    b.set(WRP[1][0], area(2, 4)).set(reg::NSCR, OPTSTRT | EOPIE);
    assert_eq!(b.sr(), BSY);
    b.pass_us(1_610);
    assert_eq!(b.sr(), BSY, "tERASE and tprog are 1618 µs");
    b.pass_us(10);
    assert_eq!((b.sr(), b.get(reg::NSCR)), (EOP, EOPIE));
    assert_eq!(b.get(WRP[1][0]), area(2, 4));

    b.mcu.reset(Reset::External).unwrap();
    b.pass_us(2_000).unlock();
    assert_eq!(b.get(WRP[1][0]), NO_AREA);
    b.options_unlock().set(reg::NSCR, OBL_LAUNCH).pass_us(2_000);
    assert_eq!((b.get(reg::NSCR), b.get(WRP[1][0])), (LOCK | OPTLOCK, area(2, 4)));
    assert_eq!(b.mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::OptionBytes));
    assert_ne!(b.word(RCC_CSR) & 1 << 25, 0);
}

/// RM section 7.4.2: the option bytes are loaded "after a power reset (BOR
/// reset or exit from Standby or Shutdown mode)" too, and by no other reset.
#[test]
fn a_power_reset_loads_the_options_and_a_system_reset_does_not() {
    for (cause, loads) in [
        (Reset::PowerOn, true),
        (Reset::External, false),
        (Reset::Software, false),
        (Reset::Watchdog, false),
    ] {
        let mut b = unlocked();
        b.options_program(OPTR, rdp(0xBB));
        b.mcu.reset(cause).unwrap();
        b.pass_us(2_000);
        assert_eq!(b.get(OPTR), if loads { rdp(0xBB) } else { SHIPPED }, "{cause:?}");
    }
    for cause in [Reset::Standby, Reset::Shutdown] {
        let mut b = unlocked();
        b.options_program(OPTR, rdp(0xBB));
        b.mcu.reset(cause).unwrap();
        b.pass_us(100);
        b.mcu.reset(Reset::External).unwrap();
        b.pass_us(2_000);
        assert_eq!(b.get(OPTR), rdp(0xBB), "{cause:?}");
    }
}

/// RM section 7.9.13: "no wait state when no option bytes modification is
/// ongoing". A write of an option register waits for one, and so does one of
/// FLASH_NSCR. The banks read on.
#[test]
fn the_option_registers_wait_while_the_options_are_programmed() {
    let mut b = unlocked();
    b.set(OPTR, rdp(0xBB)).set(reg::NSCR, OPTSTRT);
    b.go(IN_RAM, LOAD, BANK_2, 0).pass_us(2);
    assert_eq!((b.sr(), b.mcu.cpu.r[2]), (BSY, u32::MAX));
    b.go(IN_RAM, LOAD, BASE + OPTR, 0).pass_us(1_000);
    assert_eq!((b.sr(), b.mcu.cpu.r[2]), (BSY, 0));
    b.pass_us(620);
    assert_eq!((b.sr(), b.mcu.cpu.r[2]), (0, rdp(0xBB)));
    b.set(reg::NSCR, OPTSTRT).go(IN_RAM, STORE, BASE + OPTR, SHIPPED).pass_us(1_000);
    assert_eq!(b.sr(), BSY);
    b.pass_us(620);
    assert_eq!((b.sr(), b.get(OPTR)), (0, SHIPPED));
    // An erase does not keep them.
    b.set(reg::NSCR, PER | STRT).go(IN_RAM, LOAD, BASE + OPTR, 0).pass_us(2);
    assert_eq!((b.sr(), b.mcu.cpu.r[2]), (BSY, SHIPPED));
}

/// RM section 7.3.4: both banks wake "upon an option byte modification".
#[test]
fn programming_the_options_wakes_both_banks() {
    let mut b = unlocked();
    for (bank, register) in [reg::PDKEY1R, reg::PDKEY2R].into_iter().enumerate() {
        for key in POWER_DOWN_KEYS[bank] {
            b.set(register, key);
        }
    }
    assert_eq!(b.set(reg::ACR, PDREQ1 | PDREQ2).sr(), PDS);
    b.set(reg::NSCR, OPTSTRT);
    assert_eq!(b.sr(), BSY);
    b.pass_us(1_619);
    assert_eq!(b.sr(), BSY, "5 µs more");
    b.pass_us(5);
    assert_eq!(b.sr(), 0);
}

/// RM section 7.3.9: PGSERR "If STRT and OPTSTRT are set at the same time", if
/// "OPTSTRT is set while WDW is already set", and with an error flag of before
/// still set. ES0587 rev 6 section 2.2.4: WDW stays set.
#[test]
fn optstrt_that_breaks_the_sequence_sets_pgserr() {
    let mut b = unlocked();
    b.set(OPTR, rdp(0xBB)).set(reg::NSCR, PER | STRT | OPTSTRT | ERRIE);
    assert_eq!((b.sr(), b.get(reg::NSCR)), (PGSERR | OPERR, PER | ERRIE));
    b.set(reg::NSCR, OPTSTRT);
    assert_eq!(b.sr(), PGSERR | OPERR);
    b.set(reg::NSSR, PGSERR | OPERR).set(reg::NSCR, PG).store(TARGET, 0);
    b.set(reg::NSCR, PG | OPTSTRT);
    assert_eq!(b.sr(), PGSERR | WDW);
    b.options_launch();
    assert_eq!(b.get(OPTR), SHIPPED, "the old option-byte values are kept");
}

/// RM section 7.6.1 and table 63: the pages from PSTRT to PEND of an area are
/// neither programmed nor erased, once the option bytes are loaded, and WRPERR
/// is set. The other pages are as before.
#[test]
fn a_page_under_write_protection_is_neither_programmed_nor_erased() {
    for (bank, start, bker) in [(0, FLASH, 0), (1, BANK_2, BKER)] {
        for register in WRP[bank] {
            let page = |page: u32| start + page * PAGE;
            let mut b = unlocked();
            b.options_program(register, area(8, 9)).set(reg::NSCR, PG);
            b.program(page(8), QUAD_WORD).pass_us(120);
            assert_eq!(b.sr(), 0, "not loaded");
            b.options_launch();
            for (index, flag) in [(7, 0), (8, WRPERR), (9, WRPERR), (10, 0)] {
                let last = page(index + 1) - QUAD;
                b.set(reg::NSCR, PG | ERRIE).program(last, QUAD_WORD).pass_us(120);
                let error = if flag == 0 { 0 } else { OPERR };
                assert_eq!(b.sr(), flag | error, "page {index}");
                assert_eq!(b.quad(last), if flag == 0 { QUAD_WORD } else { ERASED });
                b.set(reg::NSSR, flag | error).set(reg::NSCR, PER | bker | index << 3 | STRT);
                b.pass_us(1_510);
                assert_eq!((b.sr(), b.get(reg::NSCR) & STRT), (flag, 0));
                b.set(reg::NSSR, flag);
            }
            assert_eq!(b.word(page(8)), QUAD_WORD[0], "the page is not erased");
            // The same page of the other bank.
            let other = FLASH + BANK_2 - start + 8 * PAGE;
            b.set(reg::NSCR, PG).program(other, QUAD_WORD).pass_us(120);
            assert_eq!(b.sr(), 0);
        }
    }
}

/// RM section 7.6.1: "a software mass erase cannot be performed if one area is
/// write-protected". Table 63: PSTRT equal to PEND protects one page.
#[test]
fn a_mass_erase_with_a_protected_page_sets_wrperr() {
    for (bank, cr, other) in [(0, MER1, MER2), (1, MER2, MER1)] {
        let mut b = unlocked();
        b.choose(WRP[bank][1], area(31, 31));
        for (cr, flag) in [(cr, WRPERR), (MER1 | MER2, WRPERR), (other, BSY)] {
            b.set(reg::NSSR, WRPERR).set(reg::NSCR, cr | STRT);
            assert_eq!(b.sr(), flag, "{cr:#x}");
        }
    }
}

/// RM section 7.4.2: the WRP options "cannot be modified when their UNLOCK bit
/// is cleared", nor UNLOCK set. OPTWERR is set, and "the old option-byte values
/// are kept". The other areas can be modified, and so can one whose lock is not
/// loaded.
#[test]
fn a_locked_area_cannot_be_modified() {
    let locked = area(8, 9) & !UNLOCK;
    let mut b = unlocked();
    b.options_program(WRP[0][0], area(1, 2) & !UNLOCK).choose(WRP[0][0], locked);
    assert_eq!(b.get(WRP[0][0]), locked);
    for value in [area(8, 9), area(8, 10) & !UNLOCK, area(7, 9) & !UNLOCK] {
        b.set(WRP[0][0], value).set(reg::NSCR, OPTSTRT | ERRIE);
        assert_eq!((b.sr(), b.get(reg::NSCR)), (OPTWERR | OPERR, ERRIE), "{value:#x}");
        b.set(reg::NSSR, OPTWERR | OPERR);
    }
    b.options_launch();
    assert_eq!(b.get(WRP[0][0]), locked);
    b.choose(WRP[0][1], area(1, 1));
    assert_eq!((b.get(WRP[0][0]), b.get(WRP[0][1])), (locked, area(1, 1)));
}

/// RM section 7.6.2: firmware that boots from the flash goes on as before at
/// level 1. "When the protection level is increased", there is "no mass erase".
/// Before a level 1 is loaded, it can be taken back.
#[test]
fn the_readout_protection_can_be_raised() {
    let mut b = unlocked();
    b.options_program(OPTR, rdp(0xBB)).options_program(OPTR, SHIPPED);
    b.choose(OPTR, rdp(0xBB)).choose(OPTR, rdp(0x55));
    assert_eq!(b.get(OPTR), rdp(0x55));
    assert!(b.mcu.chip.shared::<Shared>().loaded.read_protected);
    assert_ne!(b.word(IN_FLASH), u32::MAX);
    b.set(reg::NSCR, PG).program(TARGET, QUAD_WORD).pass_us(120);
    assert_eq!((b.sr(), b.quad(TARGET)), (0, QUAD_WORD));
    b.set(OPTR, SHIPPED);
    let text = b.refusal(reg::NSCR, OPTSTRT);
    assert!(text.contains("taking the readout protection back to level 0"), "{text}");
}

/// RM section 7.3.9: OPTWERR is set when attempting "to modify the option
/// bytes, except the SWAP_BANK option bit, when RDP is set to level 2".
#[test]
fn at_level_2_no_option_can_be_modified() {
    let changes =
        [(OPTR, SHIPPED), (OPTR, rdp(0xBB)), (WRP[0][0], area(1, 1)), (WRP[1][1], area(31, 16))];
    for (register, value) in changes {
        let mut b = Bench::of(Config::new(device()).option("RDP", 0xCC));
        b.unlock();
        b.options_unlock().set(register, value).set(reg::NSCR, OPTSTRT);
        assert_eq!(b.sr(), OPTWERR, "{register:#x}");
    }
    let mut b = Bench::of(Config::new(device()).option("RDP", 0xCC));
    b.unlock();
    b.options_unlock().set(OPTR, rdp(0xCC) | 1 << 20);
    assert!(b.refusal(reg::NSCR, OPTSTRT).contains("SWAP_BANK"));
}

/// RM section 7.9.13: IWDG_SW at 0 is "Hardware independent watchdog selected",
/// which runs from the reset that loads it, and so resets the chip after 512
/// ms.
#[test]
fn the_hardware_watchdog_starts_once_iwdg_sw_is_loaded() {
    let mut b = unlocked();
    let last = |b: &Bench| b.mcu.chip.last_reset().map(|(cause, _)| cause);
    b.options_program(OPTR, SHIPPED & !IWDG_SW).pass_us(600_000);
    assert_eq!(last(&b), None);
    b.options_launch().pass_us(400_000);
    assert_eq!(last(&b), Some(Reset::OptionBytes));
    b.pass_us(200_000);
    assert_eq!(last(&b), Some(Reset::Watchdog));
}

/// A test can choose the options with which the chip starts.
#[test]
fn a_chip_can_be_built_with_a_write_protected_area() {
    let config = Config::new(device()).option("WRP2A_PSTRT", 3).option("WRP2A_PEND", 3);
    let mut b = Bench::of(config);
    b.unlock();
    assert_eq!(b.get(WRP[1][0]), area(3, 3));
    b.set(reg::NSCR, PG).program(BANK_2 + 3 * PAGE, QUAD_WORD).pass_us(120);
    assert_eq!(b.sr(), WRPERR);
    let too_large = Config::new(device()).option_set("WRP2A_PSTRT", 32).unwrap_err().to_string();
    assert!(too_large.contains("WRP2A_PSTRT"), "{too_large} of the {PART}");
}

/// The banks of a smaller flash have fewer pages than the 5 bits of an area can
/// name (RM section 7.9.19). Its areas as shipped are empty, and an area can
/// end at the last page. Nothing says what one beyond that does.
#[test]
fn an_area_beyond_the_bank_of_a_smaller_flash_is_a_fault() {
    for part in SMALL {
        let (mut b, bank) = small(part);
        let last = bank / PAGE - 1;
        b.options_unlock();
        for (bank, cr) in [(0, MER1), (1, MER2)] {
            b.choose(WRP[bank][1], area(last, last));
            b.set(reg::NSCR, cr | STRT);
            assert_eq!(b.sr(), WRPERR);
            b.set(reg::NSSR, WRPERR).set(WRP[bank][0], area(last, last + 1));
            let text = b.refusal(reg::NSCR, OPTSTRT);
            assert!(text.contains("pages that the bank does not have"), "{text}");
            b.set(WRP[bank][0], NO_AREA);
        }
        let device: &'static Description =
            Box::leak(Box::new(crate::stm32u535::part(part).unwrap()));
        let config = |end| Config::new(device).option("WRP2B_PSTRT", 0).option("WRP2B_PEND", end);
        assert!(Standalone::new(config(last)).is_ok());
        let error = Standalone::new(config(last + 1)).err().unwrap().to_string();
        assert!(error.contains("pages that the bank does not have"), "{error}");
    }
}

/// Options whose effect has no model are refused as firmware programs them, by
/// name.
#[test]
fn an_option_without_a_model_is_a_fault_when_it_is_programmed() {
    for (register, bits, what) in [
        (OPTR, 1 << 8, "BOR_LEV"),
        (OPTR, 1 << 10, "BOR_LEV"),
        (OPTR, 1 << 12, "NRST_STOP"),
        (OPTR, 1 << 13, "NRST_STDBY"),
        (OPTR, 1 << 14, "NRST_SHDW"),
        (OPTR, 1 << 15, "SRAM_RST"),
        (OPTR, 1 << 17, "IWDG_STOP"),
        (OPTR, 1 << 18, "IWDG_STDBY"),
        (OPTR, 1 << 19, "WWDG_SW"),
        (OPTR, 1 << 20, "SWAP_BANK"),
        (OPTR, 1 << 21, "DUALBANK"),
        (OPTR, 1 << 22, "BKPRAM_ECC"),
        (OPTR, 1 << 23, "SRAM3_ECC"),
        (OPTR, 1 << 24, "SRAM2_ECC"),
        (OPTR, 1 << 25, "SRAM2_RST"),
        (OPTR, 1 << 26, "NSWBOOT0"),
        (OPTR, 1 << 27, "NBOOT0"),
        (OPTR, 1 << 28, "PA15_PUPEN"),
        (OPTR, 1 << 29, "IO_VDD_HSLV"),
        (OPTR, 1 << 30, "IO_VDDIO2_HSLV"),
        (OPTR, 1 << 31, "TZEN"),
        (NSBOOTADD0R, 1 << 7, "NSBOOTADD0"),
        (NSBOOTADD1R, 1 << 31, "NSBOOTADD1"),
    ] {
        let mut b = unlocked();
        let old = b.get(register);
        b.set(register, old ^ bits);
        let text = b.refusal(reg::NSCR, OPTSTRT);
        assert!(text.contains(what), "{what}: {text}");
    }
}

/// What the manual leaves open is a fault.
#[test]
fn a_key_or_a_start_that_the_manual_does_not_describe_is_a_fault() {
    for (cr, value, what) in [
        (0, OPTION_KEYS[1], "a wrong key in FLASH_OPTKEYR"),
        (LOCK, OPTION_KEYS[0], "while FLASH_NSCR's LOCK is set"),
    ] {
        let text = bench(cr).refusal(reg::OPTKEYR, value);
        assert!(text.contains(what), "{text}");
    }
    let mut b = unlocked();
    assert!(b.refusal(reg::OPTKEYR, OPTION_KEYS[0]).contains("OPTLOCK is clear"));
    let text = bench(0).mcu.write(BASE + reg::OPTKEYR, Size::Half, 0x2A3B).unwrap_err().to_string();
    assert!(text.contains("that is not a word"), "{text}");
    for (value, what) in [
        (OPTSTRT | LOCK, "in the write that locks it"),
        (OBL_LAUNCH | OPTLOCK, "in the write that locks it"),
        (OBL_LAUNCH | OPTSTRT, "in the write that starts an operation"),
        (OBL_LAUNCH | PER | STRT, "in the write that starts an operation"),
    ] {
        let text = unlocked().refusal(reg::NSCR, value);
        assert!(text.contains(what), "{text}");
    }
}
