//! Tests of the PY32F031's flash memory interface, for what differs from the
//! PY32F030's.
//!
//! RM is the PY32F031 Reference Manual V0.6, DS the PY32F031 Datasheet V1.1.
//! The parameters are typical: programming takes 1.5 ms and erasing 3.5 ms (DS
//! table 5-20).

use super::*;
use crate::py32f031;

const OPTIONS: u32 = 0x1FFF_0E80;
const USER_DATA: u32 = 0x1FFF_0D00;

fn config() -> Config {
    Config::new(py32f031::device()).params(Param::Typical)
}

/// A chip whose FLASH_CR is unlocked, with the timing for the 8 MHz HSI. The
/// factory's words are where the PY32F030's are.
fn unlocked() -> Rig {
    let mut rig = with(config());
    rig.unlock();
    rig.timing_set(1);
    rig
}

impl Rig {
    /// Have the core program `value` for an option register as RM section 4.4.2
    /// has it, and wait `us`.
    fn f031_options_program(&mut self, register: u32, value: u32, us: u64) {
        self.options_unlock();
        self.set(register, value);
        self.set(reg::CR, OPTSTRT);
        self.poke(OPTIONS, 0xFF).unwrap();
        self.wait_us(us).unwrap();
    }

    /// The same, and load the option bytes.
    fn f031_options_launch(&mut self, register: u32, value: u32) {
        // An erase and a program operation.
        self.f031_options_program(register, value, 5_000);
        assert_eq!(self.get(reg::SR), 0);
        self.forget();
        self.set(reg::CR, OBL_LAUNCH);
        self.wait_us(10).unwrap();
    }

    /// Leave nothing for [`WRITER`] to write as it starts anew.
    fn forget(&mut self) {
        for address in (0x2000_0100..self.next).step_by(4) {
            self.mcu.write(address, Size::Word, 0).unwrap();
        }
        self.next = 0x2000_0100;
    }

    /// Have the core write `first` and 31 words more to the user data page, and
    /// return FLASH_SR right after.
    fn user_program(&mut self, first: u32) -> u32 {
        self.set(reg::CR, UPG);
        for word in 0..32 {
            if word == 31 {
                self.set(reg::CR, UPG | UPGSTRT);
            }
            self.poke(USER_DATA + 4 * word, first + word).unwrap();
        }
        let status = self.get(reg::SR);
        self.wait_us(1_500).unwrap();
        self.set(reg::CR, 0);
        status
    }

    fn user_erase(&mut self) -> u32 {
        self.set(reg::CR, UPER);
        self.poke(USER_DATA, 0).unwrap();
        let status = self.get(reg::SR);
        self.wait_us(3_500).unwrap();
        self.set(reg::CR, 0);
        status
    }

    /// Reset the chip, and make it ready.
    fn f031_restart(&mut self, cause: Reset) {
        self.forget();
        self.mcu.reset(cause).unwrap();
        self.unlock();
        self.timing_set(1);
    }
}

/// RM sections 4.8.1 to 4.8.16 give the reset values, and section 4.4.1 the
/// production values of the option bytes.
#[test]
fn the_registers_start_with_their_reset_values() {
    let mut rig = with(config());
    assert_eq!((rig.get(reg::ACR), rig.get(reg::SR)), (0x0000_0700, 0));
    assert_eq!((rig.get(reg::CR), rig.get(reg::STCR)), (0xC000_0000, 0x5000));
    let options = [reg::OPTR, reg::SDKR, reg::WRPR].map(|offset| rig.get(offset));
    assert_eq!(options, [0xB8AA, 0x001F, 0xFFFF]);
    let timing = TIMING.map(|offset| rig.get(offset));
    assert_eq!(timing[..7], [0xB4, 0x1B0, 0xB4, 0x6C0, 0xB4, 0x14820, 0x14820]);
}

/// RM section 4.8.1: LATENCY 00 is for up to 24 MHz, 01 for up to 48 MHz and 10
/// for up to 72 MHz. "If 3 is configured for latency, it will be configured as
/// 2."
#[test]
fn seventy_two_mhz_need_two_wait_states() {
    let mut rig = with(config());
    let trim = rig.word(0x1FFF_0F10);
    let icscr = rig.word(RCC_ICSCR) & !0xFFFF | trim;
    rig.mcu.write(RCC_ICSCR, Size::Word, icscr).unwrap();
    rig.mcu.write(0x4002_100C, Size::Word, 0b01 << 2).unwrap(); // RCC_PLLCFGR
    rig.or(RCC_CR, 1 << 24);
    rig.wait_us(100).unwrap();
    rig.set(reg::ACR, 0x701);
    assert!(rig.mcu.write(RCC_CFGR, Size::Word, 2).is_err(), "with one wait state");
    rig.set(reg::ACR, 0x703);
    assert_eq!(rig.get(reg::ACR), 0x702);
    rig.mcu.write(RCC_CFGR, Size::Word, 2).unwrap();
    assert_eq!(rig.mcu.chip.clock().hz(), 72_000_000);
}

/// RM section 4.4.1: the words are at 0x1FFF_0E80 to 0x1FFF_0E8C, the user
/// options, the brown-out reset's, the SDK area and the write protection, each
/// with its complement.
#[test]
fn firmware_can_read_the_option_bytes() {
    let mut rig = with(config());
    let words = [0x0, 0x4, 0x8, 0xC].map(|offset| rig.word(OPTIONS + offset));
    assert_eq!(words, [0x4755_B8AA, 0xFFFF_0000, 0xFFE0_001F, 0x0000_FFFF]);
    assert!(rig.mcu.read(OPTIONS + 0x10, Size::Word).is_err());
}

/// RM section 4.4.2: the core writes to 0x1FFF_0E80 to start, and the hardware
/// erases and programs the page. DS table 5-20: 3.5 ms and 1.5 ms.
#[test]
fn a_write_to_the_option_bytes_programs_them() {
    let mut rig = unlocked();
    rig.f031_options_program(reg::OPTR, 0x0005_B8AA, 4_970);
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(30).unwrap();
    assert_eq!((rig.get(reg::SR), rig.get(reg::CR)), (0, 0));
    assert_eq!([0, 4].map(|at| rig.word(OPTIONS + at)), [0x4755_B8AA, 0xFFFA_0005]);
    let mut rig = unlocked();
    assert!(rig.poke(OPTIONS, 0xFF).unwrap_err().contains("OPTSTRT clear"));
    let mut rig = unlocked();
    rig.options_unlock();
    rig.set(reg::CR, OPTSTRT);
    assert!(rig.mcu.write(BASE + reg::OPTION_START, Size::Word, 0).is_err());
}

/// RM section 4.8.6: FLASH_OPTR has BOR_LEV in bits 19 to 17 and BOR_EN in bit
/// 16, nBOOT1 in bit 15, NRST_MODE in bit 14, WWDG_SW in bit 13, IWDG_SW in bit
/// 12, IWDG_STOP in bit 11 and RDP in bits 7 to 0.
#[test]
fn the_user_options_are_in_their_places() {
    let options = [("NRST_MODE", 1), ("RDP", 0xBB), ("BOR_EN", 1), ("BOR_LEV", 2)];
    let config = options.iter().fold(config(), |config, &(name, value)| config.option(name, value));
    let mut rig = with(config);
    assert_eq!(rig.get(reg::OPTR), 0x0005_F8BB);
    rig.unlock();
    rig.options_unlock();
    for bit in [8, 9, 10, 20, 31] {
        assert!(rig.refused(reg::OPTR, 0x0005_F8BB ^ 1 << bit).contains("a reserved bit"));
    }
    let mut rig = unlocked();
    rig.f031_options_program(reg::OPTR, 0x98AA, 5_000);
    rig.set(reg::CR, OBL_LAUNCH);
    let fault = rig.wait_us(10).unwrap_err();
    assert!(fault.contains("a WWDG_SW that firmware changed"), "{fault}");
}

/// RM section 7.1.2: BOR_EN enables the brown-out reset, and BOR_LEV selects
/// its level. DS table 5-6: VBOR3 is 2.2 V rising and 2.1 V falling.
#[test]
fn the_brown_out_reset_holds_the_chip() {
    let mut rig = with(config().option("BOR_EN", 1).option("BOR_LEV", 2));
    rig.mcu.volts_set(3.3);
    rig.wait_us(100).unwrap();
    assert!(!rig.mcu.chip.held_in_reset());
    rig.mcu.volts_set(2.0);
    rig.wait_us(100).unwrap();
    assert!(rig.mcu.chip.held_in_reset());
}

/// RM section 4.6.1: an SDK area keeps other code out, and FLASH_SDKR takes no
/// other area while one is in force. Releasing it erases the flash.
#[test]
fn another_sdk_area_is_ignored_while_one_is_in_force() {
    let mut rig = unlocked();
    rig.f031_options_launch(reg::SDKR, SDK);
    assert_eq!(rig.get(reg::SDKR), SDK);
    rig.unlock();
    rig.timing_set(1);
    rig.options_unlock();
    rig.set(reg::SDKR, 4 << 8 | 2);
    assert_eq!(rig.get(reg::SDKR), SDK);
    rig.set(reg::SDKR, 0x001F);
    assert_eq!(rig.get(reg::SDKR), 0x001F);
    rig.set(reg::CR, LOCK);
    assert!(rig.read_from(OUTSIDE, INSIDE).unwrap_err().contains(FORBIDDEN));
}

/// RM section 4.2.3 and DS table 5-20: the main flash is programmed in pages of
/// 128 bytes, in 1.5 ms.
#[test]
fn a_page_is_programmed_with_32_words() {
    let mut rig = unlocked();
    rig.set(reg::CR, PG);
    rig.page_write(TARGET);
    rig.wait_us(1_480).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(20).unwrap();
    assert_eq!((rig.get(reg::SR), rig.word(TARGET + 0x7C)), (0, 0x1234_001F));
}

/// RM sections 4.2.1, 4.8.4 and 4.8.5: the user data is a page at 0x1FFF_0D00
/// that UPG and UPGSTRT program and UPER erases. DS table 5-20 has the times.
#[test]
fn the_user_data_is_a_page_that_firmware_programs_and_erases() {
    let mut rig = unlocked();
    assert_eq!(rig.word(USER_DATA), u32::MAX);
    assert_eq!(rig.user_program(0x1234_0000), BSY);
    assert_eq!((rig.word(USER_DATA), rig.word(USER_DATA + 0x7C)), (0x1234_0000, 0x1234_001F));
    rig.f031_restart(Reset::PowerOn);
    assert_eq!((rig.get(reg::SR), rig.word(USER_DATA)), (0, 0x1234_0000));
    assert_eq!(rig.user_erase(), BSY);
    assert_eq!(rig.word(USER_DATA), u32::MAX);
}

/// RM section 4.5.7 has PG and PGSTRT in its steps, and sections 4.8.4 and
/// 4.8.5 have UPG and UPGSTRT, as Puya's HAL. The model refuses the former.
#[test]
fn the_main_flashs_bits_do_not_program_the_user_data() {
    for mode in [0, PG, PER, SER, MER, UPG | PG] {
        let mut rig = unlocked();
        rig.set(reg::CR, mode);
        assert!(rig.poke(USER_DATA, 0).unwrap_err().contains("neither its program"), "{mode:#x}");
    }
    for mode in [UPG, UPER] {
        let mut rig = unlocked();
        rig.set(reg::CR, mode);
        assert!(rig.poke(TARGET, 0).is_err(), "{mode:#x}");
    }
}

/// RM sections 4.5.7 and 4.8.4: with 0xAA55 in the first halfword, USRLOCK is
/// set after a power-on reset, and an operation on the user data sets WRPERR.
#[test]
fn a_power_reset_locks_the_user_data() {
    let mut rig = unlocked();
    rig.user_program(0x5678_AA55);
    rig.f031_restart(Reset::Software);
    assert_eq!(rig.get(reg::SR), 0);
    rig.f031_restart(Reset::PowerOn);
    assert_eq!(rig.get(reg::SR), USRLOCK);
    assert_eq!(rig.user_erase(), USRLOCK | WRPERR);
    rig.set(reg::SR, WRPERR);
    assert_eq!(rig.user_program(0), USRLOCK | WRPERR);
    assert_eq!(rig.word(USER_DATA), 0x5678_AA55);
}

/// DS table 5-20, note 2: "During Flash erase/write operations, code cannot be
/// executed from SRAM, otherwise the CPU will stop functioning." It can before
/// and after one, and an operation can be started from the flash.
#[test]
fn code_in_the_sram_cannot_run_during_an_operation() {
    // The PY32F021's documents do not say so. Its flash is taken for the same.
    for device in [py32f031::device(), crate::py32f021::device()] {
        let mut rig = with(Config::new(device).params(Param::Typical));
        rig.unlock();
        rig.timing_set(1);
        rig.stay_in_ram();
        rig.set(reg::CR, PER);
        let fault = rig.write_from(IN_RAM, TARGET).unwrap_err();
        assert!(fault.contains("code in the SRAM while the flash"), "{fault}");
    }

    let mut rig = unlocked();
    rig.stay_in_ram();
    rig.set(reg::CR, PER);
    rig.write_from(OUTSIDE, TARGET).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(3_500).unwrap();
    assert_eq!(rig.get(reg::SR), 0);
    assert_eq!(rig.read_from(IN_RAM, TARGET), Ok(u32::MAX));
}
