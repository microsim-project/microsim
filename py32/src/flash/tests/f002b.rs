//! Tests of the PY32F002B's flash memory interface.
//!
//! RM is the PY32F002B Reference Manual V1.0, DS the PY32F002B Datasheet V1.8.
//! The parameters are typical: programming takes 1 ms and erasing 3.5 ms (DS
//! table 5-18).

use super::*;
use crate::py32f002b;

/// SYSCFG_CFGR1, and RCC_APBENR2 with SYSCFG's enable: RM sections 10.1.1 and
/// 8.6.15.
const SYSCFG_CFGR1: u32 = 0x4001_0000;
const RCC_APBENR2: u32 = 0x4002_1040;
const OPTIONS: u32 = 0x1FFF_0080;
const SIZE: u32 = 24 << 10;

fn config() -> Config {
    Config::new(py32f002b::device()).params(Param::Typical)
}

/// A chip whose FLASH_CR is unlocked, with the timing of the factory.
fn ready() -> Rig {
    ready_with(config())
}

fn ready_with(config: Config) -> Rig {
    let mut rig = with(config);
    rig.make_ready();
    rig
}

impl Rig {
    /// Unlock FLASH_CR, and copy the factory's timing: RM sections 4.5.3 to
    /// 4.5.7.
    fn make_ready(&mut self) {
        self.unlock();
        let words = [0, 1, 2, 3, 4].map(|word| self.word(0x1FFF_011C + 4 * word));
        self.set(reg::TS0, words[0] & 0x1FF);
        self.set(reg::TS3, words[0] >> 9 & 0x1FF);
        self.set(reg::TS1, words[0] >> 18 & 0x3FF);
        self.set(reg::TS2P, words[1] & 0x1FF);
        self.set(reg::TPS3, words[1] >> 16);
        self.set(reg::PERTPE, words[2]);
        self.set(reg::SMERTPE, words[3]);
        self.set(reg::PRGTPE, words[4] & 0xFFFF);
        self.set(reg::PRETPE, words[4] >> 16);
    }

    /// Reset the chip with nothing for [`WRITER`] to write, and make it ready.
    fn restart(&mut self, cause: Reset) {
        for address in (0x2000_0100..self.next).step_by(4) {
            self.mcu.write(address, Size::Word, 0).unwrap();
        }
        self.next = 0x2000_0100;
        self.mcu.reset(cause).unwrap();
        self.make_ready();
    }

    /// Have the option bytes programmed with `value` for `register`, which
    /// takes 4.5 ms, or 8 ms with an erase of the flash, and load them.
    fn load_options(&mut self, register: u32, value: u32) -> Result<(), String> {
        self.program_options_after(register, value, 8010);
        self.set(reg::CR, OBL_LAUNCH);
        self.wait_us(10)
    }

    /// Have the core erase what FLASH_CR's `mode` selects at `address`, and
    /// return FLASH_SR right after.
    fn erase(&mut self, mode: u32, address: u32) -> u32 {
        self.set(reg::CR, mode);
        self.poke(address, 0).unwrap();
        let status = self.get(reg::SR);
        self.wait_us(3500).unwrap();
        self.set(reg::CR, 0);
        self.set(reg::SR, WRPERR);
        status
    }

    /// SYSCFG_CFGR1's MEM_MODE.
    fn mem_mode(&mut self) -> u32 {
        self.or(RCC_APBENR2, 1);
        self.word(SYSCFG_CFGR1) & 0b11
    }
}

/// RM sections 4.8.6 to 4.8.10 and 4.8.19 give the reset values, and section
/// 4.4.1 the production values of the option bytes. That of the SDK area is
/// 0xF4FF_0B00 there, which is all of the flash by section 4.6.1. The model has
/// none, as the manuals of the PY32F030, PY32F003 and PY32F002A do.
#[test]
fn the_registers_start_with_their_reset_values() {
    let mut rig = with(config());
    let options = [reg::OPTR, reg::SDKR, reg::BTCR, reg::WRPR].map(|offset| rig.get(offset));
    assert_eq!(options, [0xBEAA, 0x000B, 0, 0x3F]);
    assert_eq!((rig.get(reg::STCR), rig.get(reg::PRETPE)), (0x6400, 0x12C0));
    let words = [0x4, 0x8, 0xC].map(|offset| rig.word(OPTIONS + offset));
    assert_eq!(words, [0xFFF4_000B, 0xFFFF_0000, 0xFFC0_003F]);
    assert!(rig.mcu.read(OPTIONS + 0x10, Size::Word).is_err());
}

/// RM section 4.8: FLASH_TS0 to FLASH_TPS3 are a bit wider than the PY32F030's.
#[test]
fn the_timing_registers_have_the_manuals_widths() {
    for (offset, bits) in [
        (reg::TS0, 9),
        (reg::TS1, 10),
        (reg::TS2P, 9),
        (reg::TPS3, 12),
        (reg::TS3, 9),
        (reg::PERTPE, 18),
        (reg::SMERTPE, 18),
        (reg::PRGTPE, 16),
        (reg::PRETPE, 14),
    ] {
        let mut rig = ready();
        rig.set(offset, (1 << bits) - 1);
        assert_eq!(rig.get(offset), (1 << bits) - 1);
        rig.refused(offset, 1 << bits);
    }
}

/// RM sections 4.2.3.2 to 4.2.3.5, and DS table 5-18 for the times.
#[test]
fn the_flash_is_programmed_and_erased() {
    let mut rig = ready();
    rig.program(TARGET);
    assert_eq!(rig.word(TARGET + 0x7C), 0x1234_001F);
    rig.set(reg::CR, PER);
    rig.poke(TARGET, 0).unwrap();
    rig.wait_us(3480).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(20).unwrap();
    assert_eq!((rig.get(reg::SR), rig.word(TARGET)), (0, u32::MAX));
    assert_eq!(rig.erase(SER, OUTSIDE), BSY);
    assert_eq!(rig.word(OUTSIDE), u32::MAX);
    rig.stay_in_ram();
    rig.set(reg::CR, MER);
    rig.write_from(IN_RAM, FLASH).unwrap();
    rig.wait_us(3500).unwrap();
    assert_eq!((rig.get(reg::SR), rig.word(INSIDE)), (0, u32::MAX));
}

/// RM section 4.6.2: a bit of WRP protects a sector, and with one set there is
/// no mass erase. RM section 4.8.9: there are six.
#[test]
fn write_protection_has_six_sectors() {
    let mut rig = ready();
    rig.unlock_options();
    rig.refused(reg::WRPR, 0x7F);
    rig.set(reg::CR, OPTLOCK);
    rig.load_options(reg::WRPR, 0x1F).unwrap();
    rig.make_ready();
    assert_eq!(rig.erase(PER, FLASH + 0x5000), WRPERR);
    assert_eq!(rig.erase(MER, FLASH), WRPERR);
    assert_eq!(rig.erase(PER, FLASH + 0x4000), BSY);
}

/// RM section 4.6.1 and table 4-7: the SDK area is in steps of 2 KB, and other
/// code does not reach it. Taking it back erases all of the flash.
#[test]
fn an_sdk_area_keeps_others_out_until_the_flash_is_erased() {
    let mut rig = ready();
    rig.load_options(reg::SDKR, SDK).unwrap();
    assert!(rig.read_from(OUTSIDE, INSIDE).unwrap_err().contains(FORBIDDEN));

    let mut rig = ready();
    rig.load_options(reg::SDKR, SDK).unwrap();
    rig.make_ready();
    rig.stay_in_ram();
    rig.program_options_after(reg::SDKR, 0x000B, 7990);
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(20).unwrap();
    assert_eq!((rig.get(reg::SR), rig.word(FLASH), rig.word(INSIDE)), (0, u32::MAX, u32::MAX));
}

/// RM table 3-3: with BOOT0 at 0 the chip boots from main flash, whatever
/// nBOOT1 is. RM section 10.1.1: MEM_MODE is 00 then.
#[test]
fn boot0_at_0_boots_from_main_flash() {
    for nboot1 in [0, 1] {
        let mut rig = with(config().option("NBOOT1", nboot1).option("BOOT_SIZE", 1));
        rig.wait_us(10).unwrap();
        assert_eq!((rig.word(0), rig.mem_mode()), (0x2000_1000, 0b00));
        assert!((FLASH..FLASH + SIZE).contains(&rig.mcu.cpu.pc));
    }
}

/// RM table 3-3: with nBOOT1 at 0 and BOOT0 at 1 the chip boots from the SRAM,
/// which address 0 shows. RM section 10.1.1: MEM_MODE is 11 then.
#[test]
fn nboot1_at_0_and_boot0_at_1_boot_from_the_sram() {
    let mut rig = ready();
    // The vectors, and `b .`.
    for (address, word) in [(0, 0x2000_0C00), (4, 0x2000_0009), (8, 0xE7FE_E7FE)] {
        rig.mcu.write(0x2000_0000 + address, Size::Word, word).unwrap();
    }
    rig.load_options(reg::BTCR, BOOT0).unwrap();
    assert_eq!((rig.mcu.cpu.pc, rig.word(0), rig.mem_mode()), (0x2000_0008, 0x2000_0C00, 0b11));
}

/// RM table 3-3 and section 4.8.8: with nBOOT1 and BOOT0 at 1 the chip boots
/// from the Load Flash, the last 1 to 4 KB of the flash by BOOT_SIZE. RM
/// section 10.1.1: MEM_MODE is 01 then.
#[test]
fn nboot1_and_boot0_at_1_boot_from_the_load_flash() {
    for (size, start) in [(1, 0x5C00), (2, 0x5800), (3, 0x5400), (4, 0x5000), (7, 0x5000)] {
        let start = FLASH + start;
        let boot = config().option("NBOOT1", 1).option("BOOT0", 1).option("BOOT_SIZE", size);
        let mut mcu = Standalone::new(boot).unwrap();
        let words = [0x2000_0C00, start + 9, 0xE7FE_E7FE];
        let data = words.iter().flat_map(|word: &u32| word.to_le_bytes()).collect();
        mcu.load(&[Segment { addr: start, data }]).unwrap();
        let mut rig = Rig { mcu, next: 0x2000_0100 };
        rig.wait_us(5000).unwrap();
        assert_eq!((rig.mcu.cpu.pc, rig.word(0)), (start + 8, 0x2000_0C00), "{size}");
        assert_eq!(rig.mem_mode(), 0b01);
        assert!(rig.mcu.read(FLASH + SIZE - start, Size::Word).is_err(), "{size}");
        // MEM_MODE has the main flash there, and the Load Flash again.
        rig.mcu.write(SYSCFG_CFGR1, Size::Word, 0).unwrap();
        assert_eq!(rig.word(0), u32::MAX);
        rig.mcu.write(SYSCFG_CFGR1, Size::Word, 0b01).unwrap();
        assert_eq!(rig.word(0), 0x2000_0C00);
    }
}

/// RM table 3-3 has "N/A" for the Load Flash with BOOT_SIZE at 0.
#[test]
fn booting_from_no_load_flash_is_a_fault() {
    let fault = ready().load_options(reg::BTCR, NBOOT1 | BOOT0).unwrap_err();
    assert!(fault.contains("BOOT_SIZE at 0"), "{fault}");
}

/// RM sections 4.2.3.3, 4.2.3.5 and 4.6.3: a page of the Load Flash and sector
/// 5 are not erased, and WRPERR is set. The manual does not say what a mass
/// erase does.
#[test]
fn the_load_flash_is_not_erased() {
    let mut rig = ready_with(config().option("BOOT_SIZE", 1));
    rig.program(FLASH + 0x5C00);
    assert_eq!(rig.word(FLASH + 0x5C00), 0x1234_0000);
    assert_eq!(rig.erase(PER, FLASH + 0x5C00), WRPERR);
    assert_eq!(rig.erase(SER, FLASH + 0x5000), WRPERR);
    assert_eq!(rig.word(FLASH + 0x5C00), 0x1234_0000);
    assert_eq!(rig.erase(PER, FLASH + 0x5B80), BSY);
    assert_eq!(rig.erase(SER, FLASH + 0x4000), BSY);
    rig.set(reg::CR, MER);
    let fault = rig.poke(FLASH, 0).unwrap_err();
    assert!(fault.contains("has a Load Flash"), "{fault}");
}

/// RM section 4.6.3: a change of BOOT_SIZE erases the main flash, with the Load
/// Flash. One of the boot mode does not.
#[test]
fn another_boot_size_erases_the_flash() {
    let mut rig = ready_with(config().option("BOOT_SIZE", 1));
    rig.program(FLASH + 0x5C00);
    rig.program_options_after(reg::BTCR, NBOOT1 | 1, 4510);
    assert_eq!((rig.get(reg::SR), rig.word(FLASH + 0x5C00)), (0, 0x1234_0000));
    rig.stay_in_ram();
    rig.set(reg::BTCR, 2);
    rig.set(reg::CR, OPTSTRT);
    rig.set(reg::OPTION_START, 0);
    rig.wait_us(7990).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(20).unwrap();
    let words = [FLASH, FLASH + 0x5C00].map(|address| rig.word(address));
    assert_eq!((rig.get(reg::SR), words), (0, [u32::MAX; 2]));
}

/// RM section 4.5.10: the user OTP memory is programmed and erased as a page of
/// the main flash, which a mass erase leaves alone.
#[test]
fn the_user_otp_memory_is_a_page_that_firmware_programs() {
    let mut rig = ready();
    assert_eq!(rig.word(OTP), u32::MAX);
    rig.program(OTP);
    assert_eq!((rig.word(OTP), rig.word(OTP + 0x7C)), (0x1234_0000, 0x1234_001F));
    assert_eq!(rig.mcu.read(OTP + 0x7E, Size::Half), Ok(0x1234));
    rig.stay_in_ram();
    rig.set(reg::CR, MER);
    rig.write_from(IN_RAM, FLASH).unwrap();
    rig.wait_us(3500).unwrap();
    assert_eq!((rig.word(INSIDE), rig.word(OTP)), (u32::MAX, 0x1234_0000));
    rig.load();
    rig.restart(Reset::PowerOn);
    assert_eq!(rig.word(OTP), 0x1234_0000);
    assert_eq!(rig.erase(PER, OTP), BSY);
    assert_eq!(rig.word(OTP), u32::MAX);
    rig.set(reg::CR, SER);
    assert!(rig.poke(OTP, 0).is_err());
}

/// RM section 4.5.10: with 0xAA55 in the first halfword, the next power reset
/// locks the user OTP memory, which can then only be read.
#[test]
fn a_power_reset_locks_the_user_otp_memory() {
    let mut rig = ready();
    rig.set(reg::CR, PG);
    for word in 0..32 {
        if word == 31 {
            rig.set(reg::CR, PG | PGSTRT);
        }
        rig.poke(OTP + 4 * word, 0x5678_AA55).unwrap();
    }
    rig.wait_us(1000).unwrap();
    for cause in [Reset::Software, Reset::PowerOn] {
        rig.restart(cause);
        rig.set(reg::CR, PER);
        assert_eq!(rig.word(OTP), 0x5678_AA55);
        if cause == Reset::PowerOn {
            assert!(rig.poke(OTP, 0).unwrap_err().contains("which is locked"));
        }
    }
}

/// RM section 4.8.6: with NRST_MODE at 1, PC0 is a GPIO if SWD_MODE is 0, and
/// SWDIO if it is 1. The ports are built with SWDIO on its pin.
#[test]
fn firmware_can_free_pc0_but_not_move_swdio() {
    let mut rig = ready();
    rig.load_options(reg::OPTR, 0xBEAA & !(1 << 13) | 1 << 14).unwrap();
    rig.or(0x4002_1034, 1 << 2); // RCC_IOPENR
    let pc0 = rig.mcu.pad("PC0").unwrap();
    rig.mcu.write(0x5000_0800, Size::Word, 0b1101).unwrap(); // GPIOC_MODER
    rig.wait_us(1).unwrap();
    assert_eq!(rig.mcu.nets().level(pc0), Level::Low);
    let fault = ready().load_options(reg::OPTR, 0xBEAA | 1 << 14).unwrap_err();
    assert!(fault.contains("another pin for SWDIO"), "{fault}");
    let mut rig = ready();
    rig.unlock_options();
    rig.refused(reg::OPTR, 0x3EAA);
}

/// RM section 4.8.8: FLASH_BTCR has nBOOT1, BOOT0 and BOOT_SIZE. The PY32F030
/// does not have the register.
#[test]
fn flash_btcr_is_the_py32f002bs_alone() {
    let mut rig = ready();
    rig.unlock_options();
    for bit in [3, 13, 16] {
        rig.refused(reg::BTCR, 1 << bit);
    }
    rig.set(reg::BTCR, 0xC007);
    assert_eq!(rig.get(reg::BTCR), 0xC007);
    let mut rig = unlocked();
    rig.unlock_options();
    rig.refused(reg::BTCR, 0);
    assert!(rig.mcu.read(BASE + reg::BTCR, Size::Word).is_err());
}

/// RM section 8.6.9: FLASHRST is the "FLASH interface module reset". The
/// Rust crate py32-hal pulses it from the flash as it starts.
#[test]
fn flashrst_resets_the_flash_interface() {
    const RCC_AHBRSTR: u32 = 0x4002_1028;
    let mut rig = ready();
    let acr = rig.get(reg::ACR);
    rig.set(reg::ACR, acr | 1);
    assert_eq!(rig.get(reg::CR) & LOCK, 0);
    rig.mcu.write(RCC_AHBRSTR, Size::Word, 1 << 8).unwrap();
    rig.mcu.write(RCC_AHBRSTR, Size::Word, 0).unwrap();
    assert_eq!(rig.get(reg::ACR) & 1, 0);
    assert_eq!(rig.get(reg::CR) & LOCK, LOCK);
    assert_eq!(rig.get(reg::TS1), F002B_TIMING[1]);
}
