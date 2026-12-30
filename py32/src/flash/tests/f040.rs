//! Tests of the PY32F040's flash memory interface, for what differs from the
//! PY32F030's.
//!
//! RM is the PY32F040 Reference Manual V0.2, DS the PY32F040 Datasheet V1.1.

use super::*;
use crate::py32f040;

const RCC_PLLCFGR: u32 = 0x4002_100C;

/// The factory's words with the trims of the HSI: RM table 4-4.
const TRIMS: u32 = 0x1FFF_3200;

fn config() -> Config {
    Config::new(py32f040::device()).params(Param::Typical)
}

/// A chip whose FLASH_CR is unlocked, with the timing for the 8 MHz HSI.
fn unlocked() -> Rig {
    let mut rig = with(config());
    rig.unlock();
    rig.copy_factorys(1);
    rig
}

impl Rig {
    pub(super) fn copy_factorys_of_8_mhz(&mut self) {
        self.copy_factorys(1);
    }

    /// Copy the factory's timing for the frequency that HSI_FS `index` selects:
    /// RM sections 4.4.3 to 4.4.7.
    fn copy_factorys(&mut self, index: u32) {
        let words = [0, 1, 2, 3, 4].map(|word| self.word(0x1FFF_3238 + 0x28 * index + 8 * word));
        self.set(reg::TS0, words[0] & 0xFF);
        self.set(reg::TS3, words[0] >> 8 & 0xFF);
        self.set(reg::TS1, words[0] >> 16);
        self.set(reg::TS2P, words[1] & 0xFF);
        self.set(reg::TPS3, words[1] >> 16);
        self.set(reg::PERTPE, words[2]);
        self.set(reg::SMERTPE, words[3]);
        self.set(reg::PRGTPE, words[4] & 0xFFFF);
        self.set(reg::PRETPE, words[4] >> 16);
    }

    fn set_icscr(&mut self, index: u32) {
        let trim = self.word(TRIMS + 8 * index);
        let icscr = self.word(RCC_ICSCR) & 0xFFFF_0000 | trim;
        self.mcu.write(RCC_ICSCR, Size::Word, icscr).unwrap();
    }

    /// Have the core write the 64 words of the page at `page`, with PG set.
    #[track_caller]
    fn write_64_words(&mut self, page: u32) {
        for word in 0..64 {
            if word == 63 {
                let cr = self.get(reg::CR);
                self.set(reg::CR, cr | PGSTRT);
            }
            self.poke(page + 4 * word, 0x1234_0000 + word).unwrap();
        }
    }
}

/// RM sections 4.7.1 to 4.7.18 give the reset values, and section 4.3.1 the
/// production values of the option bytes.
#[test]
fn the_registers_start_with_their_reset_values() {
    let mut rig = with(config());
    assert_eq!((rig.get(reg::ACR), rig.get(reg::SR)), (0x0000_0700, 0));
    assert_eq!((rig.get(reg::CR), rig.get(reg::STCR)), (0xC000_0000, 0x6400));
    let options = [reg::OPTR, reg::SDKR, reg::WRPR].map(|offset| rig.get(offset));
    assert_eq!(options, [0xD8AA, 0x001F, 0xFFFF]);
    let timing = TIMING.map(|offset| rig.get(offset));
    assert_eq!(timing, [0xB4, 0x1B0, 0xB4, 0x6C0, 0xB4, 0x14820, 0x14820, 0x5DC0, 0x12C0]);
}

/// RM section 4.7.1 gives FLASH_ACR the reset value 0x700, and Puya's SVD
/// 0x500. Firmware made from the SVD writes that.
#[test]
fn flash_acr_takes_its_reserved_bits_as_puyas_svd_has_them() {
    let mut rig = with(config());
    for (value, reads) in [(0x501, 0x701), (0x500, 0x700)] {
        rig.set(reg::ACR, value);
        assert_eq!(rig.get(reg::ACR), reads);
    }
    assert!(rig.refused(reg::ACR, 0x503).contains("a reserved LATENCY"));
    assert!(rig.refused(reg::ACR, 0x601).contains("a reserved bit of FLASH_ACR"));
}

/// RM section 4.7.1: LATENCY 01 is for up to 48 MHz and 10 for up to 72 MHz. 11
/// is reserved. RM section 8.5.4: PLLCFGR 0110 triples the HSI.
#[test]
fn seventy_two_mhz_need_two_wait_states() {
    let mut rig = with(config());
    rig.set_icscr(4);
    rig.mcu.write(RCC_PLLCFGR, Size::Word, 0b0110).unwrap();
    let cr = rig.word(RCC_CR);
    rig.mcu.write(RCC_CR, Size::Word, cr | 1 << 24).unwrap();
    rig.wait_us(100).unwrap();
    rig.set(reg::ACR, 0x701);
    assert!(rig.mcu.write(RCC_CFGR, Size::Word, 2).is_err(), "with one wait state");
    assert!(rig.refused(reg::ACR, 0x703).contains("a reserved LATENCY"));
    assert!(rig.refused(reg::ACR, 0x002).contains("a reserved bit of FLASH_ACR"));
    rig.mcu.write(BASE, Size::Byte, 2).unwrap();
    assert_eq!(rig.get(reg::ACR), 0x702);
    rig.mcu.write(RCC_CFGR, Size::Word, 2).unwrap();
    assert_eq!(rig.mcu.chip.clock().hz(), 72_000_000);
}

/// RM section 4.2.3.2: a page is 64 words, and the operation starts with the
/// last. DS table 5-19: tprog is 1.0 ms.
#[test]
fn a_page_is_programmed_with_64_words_in_tprog() {
    let mut rig = unlocked();
    rig.set(reg::CR, PG | EOPIE);
    rig.write_64_words(TARGET);
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(985).unwrap();
    assert_eq!(rig.get(reg::SR), BSY);
    rig.wait_us(10).unwrap();
    assert_eq!(rig.get(reg::SR), EOP);
    for word in 0..64 {
        assert_eq!(rig.word(TARGET + 4 * word), 0x1234_0000 + word);
    }
    assert_eq!((rig.word(TARGET - 4), rig.word(TARGET + 256)), (u32::MAX, u32::MAX));
}

/// RM sections 4.2.3.3 to 4.2.3.5: a page has 256 bytes and a sector 8 KB. DS
/// table 5-19: tERASE is 3.0 ms for all.
///
/// RM section 4.7.5 has a "4 kbyte sector erase operation". The other sections
/// and the registers for the write protection count in 8 KB.
#[test]
fn a_word_erases_its_page_its_sector_or_all_of_the_flash() {
    const TARGET: u32 = FLASH + 0x6000;
    let pages = [TARGET - 256, TARGET, TARGET + 256, TARGET + 0x1000, TARGET + 0x2000];
    let left = |mode: u32| {
        let mut rig = unlocked();
        for page in pages {
            rig.set(reg::CR, PG);
            rig.write_64_words(page);
            rig.wait_us(1000).unwrap();
        }
        rig.set(reg::CR, mode);
        rig.poke(TARGET + 0x44, 0x55).unwrap();
        rig.wait_us(2985).unwrap();
        assert_eq!(rig.get(reg::SR), BSY);
        // The program is gone too after a mass erase, so the core faults.
        let _ = rig.wait_us(10);
        assert_eq!(rig.get(reg::SR), 0);
        pages.map(|page| rig.word(page + 252) == 0x1234_003F)
    };
    assert_eq!(left(PER), [true, false, true, true, true]);
    assert_eq!(left(SER), [true, false, false, false, true]);
    assert_eq!(left(MER), [false; 5]);
}

/// RM section 4.2.3.6 and table 4-4: the timing goes with the HSI's frequency,
/// in five words for each.
#[test]
fn an_operation_needs_the_factorys_timing_for_the_hsis_frequency() {
    for index in 0..5 {
        for (timing, runs) in [(index, true), ((index + 1) % 5, false)] {
            let mut rig = with(config());
            rig.unlock();
            rig.set_icscr(index);
            rig.copy_factorys(timing);
            rig.set(reg::CR, PER);
            assert_eq!(rig.poke(TARGET, 0).is_ok(), runs, "HSI_FS {index}, words {timing}");
        }
    }
}

/// RM section 4.3.1: the words are at 0x1FFF_3100, 0x1FFF_3108 and 0x1FFF_3118,
/// each with its complement, and those between them are reserved.
#[test]
fn firmware_can_read_the_option_bytes() {
    let mut rig = with(config());
    let words = [0x00, 0x08, 0x18].map(|offset| rig.word(0x1FFF_3100 + offset));
    assert_eq!(words, [0x2755_D8AA, 0xFFE0_001F, 0x0000_FFFF]);
    for offset in [0x04, 0x0C, 0x10, 0x14, 0x20] {
        assert!(rig.mcu.read(0x1FFF_3100 + offset, Size::Word).is_err(), "{offset:#x}");
    }
}

/// RM section 4.7.8: a bit of FLASH_WRPR is for a sector of 8 KB.
#[test]
fn write_protection_is_by_sectors_of_8_kb() {
    let mut rig = unlocked();
    rig.launch_options(reg::WRPR, 0xFFFF & !(1 << 1));
    for (address, sr) in [(FLASH + 0x2000, WRPERR), (FLASH + 0x3F00, WRPERR), (FLASH + 0x4000, BSY)]
    {
        rig.unlock();
        rig.copy_factorys(1);
        rig.set(reg::SR, WRPERR);
        rig.set(reg::CR, PER);
        rig.poke(address, 0).unwrap();
        assert_eq!(rig.get(reg::SR), sr, "{address:#x}");
        rig.wait_us(3000).unwrap();
        rig.set(reg::CR, LOCK);
    }
}

/// RM section 4.5.1: SDK_STRT and SDK_END count in steps of 4 KB. The area is
/// the third step here, 0x2000 to 0x2FFF.
#[test]
fn only_code_in_the_sdk_area_reaches_it() {
    let mut rig = unlocked();
    rig.launch_options(reg::SDKR, 2 << 8 | 2);
    assert_eq!(rig.get(reg::SDKR), 2 << 8 | 2);
    // [`STUB`] is at 0x1000, outside of the area, and at 0x2000, inside.
    let (outside, inside) = (INSIDE, OUTSIDE);
    let word = u32::from(STUB[1]) << 16 | u32::from(STUB[0]);
    assert_eq!(rig.read_from(inside, inside), Ok(word));
    assert_eq!(rig.read_from(inside, outside), Ok(word));
    assert_eq!(rig.read_from(outside, FLASH + 0x3000), Ok(u32::MAX));
    assert!(rig.read_from(outside, FLASH + 0x2FFC).unwrap_err().contains(FORBIDDEN));
}

/// RM section 4.7.6: NRST_MODE, bit 13, 1 for a GPIO. nBOOT1 is bit 14, WWDG_SW
/// bit 12, IWDG_SW bit 11 and RDP bits 7 to 0. Bits 10 to 8 are reserved.
#[test]
fn the_user_options_are_in_their_places() {
    let mut rig = with(config().option("NRST_MODE", 1).option("RDP", 0xBB));
    assert_eq!(rig.get(reg::OPTR), 0xF8BB);
    rig.unlock();
    rig.options_unlock();
    assert!(rig.refused(reg::OPTR, 0xF8BB ^ 1 << 8).contains("a reserved bit"));
    let mut rig = unlocked();
    rig.options_program(reg::OPTR, 0xC8AA);
    rig.set(reg::CR, OBL_LAUNCH);
    let fault = rig.wait_us(10).unwrap_err();
    assert!(fault.contains("a WWDG_SW that firmware changed"), "{fault}");
}
