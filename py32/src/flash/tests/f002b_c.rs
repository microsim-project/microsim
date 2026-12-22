//! Tests of the PY32F002B-C's flash memory interface, for what differs from the
//! PY32F002B's.
//!
//! RM is the PY32F002B-C Reference Manual V1.0, DS the PY32F002B-C Datasheet
//! V1.1.

use super::*;
use crate::py32f002b_c;

const RCC_ICSCR: u32 = 0x4002_1004;

/// The trim of the HSI at 24 MHz: RM section 4.5.1. The words for 48, 4 and 8
/// MHz follow.
const TRIMS: u32 = 0x1FFF_0100;

fn config() -> Config {
    Config::new(py32f002b_c::device()).params(Param::Typical)
}

impl Rig {
    /// Copy the factory's timing from the five words at `first`: RM sections
    /// 4.5.2 to 4.5.6.
    fn copy_timing(&mut self, first: u32) {
        let words = [0, 1, 2, 3, 4].map(|word| self.word(first + 4 * word));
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
}

/// RM section 4.4.1: the production values are 0x4F55_B0AA, 0xFFF8_0007,
/// 0xFFFF_0000 and 0xFFC0_003F, which RM sections 4.8.6 to 4.8.9 have as reset
/// values too.
#[test]
fn the_option_bytes_are_as_shipped() {
    let mut rig = with(config());
    let words = [0, 1, 2, 3].map(|word| rig.word(0x1FFF_0080 + 4 * word));
    assert_eq!(words, [0x4F55_B0AA, 0xFFF8_0007, 0xFFFF_0000, 0xFFC0_003F]);
    let options = [reg::OPTR, reg::SDKR, reg::BTCR, reg::WRPR].map(|offset| rig.get(offset));
    assert_eq!(options, [0xB0AA, 0x0007, 0, 0x3F]);
}

/// RM table 4-2: the factory has the timing for the HSI at 24 MHz from
/// 0x1FFF_011C, at 48 MHz from 0x1FFF_0130, at 4 MHz from 0x1FFF_0158 and at 8
/// MHz from 0x1FFF_016C. DS table 5-16: programming takes 1 ms.
#[test]
fn the_flash_is_programmed_with_the_timing_for_the_hsis_frequency() {
    let firsts = [0x1FFF_011C, 0x1FFF_0130, 0x1FFF_0158, 0x1FFF_016C];
    for (index, first) in (0..).zip(firsts) {
        let mut rig = with(config());
        rig.unlock();
        rig.set(reg::ACR, 1);
        let trim = rig.word(TRIMS + 4 * index);
        let icscr = rig.word(RCC_ICSCR) & 0xFFFF_0000 | trim;
        rig.mcu.write(RCC_ICSCR, Size::Word, icscr).unwrap();
        rig.copy_timing(firsts[(index as usize + 1) % 4]);
        rig.set(reg::CR, PER);
        assert!(rig.poke(TARGET, 0).unwrap_err().contains("FLASH_TS0"), "{first:#x}");
        let mut rig = with(config());
        rig.unlock();
        rig.set(reg::ACR, 1);
        rig.mcu.write(RCC_ICSCR, Size::Word, icscr).unwrap();
        rig.copy_timing(first);
        rig.program(TARGET);
        assert_eq!(rig.word(TARGET + 0x7C), 0x1234_001F, "{first:#x}");
    }
}

/// RM sections 4.2.3.2 to 4.2.3.4: a page of the Load Flash is not programmed,
/// the whole flash is not erased while there is one, and WRPERR is set.
#[test]
fn the_load_flash_is_neither_programmed_nor_erased() {
    let mut rig = with(config().option("BOOT_SIZE", 1));
    rig.unlock();
    rig.copy_timing(0x1FFF_011C);
    rig.set(reg::CR, PG);
    for word in 0..32 {
        if word == 31 {
            rig.set(reg::CR, PG | PGSTRT);
        }
        rig.poke(FLASH + 0x5C00 + 4 * word, 0x1234_5678).unwrap();
    }
    assert_eq!((rig.get(reg::SR), rig.get(reg::CR) & PGSTRT), (WRPERR, 0));
    for mode in [PER, SER, MER] {
        rig.set(reg::SR, WRPERR);
        rig.set(reg::CR, mode);
        rig.poke(FLASH + 0x5C00, 0).unwrap();
        assert_eq!(rig.get(reg::SR), WRPERR, "{mode:#x}");
    }
    assert_eq!(rig.word(FLASH + 0x5C00), u32::MAX);
}

/// RM section 4.8.6: FLASH_OPTR has IWDG_STOP in bit 15, which is reserved on
/// the PY32F002B. OBL_LAUNCH loads it.
#[test]
fn firmware_can_change_iwdg_stop() {
    let mut rig = with(config());
    rig.unlock();
    rig.copy_timing(0x1FFF_011C);
    rig.program_options_after(reg::OPTR, 0x30AA, 8010);
    rig.set(reg::CR, OBL_LAUNCH);
    rig.wait_us(10).unwrap();
    assert_eq!(rig.get(reg::OPTR), 0x30AA);
}
