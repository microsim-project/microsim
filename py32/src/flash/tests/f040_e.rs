//! Tests of the PY32F040-E's flash memory interface against its Reference
//! Manual V0.2 ("RM"), for what differs from the PY32F040's.

use super::*;
use crate::{py32f040_e, py32f071_e, py32f072_e};

fn config() -> Config {
    Config::new(py32f040_e::device()).params(Param::Typical)
}

/// RM sections 4.7.1 to 4.7.18 give the reset values, and section 4.3 the
/// production values of the option bytes. FLASH_PERTPE, FLASH_SMERTPE and
/// FLASH_PRGTPE are those of sections 4.7.15 to 4.7.17, and the table at the
/// start of section 4.7 has others. No hardware test has settled it.
#[test]
fn the_registers_start_with_their_reset_values() {
    let mut rig = with(config());
    assert_eq!((rig.get(reg::ACR), rig.get(reg::SR)), (0x0000_0700, 0));
    assert_eq!((rig.get(reg::CR), rig.get(reg::STCR)), (0xC000_0000, 0x6400));
    let options = [reg::OPTR, reg::SDKR, reg::WRPR].map(|offset| rig.get(offset));
    assert_eq!(options, [0xD8AA, 0, 0xFFFF]);
    let timing = TIMING.map(|offset| rig.get(offset));
    assert_eq!(timing, [0xB4, 0x1B0, 0xB4, 0x6C0, 0xB4, 0x11940, 0x11940, 0xA8C0, 0x12C0]);
}

/// RM section 4.7.7: FLASH_BORCR has BOR_LEV in bits 15 to 13 and BOR_EN in bit
/// 5, and no SDK area. Firmware can program it.
#[test]
fn flash_borcr_has_the_options_of_the_brown_out_reset_alone() {
    let mut rig = with(config());
    rig.unlock();
    rig.options_unlock();
    for bit in [0, 4, 8, 12] {
        let text = rig.refused(reg::SDKR, 1 << bit);
        assert!(text.contains("FLASH_BORCR"), "{text}");
    }
    let mut rig = with(config());
    rig.unlock();
    rig.copy_factorys_of_8_mhz();
    rig.launch_options(reg::SDKR, 0b011 << 13 | 1 << 5);
    assert_eq!(rig.get(reg::SDKR), 0b011 << 13 | 1 << 5);
}

/// RM section 4.5 has write and read protection, and no SDK area. FLASH_BORCR
/// at 0 would be one of the first 4 KB in the PY32F040's FLASH_SDKR.
#[test]
fn the_first_4_kb_are_no_sdk_area() {
    let mut rig = with(config());
    assert!(rig.read_from(INSIDE, FLASH).is_ok());
}

/// PY32F071-E Datasheet V1.4 table 5-19, note 2: "During Flash erase/write
/// operations, code cannot be executed from SRAM, otherwise the CPU will stop
/// functioning." The PY32F040-E's and the PY32F072-E's, both V1.2, do not say
/// so.
#[test]
fn code_in_the_sram_cannot_run_during_an_operation_on_the_py32f071_e() {
    let erase = |device: &'static Description| {
        let mut rig = with(Config::new(device).params(Param::Typical));
        rig.unlock();
        rig.copy_factorys_of_8_mhz();
        rig.stay_in_ram();
        rig.set(reg::CR, PER);
        rig.write_from(IN_RAM, OUTSIDE)
    };
    let fault = erase(py32f071_e::device()).unwrap_err();
    assert!(fault.contains("code in the SRAM while the flash"), "{fault}");
    erase(py32f040_e::device()).unwrap();
    erase(py32f072_e::device()).unwrap();
}
