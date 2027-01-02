//! The STM32F303, whose BOOT1 is the inverse of the option nBOOT1: RM0316 rev
//! 10 section 3.5 and DocID026415 rev 5.

use super::*;
use crate::stm32f303::device;

/// SYSCFG_CFGR1, whose other bits reset to 0x7C00_0000.
const CFGR1: u32 = 0x4001_0000;

/// MEM_MODE, with SYSCFG clocked by SYSCFGEN in RCC_APB2ENR.
fn mem_mode(mcu: &mut Standalone) -> u32 {
    mcu.write(0x4002_1018, Size::Word, 1).unwrap();
    let cfgr1 = mcu.read(CFGR1, Size::Word).unwrap();
    assert_eq!(cfgr1 & !0b111, 0x7C00_0000);
    cfgr1 & 0b111
}

/// The chip with `nboot1`, with and without its start-up.
fn configs(nboot1: u32) -> [Config; 2] {
    let config = || Config::new(device()).option("nBOOT1", nboot1);
    [config().skip_start_up(), config()]
}

/// Table 6: with BOOT0 at 0, the main flash is the boot area whatever nBOOT1
/// is.
#[test]
fn boot0_low_boots_from_the_main_flash() {
    for config in [configs(0), configs(1)].into_iter().flatten() {
        let mut b = Bench::new(config, &["BOOT0"]);
        b.drive(&[Drive::Low]);
        b.run().unwrap();
        assert_eq!(b.booted(), BootMemory::Flash);
        assert_eq!(mem_mode(&mut b.mcu), 0b000);
        assert_eq!(b.findings(), []);
    }
}

/// Table 6: with BOOT0 at 1 and nBOOT1 at 0, the SRAM is the boot area. "The
/// CPU fetches the top-of-stack value from address 0x0000 0000, then starts
/// code execution from the boot memory". Section 12.1.1: MEM_MODE is 011 then.
#[test]
fn boot0_high_with_nboot1_at_0_boots_from_the_sram() {
    for config in configs(0) {
        let mut b = Bench::new(config, &["BOOT0"]);
        b.drive(&[Drive::High]);
        b.run().unwrap();
        assert_eq!(b.booted(), BootMemory::Sram);
        assert_eq!(mem_mode(&mut b.mcu), 0b011);
        assert_eq!(b.findings(), []);
    }
}

/// Table 6: with both at 1, the system memory is the boot area. It has ST's
/// boot loader, which the model does not. nBOOT1 is 1 as shipped.
#[test]
fn boot0_high_with_nboot1_at_1_is_refused() {
    for config in configs(1).into_iter().chain([Config::new(device())]) {
        let mut b = Bench::new(config, &["BOOT0"]);
        b.drive(&[Drive::High]);
        assert_eq!(refusal(b.run()), SYSTEM_MEMORY);
    }
}

/// DocID026415 rev 5 gives BOOT0 no pull, so one that the board leaves open
/// floats.
#[test]
fn an_open_boot0_is_a_finding_at_each_reset() {
    let mut b = Bench::new(Config::new(device()), &[]);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    let finding = (FindingKind::FloatingInput, "the BOOT0 pin");
    b.run().unwrap();
    assert_eq!(b.booted(), BootMemory::Flash);
    assert_eq!(b.findings(), [finding]);
    b.mcu.reset(Reset::External).unwrap();
    b.run().unwrap();
    assert_eq!(b.findings(), [finding; 2]);
}

/// Section 3.5: "the values on both BOOT0 pin and nBOOT1 bit are latched" after
/// a reset, so a later change counts from the next reset on.
#[test]
fn each_reset_samples_boot0_anew() {
    for cause in [Reset::External, Reset::Software] {
        let [config, _] = configs(0);
        let mut b = Bench::new(config, &["BOOT0"]);
        b.drive(&[Drive::Low]);
        b.run().unwrap();
        for (boot0, old, new) in [
            (Drive::High, BootMemory::Flash, BootMemory::Sram),
            (Drive::Low, BootMemory::Sram, BootMemory::Flash),
        ] {
            b.drive(&[boot0]);
            b.run().unwrap();
            assert_eq!(b.booted(), old, "{cause:?}");
            b.mcu.reset(cause).unwrap();
            b.run().unwrap();
            assert_eq!(b.booted(), new, "{cause:?}");
        }
    }
}

/// Section 12.1.1: MEM_MODE "controls the memory internal mapping at address
/// 0x0000 0000", 0x0 the main flash and 011 the SRAM.
#[test]
fn mem_mode_shows_the_sram_or_the_flash_at_address_0() {
    let [config, _] = configs(1);
    let mut b = Bench::new(config, &["BOOT0"]);
    b.drive(&[Drive::Low]);
    b.run().unwrap();
    for (mode, sp) in [(0b011, SRAM_SP), (0b000, FLASH_SP), (0b011, SRAM_SP), (0b010, FLASH_SP)] {
        mem_mode(&mut b.mcu);
        b.mcu.write(CFGR1, Size::Word, 0x7C00_0000 | mode).unwrap();
        assert_eq!(mem_mode(&mut b.mcu), mode);
        assert_eq!(b.mcu.read(0, Size::Word), Ok(sp));
    }
}

/// Section 12.1.1: "After reset these bits take on the memory mapping selected
/// by BOOT0 pin and BOOT1 option bit." Section 9.4.4: SYSCFGRST, bit 0 of
/// RCC_APB2RSTR, resets SYSCFG alone.
#[test]
fn a_reset_of_syscfg_shows_the_memory_that_the_chip_booted_from() {
    let [config, _] = configs(0);
    let mut b = Bench::new(config, &["BOOT0"]);
    b.drive(&[Drive::High]);
    b.run().unwrap();
    mem_mode(&mut b.mcu);
    b.mcu.write(CFGR1, Size::Word, 0x7C00_0000).unwrap();
    assert_eq!(b.mcu.read(0, Size::Word), Ok(FLASH_SP));
    for value in [1, 0] {
        b.mcu.write(0x4002_100C, Size::Word, value).unwrap();
    }
    assert_eq!(mem_mode(&mut b.mcu), 0b011);
    assert_eq!(b.mcu.read(0, Size::Word), Ok(SRAM_SP));
}

/// DocID026415 rev 5 table 66: BOOT0 is low up to 0.3 VDD - 0.3 V and high from
/// 0.2 VDD + 0.95 V, 0.69 V and 1.61 V at 3.3 V.
#[test]
fn boot0_has_thresholds_of_its_own() {
    let level = |volts: f64| {
        let [config, _] = configs(0);
        let mut mcu = Standalone::wired(config, |sim, rails, chip| {
            let boot0 = sim.net_add("BOOT0");
            sim.source_add(boot0, rails.gnd, volts);
            chip.pad("BOOT0", boot0)
        });
        let mcu = mcu.as_mut().unwrap();
        mcu.volts_set(3.3);
        mcu.sim.allow(FindingKind::UnknownInput);
        mcu.load(&[spin(FLASH, FLASH_SP), spin(SRAM, SRAM_SP)]).unwrap();
        mcu.advance_to(Time::from_ms(10)).unwrap();
        let unclear = !mcu.sim.findings().is_empty();
        (mcu.cpu.sp() == SRAM_SP, unclear)
    };
    assert_eq!(level(0.68), (false, false));
    assert_eq!(level(0.70), (false, true));
    assert_eq!(level(1.60), (false, true));
    assert_eq!(level(1.62), (true, false));
}
