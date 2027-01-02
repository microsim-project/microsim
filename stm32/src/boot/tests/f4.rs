//! The STM32F411, whose BOOT1 is PB2: RM0383 rev 4 section 2.4 and DS10314
//! rev 8.

use microsim_core::param::Param;

use super::*;
use crate::stm32f411::device;
use crate::testing::boot0_low;

const PINS: [&str; 2] = ["BOOT0", "PB2"];

/// SYSCFG_MEMRMP, with SYSCFG clocked by SYSCFGEN in RCC_APB2ENR.
fn mem_mode(mcu: &mut Standalone) -> u32 {
    mcu.write(0x4002_3844, Size::Word, 1 << 14).unwrap();
    mcu.read(0x4001_3800, Size::Word).unwrap()
}

/// The chip, with and without its start-up.
fn configs() -> [Config; 2] {
    [Config::new(device()).skip_start_up(), Config::new(device())]
}

/// Table 2: with BOOT0 at 0, the main flash is the boot space whatever BOOT1
/// is. The chip does not read BOOT1 then, so PB2 may float.
#[test]
fn boot0_low_boots_from_the_main_flash() {
    for config in configs() {
        for boot1 in [Drive::Low, Drive::High, Drive::HighZ] {
            let mut b = Bench::new(config.clone(), &PINS);
            b.drive(&[Drive::Low, boot1]);
            b.run().unwrap();
            assert_eq!(b.booted(), BootMemory::Flash, "{boot1:?}");
            assert_eq!(mem_mode(&mut b.mcu), 0b00);
            assert_eq!(b.findings(), []);
        }
    }
}

/// Table 2: with BOOT0 and BOOT1 at 1, the SRAM is the boot space. "The CPU
/// fetches the top-of-stack value from address 0x0000 0000, then starts code
/// execution from the boot memory". Section 7.2.1: MEM_MODE "take the value
/// selected by the Boot pins", 11.
#[test]
fn boot0_and_boot1_high_boot_from_the_sram() {
    for config in configs() {
        let mut b = Bench::new(config, &PINS);
        b.drive(&[Drive::High, Drive::High]);
        b.run().unwrap();
        assert_eq!(b.booted(), BootMemory::Sram);
        assert_eq!(mem_mode(&mut b.mcu), 0b11);
        assert_eq!(b.findings(), []);
    }
}

/// Table 2: with BOOT0 at 1 and BOOT1 at 0, the system memory is the boot
/// space. It has ST's boot loader, which the model does not.
#[test]
fn boot0_high_with_boot1_low_is_refused() {
    for config in configs() {
        let mut b = Bench::new(config, &PINS);
        b.drive(&[Drive::High, Drive::Low]);
        assert_eq!(refusal(b.run()), SYSTEM_MEMORY);
    }
}

/// DS10314 rev 8 gives BOOT0 no pull, so one that the board leaves open floats.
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

/// Section 8.3.1: the GPIO pins are floating inputs after a reset, so PB2 has
/// no level but the board's.
#[test]
fn an_open_boot1_is_a_finding_while_boot0_is_high() {
    let mut b = Bench::new(Config::new(device()).skip_start_up(), &["BOOT0"]);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.drive(&[Drive::High]);
    assert_eq!(refusal(b.run()), SYSTEM_MEMORY);
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "the BOOT1 pin")]);
}

/// Section 2.4: "the values on the BOOT pins are latched" after a reset, and
/// "once BOOT1 has been sampled, the corresponding GPIO pin is free". So a
/// later change counts from the next reset on.
#[test]
fn each_reset_samples_the_boot_pins_anew() {
    for cause in [Reset::External, Reset::Software] {
        let mut b = Bench::new(Config::new(device()).skip_start_up(), &PINS);
        b.drive(&[Drive::Low, Drive::High]);
        b.run().unwrap();
        for (boot0, old, new) in [
            (Drive::High, BootMemory::Flash, BootMemory::Sram),
            (Drive::Low, BootMemory::Sram, BootMemory::Flash),
        ] {
            b.drive(&[boot0, Drive::High]);
            b.run().unwrap();
            assert_eq!(b.booted(), old, "{cause:?}");
            b.mcu.reset(cause).unwrap();
            b.run().unwrap();
            assert_eq!(b.booted(), new, "{cause:?}");
        }
    }
}

/// Section 2.4: only the level at the end of the reset counts. It is 3 ms at
/// most after power-on (DS10314 rev 8 table 19, tRSTTEMPO).
#[test]
fn the_level_as_the_chip_leaves_reset_counts() {
    let mut b = Bench::new(Config::new(device()).params(Param::Minimum), &PINS);
    b.drive(&[Drive::High, Drive::Low]);
    b.mcu.driver_schedule(b.drivers[0], Drive::Low, Time::from_us(400));
    b.run().unwrap();
    assert_eq!(b.booted(), BootMemory::Flash);
    assert_eq!(b.findings(), []);
}

/// Section 7.2.1: "After reset these bits take the value selected by the Boot
/// pins". Section 6.3.8: SYSCFGRST resets SYSCFG alone.
#[test]
fn a_reset_of_syscfg_shows_the_memory_that_the_chip_booted_from() {
    let mut b = Bench::new(Config::new(device()).skip_start_up(), &PINS);
    b.drive(&[Drive::High, Drive::High]);
    b.run().unwrap();
    assert_eq!(mem_mode(&mut b.mcu), 0b11);
    b.mcu.write(0x4001_3800, Size::Word, 0b00).unwrap();
    assert_eq!(b.mcu.read(0, Size::Word), Ok(FLASH_SP));
    for value in [1 << 14, 0] {
        b.mcu.write(0x4002_3824, Size::Word, value).unwrap();
    }
    assert_eq!(mem_mode(&mut b.mcu), 0b11);
    assert_eq!(b.mcu.read(0, Size::Word), Ok(SRAM_SP));
}

/// Section 3.6.3: under read protection, "no access (read, erase, program) to
/// flash memory [...] while booting from RAM", and at level 2 the chip does not
/// boot from it. What the chip does instead has no model.
#[test]
fn a_boot_from_the_sram_with_the_read_protection_on_is_refused() {
    let config = Config::new(device()).option("RDP", 0x55).skip_start_up();
    let mut b = Bench::new(config, &PINS);
    b.drive(&[Drive::High, Drive::High]);
    assert_eq!(
        refusal(b.run()),
        "booting from the SRAM, as BOOT0 and BOOT1 are high at reset, with the read protection on"
    );
}

/// DS10314 rev 8 table 53: BOOT0 is low up to 0.1 VDD + 0.1 V and high from
/// 0.17 VDD + 0.7 V, 0.43 V and 1.261 V at 3.3 V.
#[test]
fn boot0_has_thresholds_of_its_own() {
    let level = |volts: f64| {
        let mut mcu =
            Standalone::wired(Config::new(device()).skip_start_up(), |sim, rails, chip| {
                let boot0 = sim.net_add("BOOT0");
                sim.source_add(boot0, rails.gnd, volts);
                chip.pad("BOOT0", boot0).pad("PB2", rails.vcc)
            });
        let mcu = mcu.as_mut().unwrap();
        mcu.volts_set(3.3);
        mcu.sim.allow(FindingKind::UnknownInput);
        mcu.load(&[spin(FLASH, FLASH_SP), spin(SRAM, SRAM_SP)]).unwrap();
        mcu.advance_to(Time::from_ms(10)).unwrap();
        let unclear = !mcu.sim.findings().is_empty();
        (mcu.cpu.sp() == SRAM_SP, unclear)
    };
    assert_eq!(level(0.42), (false, false));
    assert_eq!(level(0.44), (false, true));
    assert_eq!(level(1.25), (false, true));
    assert_eq!(level(1.27), (true, false));
}

/// A board that grounds BOOT0 has no finding.
#[test]
fn boot0_on_ground_is_low() {
    let mut mcu = boot0_low(Config::new(device())).unwrap();
    mcu.load(&[spin(FLASH, FLASH_SP)]).unwrap();
    mcu.advance_to(Time::from_ms(10)).unwrap();
    assert!(mcu.sim.findings().is_empty());
}
