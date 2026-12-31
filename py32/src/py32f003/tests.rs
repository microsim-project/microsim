use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::units::{Frequency, Voltage};
use microsim_desc::Limits;
use microsim_loader::Segment;

use super::*;
use crate::testing::{HSE_PADS, crystal_add};

const RCC: u32 = 0x4002_1000;
const CR: u32 = RCC;
const CFGR: u32 = RCC + 0x08;
const ECSCR: u32 = RCC + 0x10;

/// The PY32F003 with a 32 MHz HSE crystal, and PWR_CR1's DBP set.
fn chip() -> Standalone {
    let config = Config::new(device()).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    let ends = HSE_PADS.map(|pad| mcu.pad(pad).unwrap());
    crystal_add(&mut mcu.sim, ends, mcu.rails.gnd, 32_000_000, None);
    mcu.write(RCC + 0x3C, Size::Word, 1 << 28).unwrap(); // RCC_APBENR1: PWREN
    let cr1 = mcu.read(0x4000_7000, Size::Word).unwrap();
    mcu.write(0x4000_7000, Size::Word, cr1 | 1 << 8).unwrap();
    mcu
}

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f003().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}", listed.name);
    }
}

/// PY32F003 Datasheet V1.9 tables 1-1 to 1-6: 64, 48, 32 and 16 KB of flash
/// with 8, 6, 4 and 2 KB of SRAM. Table 4-1: flash is at 0x0800_0000 and
/// SRAM at 0x2000_0000.
#[test]
fn a_part_has_the_flash_and_the_sram_of_its_size() {
    for (name, flash, ram) in [
        ("PY32F003F18P6", 64, 8),
        ("PY32F003F17U6", 48, 6),
        ("PY32F003W16S6", 32, 4),
        ("PY32F003L24D6", 16, 2),
    ] {
        let part = part(name).unwrap();
        let expected = ((0x0800_0000, flash << 10), (0x2000_0000, ram << 10));
        assert_eq!((part.flash, part.ram), expected, "{name}");
    }
}

/// PY32F003 Datasheet V1.9 figure 3-10: the SOP16 has PF1 and PA14 on pin
/// 4, and PF0 and PF2 on pin 5.
#[test]
fn pads_that_share_a_pin_are_on_one_net() {
    let part: &'static Description = Box::leak(Box::new(part("PY32F003W18S6").unwrap()));
    assert_eq!(part.bonds, [["PF1", "PA14"], ["PF0", "PF2"]]);
}

/// PY32F003 Datasheet V1.9 table 5-4: 1.7 V to 5.5 V for the x6 version,
/// and 2.0 V to 5.5 V for the x7.
#[test]
fn the_parts_for_105_degrees_need_2_v() {
    for (name, minimum) in [("PY32F003F18P6", 1.7), ("PY32F003F18P7", 2.0)] {
        let supplies = part(name).unwrap().supplies;
        let range = supplies.iter().find_map(|pin| pin.range).unwrap();
        let limits = [range.minimum, range.maximum].map(|limit| limit.map(Voltage::as_volts));
        assert_eq!(limits, [Some(minimum), Some(5.5)], "{name}");
    }
}

/// PY32F003 Datasheet V1.9 table 5-14: fLSI is within 1% of 32.768 kHz at
/// 25 °C, and drifts by up to 20% over temperature. tStab(LSI) is 150 µs
/// typical.
#[test]
fn the_lsi_is_as_table_5_14_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let expected = Limits { minimum: hz(25_952), typical: hz(32_768), maximum: hz(39_715) };
    assert_eq!(device().lsi_frequency, expected);
    assert_eq!(device().lsi_start_up.typical, Some(Time::from_us(150)));
}

/// PY32F003 Datasheet V1.9 table 4-2 has no SPI2 and no LED controller, and
/// neither have sections 8.6.14 and 8.6.15 of the PY32F003 Reference Manual
/// V1.5 their clocks.
#[test]
fn spi2_and_the_led_controller_are_missing() {
    assert!(["SPI2", "LED"].iter().all(|name| device().peripheral(name).is_none()));
    for (register, bit) in [(0x3C, 14), (0x40, 23)] {
        let mut mcu = chip();
        let old = mcu.read(RCC + register, Size::Word).unwrap();
        let fault = mcu.write(RCC + register, Size::Word, old | 1 << bit).unwrap_err();
        assert!(fault.to_string().contains("reserved bit"), "{fault}");
    }
}

/// PY32F003 Reference Manual V1.5 sections 8.6.1 to 8.6.17: the bits of the
/// PLL, the LSE and HSIDIV are reserved, and so are the PLL and the LSE as
/// the system clock, and the LSE as the clock of the LPTIM and the RTC.
#[test]
fn the_pll_the_lse_and_hsidiv_are_refused() {
    for (register, value) in [
        (0x00, 1 << 24), // PLLON
        (0x00, 1 << 11), // HSIDIV
        (0x08, 0b010),   // SW: PLL
        (0x08, 0b100),   // SW: LSE
        (0x10, 0b11 << 16),
        (0x18, 1 << 1),     // LSERDYIE
        (0x18, 1 << 5),     // PLLRDYIE
        (0x20, 1 << 9),     // LSECSSC
        (0x54, 0b11 << 18), // LPTIMSEL: LSE
        (0x5C, 1 << 0),     // LSEON
        (0x5C, 0b01 << 8),  // RTCSEL: LSE
        (0x5C, 1 << 25),    // LSCOSEL
    ] {
        let mut mcu = chip();
        let old = mcu.read(RCC + register, Size::Word).unwrap();
        let fault = mcu.write(RCC + register, Size::Word, old | value).unwrap_err();
        assert!(fault.to_string().contains("PY32F030"), "{register:#x} {value:#x}: {fault}");
    }
    // RCC_PLLCFGR's place.
    assert!(chip().read(RCC + 0x0C, Size::Word).is_err());
}

/// PY32F003 Reference Manual V1.5 section 8.6.4: RCC_ECSCR resets to
/// 0x0001_0000, and HSE_FREQ at 11 is for 16 to 32 MHz. Table 5-4 of the
/// PY32F003 Datasheet V1.9 allows an HCLK of 32 MHz, and section 4.8.1 of
/// the manual asks for a wait state above 24 MHz.
#[test]
fn the_hse_clocks_the_chip_at_32_mhz_with_a_wait_state() {
    let mut mcu = chip();
    assert_eq!(mcu.read(ECSCR, Size::Word), Ok(0x0001_0000));
    mcu.write(ECSCR, Size::Word, 0x0001_000C).unwrap();
    mcu.write(CR, Size::Word, 1 << 16 | 1 << 8).unwrap();
    let looping = [0x2000_1000_u32, 0x0800_0009, 0xE7FE_E7FE]; // b .
    let data = looping.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    mcu.advance_to(Time::from_ms(20)).unwrap();
    assert!(mcu.write(CFGR, Size::Word, 1).is_err(), "no wait state");
    mcu.write(0x4002_2000, Size::Word, 1).unwrap(); // FLASH_ACR: LATENCY
    assert_eq!(mcu.write(CFGR, Size::Word, 1), Ok(()));
    assert_eq!(mcu.read(CFGR, Size::Word), Ok(0b001_001));
}

/// PY32F003 Reference Manual V1.5 section 10.1.3: 00011 and 00100, SPI2's
/// on the PY32F030, are reserved.
#[test]
fn a_dma_request_of_spi2_is_refused() {
    let mut mcu = chip();
    mcu.write(RCC + 0x40, Size::Word, 1).unwrap(); // RCC_APBENR2: SYSCFG
    let cfgr3 = 0x4001_001C;
    for request in [0b00011, 0b00100] {
        let fault = mcu.write(cfgr3, Size::Word, request).unwrap_err();
        assert!(fault.to_string().contains("reserved DMA request"), "{fault}");
    }
    mcu.write(cfgr3, Size::Word, 0b00101).unwrap();
}

/// PY32F003 Reference Manual V1.5 section 7.1.3: "NRST must meet the
/// minimum width of 40 us".
#[test]
fn the_reset_pin_filters_pulses_up_to_40_us() {
    let expected = Limits { minimum: Some(Time::from_us(40)), typical: None, maximum: None };
    assert_eq!(device().nrst_pulse, Some(expected));
}
