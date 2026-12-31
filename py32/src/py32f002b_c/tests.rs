//! Tests of the PY32F002B-C against its Reference Manual V1.0 ("RM") and its
//! Datasheet V1.1 ("DS"), for what differs from the PY32F002B.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_desc::Limits;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::testing::STOP;

const RCC: u32 = 0x4002_1000;
const ICSCR: u32 = RCC + 0x04;
const CFGR: u32 = RCC + 0x08;
const CSR: u32 = RCC + 0x60;
const PWR: u32 = 0x4000_7000;
const SYSCFG: u32 = 0x4001_0000;
const EXTI: u32 = 0x4002_1800;
const IWDG: u32 = 0x4000_3000;
const FLASH_ACR: u32 = 0x4002_2000;
const DBG: u32 = 0x4001_5800;
const GPIOA: u32 = 0x5000_0000;

const IWDGRSTF: u32 = 1 << 29;
const HSI_FS: u32 = 0b111 << 13;
const MHZ: u64 = 1_000_000;

/// The PY32F002B-C with typical parameters, and the clocks of its ports,
/// SYSCFG, PWR and DBG on. It runs a loop.
fn chip() -> Standalone {
    chip_of(Config::new(device()))
}

fn chip_of(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    let looping = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE]; // b .
    let data = looping.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    set(&mut mcu, RCC + 0x34, 0b111);
    set(&mut mcu, RCC + 0x3C, 0b11 << 27);
    set(&mut mcu, RCC + 0x40, 1);
    mcu
}

#[track_caller]
fn read(mcu: &mut Standalone, address: u32) -> u32 {
    mcu.read(address, Size::Word).unwrap()
}

#[track_caller]
fn set(mcu: &mut Standalone, address: u32, value: u32) {
    mcu.write(address, Size::Word, value).unwrap();
}

/// What a write of `value` to `address` faults with.
#[track_caller]
fn refused(mcu: &mut Standalone, address: u32, value: u32) -> String {
    match mcu.write(address, Size::Word, value) {
        Err(fault) => fault.to_string(),
        Ok(()) => panic!("{address:#x} takes {value:#x}"),
    }
}

#[track_caller]
fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

/// Run the HSI at the frequency whose factory word is at `word`: RM section
/// 4.5.1.
#[track_caller]
fn hsi_run(mcu: &mut Standalone, word: u32) {
    let icscr = read(mcu, ICSCR) & 0xFFFF_0000 | read(mcu, word);
    set(mcu, ICSCR, icscr);
}

/// DS tables 1-1 and 1-2: every part has 24 KB of flash and 3 KB of SRAM. DS
/// table 4-1: they are at 0x0800_0000 and 0x2000_0000.
#[test]
fn every_part_can_be_built_and_has_24_kb_of_flash_and_3_kb_of_sram() {
    for listed in f0::py32f002b_c().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let expected = ((0x0800_0000, 24 << 10), (0x2000_0000, 3 << 10));
        assert_eq!((part.flash, part.ram), expected, "{}", listed.name);
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}: {:?}", listed.name, built.err());
    }
}

/// RM section 8.6.18: NRST_FLTDIS at 0 has a filter with a "40 us width", and
/// RM figure 7-1 a "40us filter".
#[test]
fn the_reset_pin_filters_pulses_up_to_40_us() {
    let expected = Limits { minimum: Some(Time::from_us(40)), typical: None, maximum: None };
    assert_eq!(device().nrst_pulse, Some(expected));
}

/// RM section 8.6.2: "When powered on, 24 MHz is selected by default", with the
/// words at 0x1FFF_0100 and 0x1FFF_0144.
#[test]
fn the_chip_starts_at_24_mhz_with_the_factorys_trims() {
    let mut mcu = chip();
    assert_eq!(mcu.chip.clock().hz(), 24 * MHZ);
    let (hsi, lsi) = (read(&mut mcu, 0x1FFF_0100), read(&mut mcu, 0x1FFF_0144));
    assert_eq!(read(&mut mcu, ICSCR), lsi << 16 | hsi);
}

/// RM section 8.6.2: HSI_FS has 000 for 4 MHz, 001 for 8, 100 for 24 and 101
/// for 48. RM section 4.5.1 has the words with it and the trim of each.
#[test]
fn the_hsi_runs_at_four_frequencies_with_the_factorys_trims() {
    let mut mcu = chip();
    set(&mut mcu, FLASH_ACR, 1);
    for (word, fs, mhz) in [
        (0x1FFF_0108, 0b000, 4),
        (0x1FFF_010C, 0b001, 8),
        (0x1FFF_0100, 0b100, 24),
        (0x1FFF_0104, 0b101, 48),
    ] {
        assert_eq!(read(&mut mcu, word) >> 13, fs, "{mhz} MHz");
        hsi_run(&mut mcu, word);
        assert_eq!(mcu.chip.clock().hz(), mhz * MHZ);
        assert_eq!(read(&mut mcu, ICSCR) & HSI_FS, fs << 13);
    }
}

/// RM section 8.6.2: "Others: Reserved".
#[test]
fn the_other_values_of_hsi_fs_are_refused() {
    let mut mcu = chip();
    let icscr = read(&mut mcu, ICSCR) & !HSI_FS;
    for fs in [0b010, 0b011, 0b110, 0b111] {
        let fault = refused(&mut mcu, ICSCR, icscr | fs << 13);
        assert!(fault.contains("HSI_FS"), "{fs:03b}: {fault}");
    }
}

/// DS table 5-4: fHCLK is 48 MHz at most. RM section 4.8.1: LATENCY is there
/// for the flash's reads. The PY32F030's manual gives 24 MHz as the limit
/// without it.
#[test]
fn hclk_at_48_mhz_needs_the_flashs_wait_state() {
    let mut mcu = chip();
    let icscr = read(&mut mcu, ICSCR) & 0xFFFF_0000 | read(&mut mcu, 0x1FFF_0104);
    refused(&mut mcu, ICSCR, icscr);
    set(&mut mcu, CFGR, 0b1000 << 8); // HPRE: / 2
    set(&mut mcu, ICSCR, icscr);
    assert_eq!(mcu.chip.clock().hz(), 24 * MHZ);
    refused(&mut mcu, CFGR, 0);
    set(&mut mcu, FLASH_ACR, 1);
    set(&mut mcu, CFGR, 0);
    assert_eq!(mcu.chip.clock().hz(), 48 * MHZ);
}

/// RM section 6.6.1: PWR_CR1 resets to 0x0002_0000, and has HSION_CTRL,
/// SRAM_RETV, LPR and FLS_SLPTIME alone. SRAM_RETV is one bit, and may be 0.
#[test]
fn pwr_cr1_has_no_bias_bits() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, PWR), 0x0002_0000);
    for value in [0, 1 << 19 | 1 << 17, 0b01 << 14, 0b11 << 12] {
        set(&mut mcu, PWR, value);
        assert_eq!(read(&mut mcu, PWR), value);
    }
    for bit in (0..12).chain([15, 16, 18, 20]) {
        let fault = refused(&mut mcu, PWR, 1 << bit);
        assert!(fault.contains("reserved"), "{bit}: {fault}");
    }
}

/// RM section 10.1.1: SYSCFG_CFGR1 has the I2C's analog filters in bits 16 to
/// 19. RM section 10.1.3: GPIO_ENS has the noise filters of the 18 pins.
#[test]
fn syscfg_keeps_the_filters_of_the_pins() {
    let mut mcu = chip();
    for (offset, bits) in [(0x00, 0xF_0000), (0x1C, 0x3_FFFF)] {
        set(&mut mcu, SYSCFG + offset, bits);
        assert_eq!(read(&mut mcu, SYSCFG + offset), bits);
        refused(&mut mcu, SYSCFG + offset, 1 << 20);
    }
}

/// RM section 10.1.1: TIM1_IC1_SRC and COMPx_OCREF_CLR_TIM1 connect the
/// comparators to TIM1. What they do is tested with the timers.
#[test]
fn syscfg_cfgr1_keeps_what_it_connects_to_tim1() {
    let mut mcu = chip();
    for value in [0b1111 << 2, 0] {
        set(&mut mcu, SYSCFG, value);
        assert_eq!(read(&mut mcu, SYSCFG), value);
    }
}

/// RM sections 22.9.1 to 22.9.4: DBG_IDCODE is 0x2020_0061, and the counters
/// that can stop are those of the LPTIM, the IWDG, TIM1 and TIM14.
#[test]
fn dbg_has_its_identity_code_and_the_bits_of_four_counters() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, DBG), 0x2020_0061);
    for (offset, bits) in [(0x04, 1 << 1), (0x08, 1 << 31 | 1 << 12), (0x0C, 1 << 15 | 1 << 11)] {
        set(&mut mcu, DBG + offset, bits);
        assert_eq!(read(&mut mcu, DBG + offset), bits);
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            refused(&mut mcu, DBG + offset, 1 << bit);
        }
    }
}

/// The board's driver on PA0, low, for a chip that runs [`STOP`] and wakes from
/// EXTI line 0 with PWR_CR1 at `cr1`.
fn asleep(mcu: &mut Standalone, cr1: u32) -> DriverId {
    mcu.load(&elf_parse(STOP, EM_ARM).unwrap()).unwrap();
    let net = mcu.pad("PA0").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::Low);
    set(mcu, GPIOA, 0xFFEF & !(0b11 << 10 | 0b11) | 0b01 << 10);
    set(mcu, EXTI, 1);
    set(mcu, EXTI + 0x80, 1 << 29 | 1);
    set(mcu, PWR, cr1);
    button
}

/// DS table 5-10: the chip wakes from Stop mode in 7.4 us with the main
/// regulator (LPR 00) and in 11 us with the low-power one (LPR 01), with the
/// HSI at 24 MHz, and in 6.6 us and 10.2 us at 48 MHz.
#[test]
fn the_chip_wakes_from_stop_mode_in_the_datasheets_time() {
    for (word, lpr, us) in [
        (0x1FFF_0100, 0b00, 7.4),
        (0x1FFF_0100, 0b01, 11.0),
        (0x1FFF_0104, 0b00, 6.6),
        (0x1FFF_0104, 0b01, 10.2),
    ] {
        let mut mcu = chip();
        set(&mut mcu, FLASH_ACR, 1);
        hsi_run(&mut mcu, word);
        let button = asleep(&mut mcu, 1 << 17 | lpr << 14);
        wait(&mut mcu, Time::from_ms(1));
        let pressed = mcu.now();
        mcu.drive(button, Drive::High);
        wait(&mut mcu, Time::from_us(20));
        let history = mcu.nets().history(mcu.pad("PA5").unwrap());
        let &(woken, level) = history.iter().next_back().unwrap();
        assert_eq!(level, Level::High);
        let took = (woken - pressed).as_ps() as f64 / 1e6;
        // The edge goes through EXTI, and the core has instructions to run.
        assert!((us..us + 0.5).contains(&took), "{word:#x}, LPR {lpr:02b}: {took} us");
    }
}

/// Start the watchdog, for `count` + 1 periods of 4 of the LSI's, 122 us each.
fn watchdog_start(mcu: &mut Standalone, count: u32) {
    set(mcu, IWDG, 0xCCCC);
    set(mcu, IWDG, 0x5555);
    wait(mcu, Time::from_ms(1));
    set(mcu, IWDG + 0x08, count);
    wait(mcu, Time::from_ms(1));
    set(mcu, IWDG, 0xAAAA);
}

/// RM section 4.8.6: IWDG_STOP sets "the running state of IWDG timer in Stop
/// mode", 1 for "Normal operation", which RM section 4.4.1 has as shipped.
#[test]
fn the_watchdog_resets_a_chip_in_stop_mode_as_shipped() {
    let mut mcu = chip();
    watchdog_start(&mut mcu, 99);
    asleep(&mut mcu, 1 << 17);
    wait(&mut mcu, Time::from_ms(12));
    assert_eq!(read(&mut mcu, CSR) & IWDGRSTF, 0);
    wait(&mut mcu, Time::from_ms(6));
    assert_ne!(read(&mut mcu, CSR) & IWDGRSTF, 0);
}

/// The same: 0 is "Freeze timer". 100 steps of the counter are 12.2 ms, of
/// which 3 go by before Stop mode, and 9.2 are left after it.
#[test]
fn iwdg_stop_at_0_freezes_the_watchdog_in_stop_mode() {
    let mut mcu = chip_of(Config::new(device()).option("IWDG_STOP", 0));
    watchdog_start(&mut mcu, 99);
    wait(&mut mcu, Time::from_ms(3));
    let button = asleep(&mut mcu, 1 << 17);
    wait(&mut mcu, Time::from_ms(100));
    assert_eq!(read(&mut mcu, CSR) & IWDGRSTF, 0);
    mcu.drive(button, Drive::High);
    wait(&mut mcu, Time::from_ms(9));
    assert_eq!(read(&mut mcu, CSR) & IWDGRSTF, 0);
    let led = mcu.pad("PA5").unwrap();
    assert_eq!(mcu.nets().level(led), Level::High, "awake");
    // The reset takes 4 ms.
    wait(&mut mcu, Time::from_ms(5));
    assert_ne!(read(&mut mcu, CSR) & IWDGRSTF, 0);
}
