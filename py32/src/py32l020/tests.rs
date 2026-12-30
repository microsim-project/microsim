//! Tests of the PY32L020 against its Reference Manual V1.3 ("RM") and its
//! Datasheet V2.0 ("DS"), for what differs from the PY32F002B-C.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::testing::{STOP, crystal_add};

const RCC: u32 = 0x4002_1000;
const ICSCR: u32 = RCC + 0x04;
const BDCR: u32 = RCC + 0x5C;
const CSR: u32 = RCC + 0x60;
const PWR: u32 = 0x4000_7000;
const EXTI: u32 = 0x4002_1800;
const ADC: u32 = 0x4001_2400;
const FLASH_ACR: u32 = 0x4002_2000;
const DBG: u32 = 0x4001_5800;
const GPIOA: u32 = 0x5000_0000;
const LPTIM: u32 = 0x4000_7C00;
const IWDG: u32 = 0x4000_3000;
const COMP1: u32 = 0x4001_0200;

/// PWR_CR1 for Deep_stop mode, with SRAM_RETV as after reset: RM section 6.6.1
/// and DS table 5-11.
const DEEP_STOP: u32 = 1 << 17 | 0b10 << 14;

const HSI_FS: u32 = 0b111 << 13;
const MHZ: u64 = 1_000_000;

/// The PY32L020 with typical parameters, and the clocks of its ports,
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
    let parts = f0::py32l020().unwrap().parts;
    assert_eq!(parts.len(), 5);
    for listed in parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let expected = ((0x0800_0000, 24 << 10), (0x2000_0000, 3 << 10));
        assert_eq!((part.flash, part.ram), expected, "{}", listed.name);
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}: {:?}", listed.name, built.err());
    }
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

/// RM section 8.6.2: HSI_FS has 100 for 24 MHz and 101 for 48, with the trims
/// at 0x1FFF_0100 and 0x1FFF_0104. RM section 4.8.1: LATENCY 0 is for a system
/// clock of 24 MHz and below.
#[test]
fn the_hsi_runs_at_48_mhz_with_the_flashs_wait_state() {
    let mut mcu = chip();
    let icscr = read(&mut mcu, ICSCR) & 0xFFFF_0000 | read(&mut mcu, 0x1FFF_0104);
    assert_eq!(icscr & HSI_FS, 0b101 << 13);
    refused(&mut mcu, ICSCR, icscr);
    set(&mut mcu, FLASH_ACR, 1);
    hsi_run(&mut mcu, 0x1FFF_0104);
    assert_eq!(mcu.chip.clock().hz(), 48 * MHZ);
    hsi_run(&mut mcu, 0x1FFF_0100);
    assert_eq!(mcu.chip.clock().hz(), 24 * MHZ);
}

/// RM section 8.6.2: "000: reserved", "001: reserved", which are 4 and 8 MHz on
/// the PY32F002B-C, and "Others: Reserved".
#[test]
fn the_other_values_of_hsi_fs_are_refused() {
    let mut mcu = chip();
    let icscr = read(&mut mcu, ICSCR) & !HSI_FS;
    for fs in [0b000, 0b001, 0b010, 0b011, 0b110, 0b111] {
        let fault = refused(&mut mcu, ICSCR, icscr | fs << 13);
        assert!(fault.contains("HSI_FS"), "{fs:03b}: {fault}");
    }
}

/// RM table 4-5: the words for the HSI at 4 and 8 MHz are reserved, and those
/// of the flash's timing at 24 and 48 MHz are from 0x1FFF_011C to 0x1FFF_0143.
#[test]
fn the_factory_has_words_for_24_and_48_mhz_alone() {
    let mut mcu = chip();
    for word in (0x1FFF_011C..0x1FFF_0144).step_by(4) {
        read(&mut mcu, word);
    }
    for word in [0x1FFF_0108, 0x1FFF_010C, 0x1FFF_0158, 0x1FFF_016C] {
        assert!(mcu.read(word, Size::Word).is_err(), "{word:#x}");
    }
}

/// RM section 13.4.8: ADC_CHSELR has eight pins, the temperature sensor and
/// VREFINT. Channel 10, a third of VCC on the PY32F002B-C, is reserved.
#[test]
fn chselr_ends_at_channel_9() {
    let mut mcu = chip();
    set(&mut mcu, RCC + 0x40, 1 << 20);
    set(&mut mcu, ADC + 0x28, 0x3FF);
    assert_eq!(read(&mut mcu, ADC + 0x28), 0x3FF);
    for bit in 10..32 {
        let fault = refused(&mut mcu, ADC + 0x28, 1 << bit);
        assert!(fault.contains("a reserved bit"), "{bit}: {fault}");
    }
}

/// RM section 6.6.1: PWR_CR1 resets to 0x0002_0000, and has HSION_CTRL,
/// SRAM_RETV_DLP, SRAM_RETV, LPR and FLS_SLPTIME.
// The table there has SRAM_RETV_DLP as 1 after reset.
#[test]
fn pwr_cr1_has_the_sram_retention_voltage_of_deep_stop() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, PWR), 0x0002_0000);
    for value in [0, 0b111 << 17, 0b01 << 14, 0b10 << 14, 0b11 << 12] {
        set(&mut mcu, PWR, value);
        assert_eq!(read(&mut mcu, PWR), value);
    }
    let fault = refused(&mut mcu, PWR, 0b11 << 14);
    assert!(fault.contains("a reserved value of PWR_CR1's LPR"), "{fault}");
    for bit in (0..12).chain([16, 20]) {
        let fault = refused(&mut mcu, PWR, 1 << bit);
        assert!(fault.contains("reserved"), "{bit}: {fault}");
    }
}

/// RM section 22.9.1: DBG_IDCODE is 0x2020_0061, the PY32F002B-C's.
#[test]
fn dbg_has_its_identity_code() {
    assert_eq!(read(&mut chip(), DBG), 0x2020_0061);
}

/// DS figure 3-4 and table 3-2: the SOP8 has PB6 and PC0, which can both have
/// SWDIO, on pins of their own, and none of PB0 to PB5.
#[test]
fn the_sop8_has_the_pads_of_its_figure() {
    let config = Config::new(Box::leak(Box::new(part("PY32L020L15S7").unwrap())));
    let mcu = Standalone::new(config).unwrap();
    for pad in ["PB6", "PA2", "PA3", "PA4", "PA7", "PC0"] {
        assert!(mcu.pad(pad).is_ok(), "{pad}");
    }
    let packages = f0::py32l020().unwrap().packages;
    let package = packages.iter().find(|package| package.name == "SOP8_L1").unwrap();
    assert_eq!(package.pin("2"), Some(&["PB6".to_owned()][..]));
    assert_eq!(package.pin("7"), Some(&["PC0".to_owned()][..]));
}

/// When the firmware of [`asleep`] last drove PA5 high, if it is.
fn awake(mcu: &Standalone) -> Option<Time> {
    let history = mcu.nets().history(mcu.pad("PA5").unwrap());
    history.iter().next_back().filter(|(_, level)| *level == Level::High).map(|&(at, _)| at)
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

/// DS table 5-11: the chip wakes from Stop mode in 7.4 us with the main
/// regulator (LPR 00) and in 11 us with the low-power one (LPR 01), with the
/// HSI at 24 MHz, and in 6.6 us and 10.2 us at 48 MHz. From Deep_stop mode (LPR
/// 10) it wakes in 337.3 us and 320.3 us.
#[test]
fn the_chip_wakes_from_stop_and_deep_stop_mode_in_the_datasheets_time() {
    for (word, lpr, us) in [
        (0x1FFF_0100, 0b00, 7.4),
        (0x1FFF_0100, 0b01, 11.0),
        (0x1FFF_0100, 0b10, 337.3),
        (0x1FFF_0104, 0b00, 6.6),
        (0x1FFF_0104, 0b01, 10.2),
        (0x1FFF_0104, 0b10, 320.3),
    ] {
        let mut mcu = chip();
        set(&mut mcu, FLASH_ACR, 1);
        hsi_run(&mut mcu, word);
        let button = asleep(&mut mcu, 1 << 17 | lpr << 14);
        wait(&mut mcu, Time::from_ms(1));
        let pressed = mcu.now();
        mcu.drive(button, Drive::High);
        wait(&mut mcu, Time::from_us(400));
        let took = (awake(&mcu).unwrap() - pressed).as_ps() as f64 / 1e6;
        // The edge goes through EXTI, and the core has instructions to run.
        assert!((us..us + 0.5).contains(&took), "{word:#x}, LPR {lpr:02b}: {took} us");
    }
}

/// RM section 6.6.1: FLS_SLPTIME at 01 and 11 "indicates that the program is
/// executed from SRAM after wakeup, not Flash".
#[test]
fn stop_mode_for_code_that_wakes_in_the_sram_is_a_fault() {
    for time in [0b01, 0b11] {
        let mut mcu = chip();
        asleep(&mut mcu, 1 << 17 | time << 12);
        let until = mcu.now() + Time::from_ms(1);
        let fault = mcu.advance_to(until).unwrap_err().to_string();
        assert!(fault.contains("FLS_SLPTIME"), "{time:02b}: {fault}");
    }
}

/// Start the LSE with a crystal on it, or the LSI: RM sections 8.6.17 and
/// 8.6.18.
fn low_speed_clock_start(mcu: &mut Standalone, lse: bool) {
    if !lse {
        set(mcu, CSR, 1);
        return wait(mcu, Time::from_ms(1));
    }
    let ends = ["PC1", "PB7"].map(|pad| mcu.pad(pad).unwrap());
    let ground = mcu.rails.gnd;
    crystal_add(&mut mcu.sim, ends, ground, 32_768, Some(Time::from_ms(1)));
    set(mcu, BDCR, 1);
    wait(mcu, Time::from_ms(5));
    assert_eq!(read(mcu, BDCR) & 0b10, 0b10, "LSERDY");
}

/// Have the LPTIM count 100 periods of the LSE, or of the LSI, with its
/// interrupt on: RM sections 8.6.16 and 17.6.
fn lptim_start(mcu: &mut Standalone, lse: bool) {
    set(mcu, RCC + 0x3C, 0b1001 << 28 | 1 << 27);
    // Its clock runs from the next cycle on.
    wait(mcu, Time::from_us(1));
    set(mcu, RCC + 0x54, if lse { 0b11 } else { 0b01 } << 18);
    set(mcu, LPTIM + 0x08, 1 << 1);
    set(mcu, LPTIM + 0x10, 1);
    set(mcu, LPTIM + 0x18, 100);
    set(mcu, LPTIM + 0x10, 0b11);
}

/// The text of the fault that stops the chip in the next millisecond.
#[track_caller]
fn stops_with(mcu: &mut Standalone) -> String {
    let until = mcu.now() + Time::from_ms(1);
    mcu.advance_to(until).unwrap_err().to_string()
}

/// RM section 6.1.1: "LPTIM (clock source is LSE) may wake up the Deep_stop
/// mode".
#[test]
fn the_lptim_on_the_lse_wakes_the_chip_from_deep_stop_mode() {
    let mut mcu = chip();
    low_speed_clock_start(&mut mcu, true);
    lptim_start(&mut mcu, true);
    let started = mcu.now();
    asleep(&mut mcu, DEEP_STOP);
    wait(&mut mcu, Time::from_ms(4));
    let took = (awake(&mcu).expect("the LPTIM woke the chip") - started).as_ps() as f64 / 1e6;
    // The LPTIM starts at the fifth edge of the LSE, 122 to 153 us on, and
    // counts for 100 periods, 3052 us. The wake-up takes 337.3 us.
    assert!((3511.0..3543.0).contains(&took), "{took} us");
}

/// RM section 6.1.1: "NRST" may wake up the Deep_stop mode. DS table 3-2: it is
/// on PC0, which the option NRST_MODE at 0 makes the reset pin.
#[test]
fn nrst_resets_a_chip_in_deep_stop_mode() {
    let mut mcu = chip();
    set(&mut mcu, CSR, 1 << 23);
    asleep(&mut mcu, DEEP_STOP);
    wait(&mut mcu, Time::from_ms(1));
    let net = mcu.pad("PC0").unwrap();
    let bench = mcu.sim.component_add("reset", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::Low);
    wait(&mut mcu, Time::from_us(100));
    mcu.drive(button, Drive::HighZ);
    wait(&mut mcu, Time::from_ms(10));
    assert_eq!(read(&mut mcu, CSR) >> 25 & 0b11111, 0b00010, "PINRSTF alone");
}

/// RM section 6.1.1 has the LPTIM wake the chip with the LSE as its clock, and
/// DS table 5-10 the LSI off. Neither says what the LPTIM does on the LSI.
#[test]
fn deep_stop_mode_with_the_lptim_on_the_lsi_is_a_fault() {
    let mut mcu = chip();
    low_speed_clock_start(&mut mcu, false);
    lptim_start(&mut mcu, false);
    asleep(&mut mcu, DEEP_STOP);
    let fault = stops_with(&mut mcu);
    assert!(fault.contains("Deep_stop mode while the LPTIM counts the LSI"), "{fault}");
}

/// RM section 6.1.1 has "IWDG (clock source is LSE)" wake the chip, and nothing
/// selects the LSE for it: RM figure 18-1 has the LSI alone. RM section 4.8.6:
/// with IWDG_STOP at 0 it is frozen.
#[test]
fn deep_stop_mode_with_the_watchdog_is_a_fault_unless_iwdg_stop_freezes_it() {
    for (stop, fine) in [(1, false), (0, true)] {
        let mut mcu = chip_of(Config::new(device()).option("IWDG_STOP", stop));
        set(&mut mcu, IWDG, 0xCCCC);
        wait(&mut mcu, Time::from_ms(1));
        let button = asleep(&mut mcu, DEEP_STOP);
        if fine {
            // It would reset the chip after 500 ms.
            wait(&mut mcu, Time::from_ms(600));
            mcu.drive(button, Drive::High);
            wait(&mut mcu, Time::from_ms(1));
            assert!(awake(&mcu).is_some());
        } else {
            let fault = stops_with(&mut mcu);
            assert!(fault.contains("Deep_stop mode while the watchdog"), "{fault}");
        }
    }
}

/// RM table 6-2 has the comparators and the LSE's clock security system in Stop
/// mode "VR@LPR or VR@MR", and says nothing of Deep_stop mode.
#[test]
fn deep_stop_mode_with_a_comparator_or_the_lses_security_system_is_a_fault() {
    let mut mcu = chip();
    low_speed_clock_start(&mut mcu, false);
    set(&mut mcu, RCC + 0x40, 1 << 21 | 1);
    set(&mut mcu, RCC + 0x54, 1 << 10);
    let (ground, inputs) = (mcu.rails.gnd, ["PB0", "PB1"].map(|pad| mcu.pad(pad).unwrap()));
    for input in inputs {
        mcu.sim.source_add(input, ground, 1.0);
    }
    set(&mut mcu, COMP1, 1);
    asleep(&mut mcu, DEEP_STOP);
    let fault = stops_with(&mut mcu);
    assert!(fault.contains("Deep_stop mode with a comparator on"), "{fault}");

    let mut mcu = chip();
    low_speed_clock_start(&mut mcu, true);
    set(&mut mcu, BDCR, 1 << 5 | 1);
    asleep(&mut mcu, DEEP_STOP);
    let fault = stops_with(&mut mcu);
    assert!(fault.contains("Deep_stop mode with the LSE's clock security"), "{fault}");
}
