//! Tests of the wake-up events and the pulls of PWR on the STM32U545, on the
//! whole chip in Run mode: RM0456 rev 7 sections 10.3 and 10.10.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{Fault, FindingKind};

use super::super::tests::{chip, pass, read, refusal, write};
use super::super::{APC, pulls_reserved, reg};
use super::*;
use crate::crystal::LSE_HZ;
use crate::rcc::u5::reg as rcc;
use crate::stm32u545::{Standalone, device, part};
use crate::testing::crystal_place;

const RCC: u32 = 0x4602_0C00;
const APB3ENR: u32 = RCC + 0xA8;
const GPIOA: u32 = 0x4202_0000;
const RTC: u32 = 0x4600_7800;

/// The pins of each event by WUSELx, from RM0456 rev 7 table 97. The STM32U545
/// has no PF2.
const PINS: [[&str; 3]; 8] = [
    ["PA0", "PB2", "PE4"],
    ["PA4", "PC13", "PE5"],
    ["PE6", "PA1", "PB6"],
    ["PA2", "PB1", "PB7"],
    ["PC5", "PA3", "PB8"],
    ["PB5", "PA5", "PE7"],
    ["PB15", "PA6", "PE8"],
    ["PF2", "PA7", "PB10"],
];

/// The pins that the package has, with the bit of their event and WUSELx.
fn pins() -> Vec<(u32, u32, &'static str)> {
    let all = (0..8).flat_map(|bit| (0..3).map(move |source| (bit, source)));
    let all = all.map(|(bit, source)| (bit, source, PINS[bit as usize][source as usize]));
    all.filter(|(.., pad)| device().pins.iter().any(|pin| pin == pad)).collect()
}

fn drive(mcu: &mut Standalone, pad: &str, level: Drive) -> DriverId {
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let net = mcu.pad(pad).unwrap();
    let driver = mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    set(mcu, driver, level);
    driver
}

/// Drive a pin to `level`, and run for a few microseconds.
fn set(mcu: &mut Standalone, driver: DriverId, level: Drive) {
    mcu.drive(driver, level);
    pass(mcu, 5);
}

fn put(mcu: &mut Standalone, offset: u32, value: u32) {
    write(mcu, offset, value).unwrap();
}

/// The description has the sources of table 97.
#[test]
fn the_wake_up_sources_are_those_of_the_manual() {
    let sources = &part("STM32U545RETQ").unwrap().wake_up_sources;
    assert_eq!(sources.len(), 23);
    for &(number, source) in sources.keys() {
        assert_ne!((number, source), (8, 0), "PF2");
    }
    for (bit, source, pad) in pins() {
        assert_eq!(sources[&(bit + 1, source)].as_deref(), Some(pad));
    }
    assert_eq!(sources[&(1, 2)], None, "the package has no PE4");
}

/// Sections 10.10.6 to 10.10.8, 10.10.18 and 10.10.19: each pin sets the flag
/// of its event, on the rising edge with WUPPx clear and on the falling one
/// with it set, and CWUFx clears it.
#[test]
fn each_pin_sets_its_flag_on_the_edge_that_the_polarity_selects() {
    assert_eq!(pins().len(), 17);
    for (bit, source, pad) in pins() {
        for (low, idle, active) in [(0, Drive::Low, Drive::High), (1, Drive::High, Drive::Low)] {
            let mut mcu = chip();
            let pin = drive(&mut mcu, pad, idle);
            put(&mut mcu, reg::WUCR2, low << bit);
            put(&mut mcu, reg::WUCR3, source << (2 * bit));
            put(&mut mcu, reg::WUCR1, 1 << bit);
            set(&mut mcu, pin, active);
            assert_eq!(read(&mut mcu, reg::WUSR), 1 << bit, "{pad}");
            set(&mut mcu, pin, idle);
            put(&mut mcu, reg::WUSCR, WKUP & !(1 << bit));
            assert_eq!(read(&mut mcu, reg::WUSR), 1 << bit, "{pad}: another CWUFx");
            put(&mut mcu, reg::WUSCR, 1 << bit);
            assert_eq!(read(&mut mcu, reg::WUSR), 0, "{pad}");
        }
    }
}

/// Section 10.10.18: a flag is cleared "by hardware when WUPENx = 0". The model
/// takes a pin at its active level as it is enabled for a rising edge, which is
/// not known of the STM32U545.
#[test]
fn a_flag_is_cleared_as_its_event_is_disabled() {
    let mut mcu = chip();
    drive(&mut mcu, "PA0", Drive::High);
    drive(&mut mcu, "PA4", Drive::High);
    pass(&mut mcu, 5);
    assert_eq!(read(&mut mcu, reg::WUSR), 0, "not enabled");
    put(&mut mcu, reg::WUCR1, 0b11);
    assert_eq!(read(&mut mcu, reg::WUSR), 0b11);
    put(&mut mcu, reg::WUCR1, 0b10);
    assert_eq!(read(&mut mcu, reg::WUSR), 0b10);
    put(&mut mcu, reg::WUSCR, 0b10);
    put(&mut mcu, reg::WUCR1, 0b11);
    assert_eq!(read(&mut mcu, reg::WUSR), 0b01, "WKUP2 stays at its level, without an edge");
}

/// Sections 10.10.7 and 10.10.8: WUPPx and WUSELx "must be configured when
/// WUPENx = 0". Those of another event may change.
#[test]
fn an_enabled_event_keeps_its_polarity_and_its_source() {
    let mut mcu = chip();
    drive(&mut mcu, "PA0", Drive::Low);
    put(&mut mcu, reg::WUCR1, 1);
    let polarity = "another polarity for a wake-up event that is enabled (PWR_WUCR2)";
    assert_eq!(write(&mut mcu, reg::WUCR2, 1), refusal("PWR", polarity));
    let source = "another source for a wake-up event that is enabled (PWR_WUCR3)";
    assert_eq!(write(&mut mcu, reg::WUCR3, 0b10), refusal("PWR", source));
    for (offset, value) in [(reg::WUCR2, 0xFE), (reg::WUCR3, 0xFFFC)] {
        put(&mut mcu, offset, value);
        assert_eq!(read(&mut mcu, offset), value);
    }
}

/// An event that moves to another pin follows that pin alone.
#[test]
fn an_event_leaves_the_pin_it_had() {
    let mut mcu = chip();
    let pa0 = drive(&mut mcu, "PA0", Drive::Low);
    let pb2 = drive(&mut mcu, "PB2", Drive::Low);
    put(&mut mcu, reg::WUCR1, 1);
    put(&mut mcu, reg::WUCR1, 0);
    put(&mut mcu, reg::WUCR3, 1);
    put(&mut mcu, reg::WUCR1, 1);
    set(&mut mcu, pa0, Drive::High);
    assert_eq!(read(&mut mcu, reg::WUSR), 0);
    set(&mut mcu, pb2, Drive::High);
    assert_eq!(read(&mut mcu, reg::WUSR), 1);
}

/// What table 97 has no pin for, and what the model does not have.
#[test]
fn a_source_without_a_model_is_refused() {
    let missing = "a wake-up pin that the package does not have (PWR_WUCR3)";
    let reserved = "a reserved wake-up source (PWR_WUCR3)";
    let low = "a low polarity for an internal wake-up source (PWR_WUCR2)";
    for (bit, source, polarity, what) in [
        (0, 2, 0, missing),
        (7, 0, 0, missing),
        (0, 3, 0, reserved),
        (3, 3, 0, reserved),
        (4, 3, 0, "the IWDG's early interrupt as a wake-up source (WUSEL5)"),
        (5, 3, 0, "the RTC's secure interrupts as a wake-up source (WUSEL6)"),
        (6, 3, 1, low),
        (7, 3, 1, low),
    ] {
        let mut mcu = chip();
        put(&mut mcu, reg::WUCR3, source << (2 * bit));
        put(&mut mcu, reg::WUCR2, polarity << bit);
        let enabled: Result<(), Fault> = write(&mut mcu, reg::WUCR1, 1 << bit);
        assert_eq!(enabled, refusal("PWR", what), "WKUP{} source {source}", bit + 1);
        assert_eq!(read(&mut mcu, reg::WUCR1), 0);
    }
}

/// Sections 10.10.6 to 10.10.8 and 10.10.19 to 10.10.24, without the bits of
/// pads that the chip lacks, such as PH2.
#[test]
fn a_reserved_bit_of_the_wake_up_and_pull_registers_is_refused() {
    let mut mcu = chip();
    let pulls = "setting a reserved bit of PWR_PUCRx or PWR_PDCRx";
    for (offset, bit, what) in [
        (reg::WUCR1, 8, "setting a reserved bit of PWR_WUCR1"),
        (reg::WUCR2, 24, "setting a reserved bit of PWR_WUCR2"),
        (reg::WUCR3, 16, "setting a reserved bit of PWR_WUCR3"),
        (reg::WUSCR, 8, "setting a reserved bit of PWR_WUSCR"),
        (reg::APCR, 1, "setting a reserved bit of PWR_APCR"),
        (reg::PUCRA, 14, pulls),
        (reg::PUCRA + 4, 13, pulls),
        (reg::PUCRA + 4, 15, pulls),
        (reg::PUCRA + 0x0C, 4, pulls),
        (reg::PUCRA + 0x38, 2, pulls),
    ] {
        assert_eq!(write(&mut mcu, offset, 1 << bit), refusal("PWR", what), "{offset:#x}");
    }
}

/// ST's `HAL_PWR_EnableWakeUpPin` writes `pin >> 8` to PWR_WUCR2, which for
/// WKUP2 on PC13 has WUSEL2 at bit 10, and on an active low pin WUPP2 too.
#[test]
fn pwr_wucr2_takes_what_the_hal_writes_besides_the_polarity() {
    let mut mcu = chip();
    for low in [0, 0b10] {
        put(&mut mcu, reg::WUCR2, 1 << 10 | low);
        assert_eq!(read(&mut mcu, reg::WUCR2), low);
    }
}

/// Table 97 and section 10.10.18: WUF7 with WUSEL7 at 3 is set while the RTC
/// requests its interrupt, and CWUF7 does not clear it.
#[test]
fn the_rtc_sets_wuf7_until_its_flag_is_clear() {
    let mut mcu = chip();
    crystal_place(&mut mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
    let enable = mcu.read(APB3ENR, Size::Word).unwrap() | 1 << 21;
    put(&mut mcu, reg::DBPR, 1);
    for (addr, value) in [(APB3ENR, enable), (RCC + rcc::BDCR, 1 << 15 | 1 << 8 | 1)] {
        mcu.write(addr, Size::Word, value).unwrap();
    }
    pass(&mut mcu, 2_000);
    // The wakeup timer, 2.5 ms from WUTE on.
    for (offset, value) in [(0x24, 0xCA), (0x24, 0x53), (0x14, 4), (0x18, 1 << 14 | 1 << 10)] {
        mcu.write(RTC + offset, Size::Word, value).unwrap();
    }
    put(&mut mcu, reg::WUCR3, 0b11 << 12 | 0b11 << 14);
    put(&mut mcu, reg::WUCR1, 1 << 6 | 1 << 7);
    pass(&mut mcu, 1_000);
    assert_eq!(read(&mut mcu, reg::WUSR), 0);
    pass(&mut mcu, 2_000);
    assert_eq!(read(&mut mcu, reg::WUSR), 1 << 6);
    put(&mut mcu, reg::WUSCR, 1 << 6);
    assert_eq!(read(&mut mcu, reg::WUSR), 1 << 6);
    put(&mut mcu, reg::WUCR1, 1 << 7);
    assert_eq!(read(&mut mcu, reg::WUSR), 0, "WUPEN7 is clear");
    put(&mut mcu, reg::WUCR1, 1 << 6 | 1 << 7);
    // RTC_SCR's CWUTF.
    mcu.write(RTC + 0x5C, Size::Word, 1 << 2).unwrap();
    pass(&mut mcu, 5);
    assert_eq!(read(&mut mcu, reg::WUSR), 0);
    // WKUP7 on a pin does not follow the RTC.
    drive(&mut mcu, "PA6", Drive::Low);
    put(&mut mcu, reg::WUCR1, 0);
    put(&mut mcu, reg::WUCR3, 0b01 << 12);
    put(&mut mcu, reg::WUCR1, 1 << 6);
    pass(&mut mcu, 3_000);
    assert_eq!(read(&mut mcu, reg::WUSR), 0);
}

/// Section 10.10.20: while APC is set, each bit of the pull registers pulls its
/// own pad, in Run mode too.
#[test]
fn each_pull_bit_pulls_its_pad_while_apc_is_set() {
    let mut mcu = chip();
    mcu.sim.allow(FindingKind::FloatingInput);
    // The debug pins let go: every pin in analog mode.
    let ports = mcu.read(RCC + rcc::AHB2ENR1, Size::Word).unwrap() | 0b11;
    mcu.write(RCC + rcc::AHB2ENR1, Size::Word, ports).unwrap();
    for port in [GPIOA, GPIOA + 0x400] {
        mcu.write(port, Size::Word, u32::MAX).unwrap();
    }
    let level = |mcu: &Standalone, pad: &str| mcu.nets().level(mcu.pad(pad).unwrap());
    let mut count = 0;
    for pad in device().pins.iter().filter(|pad| pad.starts_with('P')) {
        let port = pad.chars().nth(1).unwrap();
        let bit: u32 = pad[2..].parse().unwrap();
        for (down, pulled) in [(0, Level::High), (1, Level::Low)] {
            if pulls_reserved(port)[down] >> bit & 1 != 0 {
                continue;
            }
            let offset = reg::PUCRA + 8 * (port as u32 - 'A' as u32) + 4 * down as u32;
            put(&mut mcu, offset, 1 << bit);
            assert_eq!(level(&mcu, pad), Level::Floating, "{pad} without APC");
            put(&mut mcu, reg::APCR, APC);
            assert_eq!(level(&mcu, pad), pulled, "{pad}");
            assert_eq!(read(&mut mcu, offset), 1 << bit);
            put(&mut mcu, offset, 0);
            put(&mut mcu, reg::APCR, 0);
            assert_eq!(level(&mcu, pad), Level::Floating, "{pad}");
            count += 1;
        }
    }
    assert!(count > 80, "{count}");
}

/// Section 10.10.21: a pull-up "is not activated if the corresponding PDy bit
/// is also set".
#[test]
fn a_pad_with_both_pulls_is_pulled_down() {
    let mut mcu = chip();
    put(&mut mcu, reg::PUCRA, 1);
    put(&mut mcu, reg::PUCRA + 4, 1);
    put(&mut mcu, reg::APCR, APC);
    assert_eq!(mcu.nets().level(mcu.pad("PA0").unwrap()), Level::Low);
    put(&mut mcu, reg::PUCRA + 4, 0);
    assert_eq!(mcu.nets().level(mcu.pad("PA0").unwrap()), Level::High);
}

/// Sections 10.10.6 to 10.10.40: a system reset gives the registers their reset
/// value of 0.
#[test]
fn a_system_reset_clears_the_wake_up_and_pull_registers() {
    let mut mcu = chip();
    let pa0 = drive(&mut mcu, "PA0", Drive::High);
    let registers = [
        (reg::WUCR2, 0b10),
        (reg::WUCR3, 0b01 << 4),
        (reg::WUCR1, 1),
        (reg::PUCRA + 8, 1),
        (reg::APCR, APC),
    ];
    for (offset, value) in registers {
        put(&mut mcu, offset, value);
    }
    assert_eq!(read(&mut mcu, reg::WUSR), 1);
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC + rcc::AHB3ENR, Size::Word, 1 << 31 | 1 << 2).unwrap();
    for (offset, _) in registers {
        assert_eq!(read(&mut mcu, offset), 0, "{offset:#x}");
    }
    set(&mut mcu, pa0, Drive::Low);
    set(&mut mcu, pa0, Drive::High);
    assert_eq!(read(&mut mcu, reg::WUSR), 0);
    assert_eq!(mcu.nets().level(mcu.pad("PB0").unwrap()), Level::Floating);
}

/// A floating pin reads as noise on hardware, and may wake the chip. It is a
/// finding once it is enabled.
#[test]
fn a_floating_wake_up_pin_is_a_finding() {
    let mut mcu = chip();
    mcu.sim.allow(FindingKind::FloatingInput);
    pass(&mut mcu, 5);
    assert_eq!(mcu.sim.findings().iter().filter(|it| it.by == "a wake-up pin").count(), 0);
    put(&mut mcu, reg::WUCR1, 1);
    pass(&mut mcu, 5);
    assert_eq!(mcu.sim.findings().iter().filter(|it| it.by == "a wake-up pin").count(), 1);
}
