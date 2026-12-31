//! IWDG tests against the CH32V003 Reference Manual V1.9 ("RM") and the
//! CH32V003 Datasheet V1.8 ("DS"), on a whole chip whose core runs a loop.
//!
//! The LSI is at its typical 128 kHz, and starts in its typical 80 us: DS table
//! 3-12. What the IWDG shares with the STM32s' is tested there.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_stm32::iwdg::*;

use crate::ch32v003::{Config, Standalone, device};
use crate::testing::*;

const IWDG: u32 = 0x4000_3000;
const CTLR: u32 = IWDG;
const PSCR: u32 = IWDG + 0x04;
const RLDR: u32 = IWDG + 0x08;
const STATR: u32 = IWDG + 0x0C;
const RCC_RSTSCKR: u32 = 0x4002_1024;
const LSIRDY: u32 = 1 << 1;
const IWDGRSTF: u32 = 1 << 29;

const LSI_START: Time = Time::from_us(80);
/// 1 / 128 kHz.
const LSI_PERIOD: Time = Time::from_ns(7_812);

/// Set IWDG_PSCR and IWDG_RLDR, each after its key.
fn set_up(mcu: &mut Standalone, pr: u32, rl: u32) {
    for (register, value) in [(PSCR, pr), (RLDR, rl)] {
        set(mcu, CTLR, UNLOCK);
        set(mcu, register, value);
    }
}

fn was_reset(mcu: &mut Standalone) -> bool {
    read(mcu, RCC_RSTSCKR) & IWDGRSTF != 0
}

/// The watchdog resets the chip `time` from now, within `margin`, and sets
/// IWDGRSTF.
#[track_caller]
fn resets_after(mcu: &mut Standalone, time: Time, margin: Time) {
    wait(mcu, time - margin);
    assert!(!was_reset(mcu), "too early");
    wait(mcu, margin + margin);
    assert!(was_reset(mcu), "too late");
}

/// RM table 4-1.
#[test]
fn registers_read_their_reset_values() {
    let mut mcu = chip();
    let values = [CTLR, PSCR, RLDR, STATR].map(|register| read(&mut mcu, register));
    assert_eq!(values, [0, 0, 0xFFF, 0]);
}

/// RM section 4.2.1: the timeout is "(reload value + 1) clock", which is the
/// LSI's 128 kHz, divided by 4 after a reset. From 0xFFF that is 128 ms.
#[test]
fn the_watchdog_resets_the_chip_after_128_ms() {
    let mut mcu = chip();
    set(&mut mcu, CTLR, START);
    resets_after(&mut mcu, LSI_START + Time::from_ms(128), Time::from_us(10));
    // RM section 4.2.1: "After a system reset, the watchdog is off".
    set(&mut mcu, RCC_RSTSCKR, 1 << 24);
    wait(&mut mcu, Time::from_ms(300));
    assert!(!was_reset(&mut mcu));
}

/// RM section 4.3.2: IWDG_PSCR divides the LSI by 4 to 256, and 110 and 111
/// both by 256. The reload value is loaded by 0xAAAA (section 4.3.3).
#[test]
fn the_prescaler_divides_the_lsi() {
    for (pr, divider) in [4, 8, 16, 32, 64, 128, 256, 256].into_iter().enumerate() {
        let mut mcu = chip();
        set_up(&mut mcu, pr as u32, 9);
        set(&mut mcu, CTLR, START);
        // The updates complete.
        wait(&mut mcu, LSI_START + LSI_PERIOD * 6);
        assert_eq!([PSCR, RLDR, STATR].map(|register| read(&mut mcu, register)), [pr as u32, 9, 0]);
        set(&mut mcu, CTLR, RELOAD);
        resets_after(&mut mcu, LSI_PERIOD * (10 * divider), LSI_PERIOD * 2);
    }
}

/// RM section 4.3.4: PVU and RVU are set until the update is complete, "up to 5
/// LSI cycles".
#[test]
fn the_status_register_shows_the_updates_until_they_complete() {
    let mut mcu = chip();
    set(&mut mcu, CTLR, START);
    wait(&mut mcu, LSI_START + LSI_PERIOD * 10);
    set_up(&mut mcu, 0b011, 100);
    assert_eq!(read(&mut mcu, STATR), RVU | PVU);
    wait(&mut mcu, LSI_PERIOD * 4 - Time::from_us(3));
    assert_eq!(read(&mut mcu, STATR), RVU | PVU);
    wait(&mut mcu, LSI_PERIOD + Time::from_us(3));
    assert_eq!([STATR, PSCR, RLDR].map(|register| read(&mut mcu, register)), [0, 0b011, 100]);
}

/// RM section 4.3.1: IWDG_PSCR and IWDG_RLDR can be modified after 0x5555.
#[test]
fn the_registers_take_writes_only_after_the_unlock_key() {
    let mut mcu = chip();
    set(&mut mcu, PSCR, 1);
    set(&mut mcu, RLDR, 1);
    assert_eq!(read(&mut mcu, STATR), 0);
}

/// Without 0xAAAA the counter starts from 0xFFF, whatever IWDG_RLDR has.
#[test]
fn the_counter_starts_from_its_reset_value() {
    let mut mcu = chip();
    set_up(&mut mcu, 0, 9);
    set(&mut mcu, CTLR, START);
    resets_after(&mut mcu, LSI_START + Time::from_ms(128), Time::from_us(50));
}

/// WCH's example sets the prescaler and the reload value, writes 0xAAAA, and
/// only then 0xCCCC. RM section 4.3.1 has 0xAAAA load the counter.
#[test]
fn a_reload_before_the_start_is_what_the_counter_starts_from() {
    let mut mcu = chip();
    set_up(&mut mcu, 0b011, 99);
    set(&mut mcu, CTLR, RELOAD);
    set(&mut mcu, CTLR, START);
    // Until the new prescaler works, the counter may step once.
    let step = LSI_PERIOD * 32;
    resets_after(&mut mcu, LSI_START + step * 100, step + LSI_PERIOD * 5);
}

/// RM section 4.2.1: 0xAAAA "to prevent a system reset from occurring".
#[test]
fn feeding_the_watchdog_in_time_keeps_the_chip_running() {
    let mut mcu = chip();
    set(&mut mcu, CTLR, START);
    for _ in 0..4 {
        wait(&mut mcu, Time::from_ms(100));
        set(&mut mcu, CTLR, RELOAD);
    }
    resets_after(&mut mcu, Time::from_ms(128), LSI_PERIOD * 2);
}

/// RM table 16-4: with IWDGSW at 0, the hardware starts the IWDG. RM section
/// 3.3.5.3: the LSI is then "forced on and cannot be turned off".
#[test]
fn a_hardware_watchdog_runs_from_reset() {
    let mut mcu = chip_of(Config::new(device()).option("IWDGSW", 0));
    wait(&mut mcu, Time::from_us(100));
    set(&mut mcu, RCC_RSTSCKR, 0);
    assert_eq!(read(&mut mcu, RCC_RSTSCKR) & LSIRDY, LSIRDY);
    resets_after(&mut mcu, LSI_START + Time::from_ms(128), Time::from_us(200));
}

/// RM table 4-1 has registers of 16 bits, and section 4.3.2 reserved bits.
#[test]
fn bytes_and_reserved_bits_are_refused() {
    let mut mcu = chip();
    assert_eq!(mcu.read(RLDR, Size::Half), Ok(0xFFF));
    assert!(mcu.read(RLDR, Size::Byte).is_err());
    set(&mut mcu, CTLR, UNLOCK);
    refused(&mut mcu, PSCR, 1 << 3, "reserved bit");
    refused(&mut mcu, RLDR, 1 << 12, "reserved bit");
}
