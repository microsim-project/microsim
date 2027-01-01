//! The random number generator, and the SAR ADC as its source of noise. TRM 1.4
//! chapter 24 and section 34.2.

use std::collections::BTreeSet;

use microsim_esp::esp32c3::Standalone;

use crate::chip::{Bus, assert_refuses, idle};

/// RNG_DATA_REG (register 24.1).
const RNG_DATA: u32 = 0x6002_60B0;

const APB_SARADC: u32 = 0x6004_0000;
const CTRL: u32 = APB_SARADC;
const CTRL2: u32 = APB_SARADC + 0x04;
const SAR_PATT_TAB1: u32 = APB_SARADC + 0x18;
const ONETIME_SAMPLE: u32 = APB_SARADC + 0x20;
const DATA_STATUS_1: u32 = APB_SARADC + 0x2C;
const TSENS_CTRL: u32 = APB_SARADC + 0x58;

const CTRL_RESET: u32 = 0x4003_8240;
const CTRL2_RESET: u32 = 0x0000_A1FE;
const TIMER_EN: u32 = 1 << 24;

const PERIP_CLK_EN0: u32 = 0x600C_0010;
const ENABLES: u32 = 0xF9C1_E06F;
const SARADC_CLK: u32 = 1 << 28;

/// A chip whose SAR ADC has no clock: it has one after a reset (register 16.3).
fn clock_off() -> Standalone {
    let mut mcu = idle();
    mcu.set(PERIP_CLK_EN0, ENABLES & !SARADC_CLK);
    mcu
}

/// Section 24.3: every read gives another number.
#[test]
fn every_read_gives_another_random_number() {
    let mut mcu = idle();
    let numbers: BTreeSet<_> = (0..100).map(|_| mcu.get(RNG_DATA)).collect();
    assert_eq!(numbers.len(), 100);
    assert_refuses(mcu.try_set(RNG_DATA, 0), "a write to a read-only register");
}

#[test]
fn a_run_gives_the_same_random_numbers_again() {
    let numbers = || {
        let mut mcu = idle();
        [0; 4].map(|_| mcu.get(RNG_DATA))
    };
    assert_eq!(numbers(), numbers());
}

/// Chapter 24 has no other register, and the rest of APB_CTRL has no chapter.
#[test]
fn the_other_registers_of_apb_ctrl_are_a_fault() {
    assert_refuses(idle().try_get(0x6002_6000), "SYSCLK_CONF");
}

/// ESP-IDF v5.5.2's `bootloader_random_enable`: the pattern table has a channel
/// of the ADC2 that is no pin. Table 34.2-1 has channel 0 as its only one.
#[test]
fn a_scan_of_a_channel_inside_the_chip_runs() {
    let mut mcu = idle();
    mcu.set(CTRL, CTRL_RESET & !(7 << 15));
    mcu.set(SAR_PATT_TAB1, 0x9C_FFFF);
    mcu.set(CTRL2, CTRL2_RESET | TIMER_EN);
    assert_eq!(mcu.get(CTRL2), CTRL2_RESET | TIMER_EN);
}

/// Table 34.2-1: channels 0 to 4 of ADC1 and channel 0 of ADC2 are pins. An
/// entry has the ADC in bit 5 and the channel in bits 4 to 2 (figure 34.2-5).
#[test]
fn a_scan_of_a_pin_is_a_fault() {
    for (entry, is_pin) in
        [(0, true), (4 << 2 | 3, true), (5 << 2, false), (1 << 5, true), (1 << 5 | 1 << 2, false)]
    {
        let mut mcu = idle();
        mcu.set(CTRL, CTRL_RESET & !(7 << 15));
        mcu.set(SAR_PATT_TAB1, entry << 18 | 0x3_FFFF);
        let started = mcu.try_set(CTRL2, CTRL2_RESET | TIMER_EN);
        if is_pin {
            assert_refuses(started, "a scan of pins by the SAR ADC");
        } else {
            started.unwrap();
        }
    }
}

/// Section 34.2.3.6: the entries up to APB_SARADC_SAR_PATT_LEN are used.
#[test]
fn a_scan_uses_the_entries_up_to_the_length_of_the_table() {
    for (length, is_pin) in [(0, false), (1, true)] {
        let mut mcu = idle();
        mcu.set(SAR_PATT_TAB1, 0x9C_0FFF);
        mcu.set(CTRL, CTRL_RESET & !(7 << 15) | length << 15);
        let started = mcu.try_set(CTRL2, CTRL2_RESET | TIMER_EN);
        assert_eq!(started.is_err(), is_pin, "{length}");
    }
}

#[test]
fn a_measurement_is_a_fault() {
    assert_refuses(idle().try_set(ONETIME_SAMPLE, 1 << 29), "ONETIME_SAMPLE");
    assert_refuses(idle().try_get(DATA_STATUS_1), "1_DATA_STATUS");
    assert_refuses(idle().try_set(CTRL, CTRL_RESET | 3), "the SAR ADC started by software");
    // Register 34.20.
    assert_eq!(idle().get(TSENS_CTRL), 0x1_8000);
    assert_refuses(idle().try_set(TSENS_CTRL, 1 << 22), "the temperature sensor");
}

/// ESP-IDF v6.1's `bootloader_random_disable` does this.
#[test]
fn an_access_to_the_sar_adc_without_its_clock_does_nothing() {
    let mut mcu = clock_off();
    assert_eq!(mcu.get(CTRL2), 0);
    mcu.set(CTRL2, 0);
    mcu.set(PERIP_CLK_EN0, ENABLES | SARADC_CLK);
    assert_eq!(mcu.get(CTRL2), CTRL2_RESET);
}
