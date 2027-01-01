//! Tests of the PY32L090's Stop modes against its Reference Manual (Chinese)
//! V0.2 ("RM") and Datasheet V1.4 ("DS").

use microsim_core::sim::net::Level;

use super::testing::*;
use super::*;
use crate::testing::crystal_add;

/// The edge through EXTI and the firmware's first instruction, at 8 MHz and at
/// 2 MHz.
const REACTION: Time = Time::from_us(1);
const SLOW_REACTION: Time = Time::from_us(4);

/// RM table 5-4: from run mode, the chip wakes on the HSI. DS table 5-17, with
/// note 4's settings: 11 us from Stop 0 and Stop 1 and 12 us from Stop 2 and
/// Stop 3 with the low-power regulator, and 22 us and 23 us with the deep one.
#[test]
fn a_pin_wakes_the_chip_from_each_stop_mode_in_the_datasheets_time() {
    for (mode, [low, deep]) in [(1, [11, 22]), (2, [11, 22]), (3, [12, 23]), (4, [12, 23])] {
        for (clear, bits, us) in [(0, LPR, low), (HSION_CTRL, DLPR | 0b01 << 12, deep)] {
            let mut b = bench();
            // As Puya's HAL does: LPMS, then VR_MODE.
            b.cr1(clear, mode | bits & FLS_SLPTIME).cr1(clear, mode | bits);
            b.sleep().after(Time::from_ms(5));
            assert_eq!(b.level("PB5"), Level::Low);
            let took = b.wake(Time::from_us(50));
            let expected = Time::from_us(us);
            assert!((expected..=expected + REACTION).contains(&took), "Stop {mode}: {took:?}");
            assert_eq!(b.read(PWR + reg::CR1), CR1_RESET & !clear | mode | bits);
            assert_eq!(b.mcu.chip.clock().hz(), 8_000_000);
        }
    }
}

/// RM table 5-4: from low-power run mode, the chip wakes on the MSI, in that
/// mode. DS table 5-17: with the low-power regulator, 22 us from Stop 0, 23 us
/// from Stop 1 and 31 us from the others, and 8 us more with the deep one.
#[test]
fn a_stop_mode_leads_back_into_low_power_run_mode() {
    for (mode, us) in [(1, 22), (2, 23), (3, 31), (4, 31)] {
        for (bits, more) in [(LPR, 0), (DLPR | 0b01 << 12, 8)] {
            let mut b = bench();
            b.low_power_run().cr1(0, mode | bits).sleep().after(Time::from_ms(5));
            let took = b.wake(Time::from_us(60));
            let expected = Time::from_us(us + more);
            assert!((expected..=expected + SLOW_REACTION).contains(&took), "{mode}: {took:?}");
            assert_eq!(b.mcu.chip.clock().hz(), 2_000_000);
            // RCC_CR: MSION and MSIRDY, without HSION.
            assert_eq!(b.read(RCC_CR), 1 << 7 | 1 << 9);
            // Still in low-power run mode.
            b.modify(RCC_CR, 0, 1 << 8).after(Time::from_us(5));
            let text = b.mcu.write(RCC_CFGR, Size::Word, 0).unwrap_err().to_string();
            assert!(text.contains("in low-power run mode"), "{text}");
        }
    }
}

/// RM section 5.4.1: FLSSLP_CTRL has the flash wake with the MSI, with
/// FLS_SLPTIME at 11. The model takes the flash's 3 us off.
#[test]
fn flsslp_ctrl_shortens_the_wake_up_into_low_power_run_mode() {
    let mut b = bench();
    b.low_power_run().cr1(0, 1 | LPR | FLSSLP_CTRL | 0b11 << 12).sleep();
    let took = b.wake(Time::from_us(50));
    let expected = Time::from_us(19);
    assert!((expected..=expected + SLOW_REACTION).contains(&took), "{took:?}");
}

/// RM table 5-3: Stop 1 and Stop 3 switch SRAM2 off, from 0x2000_2000, and
/// SRAM1 keeps what it holds.
#[test]
fn stop_1_and_stop_3_lose_sram2() {
    for (mode, kept) in [(1, true), (2, false), (3, true), (4, false)] {
        let mut b = bench();
        let words = [0x2000_1FFC, 0x2000_2000, 0x2000_7FFC];
        for word in words {
            b.set(word, 0x1234_5678);
        }
        b.cr1(0, mode | LPR).sleep().wake(Time::from_us(20));
        let held = words.map(|word| b.mcu.read(word, Size::Word) == Ok(0x1234_5678));
        assert_eq!(held, [true, kept, kept], "Stop {mode}");
    }
}

/// RM table 5-3, note 7: Stop 2 and Stop 3 switch the DMA and the CRC off,
/// among others. RCC, the ports and EXTI keep their registers.
#[test]
fn stop_2_and_stop_3_reset_the_peripherals_that_cannot_wake_the_chip() {
    const CRC_INIT: u32 = 0x4002_3010;
    const DMA_CPAR1: u32 = 0x4002_0010;
    for (mode, kept) in [(1, true), (2, true), (3, false), (4, false)] {
        let mut b = bench();
        // RCC_AHBENR: DMAEN and CRCEN.
        b.modify(0x4002_1038, 0, 1 | 1 << 12);
        b.set(CRC_INIT, 0x1234_5678).set(DMA_CPAR1, 0x4001_2440);
        let before = [CRC_INIT, DMA_CPAR1].map(|addr| b.read(addr));
        b.cr1(0, mode | LPR).sleep().wake(Time::from_us(20));
        let after = [CRC_INIT, DMA_CPAR1].map(|addr| b.read(addr));
        assert_eq!(after, if kept { before } else { [0xFFFF_FFFF, 0] }, "Stop {mode}");
        assert_eq!((b.read(EXTI), b.read(0x4002_1038) & 1), (1 << 1, 1));
    }
}

/// RM table 5-4: the PLL, the HSE, the HSI and the MSI stop, and section 6.4.1
/// has the hardware clear PLLON, HSEON and HSION. The system clock may be any
/// of them before.
#[test]
fn a_stop_mode_stops_the_pll_and_leaves_the_hsi() {
    let mut b = bench();
    // The PLL at 48 MHz from the HSI: RCC_PLLCFGR's PLLMUL at 6.
    b.set(0x4002_2000, 1).set(0x4002_100C, 4 << 2).modify(RCC_CR, 0, 1 << 24 | 1 << 7);
    b.after(Time::from_us(50)).set(RCC_CFGR, 0b010);
    assert_eq!(b.mcu.chip.clock().hz(), 48_000_000);
    b.cr1(0, 1 | LPR).sleep().wake(Time::from_us(20));
    assert_eq!((b.read(RCC_CR), b.read(RCC_CFGR)), (1 << 8 | 1 << 10, 0));
}

/// RM table 5-3: the LSE runs on.
#[test]
fn the_lse_runs_on_in_a_stop_mode() {
    let mut b = bench();
    let ends = ["PA6", "PA7"].map(|pad| b.mcu.pad(pad).unwrap());
    crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 32_768, Some(Time::from_ms(1)));
    b.cr1(0, DBP | 1 | LPR).modify(RCC_BDCR, 0b1111 << 10, 0b0101 << 10);
    b.after(Time::from_ms(200)).sleep().wake(Time::from_us(20));
    // LSERDY.
    assert_ne!(b.read(RCC_BDCR) & 1 << 1, 0);
}
/// What the model does not have, or the manual rules out, is refused on the way
/// into a Stop mode.
#[test]
fn what_a_stop_mode_cannot_follow_is_refused() {
    type Setup = fn(&mut Asleep);
    let cases: [(Setup, &str); 7] = [
        (|_| (), "without a Stop mode or Standby mode"),
        // RM table 5-4: the HSI at 8 MHz, and no HSIDIV, HPRE or PPRE.
        (
            |b| {
                b.modify(RCC_ICSCR, 0, 0b010 << 13).cr1(0, 1);
            },
            "without the HSI on at 8 MHz",
        ),
        (
            |b| {
                b.modify(RCC_CR, 0, 1 << 11).cr1(0, 1);
            },
            "HSIDIV, HPRE or PPRE",
        ),
        (
            |b| {
                b.set(RCC_CFGR, 0b1000 << 8).cr1(0, 1);
            },
            "HSIDIV, HPRE or PPRE",
        ),
        // FLS_SLPTIME at 1 us.
        (
            |b| {
                b.cr1(0, 1 | 0b10 << 12);
            },
            "FLS_SLPTIME",
        ),
        (
            |b| {
                b.low_power_run();
            },
            "without a Stop mode or Standby mode",
        ),
        // MCO with SYSCLK.
        (
            |b| {
                b.set(RCC_CFGR, 0b0001 << 24).cr1(0, 1);
            },
            "MCO",
        ),
    ];
    for (setup, what) in cases {
        let mut b = bench();
        setup(&mut b);
        let text = b.refused();
        assert!(text.contains(what), "{what}: {text}");
    }
}

/// RM table 5-4, note 4: the flags come first.
#[test]
fn deep_sleep_before_the_chip_has_left_low_power_run_mode_is_refused() {
    let mut b = bench();
    b.low_power_run().set(GO, 1);
    while b.level("PB5") == Level::High {
        b.after(Time::from_ns(500));
    }
    b.cr1(0, LPMS_LPRUN).cr1(0, 0);
    let text = b.run(Time::from_us(2)).unwrap_err().to_string();
    assert!(text.contains("before PWR_SR's MR_RDY and LPRUN_RUN_SWF"), "{text}");
}
