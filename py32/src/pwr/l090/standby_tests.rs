//! Tests of the PY32L090's Standby mode against its Reference Manual (Chinese)
//! V0.2 ("RM"), the PY32T090 Reference Manual V0.3 and the PY32L090 Datasheet
//! V1.4 ("DS").

use microsim_core::sim::net::Level;

use super::testing::*;
use super::*;
use crate::testing::{Bench, RCC_APBENR1, crystal_add};
use crate::{Config, py32l090};

const CR3: u32 = PWR + reg::CR3;
const CR4: u32 = PWR + reg::CR4;
const SR: u32 = PWR + reg::SR;
const SCR: u32 = PWR + reg::SCR;
/// WKUP4, PA1: RM section 5.4.3.
const WKUP4: u32 = 1 << 4;
const PWREN: u32 = 1 << 28;

/// A chip whose deep sleep is Standby mode, as Puya's HAL has it, which PA1
/// wakes.
fn standby() -> Asleep {
    let mut b = bench();
    b.set(EXTI, 0).set(CR3, WKUP4).cr1(0, LPMS_STANDBY | DLPR);
    b
}

/// The registers of PWR after the chip has woken.
fn registers<const N: usize>(b: &mut Asleep, registers: [u32; N]) -> [u32; N] {
    b.modify(RCC_APBENR1, 0, PWREN);
    registers.map(|register| b.read(register))
}

/// DS table 5-17: 25 us, or 230 us with the option bytes loaded again, which is
/// LD_EN. RM section 5.4.1: STDBY_MRRDY_WAIT adds 5, 10 or 20 us.
#[test]
fn a_wake_up_pin_wakes_the_chip_in_the_datasheets_time() {
    for (cr3, wait, us) in
        [(0, 0, 25), (LD_EN, 0, 230), (0, 0b01, 30), (0, 0b10, 35), (0, 0b11, 45)]
    {
        let mut b = standby();
        b.set(CR3, WKUP4 | cr3).cr1(0, LPMS_STANDBY | DLPR | wait << 26);
        b.sleep().after(Time::from_ms(5));
        assert_eq!(b.level("PB5"), Level::Floating, "the chip is in Standby mode");
        let took = b.wake(Time::from_us(300));
        // The firmware sets PB5 up in its first 15 instructions.
        let expected = Time::from_us(us);
        assert!((expected..=expected + Time::from_us(5)).contains(&took), "{took:?}");
    }
}

/// RM sections 5.4.1 to 5.4.14: PWR_CR1 and PWR_CR2 are reset, and the others
/// are not. SBF, bit 8, and the pin's WUF4 are set.
#[test]
fn pwr_keeps_the_registers_whose_descriptions_say_so() {
    let mut b = standby();
    let kept = [(CR3, WKUP4 | APC), (PWR + 0x28, 1 << 7), (PWR + 0x2C, 1 << 8)];
    for (register, value) in kept {
        b.set(register, value);
    }
    b.set(PWR + reg::CR2, 0b011 << 4).set(SCR, VCC_PORF).sleep();
    assert_eq!([b.level("PB7"), b.level("PB8")], [Level::High, Level::Low]);
    b.wake(Time::from_us(50));
    let values = registers(&mut b, [PWR + reg::CR1, PWR + reg::CR2, SR]);
    assert_eq!(values, [CR1_RESET, 0, MR_RDY | SBF | WKUP4]);
    for (register, value) in kept {
        assert_eq!(b.read(register), value, "{register:#x}");
    }
    b.set(SCR, SBF | WKUP4);
    assert_eq!(b.read(SR), MR_RDY);
}

/// RM section 5.4.4: WPx at 01 wakes by a falling edge, and at 00 by a rising
/// one.
#[test]
fn wpx_selects_the_edge() {
    let mut b = standby();
    b.mcu.drive(b.pa1, Drive::High);
    b.after(Time::from_us(1)).set(CR4, 0b01 << 8).set(SCR, 0xFF).sleep().after(Time::from_ms(1));
    b.mcu.drive(b.pa1, Drive::Low);
    b.after(Time::from_us(50));
    assert_eq!(b.level("PB5"), Level::High, "the chip runs");

    let mut b = standby();
    b.mcu.drive(b.pa1, Drive::High);
    b.after(Time::from_us(1)).set(SCR, 0xFF).sleep();
    b.mcu.drive(b.pa1, Drive::Low);
    b.after(Time::from_ms(1));
    assert_eq!(b.level("PB5"), Level::Floating, "the chip sleeps on");
    b.wake(Time::from_us(50));
}

/// RM table 5-3, note 14, and section 5.4.3: SRAM1 keeps what it holds unless
/// SRAM1PDSTD is set. SRAM2 does not.
#[test]
fn sram1_keeps_what_it_holds_unless_sram1pdstd_is_set() {
    for (cr3, kept) in [(0, [true, false]), (SRAM1PDSTD, [false, false])] {
        let mut b = standby();
        let words = [0x2000_1FFC, 0x2000_2000];
        for word in words {
            b.set(word, 0x1234_5678);
        }
        b.set(CR3, WKUP4 | cr3).sleep().wake(Time::from_us(50));
        let held = words.map(|word| b.mcu.read(word, Size::Word) == Ok(0x1234_5678));
        assert_eq!(held, kept, "{cr3:#x}");
    }
}

/// RM table 5-4: NRST ends Standby mode, and section 5.4.5 has PINRST_WUF, bit
/// 13, for it. Section 6.1.3: the chip does not drive NRST low itself.
#[test]
fn nrst_wakes_the_chip_and_sets_its_flag() {
    let mut b = standby();
    b.sleep();
    b.mcu.drive(b.nrst, Drive::Low);
    b.after(Time::from_us(100));
    b.mcu.drive(b.nrst, Drive::HighZ);
    b.after(Time::from_ms(1));
    assert_eq!(b.level("PB5"), Level::High, "the chip runs");
    assert_eq!(registers(&mut b, [SR]), [VCC_PORF | MR_RDY | SBF | PINRST_WUF]);

    let mut b = standby();
    b.sleep().wake(Time::from_us(50));
    let nrst = b.mcu.pad("PD13").unwrap();
    assert!(b.mcu.nets().history(nrst).iter().all(|&(_, to)| to != Level::Low));
}

/// RM tables 5-3 and 5-4: the LSI and the LSE run on, and RCC_BDCR is in the
/// backup domain. The chip wakes on the HSI, whatever clocked it before.
#[test]
fn the_low_speed_clocks_run_on_and_the_chip_wakes_on_the_hsi() {
    for low_power_run in [false, true] {
        let mut b = bench();
        let ends = ["PA6", "PA7"].map(|pad| b.mcu.pad(pad).unwrap());
        crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 32_768, Some(Time::from_ms(1)));
        b.cr1(0, DBP).modify(RCC_BDCR, 0b1111 << 10, 0b0101 << 10 | 1 << 26);
        b.after(Time::from_ms(200));
        let bdcr = b.read(RCC_BDCR);
        // LSERDY and LSIRDY.
        assert_eq!(bdcr & (1 << 1 | 1 << 27), 1 << 1 | 1 << 27);
        if low_power_run {
            b.low_power_run();
        }
        b.set(CR3, WKUP4).cr1(0, LPMS_STANDBY | DLPR).sleep().wake(Time::from_us(50));
        assert_eq!(b.read(RCC_BDCR), bdcr);
        assert_eq!((b.mcu.chip.clock().hz(), b.read(RCC_CFGR)), (8_000_000, 0));
    }
}

/// RM section 5.4.6: with PD13 as NRST, PU13 has to be set. Table 5-4: the HSI
/// has to be on. What the model does not know is a wake-up pin's flag.
#[test]
fn what_standby_mode_cannot_follow_is_refused() {
    let mut b = standby();
    b.set(PWR + reg::PUCRD, 0);
    assert!(b.refused().contains("PU13 clear"));
    let mut b = standby();
    b.mcu.drive(b.pa1, Drive::High);
    b.after(Time::from_us(1));
    assert_eq!(b.read(SR) & 0xFF, WKUP4);
    assert!(b.refused().contains("the flag of a wake-up pin"));
    // As a GPIO pin, PD13 needs no pull-up.
    let mut b = on(Config::new(py32l090::device()).option("NRST_MODE", 1));
    b.set(CR3, WKUP4).cr1(0, LPMS_STANDBY | DLPR).set(PWR + reg::PUCRD, 0);
    b.sleep().wake(Time::from_us(50));
}

/// The QFN32_K1 package has no PC5 and no PC10: DS table 3-2.
#[test]
fn a_wake_up_pin_without_a_pad_is_refused() {
    let chip = py32l090::part("PY32L090K1BU7").unwrap();
    let config = Config::new(Box::leak(Box::new(chip)));
    let text = Bench::with(config, PWR).enable(RCC_APBENR1, PWREN).refused(reg::CR3, 1 << 1);
    assert!(text.contains("a wake-up pin that the package does not have"), "{text}");
}
