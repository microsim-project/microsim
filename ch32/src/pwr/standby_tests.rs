//! Tests of Standby mode against the CH32V003 Reference Manual V1.9 ("RM") and
//! the CH32V003 Datasheet V1.8 ("DS").

use microsim_core::Fault;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_stm32::iwdg::{START, UNLOCK};

use super::{AWUEN, PDDS, PVDE, reg};
use crate::ch32v003::{Config, Standalone, device};
use crate::testing::*;

const PWR: u32 = 0x4000_7000;
const RCC_AHBPCENR: u32 = 0x4002_1014;
const RCC_APB1PCENR: u32 = 0x4002_101C;
const RCC_RSTSCKR: u32 = 0x4002_1024;
const LPWRRSTF: u32 = 1 << 31;
const IWDGRSTF: u32 = 1 << 29;
const TIM2: u32 = 0x4000_0000;
const TIM_CNT: u32 = TIM2 + 0x24;
// EXTI's registers, RM section 6.5.1.
const INTENR: u32 = EXTI;
const EVENR: u32 = EXTI + 0x04;
const RTENR: u32 = EXTI + 0x08;
const FTENR: u32 = EXTI + 0x0C;
const SWIEVR: u32 = EXTI + 0x10;

const RAM: u32 = 0x2000_0000;
/// The program sleeps once this word is not 0.
const GO: u32 = RAM;
/// What it writes to PFIC_SCTLR before.
const SCTLR: u32 = RAM + 4;

const SLEEPDEEP: u32 = 1 << 2;
const WFITOWFE: u32 = 1 << 3;

/// Registers of the program: how often it went on after WFI, how often the
/// handler ran, and SysTick's count before the last sleep and after it.
const WAKES: usize = 8;
const HANDLED: usize = 9;
const BEFORE: usize = 14;
const AFTER: usize = 15;

/// The program sleeps each time the test sets [`GO`]. The interrupts of EXTI's
/// lines 0 to 7 and of the automatic wake-up are on, and SysTick counts HCLK.
const PROGRAM: &[u8] = asm!(
    "
    la a1, handler
    csrw mtvec, a1
    lui a2, 0xe000e
    lui a1, 0x300
    sw a1, 0x100(a2)
    csrsi mstatus, 8
    lui a2, 0xe000f
    li a1, 5
    sw a1, 0(a2)
    lui a0, 0x20000
    again:
    lw a1, 0(a0)
    beqz a1, again
    sw zero, 0(a0)
    lw a1, 4(a0)
    sw a1, -0x2f0(a2)
    lw a4, 8(a2)
    wfi
    lw a5, 8(a2)
    addi s0, s0, 1
    j again
    .balign 4
    handler:
    li a3, 0x40010400
    lw a1, 0x14(a3)
    sw a1, 0x14(a3)
    addi s1, s1, 1
    mret
    "
);

/// DS table 3-13.
const WAKE_UP: Time = Time::from_us(200);

/// The chip `config` with the program, the clocks of the ports, AFIO, TIM2 and
/// PWR on, and PDDS set.
fn chip_with(config: Config) -> Standalone {
    let mut mcu = chip_of(config);
    mcu.volts_set(3.3);
    mcu.load(&elf_parse(PROGRAM, EM_RISCV).unwrap()).unwrap();
    set(&mut mcu, RCC_APB1PCENR, 1 << 28 | 1);
    set(&mut mcu, PWR + reg::CTLR, PDDS);
    set(&mut mcu, SCTLR, SLEEPDEEP | WFITOWFE);
    wait(&mut mcu, Time::from_us(50));
    mcu
}

fn standby_chip() -> Standalone {
    chip_with(Config::new(device()))
}

/// The chip with a falling edge of PC2 as an event of EXTI, and the driver on
/// it, which is high.
fn chip_with_pin(mask: u32) -> (Standalone, DriverId) {
    let mut mcu = standby_chip();
    let pin = bench(&mut mcu, "PC2");
    mcu.drive(pin, Drive::High);
    set(&mut mcu, AFIO_EXTICR, 0b10 << 4);
    set(&mut mcu, mask, 1 << 2);
    set(&mut mcu, FTENR, 1 << 2);
    (mcu, pin)
}

/// Have the program go to sleep, and give it the time.
#[track_caller]
fn sleep(mcu: &mut Standalone) {
    set(mcu, GO, 1);
    wait(mcu, Time::from_us(20));
    assert!(mcu.cpu.sleeping());
}

/// Run until the program has woken for the `times`th time, and return how long
/// that took, to 1 us.
#[track_caller]
fn wake_wait(mcu: &mut Standalone, times: u32, at_most: Time) -> Time {
    let start = mcu.now();
    while mcu.cpu.x(WAKES) < times {
        assert!(mcu.now() < start + at_most, "no wake-up in {at_most:?}");
        wait(mcu, Time::from_us(1));
    }
    mcu.now() - start
}

/// The fault of going to sleep now.
#[track_caller]
fn sleep_fault(mcu: &mut Standalone) -> String {
    set(mcu, GO, 1);
    let until = mcu.now() + Time::from_us(50);
    let fault: Fault = mcu.run_until(until).expect_err("the chip went to sleep");
    fault.to_string()
}

/// RM section 2.3.3: "Any external interrupt/event" ends it. DS table 3-13: it
/// takes 200 us. The interrupt's handler runs first (RM section 2.3.1).
#[test]
fn an_edge_of_exti_wakes_the_chip_200_us_later() {
    for (mask, sctlr, handled) in [(EVENR, SLEEPDEEP | WFITOWFE, 0), (INTENR, SLEEPDEEP, 1)] {
        let (mut mcu, pin) = chip_with_pin(mask);
        set(&mut mcu, SCTLR, sctlr);
        sleep(&mut mcu);
        wait(&mut mcu, Time::from_ms(10));
        assert_eq!(mcu.cpu.x(WAKES), 0);
        mcu.drive(pin, Drive::Low);
        let took = wake_wait(&mut mcu, 1, Time::from_ms(1));
        assert!((WAKE_UP..WAKE_UP + Time::from_us(12)).contains(&took), "{took:?}");
        assert_eq!(mcu.cpu.x(HANDLED), handled);
    }
}

/// The wake-up time is a parameter of the chip.
#[test]
fn the_wake_up_time_can_be_set() {
    let config = Config::new(device()).param_force("tWUSTDBY", Time::from_us(500)).unwrap();
    let mut mcu = chip_with(config);
    set(&mut mcu, EVENR, 1 << 9);
    set(&mut mcu, FTENR, 1 << 9);
    awu_start(&mut mcu, 2);
    set(&mut mcu, GO, 1);
    let took = wake_wait(&mut mcu, 1, Time::from_ms(3));
    // 16 periods of the LSI, and half of one.
    let expected = Time::from_us(125 + 4 + 500);
    assert!(
        (expected - Time::from_us(2)..expected + Time::from_us(12)).contains(&took),
        "{took:?}"
    );
}

/// RM section 2.3.3: the "high frequency clock (HSE/HSI/PLL) domain" is off,
/// "the SRAM and register contents held, and the I/O pin state held". So the
/// timer and SysTick stand still.
#[test]
fn hclk_stands_still_and_the_pins_hold() {
    let (mut mcu, pin) = chip_with_pin(EVENR);
    pins_set_up(&mut mcu, GPIOC, &[0], 0b0001);
    set(&mut mcu, GPIOC + 0x0C, 1);
    // CEN.
    set(&mut mcu, TIM2, 1);
    sleep(&mut mcu);
    let before = read(&mut mcu, TIM_CNT);
    wait(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, TIM_CNT), before);
    assert_eq!(level(&mcu, "PC0"), Level::High);
    mcu.drive(pin, Drive::Low);
    wake_wait(&mut mcu, 1, Time::from_ms(1));
    // HCLK is 8 MHz.
    let counted = read(&mut mcu, TIM_CNT) - before;
    assert!((1..200).contains(&counted), "{counted}");
    let ticks = mcu.cpu.x(AFTER) - mcu.cpu.x(BEFORE);
    assert!(ticks < 20, "{ticks}");
}

/// RM section 2.3.3: "the HSI is called the default system clock". RM section
/// 3.4.1: hardware clears HSEON and PLLON, and sets HSION.
#[test]
fn the_chip_wakes_on_the_hsi_without_the_hse_and_the_pll() {
    let (mut mcu, pin) = chip_with_pin(EVENR);
    crystal_add(&mut mcu, 24 * MHZ);
    set(&mut mcu, AFIO_PCFR1, 1 << 15);
    let ctlr = read(&mut mcu, RCC_CTLR);
    set(&mut mcu, RCC_CTLR, ctlr | 1 << 16);
    wait(&mut mcu, Time::from_ms(3));
    set(&mut mcu, RCC_CFGR0, 1 << 16);
    set(&mut mcu, RCC_CTLR, ctlr | 1 << 16 | 1 << 24);
    wait(&mut mcu, Time::from_us(200));
    set(&mut mcu, FLASH_ACTLR, 1);
    set(&mut mcu, RCC_CFGR0, 1 << 16 | 0b10);
    assert_eq!(mcu.chip.clock().hz(), 48 * MHZ);
    sleep(&mut mcu);
    mcu.drive(pin, Drive::Low);
    let took = wake_wait(&mut mcu, 1, Time::from_ms(1));
    assert!((WAKE_UP..WAKE_UP + Time::from_us(5)).contains(&took), "{took:?}");
    assert_eq!(read(&mut mcu, RCC_CTLR), ctlr);
    assert_eq!(read(&mut mcu, RCC_CFGR0), 1 << 16);
    assert_eq!(mcu.chip.clock().hz(), 24 * MHZ);
    // Firmware can start them again.
    set(&mut mcu, RCC_CTLR, ctlr | 1 << 16);
    wait(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, RCC_CTLR), ctlr | 0b11 << 16);
}

/// Start the LSI, and the automatic wake-up after 16 counts of the LSI over
/// 2^(`prescaler` - 1).
fn awu_start(mcu: &mut Standalone, prescaler: u32) {
    set(mcu, RCC_RSTSCKR, 1);
    wait(mcu, Time::from_us(81));
    set(mcu, PWR + reg::AWUPSC, prescaler - 1);
    set(mcu, PWR + reg::AWUWR, 15);
    set(mcu, PWR + reg::AWUCSR, AWUEN);
}

/// RM section 2.3.4: the automatic wake-up counts the LSI, which runs on, and
/// wakes the chip periodically.
#[test]
fn the_automatic_wake_up_ends_standby_mode_time_and_again() {
    let mut mcu = standby_chip();
    set(&mut mcu, EVENR, 1 << 9);
    set(&mut mcu, FTENR, 1 << 9);
    // The LSI over 64, 500 us a count.
    awu_start(&mut mcu, 8);
    let start = mcu.now();
    for times in 1..=3 {
        set(&mut mcu, GO, 1);
        wake_wait(&mut mcu, times, Time::from_ms(9));
        let took = mcu.now() - start;
        let expected = Time::from_ms(8 * u64::from(times)) + WAKE_UP;
        let window = expected..expected + Time::from_us(20);
        assert!(window.contains(&took), "{times}: {took:?}");
    }
}

/// RM section 2.2.2: the PVD's output is on EXTI line 8.
#[test]
fn the_voltage_detector_ends_standby_mode() {
    let mut mcu = standby_chip();
    // PLS 1: PVD0 rises as VDD falls below 2.9 V.
    set(&mut mcu, PWR + reg::CTLR, PDDS | PVDE | 1 << 5);
    set(&mut mcu, EVENR, 1 << 8);
    set(&mut mcu, RTENR, 1 << 8);
    sleep(&mut mcu);
    mcu.volts_set(2.75);
    wake_wait(&mut mcu, 1, Time::from_ms(1));
}

/// RM section 2.3.3: the IWDG works in Standby mode, and its reset ends it.
#[test]
fn the_watchdog_resets_a_chip_in_standby_mode() {
    let mut mcu = standby_chip();
    set(&mut mcu, 0x4000_3000, UNLOCK);
    set(&mut mcu, 0x4000_3000, START);
    set(&mut mcu, TIM2, 1);
    sleep(&mut mcu);
    wait(&mut mcu, Time::from_ms(127));
    assert_eq!(read(&mut mcu, RCC_RSTSCKR) & IWDGRSTF, 0);
    wait(&mut mcu, Time::from_ms(2));
    assert_eq!(read(&mut mcu, RCC_RSTSCKR) & IWDGRSTF, IWDGRSTF);
    // HCLK runs again.
    set(&mut mcu, RCC_APB1PCENR, 1);
    set(&mut mcu, TIM2, 1);
    wait(&mut mcu, Time::from_us(10));
    assert_ne!(read(&mut mcu, TIM_CNT), 0);
}

/// RM table 16-4: with STANDYRST at 0, the chip "generates a system reset when
/// entering Standby mode". RM section 3.4.9 has the flag.
#[test]
fn standyrst_at_0_resets_the_chip_instead() {
    let mut mcu = chip_with(Config::new(device()).option("STANDYRST", 0));
    assert_eq!(read(&mut mcu, RCC_RSTSCKR) & LPWRRSTF, 0);
    set(&mut mcu, GO, 1);
    wait(&mut mcu, Time::from_us(50));
    assert_eq!(read(&mut mcu, RCC_RSTSCKR) & LPWRRSTF, LPWRRSTF);
    assert_eq!(read(&mut mcu, RCC_APB1PCENR), 0);
    assert!(!mcu.cpu.sleeping());
}

/// What the documents leave open, or what the model does not have.
#[test]
fn what_standby_mode_would_cut_short_is_a_fault() {
    let mut mcu = standby_chip();
    set(&mut mcu, PWR + reg::CTLR, 0);
    let fault = sleep_fault(&mut mcu);
    assert!(fault.contains("PDDS clear"), "{fault}");

    let mut mcu = standby_chip();
    // The PVD's line, whose interrupt the program leaves off in the PFIC.
    set(&mut mcu, INTENR, 1 << 8);
    set(&mut mcu, SWIEVR, 1 << 8);
    let fault = sleep_fault(&mut mcu);
    assert!(fault.contains("a line of EXTI pending"), "{fault}");

    let mut mcu = standby_chip();
    let apb2 = read(&mut mcu, RCC_APB2PCENR);
    set(&mut mcu, RCC_APB2PCENR, apb2 | 1 << 9);
    // ADON, the longest sampling, and SWSTART: 63 us.
    set(&mut mcu, 0x4001_2408, 1);
    wait(&mut mcu, Time::from_us(10));
    set(&mut mcu, 0x4001_2410, 0b111);
    set(&mut mcu, 0x4001_2408, 1 | 0b111 << 17 | 1 << 20);
    set(&mut mcu, 0x4001_2408, 1 | 0b111 << 17 | 1 << 20 | 1 << 22);
    let fault = sleep_fault(&mut mcu);
    assert!(fault.contains("while the ADC converts or calibrates"), "{fault}");

    let mut mcu = standby_chip();
    let apb2 = read(&mut mcu, RCC_APB2PCENR);
    set(&mut mcu, RCC_APB2PCENR, apb2 | 1 << 9);
    // ADON, and EXTTRIG with EXTSEL at 110, which is PD3 or PC2.
    let pin = bench(&mut mcu, "PD3");
    mcu.drive(pin, Drive::Low);
    set(&mut mcu, 0x4001_2408, 1 | 0b111 << 17 | 1 << 20);
    set(&mut mcu, 0x4001_2408, 1 | 0b110 << 17 | 1 << 20);
    let fault = sleep_fault(&mut mcu);
    assert!(fault.contains("which a pin triggers"), "{fault}");

    let mut mcu = standby_chip();
    // HSERDYIE.
    crystal_add(&mut mcu, 24 * MHZ);
    set(&mut mcu, AFIO_PCFR1, 1 << 15);
    set(&mut mcu, 0x4002_1008, 1 << 11);
    let ctlr = read(&mut mcu, RCC_CTLR);
    set(&mut mcu, RCC_CTLR, ctlr | 1 << 16);
    let fault = sleep_fault(&mut mcu);
    assert!(fault.contains("before a clock is ready"), "{fault}");

    let mut mcu = standby_chip();
    let cfgr0 = read(&mut mcu, RCC_CFGR0);
    set(&mut mcu, RCC_CFGR0, cfgr0 | 0b100 << 24);
    let fault = sleep_fault(&mut mcu);
    assert!(fault.contains("a clock on the output MCO"), "{fault}");

    let mut mcu = standby_chip();
    for pad in ["PA1", "PA2"] {
        let pin = bench(&mut mcu, pad);
        mcu.drive(pin, Drive::Low);
    }
    set(&mut mcu, 0x4002_3800, 1 << 16);
    let fault = sleep_fault(&mut mcu);
    assert!(fault.contains("the operational amplifier on"), "{fault}");
}

/// RM section 2.3.3: the chip waits for the flash. The model refuses that. The
/// program runs from the SRAM, as the core would wait for the flash itself.
#[test]
fn standby_mode_during_a_flash_operation_is_a_fault() {
    let mut mcu = standby_chip();
    let start = RAM + 0x100;
    let mut segments = elf_parse(PROGRAM, EM_RISCV).unwrap();
    segments.iter_mut().for_each(|segment| segment.addr += start);
    mcu.load(&segments).unwrap();
    mcu.cpu.pc = start;
    wait(&mut mcu, Time::from_us(50));
    for value in [0x4567_0123, 0xCDEF_89AB] {
        set(&mut mcu, 0x4002_2004, value);
    }
    // PER, FLASH_ADDR and STRT.
    set(&mut mcu, 0x4002_2010, 1 << 1);
    set(&mut mcu, 0x4002_2014, 0x0800_3C00);
    set(&mut mcu, 0x4002_2010, 1 << 1 | 1 << 6);
    let fault = sleep_fault(&mut mcu);
    assert!(fault.contains("BSY"), "{fault}");
}

/// RM section 3.4.6: SRAMEN is for Sleep mode, which a WFI without SLEEPDEEP
/// enters, and the SRAM is there again as the core runs.
#[test]
fn sleep_mode_with_sramen_clear_keeps_the_sram() {
    let (mut mcu, pin) = chip_with_pin(EVENR);
    set(&mut mcu, RCC_AHBPCENR, 0);
    set(&mut mcu, SCTLR, WFITOWFE);
    set(&mut mcu, RAM + 8, 0x1234_5678);
    sleep(&mut mcu);
    mcu.drive(pin, Drive::Low);
    wake_wait(&mut mcu, 1, Time::from_us(5));
    assert_eq!(mcu.read(RAM + 8, Size::Word), Ok(0x1234_5678));
}
