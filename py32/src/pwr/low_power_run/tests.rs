//! Tests of low-power run mode against the PY32F032 Reference Manual (Chinese)
//! V0.3 ("RM") and the PY32F032 Datasheet V0.11 ("DS"), on a whole PY32F032.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_loader::{EM_ARM, elf_parse};

use super::super::{F032_CR1_RESET, LPRUN2RUN_RDY, MR_RDY, VR_MODE_DLPR, reg};
use super::*;
use crate::py32f032::{Config, device, part};
use crate::testing::{Bench, RCC_APBENR1, RCC_CFGR, RCC_CSR};

const PWR: u32 = 0x4000_7000;
const RCC_CR: u32 = 0x4002_1000;
const HSION: u32 = 1 << 8;
/// HSIDIV at 4: HSISYS at 2 MHz.
const DIV_4: u32 = 0b010 << 11;
const FLASH: u32 = 0x4002_2000;
const FLASH_CR: u32 = FLASH + 0x14;
const PER: u32 = 1 << 1;

fn write(b: &mut Bench, address: u32, value: u32) {
    b.mcu.write(address, Size::Word, value).unwrap();
}

fn refused(b: &mut Bench, address: u32, value: u32) -> String {
    b.mcu.write(address, Size::Word, value).unwrap_err().to_string()
}

fn later(b: &mut Bench, time: Time) {
    let end = b.mcu.now() + time;
    assert_eq!(b.mcu.advance_to(end), Ok(Stop::Deadline));
}

fn on(chip: &'static crate::Description) -> Bench {
    Bench::with(Config::new(chip), PWR).enable(RCC_APBENR1, 1 << 28)
}

/// The chip in low-power run mode, on the low-power regulator.
fn running() -> Bench {
    let mut b = on(device());
    write(&mut b, RCC_CR, HSION | DIV_4);
    b.set(reg::CR1, F032_CR1_RESET | VR_MODE_LPR | LPRUN);
    b
}

/// RM section 6.4.1: VR_MODE at 01 is the low-power regulator, and LPMS at 001
/// low-power run mode. Section 6.4.3: MR_RDY is 0 on another regulator than the
/// main one. Table 6-3 has the mode with either. Puya's HAL sets VR_MODE first,
/// and its LL example LPMS.
#[test]
fn low_power_run_mode_works_with_either_regulator() {
    for (first, flags) in [(LPRUN, MR_RDY), (VR_MODE_LPR, 0)] {
        let mut b = on(device());
        write(&mut b, RCC_CR, HSION | DIV_4);
        for (step, flags) in [(first, flags), (LPRUN | VR_MODE_LPR, 0)] {
            b.set(reg::CR1, F032_CR1_RESET | step);
            assert_eq!((b.read(reg::CR1), b.read(reg::F032_SR)), (F032_CR1_RESET | step, flags));
        }
    }
}

/// RM section 6.1.1: "the system clock is HSISYS, at 2 MHz at most". HSIDIV at
/// 2 leaves 4 MHz, and the LSI is another clock.
#[test]
fn low_power_run_mode_needs_hsisys_at_2_mhz_or_below() {
    for (cr, taken) in [(0, false), (0b001 << 11, false), (DIV_4, true), (0b111 << 11, true)] {
        for step in [LPRUN, VR_MODE_LPR] {
            let mut b = on(device());
            write(&mut b, RCC_CR, HSION | cr);
            let written = b.mcu.write(PWR, Size::Word, F032_CR1_RESET | step);
            assert_eq!(written.is_ok(), taken, "{cr:#x}");
        }
    }
    let mut b = on(device());
    write(&mut b, RCC_CSR, 1);
    later(&mut b, Time::from_ms(1));
    write(&mut b, RCC_CFGR, 0b011);
    assert!(b.refused(reg::CR1, F032_CR1_RESET | LPRUN).contains("another system clock"));
}

#[test]
fn a_faster_clock_is_refused_in_low_power_run_mode() {
    let mut b = running();
    let text = refused(&mut b, RCC_CR, HSION | 0b001 << 11);
    assert!(text.contains("another system clock"), "{text}");
    write(&mut b, RCC_CR, HSION | 0b011 << 11);
    assert_eq!(b.mcu.chip.clock().hz(), 1_000_000);
}

/// RM section 6.1.1: "version B supports only Sleep and Stop modes".
#[test]
fn version_b_has_no_low_power_run_mode() {
    let mut b = on(Box::leak(Box::new(part("PY32F032K28T7-B").unwrap())));
    write(&mut b, RCC_CR, HSION | DIV_4);
    for step in [LPRUN, VR_MODE_LPR] {
        assert!(b.refused(reg::CR1, F032_CR1_RESET | step).contains("version B"));
    }
}

/// RM table 6-3, note 4: the main regulator, then LPMS, then the wait for
/// MR_RDY and LPRUN2RUN_RDY, and then the faster clock. The times are the
/// model's, as no document has them.
#[test]
fn the_chip_leaves_low_power_run_mode_once_both_flags_are_set() {
    let mut b = running();
    b.set(reg::CR1, F032_CR1_RESET | LPRUN);
    later(&mut b, Time::from_us(1));
    b.set(reg::CR1, F032_CR1_RESET);
    assert_eq!(b.read(reg::F032_SR), 0);
    later(&mut b, Time::from_us(2));
    assert_eq!(b.read(reg::F032_SR), MR_RDY);
    let text = refused(&mut b, RCC_CR, HSION);
    assert!(text.contains("LPRUN2RUN_RDY"), "{text}");
    later(&mut b, Time::from_us(1));
    assert_eq!(b.read(reg::F032_SR), MR_RDY | LPRUN2RUN_RDY);
    write(&mut b, RCC_CR, HSION);
    assert_eq!(b.mcu.chip.clock().hz(), 8_000_000);
}

/// RM section 6.4.3: LPRUN2RUN_RDY is 1 once the chip has left the mode. The
/// model clears it on the way in.
#[test]
fn going_in_again_clears_lprun2run_rdy() {
    let mut b = running();
    b.set(reg::CR1, F032_CR1_RESET);
    later(&mut b, Time::from_us(10));
    assert_ne!(b.read(reg::F032_SR) & LPRUN2RUN_RDY, 0);
    b.set(reg::CR1, F032_CR1_RESET | LPRUN);
    assert_eq!(b.read(reg::F032_SR), MR_RDY);
}

/// The same note: VR_MODE comes before LPMS.
#[test]
fn leaving_before_the_main_regulator_is_selected_is_refused() {
    let mut b = running();
    let text = b.refused(reg::CR1, F032_CR1_RESET | VR_MODE_LPR);
    assert!(text.contains("without the main regulator"), "{text}");
}

/// RM section 4.7.5: PG, PER, SER, MER, UPG, UPER and the start bits "cannot be
/// written in lprun mode".
#[test]
fn flash_crs_operations_ignore_writes_in_low_power_run_mode() {
    let mut b = running();
    for key in [0x4567_0123, 0xCDEF_89AB] {
        write(&mut b, FLASH + 0x08, key);
    }
    let old = b.mcu.read(FLASH_CR, Size::Word).unwrap();
    for bit in [0, 1, 2, 4, 5, 11, 18, 19] {
        write(&mut b, FLASH_CR, old | 1 << bit);
        assert_eq!(b.mcu.read(FLASH_CR, Size::Word), Ok(old), "bit {bit}");
    }
    write(&mut b, FLASH_CR, old | 1 << 24); // EOPIE
    assert_eq!(b.mcu.read(FLASH_CR, Size::Word), Ok(old | 1 << 24));
    b.set(reg::CR1, F032_CR1_RESET);
    later(&mut b, Time::from_us(10));
    write(&mut b, FLASH_CR, old | PER);
    assert_eq!(b.mcu.read(FLASH_CR, Size::Word), Ok(old | PER));
}

/// RM table 6-3: "low-power run mode supports only a power reset, the IWDG's
/// reset and the pin's". The chip starts again at 8 MHz.
#[test]
fn only_three_resets_work_in_low_power_run_mode() {
    for cause in [Reset::PowerOn, Reset::External, Reset::Watchdog] {
        let mut b = running();
        b.mcu.reset(cause).unwrap();
        later(&mut b, Time::from_ms(10));
        assert_eq!(b.mcu.chip.clock().hz(), 8_000_000, "{cause:?}");
        let mut b = b.enable(RCC_APBENR1, 1 << 28);
        assert_eq!((b.read(reg::CR1), b.read(reg::F032_SR)), (F032_CR1_RESET, MR_RDY));
    }
    for cause in [Reset::Software, Reset::WindowWatchdog, Reset::OptionBytes] {
        let mut b = running();
        let reset = b.mcu.reset(cause).map_err(|fault| fault.to_string());
        let end = b.mcu.now() + Time::from_ms(10);
        let run = reset.and_then(|()| b.mcu.advance_to(end).map_err(|fault| fault.to_string()));
        let text = run.unwrap_err();
        assert!(text.contains("in low-power run mode"), "{cause:?}: {text}");
    }
}

/// Goes into deep sleep once the test sets the word at 0x2000_0000, and drives
/// PA5 high after it.
const STOPS: &[u8] = thumb_asm!(
    "
        .word 0x20000800, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0xE000E100   @ NVIC_ISER
        movs r1, #0x20        @ EXTI0_1
        str r1, [r0]
        ldr r0, =0xE000ED10   @ SCR
        movs r2, #4           @ SLEEPDEEP
        str r2, [r0]
        ldr r0, =0x50000018   @ GPIOA_BSRR
        movs r2, #0x20        @ PA5
        movs r1, #1
        lsls r1, r1, #29      @ SRAM
    1:
        ldr r3, [r1]
        cmp r3, #0
        beq 1b
        wfi
        str r2, [r0]
        b .
        .ltorg
    "
);

/// RM table 6-3: from low-power run mode, Stop mode leads back into it, with
/// "the clock from before (HSI2M)" and the low-power regulator. DS table 5-13:
/// after 15 us.
#[test]
fn stop_mode_leads_back_into_low_power_run_mode() {
    let mut b = running();
    b.mcu.load(&elf_parse(STOPS, EM_ARM).unwrap()).unwrap();
    let (pa0, pa5) = (b.mcu.pad("PA0").unwrap(), b.mcu.pad("PA5").unwrap());
    let outside = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(outside, b.mcu.rails);
    let sender = b.mcu.nets_mut().driver_add(pa0, outside, Electrical::PLACEHOLDER);
    b.mcu.drive(sender, Drive::Low);
    for (address, value) in [
        (0x2000_0000, 0),
        (0x4002_1034, 1),           // RCC_IOPENR
        (0x5000_0000, 0xEBFF_F7FC), // GPIOA_MODER: PA0 an input, PA5 an output
        (0x4002_1800, 1),           // EXTI_RTSR
        (0x4002_1818, 1),           // EXTI_IMR
    ] {
        write(&mut b, address, value);
    }
    b.set(reg::CR1, F032_CR1_RESET | VR_MODE_DLPR | LPRUN);
    write(&mut b, 0x2000_0000, 1);
    later(&mut b, Time::from_us(200));
    b.mcu.drive(sender, Drive::High);
    later(&mut b, Time::from_us(13));
    assert_ne!(b.mcu.nets().level(pa5), Level::High);
    later(&mut b, Time::from_us(5));
    assert_eq!(b.mcu.nets().level(pa5), Level::High);
    assert_eq!(b.mcu.chip.clock().hz(), 2_000_000);
    assert_eq!(b.mcu.read(RCC_CR, Size::Word).unwrap() & 0b111 << 11, DIV_4);
    assert_eq!((b.read(reg::CR1) & LPMS, b.read(reg::F032_SR)), (LPRUN, 0));
    assert!(refused(&mut b, RCC_CR, HSION).contains("another system clock"));
}
