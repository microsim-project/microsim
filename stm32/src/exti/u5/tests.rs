//! Tests of EXTI on the STM32U545, on the whole chip: RM0456 rev 7 chapter 23.
//!
//! What it shares with the C0's EXTI is tested on the STM32C031.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::comp::tests::output_set;
use crate::rcc::u5::tests::{chip, pass, refusal_of};
use crate::stm32u545::{Standalone, device};

const EXTI: u32 = 0x4602_2000;
const AHB2ENR1: u32 = 0x4602_0C8C;
const GPIOC: u32 = 0x4202_0800;

/// The configurable lines, by table 189.
const LINES: u32 = 0x03FB_FFFF;

fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(EXTI + offset, Size::Word).unwrap()
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(EXTI + offset, Size::Word, value)
}

/// EXTI refusing something it does not model.
fn refusal<T>(what: &'static str) -> Result<T, Fault> {
    refusal_of("EXTI", what)
}

/// The interrupts of EXTI's that are requested 2 µs from now.
fn requested(mcu: &mut Standalone) -> u64 {
    pass(mcu, Time::from_us(2));
    let cycle = mcu.cycles();
    // PVD_PVM, and EXTI0 to EXTI15 from 11, and the IWDG's after them.
    mcu.chip.io.interrupts(cycle).low() & (0x1_FFFF << 11 | 1 << 1)
}

/// Make PC13 an input, driven low from outside, and line 13's pin.
fn button(mcu: &mut Standalone) -> DriverId {
    let clocks = mcu.read(AHB2ENR1, Size::Word).unwrap();
    mcu.write(AHB2ENR1, Size::Word, clocks | 1 << 2).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let net = mcu.pad("PC13").unwrap();
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    mcu.write(GPIOC, Size::Word, 0xF3FF_FFFF).unwrap();
    write(mcu, reg::EXTICR4, 0x02 << 8).unwrap();
    driver
}

/// Table 186: lines 0 to 15 have vectors 11 to 26, and lines 16 and 19 to 22
/// vector 1. Line 25 has the IWDG's, 27. Section 23.6.3: a software trigger is
/// "independent from the setting in EXTI_RTSR and EXTI_FTSR".
#[test]
fn every_line_with_a_vector_of_extis_requests_it() {
    for line in (0..=16).chain(19..=22).chain([25]) {
        let irq = match line {
            0..16 => 11 + line,
            25 => 27,
            _ => 1,
        };
        let mut mcu = chip();
        write(&mut mcu, reg::IMR1, 1 << line).unwrap();
        write(&mut mcu, reg::SWIER1, 1 << line).unwrap();
        assert_eq!(read(&mut mcu, reg::RPR1), 1 << line);
        assert_eq!(requested(&mut mcu), 1 << irq, "line {line}");
        write(&mut mcu, reg::RPR1, 1 << line).unwrap();
        assert_eq!(requested(&mut mcu), 0, "line {line}");
    }
}

/// Tables 186 and 189: line 24, LSECSS's, has vector 125.
#[test]
fn line_24_requests_vector_125() {
    let requests = |mcu: &mut Standalone| {
        pass(mcu, Time::from_us(2));
        *mcu.chip.io.interrupts(mcu.cycles())
    };
    let mut mcu = chip();
    write(&mut mcu, reg::SWIER1, 1 << 24).unwrap();
    assert_eq!((read(&mut mcu, reg::RPR1), requests(&mut mcu)), (0, Lines::NONE), "masked");
    write(&mut mcu, reg::IMR1, 1 << 24).unwrap();
    write(&mut mcu, reg::SWIER1, 1 << 24).unwrap();
    assert_eq!(read(&mut mcu, reg::RPR1), 1 << 24);
    assert_eq!(requests(&mut mcu), Lines::line(125));
    write(&mut mcu, reg::RPR1, 1 << 24).unwrap();
    assert_eq!(requests(&mut mcu), Lines::NONE);
    write(&mut mcu, reg::SWIER1, 1 << 24).unwrap();
    assert_eq!(requests(&mut mcu), Lines::line(125));
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(requests(&mut mcu), Lines::NONE);
}

/// Section 23.6.10: EXTI_IMR1 resets to 0, and section 23.3.1: "The pending
/// register is only set for an unmasked interrupt".
#[test]
fn every_line_is_masked_after_reset() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, reg::IMR1), 0);
    write(&mut mcu, reg::SWIER1, 0x0079_FFFF).unwrap();
    assert_eq!(read(&mut mcu, reg::RPR1), 0);
    assert_eq!(requested(&mut mcu), 0);
}

/// Sections 23.6.1, 23.6.2 and 23.6.8: EXTICR4 has line 13's port, 0x02 for
/// port C, and RTSR1 and FTSR1 select its edges. PC13 is the button of the
/// NUCLEO-U545RE-Q.
#[test]
fn an_edge_on_pc13_requests_exti13() {
    let mut mcu = chip();
    let button = button(&mut mcu);
    write(&mut mcu, reg::IMR1, 1 << 13).unwrap();
    write(&mut mcu, reg::RTSR1, 1 << 13).unwrap();
    assert_eq!(requested(&mut mcu), 0);
    mcu.drive(button, Drive::High);
    assert_eq!(requested(&mut mcu), 1 << 24);
    assert_eq!((read(&mut mcu, reg::RPR1), read(&mut mcu, reg::FPR1)), (1 << 13, 0));
    write(&mut mcu, reg::RPR1, 1 << 13).unwrap();
    write(&mut mcu, reg::FTSR1, 1 << 13).unwrap();
    mcu.drive(button, Drive::Low);
    assert_eq!(requested(&mut mcu), 1 << 24);
    assert_eq!((read(&mut mcu, reg::RPR1), read(&mut mcu, reg::FPR1)), (0, 1 << 13));
}

/// Section 23.6.8: 0x05 is port F, which the STM32U545 does not have, 0x08 and
/// 0x09 are ports of larger chips, and the others are reserved.
#[test]
fn a_line_on_no_port_of_the_chip_is_refused() {
    let mut mcu = chip();
    for value in [0x08, 0x09, 0x0A, 0xFF] {
        let what = "an EXTI_EXTICRx value of no port of the chip";
        assert_eq!(write(&mut mcu, reg::EXTICR1, value), refusal(what));
    }
    write(&mut mcu, reg::EXTICR1, 0x05).unwrap();
    write(&mut mcu, reg::RTSR1, 1).unwrap();
    let what = "an EXTI line on a port the chip does not have";
    assert_eq!(write(&mut mcu, reg::IMR1, 1), refusal(what));
}

/// Sections 23.6.1 to 23.6.5, 23.6.10 and 23.6.11: the registers have a bit for
/// each line. Table 189: line 18, COMP2's, is "Not available in STM32U535/545
/// devices".
#[test]
fn the_registers_have_the_lines_of_the_chip() {
    let mut mcu = chip();
    for offset in [reg::IMR1, reg::EMR1] {
        write(&mut mcu, offset, LINES).unwrap();
        assert_eq!(read(&mut mcu, offset), LINES);
        write(&mut mcu, offset, 0).unwrap();
    }
    for (offset, what) in [
        (reg::RTSR1, "a reserved bit of EXTI_RTSR1"),
        (reg::FTSR1, "a reserved bit of EXTI_FTSR1"),
        (reg::SWIER1, "a reserved bit of EXTI_SWIER1"),
        (reg::RPR1, "a reserved bit of EXTI_RPR1"),
        (reg::FPR1, "a reserved bit of EXTI_FPR1"),
        (reg::IMR1, "a reserved bit of EXTI_IMR1"),
        (reg::EMR1, "a reserved bit of EXTI_EMR1"),
    ] {
        for bit in [18, 26] {
            assert_eq!(write(&mut mcu, offset, 1 << bit), refusal(what));
        }
    }
}

/// Sections 23.6.6 and 23.6.9: a nonsecure write is ignored, as every one is
/// with TZEN = 0. EXTI_LOCKR reads as zero then, and EXTI_SECCFGR1 its reset
/// value.
#[test]
fn seccfgr_and_lockr_stay_0_without_trustzone() {
    let mut mcu = chip();
    for offset in [reg::SECCFGR1, reg::LOCKR] {
        write(&mut mcu, offset, LINES).unwrap();
        assert_eq!(read(&mut mcu, offset), 0);
    }
}

/// Tables 186 and 189: line 17 is COMP1's output, whose vector is 72. RM0456
/// rev 7 section 37.6: "select the rising, falling or both edges sensitivity".
#[test]
fn an_edge_of_comp1_requests_its_vector() {
    const COMP: u32 = 72;
    let requests = |mcu: &mut Standalone| {
        pass(mcu, Time::from_us(2));
        let cycle = mcu.cycles();
        mcu.chip.io.interrupts(cycle).iter().any(|irq| irq == COMP)
    };
    for (trigger, pending, high) in [(reg::RTSR1, reg::RPR1, true), (reg::FTSR1, reg::FPR1, false)]
    {
        let mut mcu = chip();
        output_set(&mut mcu, !high);
        write(&mut mcu, trigger, 1 << 17).unwrap();
        write(&mut mcu, reg::IMR1, 1 << 17).unwrap();
        assert!(!requests(&mut mcu));
        output_set(&mut mcu, high);
        assert!(requests(&mut mcu));
        assert_eq!(read(&mut mcu, pending), 1 << 17);
        write(&mut mcu, pending, 1 << 17).unwrap();
        assert!(!requests(&mut mcu));
        output_set(&mut mcu, !high);
        assert!(!requests(&mut mcu), "the other edge");
        write(&mut mcu, reg::SWIER1, 1 << 17).unwrap();
        assert!(requests(&mut mcu), "the software trigger");
    }
}

#[test]
fn what_exti_does_not_model_is_refused() {
    let unlock = "an edge of the MSI's PLL losing its lock, on EXTI line 23";
    let pvd = "an edge of the PVD's output, on EXTI line 16";
    let monitor = "an edge of a supply monitor's output, on EXTI lines 19 to 22";
    let trigger = "a software trigger of EXTI line 23, whose vector the model does not request";
    let mut mcu = chip();
    for (line, edge) in [(16, pvd), (19, monitor), (22, monitor)] {
        assert_eq!(write(&mut mcu, reg::RTSR1, 1 << line), refusal(edge));
        assert_eq!(write(&mut mcu, reg::FTSR1, 1 << line), refusal(edge));
    }
    assert_eq!(write(&mut mcu, reg::RTSR1, 1 << 23), refusal(unlock));
    assert_eq!(write(&mut mcu, reg::FTSR1, 1 << 23), refusal(unlock));
    assert_eq!(write(&mut mcu, reg::SWIER1, 1 << 23), refusal(trigger));
    write(&mut mcu, reg::PRIVCFGR1, 0).unwrap();
    let privileged = "a privileged EXTI line (EXTI_PRIVCFGR1)";
    assert_eq!(write(&mut mcu, reg::PRIVCFGR1, 1), refusal(privileged));
}

/// Tables 186 and 190: firmware that waits in WFI for a press on PC13 takes
/// vector 24, clears the pending bit and counts the press in R4.
#[test]
fn a_button_wakes_firmware_through_exti13() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .rept 38
            .word 0
            .endr
            .word pressed           @ position 40, IRQ24
            .thumb_func
        main:
            ldr r0, =0xE000E100     @ NVIC_ISER0
            ldr r1, =1 << 24
            str r1, [r0]
        idle:
            wfi
            b idle
            .thumb_func
        pressed:
            ldr r0, =0x4602200C     @ EXTI_RPR1
            ldr r1, =1 << 13
            str r1, [r0]
            ldr r1, [r0]
            adds r4, #1
            bx lr
        "
    );
    let mut mcu = Standalone::new(crate::Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let button = button(&mut mcu);
    write(&mut mcu, reg::RTSR1, 1 << 13).unwrap();
    write(&mut mcu, reg::IMR1, 1 << 13).unwrap();
    pass(&mut mcu, Time::from_us(20));
    assert_eq!(mcu.cpu.r[4], 0);
    for presses in 1..=3 {
        for drive in [Drive::High, Drive::Low] {
            mcu.drive(button, drive);
            pass(&mut mcu, Time::from_us(20));
        }
        assert_eq!(mcu.cpu.r[4], presses);
    }
}
