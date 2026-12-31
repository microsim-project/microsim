//! Tests of EXTI against the Reference Manual V1.9 ("RM"). What the model has
//! in common with the STM32F3's is tested there.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};

use crate::testing::*;

const INTENR: u32 = EXTI;
const EVENR: u32 = EXTI + 0x04;
const RTENR: u32 = EXTI + 0x08;
const FTENR: u32 = EXTI + 0x0C;
const SWIEVR: u32 = EXTI + 0x10;
const INTFR: u32 = EXTI + 0x14;

/// RM sections 6.5.1.3 to 6.5.1.6: an edge that EXTI_RTENR or EXTI_FTENR
/// selects sets the line's flag, and writing 1 clears it.
#[test]
fn a_selected_edge_sets_the_flag_of_its_line() {
    for (register, edge, other) in
        [(RTENR, Drive::High, Drive::Low), (FTENR, Drive::Low, Drive::High)]
    {
        let mut mcu = chip();
        let pin = bench(&mut mcu, "PD4");
        mcu.drive(pin, other);
        set(&mut mcu, AFIO_EXTICR, 0b11 << 8);
        set(&mut mcu, INTENR, 1 << 4);
        set(&mut mcu, register, 1 << 4);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(read(&mut mcu, INTFR), 0);
        mcu.drive(pin, edge);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(read(&mut mcu, INTFR), 1 << 4);
        set(&mut mcu, INTFR, 1 << 4);
        assert_eq!(read(&mut mcu, INTFR), 0);
        mcu.drive(pin, other);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(read(&mut mcu, INTFR), 0, "the other edge");
    }
}

/// RM figure 6-1: EXTI_INTENR is before EXTI_INTFR.
#[test]
fn an_edge_of_a_masked_line_sets_no_flag() {
    let mut mcu = chip();
    let pin = bench(&mut mcu, "PA1");
    mcu.drive(pin, Drive::Low);
    set(&mut mcu, RTENR, 1 << 1);
    wait(&mut mcu, Time::from_us(1));
    mcu.drive(pin, Drive::High);
    wait(&mut mcu, Time::from_us(1));
    set(&mut mcu, INTENR, 1 << 1);
    assert_eq!(read(&mut mcu, INTFR), 0);
}

/// RM section 7.3.2.2: 00 is port A, 10 port C and 11 port D.
#[test]
fn exticr_gives_a_line_its_port() {
    for (value, own) in [(0b00, "PA2"), (0b10, "PC2"), (0b11, "PD2")] {
        let mut mcu = chip();
        let pads = ["PA2", "PC2", "PD2"];
        let pins = pads.map(|pad| bench(&mut mcu, pad));
        pins.iter().for_each(|&pin| mcu.drive(pin, Drive::Low));
        set(&mut mcu, AFIO_EXTICR, value << 4);
        set(&mut mcu, INTENR, 1 << 2);
        set(&mut mcu, RTENR, 1 << 2);
        for (pad, pin) in pads.into_iter().zip(pins) {
            wait(&mut mcu, Time::from_us(1));
            mcu.drive(pin, Drive::High);
            wait(&mut mcu, Time::from_us(1));
            assert_eq!(read(&mut mcu, INTFR) != 0, pad == own, "{pad} with {value:02b}");
            set(&mut mcu, INTFR, 1 << 2);
        }
    }
}

/// The manual does not say whether the move is an edge.
#[test]
fn a_line_that_exti_watches_cannot_change_its_port() {
    let mut mcu = chip();
    let pin = bench(&mut mcu, "PA2");
    mcu.drive(pin, Drive::Low);
    set(&mut mcu, INTENR, 1 << 2);
    set(&mut mcu, RTENR, 1 << 2);
    refused(&mut mcu, AFIO_EXTICR, 0b10 << 4, "moving an EXTI line");
    set(&mut mcu, AFIO_EXTICR, 0b10 << 6);
}

/// Table 6-2: line 8 is the PVD's and line 9 the wake-up timer's. RM sections
/// 6.5.1.1 to 6.5.1.6: bits 31 to 10 are reserved.
#[test]
fn what_exti_does_not_model_is_refused() {
    let mut mcu = chip();
    refused(&mut mcu, RTENR, 1 << 8, "PVD");
    refused(&mut mcu, FTENR, 1 << 9, "wake-up timer");
    refused(&mut mcu, SWIEVR, 1 << 9, "whose vectors PWR has");
    for (address, name) in [(INTENR, "INTENR"), (EVENR, "EVENR"), (INTFR, "INTFR")] {
        refused(&mut mcu, address, 1 << 10, name);
    }
    // PD1 is the debug interface's until AFIO_PCFR1 has it otherwise.
    set(&mut mcu, AFIO_EXTICR, 0b11 << 2);
    set(&mut mcu, INTENR, 1 << 1);
    refused(&mut mcu, RTENR, 1 << 1, "the debug interface");
}

/// The program sleeps, and a pin's edge wakes it. Lines 0 to 7 share number 20.
/// The handler clears the flag, which ends the request.
///
/// RM table 6-1 and sections 6.4.3 and 6.5.1.6.
#[test]
fn an_edge_wakes_the_core_with_interrupt_20() {
    let mut mcu = loaded(asm!(
        "
        li a0, 0x40021000
        li a1, 0x31
        sw a1, 0x18(a0)
        li a0, 0x40011000
        li a1, 0x44444441
        sw a1, 0(a0)
        li a0, 0x40010000
        li a1, 0x3000
        sw a1, 8(a0)
        la a1, handler
        csrw mtvec, a1
        lui a2, 0xe000e
        lui a1, 0x100
        sw a1, 0x100(a2)
        li a5, 0x40010400
        li a1, 0x40
        sw a1, 0(a5)
        sw a1, 8(a5)
        csrsi mstatus, 8
        sleep:
        wfi
        addi s0, s0, 1
        j sleep
        .balign 4
        handler:
        csrr s1, mcause
        li a1, 0x40
        sw a1, 0x14(a5)
        li a0, 0x40011000
        lw a1, 0xc(a0)
        xori a1, a1, 1
        sw a1, 0xc(a0)
        mret
        "
    ));
    let pin = bench(&mut mcu, "PD6");
    mcu.drive(pin, Drive::High);
    wait(&mut mcu, Time::from_ms(1));
    for woken in 1..=3 {
        mcu.drive(pin, Drive::Low);
        wait(&mut mcu, Time::from_us(100));
        mcu.drive(pin, Drive::High);
        wait(&mut mcu, Time::from_us(100));
        assert_eq!((mcu.cpu.x(8), mcu.cpu.x(9)), (woken, 0x8000_0014));
        let expected = if woken % 2 != 0 { Level::High } else { Level::Low };
        assert_eq!(level(&mcu, "PC0"), expected);
    }
}

/// An event ends WFI with WFITOWFE, without the PFIC, and leaves no flag. A
/// software trigger is one too.
///
/// RM sections 6.4.2, 6.4.3 and 6.5.1.5.
#[test]
fn an_event_ends_a_wait_and_sets_no_flag() {
    let mut mcu = loaded(asm!(
        "
        li a0, 0x40021000
        li a1, 0x31
        sw a1, 0x18(a0)
        li a0, 0x40010000
        li a1, 0x80
        sw a1, 8(a0)
        li a5, 0x40010400
        li a1, 8
        lui a2, 0xe000f
        sw a1, -0x2f0(a2)
        sw a1, 4(a5)
        sw a1, 8(a5)
        sw a1, 0x10(a5)
        wfi
        addi s0, zero, 1
        wfi
        addi s0, zero, 2
        j .
        "
    ));
    let pin = bench(&mut mcu, "PC3");
    mcu.drive(pin, Drive::Low);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.cpu.x(8), 1, "the software trigger ended the first");
    mcu.drive(pin, Drive::High);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.cpu.x(8), 2);
    assert_eq!(read(&mut mcu, INTFR), 0);
}
