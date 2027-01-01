//! Tests of the PWM timer against the PY32L090 Reference Manual (Chinese) V0.2
//! ("RM"). The pins are those of the PY32L090 Datasheet V1.4 tables 3-3 to 3-6.

use microsim_core::sim::net::{Drive, Level};
use microsim_stm32::timer::{BIF, UIF, ccif};

use super::*;
use crate::testing::Bench;
use crate::timer::tests::f040::alternate;
use crate::timer::tests::l090::{Comparators, chip, dma_on, history, input};

const BASE: u32 = 0x4001_4C00;
/// RM section 10.1.3.
const IRQ: u32 = 19;
/// OC1M for PWM mode 1, section 22.4.7.
const PWM1: u32 = 0b10;
const PWM2: u32 = 0b11;
const ECE: u32 = 1 << 14;

fn pwm() -> Bench {
    chip(BASE)
}

/// RM section 22.4.11 has PWM_ARR at 0xFFFF after reset, and section 22.4.5 UIF
/// as the counter overflows.
#[test]
fn it_counts_and_requests_its_update_interrupt() {
    let mut b = pwm();
    assert_eq!((b.read(reg::ARR), b.read(reg::CR2), b.read(reg::CMR)), (0xFFFF, 1, 0));
    b.set(reg::ARR, 9).set(reg::DIER, UIE).at(100).set(reg::CR1, CEN);
    assert_eq!((b.at(109).read(reg::CNT), b.read(reg::SR) & UIF), (9, 0));
    assert_eq!((b.at(110).read(reg::CNT), b.read(reg::SR) & UIF), (0, UIF));
    assert_eq!(b.at(111).mcu.chip.io.interrupts(111).low() & 1 << IRQ, 1 << IRQ);
}

/// RM section 22.3.1.1: in mode 1 a channel is active while PWM_CNT is below
/// PWM_CCRx, and in mode 2 inactive. Section 22.4.8: CxP inverts it.
#[test]
fn every_channel_drives_its_pin_as_its_fields_in_cmr_and_cer_say() {
    for (channel, pin, af) in [(0, "PA13", 1), (1, "PC15", 9), (2, "PA15", 7), (3, "PB0", 7)] {
        for (mode, polarity, starts_high) in
            [(PWM1, 0, true), (PWM1, 1, false), (PWM2, 0, false), (PWM2, 1, true)]
        {
            let mut b = pwm();
            alternate(&mut b, pin, af);
            b.set(reg::ARR, 9).set(reg::CCR1 + 4 * channel, 3).set(reg::BDTR, MOE);
            b.set(reg::CMR, mode << (2 * channel));
            b.set(reg::CER, (polarity << 1 | 1) << (4 * channel)).at(100).set(reg::CR1, CEN);
            b.at(122);
            let [before, after] =
                if starts_high { [Level::High, Level::Low] } else { [Level::Low, Level::High] };
            let expected = [(103, after), (110, before), (113, after), (120, before)];
            assert!(history(&b, pin).ends_with(&expected), "channel {channel}, mode {mode:#b}");
        }
    }
}

/// RM section 22.3.1.2: with CMS the counter goes up to PWM_ARR and down again.
/// Section 22.4.1: CMS 01 flags a match as it counts down, 10 as it counts up
/// and 11 both ways.
#[test]
fn cms_has_it_count_up_and_down() {
    for (cms, up, down) in [(0b01, false, true), (0b10, true, false), (0b11, true, true)] {
        let mut b = pwm();
        b.set(reg::ARR, 8).set(reg::CCR1, 4).set(reg::CMR, PWM1);
        b.set(reg::CR1, cms << 5).at(100).set(reg::CR1, cms << 5 | CEN);
        assert_eq!([104, 108, 112].map(|cycle| b.at(cycle).read(reg::CNT)), [4, 8, 4]);
        let mut b = pwm();
        b.set(reg::ARR, 8).set(reg::CCR1, 4).set(reg::CMR, PWM1);
        b.set(reg::CR1, cms << 5).at(100).set(reg::CR1, cms << 5 | CEN);
        assert_eq!(b.at(107).read(reg::SR) & ccif(1) != 0, up, "{cms:#b}");
        b.set(reg::SR, 0);
        assert_eq!(b.at(115).read(reg::SR) & ccif(1) != 0, down, "{cms:#b}");
    }
}

/// RM section 22.4.7: with OCxPE a write of PWM_CCRx takes effect at the next
/// update event, and without it at once.
#[test]
fn ocxpe_preloads_the_compare_registers() {
    for channel in 0..4 {
        for preloaded in [false, true] {
            let mut b = pwm();
            let ccr = reg::CCR1 + 4 * channel;
            b.set(reg::ARR, 99).set(reg::CMR, u32::from(preloaded) << (8 + channel));
            b.set(ccr, 50).set(reg::EGR, UG).set(reg::SR, 0).at(100).set(reg::CR1, CEN);
            b.at(110).set(ccr, 20);
            let flag = ccif(1 + channel as usize);
            assert_eq!(b.at(125).read(reg::SR) & flag == 0, preloaded, "channel {channel}");
            b.at(205).set(reg::SR, 0);
            assert_eq!(b.at(225).read(reg::SR) & flag, flag, "channel {channel}");
        }
    }
}

/// RM section 22.3.2: with CxE and CxNE the outputs are complementary, with a
/// dead-time of DTG.
#[test]
fn the_complementary_outputs_follow_with_a_dead_time() {
    for (channel, pins) in [(0, [("PA13", 1), ("PA14", 1)]), (1, [("PC15", 9), ("PC3", 13)])] {
        let mut b = pwm();
        for (pin, af) in pins {
            alternate(&mut b, pin, af);
        }
        b.set(reg::ARR, 9).set(reg::CCR1 + 4 * channel, 3).set(reg::CMR, PWM1 << (2 * channel));
        b.set(reg::BDTR, MOE | 2).set(reg::CER, 0b0101 << (4 * channel));
        b.at(100).set(reg::CR1, CEN).at(119);
        // The reference falls at 103 and rises at 110.
        let output = [(103, Level::Low), (112, Level::High), (113, Level::Low)];
        assert!(history(&b, pins[0].0).ends_with(&output), "channel {channel}");
        let complement = [(105, Level::High), (110, Level::Low), (115, Level::High)];
        assert!(history(&b, pins[1].0).ends_with(&complement), "channel {channel}");
    }
}

/// RM section 22.3.3: a break clears MOE and sets BIF. Section 22.4.2: BKINE,
/// set after reset, connects BKIN, and BKINP inverts it.
#[test]
fn bkin_breaks_it_as_cr2_connects_it() {
    for (cr2, breaks) in [(1, true), (0, false)] {
        let mut b = pwm();
        let driver = input(&mut b, "PB9", 13);
        b.at(50).set(reg::CR2, cr2).set(reg::BDTR, MOE | BKE | BKP).at(100);
        assert_eq!(b.read(reg::BDTR) & MOE, MOE);
        b.mcu.drive(driver, Drive::High);
        let broken = (b.at(110).read(reg::BDTR) & MOE == 0, b.read(reg::SR) & BIF != 0);
        assert_eq!(broken, (breaks, breaks));
    }
    let mut b = pwm();
    let driver = input(&mut b, "PB9", 13);
    b.mcu.drive(driver, Drive::High);
    b.at(50).set(reg::CR2, 1 | 1 << 9).set(reg::BDTR, MOE | BKE | BKP).at(100);
    assert_eq!(b.read(reg::BDTR) & MOE, MOE);
    b.mcu.drive(driver, Drive::Low);
    assert_eq!(b.at(110).read(reg::BDTR) & MOE, 0);
}

/// RM section 8.1.2: PVDL connects the voltage detector to the break.
#[test]
fn the_voltage_detector_breaks_it_with_pvdl() {
    for locked in [false, true] {
        let mut b = pwm();
        input(&mut b, "PB9", 13);
        b.mcu.write(0x4000_7004, Size::Word, 0b111 << 4 | 1).unwrap(); // PWR_CR2
        b.mcu.write(0x4001_0004, Size::Word, u32::from(locked) << 2).unwrap(); // SYSCFG_CFGR2
        b.at(4000).set(reg::BDTR, MOE | BKE | BKP).at(4100);
        assert_eq!(b.read(reg::BDTR) & MOE, MOE);
        b.mcu.volts_set(3.9);
        assert_eq!(b.at(8000).read(reg::BDTR) & MOE == 0, locked);
    }
}

/// RM section 22.4.16: LOCK level 1 protects PWM_CR2 and most of PWM_BDTR,
/// level 2 the polarities too, and level 3 PWM_CMR too.
#[test]
fn lock_protects_more_with_each_level() {
    for level in 0..4 {
        let mut b = pwm();
        b.set(reg::BDTR, level << 8).set(reg::CR2, 0).set(reg::BDTR, level << 8 | DTG);
        b.set(reg::CER, 0b10).set(reg::CMR, PWM1);
        assert_eq!(b.read(reg::CR2), u32::from(level > 0), "level {level}");
        assert_eq!(b.read(reg::BDTR) & DTG, if level > 0 { 0 } else { DTG }, "level {level}");
        assert_eq!(b.read(reg::CER), if level > 1 { 0 } else { 0b10 }, "level {level}");
        assert_eq!(b.read(reg::CMR), if level > 2 { 0 } else { PWM1 }, "level {level}");
    }
}

/// RM section 22.4.3: with ECE the counter counts the edges of ETR, which
/// ETRSEL 000 has from the pin PWM_ETR.
#[test]
fn etr_clocks_it() {
    let mut b = pwm();
    let driver = input(&mut b, "PD3", 2);
    b.at(50).set(reg::SMCR, ECE).at(100).set(reg::CR1, CEN);
    for count in 1..4 {
        b.mcu.drive(driver, Drive::High);
        let now = b.mcu.cycles();
        assert_eq!(b.at(now + 10).read(reg::CNT), count);
        b.mcu.drive(driver, Drive::Low);
        b.at(now + 20);
    }
}

/// RM section 8.1.3 numbers its DMA requests, 0x34 to 0x37 for the channels and
/// 0x38 for the update, which section 22.4.4 enables.
#[test]
fn its_dma_requests_move_an_item_each() {
    for (number, enable) in
        [(0x34, ccde(1)), (0x35, ccde(2)), (0x36, ccde(3)), (0x37, ccde(4)), (0x38, UDE)]
    {
        let mut b = pwm();
        dma_on(&mut b, number);
        b.set(reg::ARR, 50);
        for channel in 0..4 {
            b.set(reg::CCR1 + 4 * channel, 10);
        }
        b.set(reg::DIER, enable).at(100).set(reg::CR1, CEN);
        let left = |b: &mut Bench| b.mcu.read(0x4002_000C, Size::Word).unwrap();
        assert_eq!(left(b.at(105)), 2, "request {number:#x}");
        assert_eq!(left(b.at(155)), 1, "request {number:#x}");
    }
}

/// RM sections 22.4.17 and 22.4.18: a burst through PWM_DMAR reaches the
/// registers from DBA on. The update has one write PWM_CCR1 and PWM_CCR2.
#[test]
fn a_dma_burst_reaches_the_registers_from_dba_on() {
    let mut b = pwm();
    b.set(reg::DCR, (1 << 8) | (reg::CCR1 / 4));
    for (at, value) in [
        (0x4001_0008, 0x3F3F_3F38), // SYSCFG_CFGR3
        (0x2000_0100, 11),
        (0x2000_0104, 22),
        (0x4002_0010, BASE + reg::DMAR),
        (0x4002_0014, 0x2000_0100),
        (0x4002_000C, 2),
        // Words, MINC and DIR, from memory.
        (0x4002_0008, 0b10 << 14 | 0b10 << 12 | 1 << 10 | 1 << 5),
        (0x4002_0008, 0b10 << 14 | 0b10 << 12 | 1 << 10 | 1 << 5 | 1),
    ] {
        b.mcu.write(at, Size::Word, value).unwrap();
    }
    b.set(reg::DIER, UDE).at(100).set(reg::EGR, UG).at(200);
    assert_eq!((b.read(reg::CCR1), b.read(reg::CCR1 + 4)), (11, 22));
}

/// PWM_CR2 and PWM_CMR read as they were written, whole or by halves.
#[test]
fn the_packed_registers_keep_their_values() {
    let mut b = pwm();
    for value in [0xA00 | 0b110, 1 << 13 | 1, 0] {
        assert_eq!(b.set(reg::CR2, value).read(reg::CR2), value);
    }
    for value in [0xFFF, 0x5AB, 0xA02, 0] {
        assert_eq!(b.set(reg::CMR, value).read(reg::CMR), value, "{value:#x}");
        assert_eq!(b.mcu.read(BASE + reg::CMR, Size::Half), Ok(value));
    }
    b.mcu.write(BASE + reg::CMR, Size::Half, 0xF0F).unwrap();
    assert_eq!(b.read(reg::CMR), 0xF0F);
}

/// RM section 22.4: what the manual reserves, and what the model refuses by
/// name.
#[test]
fn what_it_lacks_is_refused() {
    for (offset, value, why) in [
        (reg::CR1, 1 << 3, "reserved bit of TIMx_CR1"),
        (reg::CR2, 1 << 3, "a reserved bit of PWM_CR2"),
        (reg::CR2, 0b011 << 13, "reserved"),
        (reg::CR2, 0b100 << 13, "the PWM timer on the system clock"),
        (reg::CR2, 0b101 << 13, "PWM_ETR_HS"),
        (reg::SMCR, 1, "reserved bit of TIMx_SMCR"),
        (reg::DIER, 1 << 6, "reserved bit of TIMx_DIER"),
        (reg::EGR, 1 << 1, "reserved bit of TIMx_EGR"),
        (reg::CMR, 0b01, "the reserved value 01 of an OCxM"),
        (reg::CMR, 1 << 12, "a reserved bit of PWM_CMR"),
        (reg::CER, 1, "the reserved value 00 of its OCxM"),
        (reg::CER, 1 << 10, "reserved bit of TIMx_CCER"),
        (reg::BDTR, 1 << 11, "reserved bit of TIMx_BDTR"),
        (reg::DCR, 1, "a DMA burst (PWM_DCR) that reaches PWM_CR2"),
        (reg::DCR, 3 << 8 | 3, "a DMA burst (PWM_DCR) that reaches PWM_CR2"),
        (reg::DCR, 18, "a DMA burst (PWM_DCR) that reaches PWM_CR2"),
    ] {
        let text = pwm().refused(offset, value);
        assert!(text.contains(why), "{offset:#x}: {text}");
    }
    // The places of TIMx_CCMR2, TIMx_RCR and TIMx_AF1.
    for offset in [0x1C, 0x30, 0x60] {
        assert!(pwm().mcu.read(BASE + offset, Size::Word).is_err(), "{offset:#x}");
    }
}

/// RM section 22.4.2: ETRSEL 001 is COMP1 and 010 COMP2. BKCMP1E and BKCMP2E
/// connect them to the break, and BKCMP1P and BKCMP2P invert them.
#[test]
fn the_comparators_clock_it_and_break_it() {
    for which in [0, 1] {
        let mut b = pwm();
        let comparators = Comparators::on(&mut b);
        b.set(reg::CR2, 1 | (which as u32 + 1) << 13).set(reg::SMCR, ECE).set(reg::CR1, CEN);
        for (at, high) in [(200, true), (220, false), (240, true)] {
            comparators.switch(&mut b, which, high, at);
            comparators.switch(&mut b, 1 - which, !high, at + 10);
        }
        assert_eq!(b.at(260).read(reg::CNT), 2);
        for inverted in [false, true] {
            let mut b = pwm();
            let comparators = Comparators::on(&mut b);
            comparators.switch(&mut b, which, inverted, 200);
            b.set(reg::CR2, 1 << (1 + which) | u32::from(inverted) << (10 + which));
            b.set(reg::BDTR, MOE | BKE | BKP);
            comparators.switch(&mut b, 1 - which, true, 220);
            assert_eq!(b.at(230).read(reg::BDTR) & MOE, MOE);
            comparators.switch(&mut b, which, !inverted, 240);
            b.at(245);
            assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (0, BIF));
        }
    }
}
