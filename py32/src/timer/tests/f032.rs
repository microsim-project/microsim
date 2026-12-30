//! Tests of the PY32F032's timers against the PY32F032 Reference Manual
//! (Chinese) V0.3 ("RM"). The pins are those of the PY32F032 Datasheet V0.11.
//! What the timers share with the STM32G0's is tested there.

use microsim_core::sim::net::SourceId;
use microsim_stm32::timer::{
    COMDE, COMG, DIR, ECE, MMS_3, SBIF, SMS_3, TDE, TG, UIFREMAP, ccof, icir,
};

use super::f040::{SYSCFG, alternate, drive};
use super::*;
use crate::adc::f032::reg as adc;
use crate::py32f032;
use crate::testing::Bench as Chip;
use crate::timer::f032 as model;

/// Every timer and its first interrupt: RM table 12-1.
const TIMERS: [(u32, u32); 5] =
    [(TIM1_BASE, 13), (TIM3_BASE, 16), (TIM14_BASE, 19), (TIM16_BASE, 21), (TIM17_BASE, 22)];

const TISEL: u32 = 0x5C;
const AF1: u32 = 0x60;
const AF2: u32 = 0x64;

/// The chip with its ports, SYSCFG, the DMA, PWR and the timers clocked, for a
/// test of the timer at `base`.
fn chip(base: u32) -> Chip {
    let mut b = Chip::with(Config::new(py32f032::device()), base);
    b.mcu.volts_set(3.3);
    b.or(0x4002_1034, 0b10_0011) // RCC_IOPENR
        .or(0x4002_1038, 1) // RCC_AHBENR: DMA
        .or(0x4002_103C, 1 << 28 | 1 << 1) // RCC_APBENR1: PWR and TIM3
        .or(0x4002_1040, 1 | 1 << 11 | 1 << 15 | 0b11 << 17); // RCC_APBENR2: SYSCFG and the others
    b
}

/// The level of `pin` from cycle 100 on, as its changes.
fn history(b: &Chip, pin: &str) -> Vec<(u64, Level)> {
    let clock = b.mcu.chip.clock();
    let history = b.mcu.nets().history(b.mcu.pad(pin).unwrap()).iter();
    let changes = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
    changes.filter(|&(cycle, _)| cycle >= 100).collect()
}

/// RM table 12-1 has the positions of the interrupts, and section 17.3.2: the
/// counter starts one clock cycle after CEN is set. Sections 17.4.12, 18.4.12,
/// 19.4.9 and 20.3.10: TIMx_ARR is 0xFFFF after reset.
#[test]
fn every_timer_counts_and_requests_its_update_interrupt() {
    for (base, irq) in TIMERS {
        let mut b = chip(base);
        assert_eq!(b.read(reg::ARR), 0xFFFF, "{base:#x}");
        b.set(reg::ARR, 9).set(reg::DIER, UIE).at(100).set(reg::CR1, CEN);
        assert_eq!((b.at(109).read(reg::CNT), b.read(reg::SR) & UIF), (9, 0), "{base:#x}");
        assert_eq!((b.at(110).read(reg::CNT), b.read(reg::SR) & UIF), (0, UIF), "{base:#x}");
        let requests = b.at(111).mcu.chip.io.interrupts(111).low();
        assert_eq!(requests >> 13 & 0x3FF, 1 << (irq - 13), "{base:#x}");
    }
}

/// RM section 18.2 has a 16-bit counter for TIM3, and so has Puya's header.
/// Section 18.4.10 has TIM3_CNT with 32 bits. No hardware test has settled it.
#[test]
fn every_counter_has_16_bits() {
    for (base, _) in TIMERS {
        for offset in [reg::CNT, reg::ARR] {
            let text = chip(base).refused(offset, 0x1_0000);
            assert!(text.contains("reserved bit"), "{base:#x}: {text}");
        }
    }
}

/// RM section 17.3.12: in PWM mode 1 the output is active while CNT < CCRx. The
/// timers with a break need MOE too.
#[test]
fn every_channel_drives_its_pin_with_pwm() {
    for (base, channel, pin, af) in [
        (TIM1_BASE, 1, "PA8", 2),
        (TIM1_BASE, 2, "PA9", 2),
        (TIM1_BASE, 3, "PA10", 2),
        (TIM1_BASE, 4, "PA11", 2),
        (TIM3_BASE, 1, "PA6", 1),
        (TIM3_BASE, 2, "PA7", 1),
        (TIM3_BASE, 3, "PB0", 1),
        (TIM3_BASE, 4, "PB1", 1),
        (TIM14_BASE, 1, "PA4", 4),
        (TIM16_BASE, 1, "PB8", 2),
        (TIM17_BASE, 1, "PA7", 5),
    ] {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        let ccmr = if channel < 3 { reg::CCMR1 } else { reg::CCMR2 };
        b.set(reg::ARR, 9).set(reg::ccr(channel), 3);
        b.set(ccmr, oc1m(mode::PWM1) << (8 * ((channel - 1) % 2)));
        if [TIM1_BASE, TIM16_BASE, TIM17_BASE].contains(&base) {
            b.set(reg::BDTR, MOE);
        }
        b.set(reg::CCER, 1 << (4 * (channel - 1))).at(100).set(reg::CR1, CEN).at(122);
        let expected =
            [(103, Level::Low), (110, Level::High), (113, Level::Low), (120, Level::High)];
        assert!(history(&b, pin).ends_with(&expected), "{base:#x}, channel {channel}");
    }
}

/// RM sections 17.3.13 and 20.2.10: the complementary output has a dead-time of
/// DTG after the change of the reference.
#[test]
fn the_complementary_outputs_follow_with_a_dead_time() {
    for (base, pins) in [
        (TIM1_BASE, [("PA8", 2), ("PA7", 2)]),
        (TIM16_BASE, [("PB8", 2), ("PB6", 2)]),
        (TIM17_BASE, [("PA7", 5), ("PB7", 2)]),
    ] {
        let mut b = chip(base);
        for (pin, af) in pins {
            alternate(&mut b, pin, af);
        }
        b.set(reg::ARR, 9).set(reg::CCR1, 3).set(reg::CCMR1, oc1m(mode::PWM1));
        b.set(reg::BDTR, MOE | 2).set(reg::CCER, CC1E | CC1NE).at(100).set(reg::CR1, CEN).at(119);
        // The reference falls at 103 and rises at 110.
        let ch1 = [(103, Level::Low), (112, Level::High), (113, Level::Low)];
        assert!(history(&b, pins[0].0).ends_with(&ch1), "{base:#x}");
        let ch1n = [(105, Level::High), (110, Level::Low), (115, Level::High)];
        assert!(history(&b, pins[1].0).ends_with(&ch1n), "{base:#x}");
    }
}

/// RM sections 17.4.19 to 17.4.21 have channels 5 and 6 of TIM1 with TIM1_CCR5
/// at 0x48, TIM1_CCR6 at 0x4C and TIM1_CCMR3 at 0x50, and section 17.4.5
/// CC5IF and CC6IF as bits 16 and 17 of TIM1_SR.
#[test]
fn channels_5_and_6_of_tim1_compare_inside_the_chip() {
    let mut b = chip(TIM1_BASE);
    b.set(0x48, 5).set(0x4C, 7).set(0x50, oc1m(mode::PWM1));
    b.set(reg::CCER, 1 << 16 | 1 << 20).at(100).set(reg::CR1, CEN);
    let mut flags = |cycle| b.at(cycle).read(reg::SR) >> 16;
    assert_eq!([104, 105, 106, 107].map(&mut flags), [0, 0b01, 0b01, 0b11]);
    // The places of the STM32G0's TIM1_CCMR3, TIM1_CCR5 and TIM1_CCR6.
    for offset in [0x54, 0x58] {
        assert!(b.mcu.read(TIM1_BASE + offset, Size::Word).is_err(), "{offset:#x}");
    }
    // It has no GC5C1.
    assert!(b.refused(0x48, 1 << 29).contains("reserved bit of TIMx_CCRx"));
}

/// RM sections 17.4.5, 18.4.5, 19.4.3 and 20.3.4: ICxIR, bits 18, 19, 24 and
/// 25, is set if the rising edge triggers the capture, and ICxIF, bits 26 to
/// 29, if the falling one does. Reading TIMx_CCRx clears them.
#[test]
fn the_status_shows_which_edge_each_channel_captured() {
    for (base, channel, pin, af, flags) in [
        (TIM1_BASE, 1, "PA8", 2, [18, 26]),
        (TIM1_BASE, 2, "PA9", 2, [19, 27]),
        (TIM1_BASE, 3, "PA10", 2, [24, 28]),
        (TIM1_BASE, 4, "PA11", 2, [25, 29]),
        (TIM3_BASE, 1, "PA6", 1, [18, 26]),
        (TIM3_BASE, 4, "PB1", 1, [25, 29]),
        (TIM14_BASE, 1, "PA4", 4, [18, 26]),
        (TIM16_BASE, 1, "PB8", 2, [18, 26]),
        (TIM17_BASE, 1, "PA7", 5, [18, 26]),
    ] {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        let driver = drive(&mut b, pin);
        let ccmr = if channel < 3 { reg::CCMR1 } else { reg::CCMR2 };
        b.at(50).set(ccmr, 0b01 << (8 * ((channel - 1) % 2)));
        b.set(reg::CCER, 0b1011 << (4 * (channel - 1))).at(100).set(reg::CR1, CEN);
        let all = ccif(channel) | ccof(channel) | 0xFFFF << 16;
        for (level, flag) in [(Drive::High, flags[0]), (Drive::Low, flags[1])] {
            b.mcu.drive(driver, level);
            let cycle = b.mcu.cycles() + 10;
            // Channels 5 and 6 of TIM1 match at 0 too.
            let status = b.at(cycle).read(reg::SR) & all & !(ccif(5) | ccif(6));
            assert_eq!(status, ccif(channel) | 1 << flag, "{base:#x}, channel {channel}");
            b.read(reg::ccr(channel));
            let status = b.read(reg::SR) & all & !(ccif(5) | ccif(6));
            assert_eq!(status, 0, "{base:#x}, channel {channel}");
        }
    }
}

/// RM section 17.4.5: the flags of the edges are cleared by writing 0.
#[test]
fn a_write_of_0_clears_the_flag_of_an_edge() {
    let mut b = chip(TIM1_BASE);
    alternate(&mut b, "PA8", 2);
    let driver = drive(&mut b, "PA8");
    b.at(50).set(reg::CCMR1, 0b01).set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    b.mcu.drive(driver, Drive::High);
    b.at(110);
    // A 0 at the place of the PY32F031's IC1IR, which is CC5IF here.
    b.set(reg::SR, !icir(1));
    assert_eq!(b.read(reg::SR) & 1 << 18, 1 << 18);
    b.set(reg::SR, !(1 << 18));
    assert_eq!(b.read(reg::SR) & (1 << 18 | CC1IF), CC1IF);
}

/// The tables of RM sections 17.4.3 and 18.4.3 with the timers that the chip
/// has. They have the second row, TIM16's and TIM17's OC1, at TS 100 and 101,
/// which are TI1F_ED and TI1FP1 in the field TS. The test takes that and Puya's
/// HAL, whose ITR4 and ITR5 are TS 01000 and 01001. No hardware test has
/// settled it. The masters send CNT_EN with MMS 001.
#[test]
fn the_timers_start_each_other_by_their_internal_triggers() {
    for (slave, masters) in [
        (TIM1_BASE, [None, None, Some(TIM3_BASE), None, Some(TIM16_BASE), Some(TIM17_BASE)]),
        (
            TIM3_BASE,
            [Some(TIM1_BASE), None, None, Some(TIM14_BASE), Some(TIM16_BASE), Some(TIM17_BASE)],
        ),
    ] {
        for (trigger, master) in (0..).zip(masters) {
            let mut b = chip(slave);
            // TS[4:3] are bits 21 and 20.
            let ts = if trigger < 4 { trigger << 4 } else { 1 << 20 | (trigger - 4) << 4 };
            let Some(master) = master else {
                let text = b.refused(reg::SMCR, ts | 0b110);
                let missing = "internal trigger that the timer does not have";
                assert!(text.contains(missing), "{text}");
                continue;
            };
            let mut write =
                |offset, value| b.mcu.write(master + offset, Size::Word, value).unwrap();
            let by_output = ![TIM1_BASE, TIM3_BASE].contains(&master);
            if by_output {
                write(reg::CCR1, 10);
                write(reg::CCMR1, oc1m(mode::PWM2));
                if master != TIM14_BASE {
                    write(reg::BDTR, MOE);
                }
                write(reg::CCER, CC1E);
            } else {
                write(reg::CR2, 0b001 << 4);
            }
            b.set(reg::SMCR, ts | 0b110).at(100);
            b.mcu.write(master + reg::CR1, Size::Word, CEN).unwrap();
            let count = b.at(150).read(reg::CNT);
            let expected = if by_output { 38..=40 } else { 50..=50 };
            assert!(expected.contains(&count), "{slave:#x}, ITR{trigger}: {count}");
        }
    }
}

/// RM section 17.3.18: with SMS 1000 and OCxM 1000 or 1001, a trigger starts
/// the pulse and another before its end extends it. Counting up, CCRx is 0 and
/// TIM1_ARR sets the length.
#[test]
fn a_trigger_extends_the_pulse_of_tim1s_retriggerable_mode() {
    // OCxM 1000 is active until the trigger, so CC1P makes the pulse high.
    for (ocm, polarity) in [(0b1000, CC1P), (0b1001, 0)] {
        let mut b = chip(TIM1_BASE);
        alternate(&mut b, "PA8", 2);
        alternate(&mut b, "PA9", 2);
        let driver = drive(&mut b, "PA9");
        b.at(50).set(reg::ARR, 49).set(reg::CCR1, 0);
        b.set(reg::CCMR1, 0b01 << 8 | (ocm & 0b111) << 4 | (ocm >> 3) << 16);
        b.set(reg::BDTR, MOE).set(reg::CCER, CC1E | polarity);
        // TS 110 is TI2FP2.
        b.set(reg::SMCR, SMS_3 | 0b110 << 4).set(reg::CR1, OPM);
        for cycle in [100, 130] {
            b.at(cycle).mcu.drive(driver, Drive::High);
            b.at(cycle + 5).mcu.drive(driver, Drive::Low);
        }
        b.at(300);
        let changes = history(&b, "PA8");
        let [(start, Level::High), (end, Level::Low)] = changes[..] else { panic!("{changes:?}") };
        assert!((100..110).contains(&start), "OC1M {ocm:#b}: {start}");
        assert!((130 + 49..=130 + 60).contains(&end), "OC1M {ocm:#b}: {end}");
    }
}

/// The timers with a break, and a pin with BKIN of each.
const BREAKS: [(u32, &str, u32); 3] =
    [(TIM1_BASE, "PA6", 2), (TIM16_BASE, "PB5", 2), (TIM17_BASE, "PB4", 5)];

/// RM sections 17.3.14 and 20.2.11: a break clears MOE. Sections 17.4.23 and
/// 20.3.15: BKINE, bit 0 of TIMx_AF1 and set after reset, connects BKIN, and
/// BKINP, bit 9, inverts it.
#[test]
fn bkin_breaks_the_three_timers_as_af1_connects_it() {
    for (base, pin, af) in BREAKS {
        for (af1, breaks) in [(1, true), (0, false), (1 | 1 << 9, false)] {
            let mut b = chip(base);
            alternate(&mut b, pin, af);
            let driver = drive(&mut b, pin);
            assert_eq!(b.read(AF1), 1, "{base:#x}");
            // An input that is active low is quiet while it is high.
            b.mcu.drive(driver, if af1 >> 9 == 1 { Drive::High } else { Drive::Low });
            b.at(50).set(AF1, af1).set(reg::BDTR, MOE | BKE | BKP).at(100);
            assert_eq!(b.read(reg::BDTR) & MOE, MOE, "{base:#x}, {af1:#x}");
            if af1 >> 9 == 0 {
                b.mcu.drive(driver, Drive::High);
            }
            let state = |b: &mut Chip| (b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF);
            let expected = if breaks { (0, BIF) } else { (MOE, 0) };
            assert_eq!(state(b.at(110)), expected, "{base:#x}, {af1:#x}");
            if af1 >> 9 == 1 {
                b.mcu.drive(driver, Drive::Low);
                assert_eq!(state(b.at(120)), (0, BIF), "{base:#x}, {af1:#x}");
            }
        }
    }
}

/// RM sections 17.4.18 and 17.4.23: LOCK level 1 protects TIMx_AF1.
#[test]
fn lock_level_1_keeps_af1() {
    for (base, ..) in BREAKS {
        let mut b = chip(base);
        b.set(reg::BDTR, 0b01 << 8).set(AF1, 0);
        assert_eq!(b.read(AF1), 1, "{base:#x}");
    }
}

/// RM section 10.1.2, PVDL, connects the voltage detector to the system break
/// of TIM1, TIM16 and TIM17. Section 17.4.5: SBIF of TIM1 tells that it is
/// active, and by figure 17-41 whatever BKE says. Section 20.3.4 has none.
#[test]
fn the_voltage_detector_breaks_the_three_timers_with_pvdl() {
    for (base, pin, af) in BREAKS {
        for (locked, bke) in [(true, BKE), (true, 0), (false, BKE)] {
            let mut b = chip(base);
            alternate(&mut b, pin, af);
            drive(&mut b, pin);
            b.mcu.write(0x4000_7004, Size::Word, 0b111 << 4 | 1).unwrap(); // PWR_CR2: PVDT and PVDE
            b.mcu.write(SYSCFG + 4, Size::Word, u32::from(locked) << 2).unwrap();
            b.at(2000).set(reg::BDTR, MOE | bke | BKP).at(2100);
            assert_eq!(b.read(reg::BDTR) & MOE, MOE, "{base:#x}");
            b.mcu.volts_set(2.5);
            b.at(4000);
            let broken = locked && bke != 0;
            assert_eq!(b.read(reg::BDTR) & MOE == 0, broken, "{base:#x}");
            assert_eq!(b.read(reg::SR) & BIF != 0, broken, "{base:#x}");
            assert_eq!(b.read(reg::SR) & SBIF != 0, locked && base == TIM1_BASE, "{base:#x}");
        }
    }
}

/// RM sections 17.4.3 and 18.4.3, external clock mode 2: the counter counts the
/// rising edges of ETR, which is a pin with ETRSEL 0000 (sections 17.4.23 and
/// 18.4.18).
#[test]
fn etr_clocks_tim1_and_tim3() {
    for (base, pin, af) in [(TIM1_BASE, "PA12", 2), (TIM3_BASE, "PA1", 12)] {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        let driver = drive(&mut b, pin);
        b.at(50).set(reg::SMCR, ECE).at(100).set(reg::CR1, CEN);
        for count in 1..4 {
            b.mcu.drive(driver, Drive::High);
            let now = b.mcu.cycles();
            assert_eq!(b.at(now + 10).read(reg::CNT), count, "{base:#x}");
            b.mcu.drive(driver, Drive::Low);
            b.at(now + 20);
        }
    }
}

/// RM section 10.1.3 numbers the DMA requests of the timers, and the bits of
/// TIMx_DIER enable each. The bits of TIMx_EGR make the events: sections
/// 17.4.6, 18.4.6 and 20.3.5.
#[test]
fn every_dma_request_of_a_timer_moves_an_item() {
    let compare = |x| (ccde(x), ccg(x));
    let (update, trigger, com) = ((UDE, UG), (TDE, TG), (COMDE, COMG));
    let requests = [
        (0x13, TIM1_BASE, compare(1)),
        (0x14, TIM1_BASE, compare(2)),
        (0x15, TIM1_BASE, compare(3)),
        (0x16, TIM1_BASE, compare(4)),
        (0x17, TIM1_BASE, com),
        (0x18, TIM1_BASE, trigger),
        (0x19, TIM1_BASE, update),
        (0x20, TIM3_BASE, compare(1)),
        (0x21, TIM3_BASE, compare(2)),
        (0x22, TIM3_BASE, compare(3)),
        (0x23, TIM3_BASE, compare(4)),
        (0x24, TIM3_BASE, update),
        (0x25, TIM3_BASE, trigger),
        (0x2D, TIM16_BASE, compare(1)),
        (0x2E, TIM16_BASE, update),
        (0x2F, TIM17_BASE, compare(1)),
        (0x30, TIM17_BASE, update),
    ];
    for (number, base, (enable, event)) in requests {
        let mut b = chip(base);
        for (at, value) in [
            (SYSCFG + 8, 0x3F_3F00 | number),       // SYSCFG_CFGR3: DMA1_MAP
            (0x2000_0100, 0x1234_5678),             // The source
            (0x4002_0010, 0x2000_0100),             // DMA_CPAR1
            (0x4002_0014, 0x2000_0200),             // DMA_CMAR1
            (0x4002_000C, 2),                       // DMA_CNDTR1
            (0x4002_0008, 0b10 << 14 | 0b10 << 12), // DMA_CCR1: words
            (0x4002_0008, 0b10 << 14 | 0b10 << 12 | 1),
        ] {
            b.mcu.write(at, Size::Word, value).unwrap();
        }
        if enable == COMDE {
            b.set(reg::CR2, CCPC);
        }
        b.set(reg::DIER, enable).at(100);
        let left = |b: &mut Chip| b.mcu.read(0x4002_000C, Size::Word).unwrap();
        assert_eq!(left(&mut b), 2, "request {number:#x}");
        b.set(reg::EGR, event).at(150);
        assert_eq!(left(&mut b), 1, "request {number:#x}");
        assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0x1234_5678), "request {number:#x}");
    }
}

/// RM sections 17.4.25 and 17.4.26: TIM1_DCR is at 0x3DC and TIM1_DMAR at
/// 0x3E0, and DBA counts registers from TIM1_CR1. The channel writes
/// TIM1_CCR5 and TIM1_CCR6, registers 18 and 19, at one update event.
#[test]
fn a_dma_burst_reaches_the_registers_from_dba_on() {
    let mut b = chip(TIM1_BASE);
    b.set(0x3DC, 1 << 8 | 18);
    for (at, value) in [
        (SYSCFG + 8, 0x3F_3F19),
        (0x2000_0100, 11),
        (0x2000_0104, 22),
        (0x4002_0010, TIM1_BASE + 0x3E0),
        (0x4002_0014, 0x2000_0100),
        (0x4002_000C, 2),
        // Words, MINC and DIR, from memory.
        (0x4002_0008, 0b10 << 14 | 0b10 << 12 | 1 << 10 | 1 << 5),
        (0x4002_0008, 0b10 << 14 | 0b10 << 12 | 1 << 10 | 1 << 5 | 1),
    ] {
        b.mcu.write(at, Size::Word, value).unwrap();
    }
    b.set(reg::DIER, UDE).at(100).set(reg::EGR, UG).at(200);
    assert_eq!((b.read(0x48), b.read(0x4C)), (11, 22));
}

/// RM section 11.3.5.5: a bulk transfer moves a block and acknowledges it once.
/// Puya's example TIM1_DMABurst_twice has a timer burst for each update that
/// way: "each burst updates three registers".
#[test]
fn each_update_moves_a_burst_as_a_bulk_transfer() {
    let mut b = chip(TIM1_BASE);
    b.set(0x3DC, 1 << 8 | 18);
    for (index, value) in (0..).zip([11, 22, 33, 44, 55, 66]) {
        b.mcu.write(0x2000_0100 + 4 * index, Size::Word, value).unwrap();
    }
    // Words, MNORLD, MINC, TRANST, CIRC and DIR.
    let ccr = 1 << 21 | 0b10 << 14 | 0b10 << 12 | 1 << 10 | 0b111 << 5;
    for (at, value) in [
        (SYSCFG + 8, 0x3F_3F19),
        (0x4002_0010, TIM1_BASE + 0x3E0),
        (0x4002_0014, 0x2000_0100),
        (0x4002_000C, 2),
        (0x4002_0018, 3), // DMA_CNBTR1
        (0x4002_0008, ccr),
        (0x4002_0008, ccr | 1),
    ] {
        b.mcu.write(at, Size::Word, value).unwrap();
    }
    b.set(reg::DIER, UDE);
    for (at, values) in [(1_000, (11, 22)), (2_000, (33, 44)), (3_000, (55, 66))] {
        b.at(at).set(reg::EGR, UG).at(at + 200);
        assert_eq!((b.read(0x48), b.read(0x4C)), values);
    }
}

/// TIM14, TIM16 and TIM17 have no TIMx_SMCR (RM chapters 19 and 20), which
/// HAL_TIM_IC_Start_IT and its like read on every timer.
#[test]
fn the_place_of_smcr_takes_only_0() {
    for base in [TIM14_BASE, TIM16_BASE, TIM17_BASE] {
        let mut b = chip(base);
        assert_eq!(b.set(reg::SMCR, 0).read(reg::SMCR), 0);
        assert!(b.refused(reg::SMCR, 1).contains("reserved bit of TIMx_SMCR"));
    }
}

/// RM sections 17.4.1 and 18.4.1, OPM: the counter stops at the next update
/// event. Sections 19.4.1 and 20.3.1 have none.
#[test]
fn a_one_pulse_counter_stops_at_the_update_event() {
    for (base, _) in TIMERS {
        let mut b = chip(base);
        if ![TIM1_BASE, TIM3_BASE].contains(&base) {
            let text = b.refused(reg::CR1, OPM);
            assert!(text.contains("reserved bit of TIMx_CR1"), "{text}");
            continue;
        }
        b.set(reg::ARR, 9).at(100).set(reg::CR1, OPM | CEN);
        assert_eq!((b.at(109).read(reg::CNT), b.read(reg::CR1)), (9, OPM | CEN), "{base:#x}");
        assert_eq!((b.at(150).read(reg::CNT), b.read(reg::CR1)), (0, OPM), "{base:#x}");
    }
}

/// RM section 19.4.11: TI1SEL has TIM14 capture RTCCLK (0001), HSE/32 (0010) or
/// MCO (0011). Section 20.3.14: that of TIM16 and TIM17 is MCO (0010), HSE/32
/// (0011) or the LSI (0110).
#[test]
fn tisel_has_the_timers_capture_the_clocks_of_rcc() {
    let sources: [(u32, &[(u32, f64)]); 3] = [
        (TIM14_BASE, &[(0b0001, 32_768.0), (0b0010, 750_000.0), (0b0011, 62_500.0)]),
        (TIM16_BASE, &[(0b0010, 62_500.0), (0b0011, 750_000.0), (0b0110, 32_768.0)]),
        (TIM17_BASE, &[(0b0010, 62_500.0), (0b0011, 750_000.0), (0b0110, 32_768.0)]),
    ];
    for (base, sources) in sources {
        let mut b = chip(base);
        let ends = ["PF0", "PF1"].map(|pad| b.mcu.pad(pad).unwrap());
        let settles = Some(Time::from_us(100));
        crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 24_000_000, settles);
        b.or(0x4002_1060, 1); // RCC_CSR: LSION
        b.or(0x4002_1000, 1 << 16).at(40_000); // RCC_CR: HSEON
        // RCC_BDCR: RTCSEL, the LSI, and RTCEN, with DBP in PWR_CR1.
        b.or(0x4000_7000, 1 << 8).or(0x4002_105C, 0b10 << 8).or(0x4002_105C, 1 << 15);
        // The HSI, 8 MHz, over 128 on MCO.
        b.or(RCC_CFGR, 0b1110 << 28 | 0b011 << 24);
        for &(source, expected) in sources {
            captures_at(&mut b, 8_000_000, (TISEL, source), expected);
        }
    }
}

/// RM sections 17.4, 18.4, 19.4 and 20.3: what the manual reserves, and what
/// the model refuses by name.
#[test]
fn what_the_timers_lack_is_refused() {
    for (base, offset, value, why) in [
        (TIM1_BASE, reg::CR1, UIFREMAP, "reserved bit of TIMx_CR1"),
        (TIM3_BASE, reg::CR1, UIFREMAP, "reserved bit of TIMx_CR1"),
        (TIM1_BASE, reg::CR2, MMS_3, "encoder clock"),
        (TIM3_BASE, reg::CR2, MMS_3, "encoder clock"),
        (TIM1_BASE, reg::CR2, 1 << 20, "reserved bit of TIMx_CR2"),
        (TIM1_BASE, reg::BDTR, 1 << 16, "reserved bit of TIMx_BDTR"),
        (TIM1_BASE, reg::EGR, 1 << 8, "reserved bit of TIMx_EGR"),
        // Combined and asymmetric PWM.
        (TIM1_BASE, reg::CCMR1, 1 << 16 | 0b100 << 4, "a reserved TIMx_CCMRx OCxM value"),
        (TIM1_BASE, reg::CCMR1, 1 << 16 | 0b110 << 4, "a reserved TIMx_CCMRx OCxM value"),
        (TIM1_BASE, reg::CCR1, 1 << 16, "phase shift"),
        (TIM1_BASE, AF1, 1 << 20, "phase shift"),
        (TIM1_BASE, AF1, 1 << 18, "INTR_SEL"),
        (TIM1_BASE, AF1, 0b0110 << 14, "reserved TIMx_AF1 ETRSEL value"),
        (TIM3_BASE, AF1, 0b0101 << 14, "reserved TIMx_AF1 ETRSEL value"),
        (TIM1_BASE, AF2, 0b010 << 16, "reserved TIMx_AF2 OCRSEL value"),
        (TIM3_BASE, AF2, 0b010 << 16, "reserved TIMx_AF2 OCRSEL value"),
        (TIM3_BASE, TISEL, 0b0011, "reserved"),
        (TIM3_BASE, reg::SMCR, SMS_3, "reserved bit of TIMx_SMCR"),
        (TIM3_BASE, reg::CCMR1, 1 << 16, "reserved bit of TIMx_CCMRx"),
        (TIM14_BASE, reg::DIER, UDE, "reserved bit of TIMx_DIER"),
        (TIM14_BASE, TISEL, 0b0100, "reserved"),
        (TIM16_BASE, reg::CR1, DIR, "reserved bit of TIMx_CR1"),
        (TIM16_BASE, reg::CR2, timer::CCUS, "reserved bit of TIMx_CR2"),
        (TIM16_BASE, TISEL, 0b0001, "reserved"),
        (TIM16_BASE, TISEL, 0b0100, "the RTC's alarm"),
        (TIM17_BASE, TISEL, 0b0101, "the failure of the LSE"),
    ] {
        let text = chip(base).refused(offset, value);
        let found = text.to_lowercase().contains(&why.to_lowercase());
        assert!(found, "{base:#x} {offset:#x}: {text}");
    }
    // The places of the PY32F031's TIMx_DCR, TIMx_DMAR and TIMx_OR.
    for offset in [0x4C, 0x50] {
        assert!(chip(TIM3_BASE).mcu.read(TIM3_BASE + offset, Size::Word).is_err());
        assert!(chip(TIM14_BASE).mcu.read(TIM14_BASE + offset, Size::Word).is_err());
    }
}

/// The comparators of the chip, with their positive inputs on PA1 and PA3
/// against 2 V.
struct Comparators([SourceId; 2]);

impl Comparators {
    fn on(b: &mut Chip) -> Comparators {
        let gnd = b.mcu.rails.gnd;
        let mut source = |pin, volts| {
            let net = b.mcu.pad(pin).unwrap();
            b.mcu.sim.source_add(net, gnd, volts)
        };
        let inputs = [source("PA1", 1.0), source("PA3", 1.0)];
        source("PB1", 2.0);
        source("PB7", 2.0);
        b.or(0x4002_1040, 0b11 << 21); // COMP1EN and COMP2EN in RCC_APBENR2
        // INPSEL, INMSEL and EN.
        b.mcu.write(0x4001_0200, Size::Word, 2 << 5 | 1).unwrap();
        b.mcu.write(0x4001_0210, Size::Word, 2 << 5 | 1 << 1 | 1).unwrap();
        Comparators(inputs)
    }

    /// Have the output of COMP1, 0, or COMP2 be `high` at cycle `at`.
    fn switch(&self, b: &mut Chip, which: usize, high: bool, at: u64) {
        b.at(at - 1);
        let now = b.mcu.now();
        b.mcu.nets_mut().source_set(self.0[which], if high { 3.0 } else { 1.0 }, now);
        b.at(at);
        let net = b.mcu.nets().find(["COMP1_TIM", "COMP2_TIM"][which]).unwrap();
        assert_eq!(b.mcu.nets().level(net) == Level::High, high);
    }
}

/// RM sections 17.4.22 and 18.4.17: TIxSEL 0001 is COMP1 and 0010 COMP2, for
/// each input of TIM1 and TIM3.
#[test]
fn each_channel_of_tim1_and_tim3_captures_a_comparator() {
    for base in [TIM1_BASE, TIM3_BASE] {
        for channel in 1..=4 {
            for which in [0, 1] {
                let mut b = chip(base);
                let comparators = Comparators::on(&mut b);
                let (ccmr, shift) =
                    ([reg::CCMR1, reg::CCMR2][(channel - 1) / 2], 8 * ((channel - 1) % 2));
                b.set(TISEL, (which as u32 + 1) << (8 * (channel - 1)));
                b.set(ccmr, 1 << shift).set(reg::CCER, 1 << (4 * (channel - 1)));
                b.at(100).set(reg::CR1, CEN);
                comparators.switch(&mut b, 1 - which, true, 150);
                assert_eq!(b.at(160).read(reg::SR) & ccif(channel), 0);
                comparators.switch(&mut b, which, true, 200);
                assert_eq!(b.at(210).read(reg::SR) & ccif(channel), ccif(channel));
                let captured = b.read(reg::ccr(channel));
                assert!((99..=103).contains(&captured), "{base:#x}, TI{channel}: {captured}");
            }
        }
    }
}

/// RM sections 17.4.23 and 18.4.18: ETRSEL 0001 is COMP1 and 0010 COMP2. The
/// ADC's watchdog is 0101 on TIM1 and 0110 on TIM3.
#[test]
fn the_comparators_and_the_watchdog_clock_tim1_and_tim3_as_etr() {
    for (base, watchdog) in [(TIM1_BASE, 0b0101), (TIM3_BASE, 0b0110)] {
        for which in [0, 1] {
            let mut b = chip(base);
            let comparators = Comparators::on(&mut b);
            b.set(AF1, (which as u32 + 1) << 14).set(reg::SMCR, ECE).set(reg::CR1, CEN);
            for (at, high) in [(200, true), (220, false), (240, true), (260, false), (280, true)] {
                comparators.switch(&mut b, which, high, at);
                comparators.switch(&mut b, 1 - which, !high, at + 10);
            }
            assert_eq!(b.at(300).read(reg::CNT), 3, "{base:#x}");
        }
        let mut b = chip(base);
        b.set(AF1, watchdog << 14).set(reg::SMCR, ECE).set(reg::CR1, CEN).at(200);
        let net = b.mcu.nets().find("ADC_AWD_OUT").unwrap();
        // PA0 is above a window of 0 V, and the ADC converts it with PCLK, once
        // it has started.
        let (pa0, gnd) = (b.mcu.pad("PA0").unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(pa0, gnd, 1.0);
        b.or(0x4002_1040, 1 << 20);
        const ADC: u32 = 0x4001_2400;
        for (offset, value) in
            [(adc::CCR, 0b11 << 16), (adc::TR, 0), (adc::CFGR, 1 << 23), (adc::CR, 1)]
        {
            b.mcu.write(ADC + offset, Size::Word, value).unwrap();
        }
        b.at(300).mcu.write(ADC + adc::CR, Size::Word, 1 << 2).unwrap();
        b.at(330);
        assert_eq!((b.mcu.nets().level(net), b.read(reg::CNT)), (Level::High, 1), "{base:#x}");
    }
}

/// RM sections 17.4.23 and 20.3.15: BKCMP1E and BKCMP2E connect the comparators
/// to the break, and BKCMP1P and BKCMP2P invert them.
#[test]
fn either_comparator_breaks_the_three_timers() {
    for (base, ..) in BREAKS {
        for which in [0, 1] {
            for inverted in [false, true] {
                let mut b = chip(base);
                let comparators = Comparators::on(&mut b);
                comparators.switch(&mut b, which, inverted, 200);
                let polarity = u32::from(inverted) << (10 + which);
                b.set(AF1, 1 << (1 + which) | polarity).set(reg::BDTR, MOE | BKE | BKP);
                comparators.switch(&mut b, 1 - which, true, 220);
                assert_eq!(b.at(230).read(reg::BDTR) & MOE, MOE, "{base:#x}");
                comparators.switch(&mut b, which, !inverted, 240);
                b.at(245);
                assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (0, BIF));
            }
        }
    }
    // The manual does not say how they go together with BKP clear.
    let mut b = chip(TIM1_BASE);
    Comparators::on(&mut b);
    b.at(200).set(AF1, 0b11 << 1);
    assert!(b.refused(reg::BDTR, BKE).contains("more than one of its pin and the comparators"));
}

/// RM sections 17.4.24 and 18.4.19: OCRSEL 000 is COMP1 and 001 COMP2. Section
/// 17.4.7, OC1CE: OC1REF is cleared while the input is high.
#[test]
fn ocrsel_has_either_comparator_clear_an_output() {
    for (base, pin, af) in [(TIM1_BASE, "PA8", 2), (TIM3_BASE, "PA6", 1)] {
        for which in [0, 1] {
            let mut b = chip(base);
            alternate(&mut b, pin, af);
            let comparators = Comparators::on(&mut b);
            // OC1 active throughout.
            b.set(AF2, (which as u32) << 16).set(reg::ARR, 9).set(reg::ccr(1), 20);
            b.set(reg::CCMR1, oc1m(mode::PWM1) | timer::OC1CE).set(reg::CCER, CC1E);
            if base == TIM1_BASE {
                b.set(reg::BDTR, MOE);
            }
            b.at(100).set(reg::CR1, CEN);
            let level = |b: &Chip| b.mcu.nets().level(b.mcu.pad(pin).unwrap());
            comparators.switch(&mut b, 1 - which, true, 200);
            assert_eq!(level(b.at(215)), Level::High, "{base:#x}");
            comparators.switch(&mut b, which, true, 220);
            assert_eq!(level(b.at(235)), Level::Low, "{base:#x}");
            let change = b.refused(AF2, (1 - which as u32) << 16);
            assert!(change.contains("OCRSEL) in use"), "{change}");
            comparators.switch(&mut b, which, false, 240);
            assert_eq!(level(b.at(255)), Level::High, "{base:#x}");
        }
    }
}

/// RM sections 17.4, 18.4, 19.4 and 20.3.
#[test]
fn a_timer_lists_the_registers_its_capabilities_name() {
    for (caps, registers) in [
        (model::TIM1, model::TIM1_REGISTERS),
        (model::TIM3, model::TIM3_REGISTERS),
        (model::TIM14, model::TIM14_REGISTERS),
        (model::TIM16, model::TIM16_REGISTERS),
    ] {
        lists(&caps, registers);
    }
}
