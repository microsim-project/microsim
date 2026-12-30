//! Tests of the PY32F031's timers against the PY32F031 Reference Manual V0.6
//! ("RM"). The pins are those of the PY32F031 Datasheet V1.1 tables 3-3 to 3-5.

use microsim_core::FindingKind;
use microsim_stm32::timer::{COMDE, COMG, DIR, ECE, SMS_3, TDE, TG, UIFREMAP, ccof, icif, icir};

use super::f040::{SYSCFG, TIM2_BASE, alternate, drive};
use super::*;
use crate::py32f031;
use crate::testing::Bench as Chip;
use crate::timer::f031 as model;

/// Every timer and its first interrupt: RM table 12-1.
const TIMERS: [(u32, u32); 5] =
    [(TIM1_BASE, 13), (TIM2_BASE, 15), (TIM14_BASE, 19), (TIM16_BASE, 21), (TIM17_BASE, 22)];

/// TIM1_CH1 in SYSCFG_CFGR3: RM section 10.1.3.
const FIRST_REQUEST: u32 = 11;

/// The chip with its ports, SYSCFG, the DMA, PWR and the timers clocked, for a
/// test of the timer at `base`.
fn chip(base: u32) -> Chip {
    let mut b = Chip::with(Config::new(py32f031::device()), base);
    b.mcu.volts_set(3.3);
    b.or(0x4002_1034, 0b10_0011) // RCC_IOPENR
        .or(0x4002_1038, 1) // RCC_AHBENR: DMA
        .or(0x4002_103C, 1 << 28 | 1) // RCC_APBENR1: PWR and TIM2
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

/// RM table 12-1 has the positions of the interrupts, and section 18.3.2: "the
/// counter starts counting 1 clock cycle after setting the CEN bit". Sections
/// 18.4.12, 19.4.12, 20.4.9 and 21.3.10: TIMx_ARR is 0xFFFF after reset.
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

/// RM section 19.2: "32-bit up, down, up/down auto-reload counter". Sections
/// 19.4.10 and 19.4.12 to 19.4.16 have TIM2_CNT, TIM2_ARR and TIM2_CCRx with 32
/// bits.
#[test]
fn tim2_counts_with_32_bits() {
    let mut b = chip(TIM2_BASE);
    b.set(reg::ARR, 0xFFFF_FFFF).set(reg::CNT, 0xFFFF).set(reg::CCR4, 0x1_0005);
    b.at(100).set(reg::CR1, CEN);
    assert_eq!((b.at(104).read(reg::CNT), b.read(reg::SR) & ccif(4)), (0x1_0003, 0));
    assert_eq!(b.at(110).read(reg::SR) & (ccif(4) | UIF), ccif(4));
    b.set(reg::CNT, 0xFFFF_FFFE).at(120);
    assert_eq!(b.read(reg::SR) & UIF, UIF);
    assert!(b.read(reg::CNT) < 10);
    for base in [TIM1_BASE, TIM14_BASE, TIM16_BASE] {
        for offset in [reg::CNT, reg::ARR, reg::CCR1] {
            let text = chip(base).refused(offset, 0x1_0000);
            assert!(text.contains("reserved bit"), "{text}");
        }
    }
}

/// RM section 19.3.9: in PWM mode 1 the output is active while CNT < CCRx. The
/// timers with a break need MOE too (table 18-3).
#[test]
fn every_channel_drives_its_pin_with_pwm() {
    for (base, channel, pin, af) in [
        (TIM1_BASE, 1, "PA8", 2),
        (TIM1_BASE, 2, "PA9", 2),
        (TIM1_BASE, 3, "PA10", 2),
        (TIM1_BASE, 4, "PA11", 2),
        (TIM2_BASE, 1, "PA6", 1),
        (TIM2_BASE, 2, "PA7", 1),
        (TIM2_BASE, 3, "PB0", 1),
        (TIM2_BASE, 4, "PB1", 1),
        (TIM14_BASE, 1, "PA4", 4),
        (TIM16_BASE, 1, "PB8", 2),
        (TIM17_BASE, 1, "PB9", 2),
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

/// RM sections 18.3.11 and 21.2.10: the complementary output has a dead-time of
/// DTG after the change of the reference.
#[test]
fn the_complementary_outputs_follow_with_a_dead_time() {
    for (base, pins, afs) in [
        (TIM1_BASE, ["PA8", "PB13"], [2, 2]),
        (TIM16_BASE, ["PB8", "PB6"], [2, 2]),
        (TIM17_BASE, ["PB9", "PB7"], [2, 2]),
    ] {
        let mut b = chip(base);
        for (pin, af) in pins.into_iter().zip(afs) {
            alternate(&mut b, pin, af);
        }
        b.set(reg::ARR, 9).set(reg::CCR1, 3).set(reg::CCMR1, oc1m(mode::PWM1));
        b.set(reg::BDTR, MOE | 2).set(reg::CCER, CC1E | CC1NE).at(100).set(reg::CR1, CEN).at(119);
        // The reference falls at 103 and rises at 110.
        let ch1 = [(103, Level::Low), (112, Level::High), (113, Level::Low)];
        assert!(history(&b, pins[0]).ends_with(&ch1), "{base:#x}");
        let ch1n = [(105, Level::High), (110, Level::Low), (115, Level::High)];
        assert!(history(&b, pins[1]).ends_with(&ch1n), "{base:#x}");
    }
}

/// RM sections 18.4.5, 19.4.5, 20.4.3 and 21.3.4: ICxIR is set if the rising
/// edge triggers the capture, and ICxIF if the falling one does.
#[test]
fn the_status_shows_which_edge_each_channel_captured() {
    for (base, channel, pin, af) in [
        (TIM1_BASE, 1, "PA8", 2),
        (TIM2_BASE, 2, "PA7", 1),
        (TIM14_BASE, 1, "PA4", 4),
        (TIM16_BASE, 1, "PB8", 2),
        (TIM17_BASE, 1, "PB9", 2),
    ] {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        let driver = drive(&mut b, pin);
        b.at(50).set(reg::CCMR1, 0b01 << (8 * (channel - 1)));
        b.set(reg::CCER, 0b1011 << (4 * (channel - 1))).at(100).set(reg::CR1, CEN);
        let flags = ccif(channel) | ccof(channel) | icir(channel) | icif(channel);
        for (level, edge) in [(Drive::High, icir(channel)), (Drive::Low, icif(channel))] {
            b.mcu.drive(driver, level);
            let cycle = b.mcu.cycles() + 10;
            let status = b.at(cycle).read(reg::SR) & flags;
            assert_eq!(status, ccif(channel) | edge, "{base:#x}, channel {channel}");
            b.read(reg::ccr(channel));
            assert_eq!(b.read(reg::SR) & flags, 0, "{base:#x}, channel {channel}");
        }
    }
}

/// RM tables 18-2 and 19-2. The field TS in section 18.4.3 has TIM2 as ITR2 of
/// TIM1 and reserves ITR1, but Puya's example TIM1_TIM2_Cascade has TIM1 follow
/// TIM2 by ITR1. No hardware test has settled it. The masters send CNT_EN with
/// MMS 001.
#[test]
fn tim1_and_tim2_start_each_other_by_their_internal_triggers() {
    for (slave, masters) in
        [(TIM1_BASE, [None, Some(TIM2_BASE), None]), (TIM2_BASE, [Some(TIM1_BASE), None, None])]
    {
        for (trigger, master) in (0..).zip(masters) {
            let mut b = chip(slave);
            let smcr = trigger << 4 | 0b110;
            let Some(master) = master else {
                let text = b.refused(reg::SMCR, smcr);
                let missing = "internal trigger that the timer does not have";
                assert!(text.contains(missing), "{text}");
                continue;
            };
            b.mcu.write(master + reg::CR2, Size::Word, 0b001 << 4).unwrap();
            b.set(reg::SMCR, smcr).at(100);
            b.mcu.write(master + reg::CR1, Size::Word, CEN).unwrap();
            assert_eq!(b.at(150).read(reg::CNT), 50, "{slave:#x}, ITR{trigger}");
        }
    }
}

/// RM tables 18-2 and 19-2: ITR3 is OC1 of TIM17 for TIM1, and of TIM14 for
/// TIM2.
#[test]
fn the_output_of_a_timer_without_trgo_starts_another() {
    for (slave, master) in [(TIM1_BASE, TIM17_BASE), (TIM2_BASE, TIM14_BASE)] {
        let mut b = chip(slave);
        let mut write = |offset, value| b.mcu.write(master + offset, Size::Word, value).unwrap();
        write(reg::CCR1, 10);
        write(reg::CCMR1, oc1m(mode::PWM2));
        if master == TIM17_BASE {
            write(reg::BDTR, MOE);
        }
        write(reg::CCER, CC1E);
        b.set(reg::SMCR, 3 << 4 | 0b110).at(100);
        b.mcu.write(master + reg::CR1, Size::Word, CEN).unwrap();
        assert_eq!(b.at(109).read(reg::CR1) & CEN, 0, "{slave:#x}");
        let count = b.at(150).read(reg::CNT);
        assert!((38..=40).contains(&count), "{slave:#x}: {count}");
    }
}

/// RM section 18.3.16: with SMS 1000 and OCxM 1000 or 1001, "the pulse starts
/// as soon as the trigger occurs", and with a new trigger before its end "the
/// pulse is extended". Counting up, CCRx is 0 and "the ARR register sets the
/// pulse length".
#[test]
fn a_trigger_extends_the_pulse_of_tim1s_retriggerable_mode() {
    // OCxM 1000 is active until the trigger, so CC1P makes the pulse high.
    for (ocm, polarity) in [(0b1000, CC1P), (0b1001, 0)] {
        let mut b = chip(TIM1_BASE);
        alternate(&mut b, "PA8", 2);
        alternate(&mut b, "PA9", 2);
        let driver = drive(&mut b, "PA9");
        b.at(50).set(reg::ARR, 49).set(reg::CCR1, 0);
        // OC1M, and TI2 captured by channel 2.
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

/// RM sections 18.3.12 and 21.2.11: a break clears MOE.
#[test]
fn bkin_breaks_the_three_timers() {
    for (base, pin, af) in BREAKS {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        let driver = drive(&mut b, pin);
        b.at(50).set(reg::BDTR, MOE | BKE | BKP).at(100);
        assert_eq!(b.read(reg::BDTR) & MOE, MOE, "{base:#x}");
        b.mcu.drive(driver, Drive::High);
        b.at(110);
        assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (0, BIF), "{base:#x}");
    }
}

/// AN1034E, with the erratum of a break and a pair that idles apart, is about
/// the PY32F040 alone, and AN1038 V1.6 has none like it.
#[test]
fn a_break_with_a_pair_that_idles_apart_is_no_finding() {
    for base in [TIM1_BASE, TIM16_BASE, TIM17_BASE] {
        let mut b = chip(base);
        b.mcu.sim.allow(FindingKind::FloatingInput);
        b.set(reg::CR2, ois(1)).set(reg::BDTR, BKE | BKP | MOE);
        b.at(50).set(reg::CCER, CC1E | CC1NE);
        let mut found = b.mcu.sim.findings().iter();
        assert!(!found.any(|found| found.kind == FindingKind::Erratum), "{base:#x}");
    }
}

/// RM section 10.1.2, PVD_LOCK, connects the voltage detector to the break of
/// TIM1, TIM16 and TIM17.
#[test]
fn the_voltage_detector_breaks_the_three_timers_with_pvd_lock() {
    for (base, pin, af) in BREAKS {
        for locked in [true, false] {
            let mut b = chip(base);
            alternate(&mut b, pin, af);
            drive(&mut b, pin);
            b.mcu.write(0x4000_7004, Size::Word, 0b111 << 4 | 1).unwrap(); // PWR_CR2: PVDT and PVDE
            b.mcu.write(SYSCFG + 4, Size::Word, u32::from(locked) << 2).unwrap();
            b.at(1000).set(reg::BDTR, MOE | BKE | BKP).at(1100);
            assert_eq!(b.read(reg::BDTR) & MOE, MOE, "{base:#x}");
            b.mcu.volts_set(2.5);
            b.at(2000);
            assert_eq!(b.read(reg::BDTR) & MOE == 0, locked, "{base:#x}");
        }
    }
}

/// The chip with both comparators low from cycle 1000 on: PB8 and PB6 at 1 V
/// against PB1 and PB7 at 2 V. RM sections 15.4.1 and 15.4.3 have them all as
/// INPSEL and INMSEL 0.
fn with_comparators(base: u32) -> Chip {
    let mut b = chip(base);
    let gnd = b.mcu.rails.gnd;
    for (pin, volts) in [("PB8", 1.0), ("PB1", 2.0), ("PB6", 1.0), ("PB7", 2.0)] {
        let net = b.mcu.pad(pin).unwrap();
        b.mcu.sim.source_add(net, gnd, volts);
    }
    b.or(0x4002_1040, 0b11 << 21); // RCC_APBENR2: COMP1 and COMP2
    b.or(SYSCFG + 0x24, 1 << 8 | 1 << 1 | 1 << 6 | 1 << 7); // PB_ANA2EN
    b.or(0x4001_0200, 1).or(0x4001_0210, 1).at(1000);
    b
}

/// Put the positive input of COMP1 or COMP2 at `volts`.
fn compare(b: &mut Chip, comparator: usize, volts: f64) {
    let (net, gnd) = (b.mcu.pad(["PB8", "PB6"][comparator - 1]).unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.nets().source_between(net, gnd).unwrap();
    b.mcu.sim.source_set(source, volts);
}

/// RM section 10.1.2, COMPx_BRK_TIMy, in bits 3 to 8.
#[test]
fn a_comparator_that_syscfg_connects_breaks_its_timer() {
    for (index, (base, pin, af)) in BREAKS.into_iter().enumerate() {
        for comparator in [1, 2] {
            for connected in 0..6 {
                let mut b = with_comparators(base);
                alternate(&mut b, pin, af);
                drive(&mut b, pin);
                b.or(SYSCFG + 4, 1 << (3 + connected));
                b.set(reg::BDTR, MOE | BKE | BKP).at(1100);
                assert_eq!(b.read(reg::BDTR) & MOE, MOE);
                compare(&mut b, comparator, 3.0);
                b.at(1120);
                let broken = b.read(reg::BDTR) & MOE == 0;
                let expected = connected == 2 * index + comparator - 1;
                assert_eq!(broken, expected, "{base:#x}, COMP{comparator}, bit {connected}");
            }
        }
    }
}

/// RM section 10.1.2, COMPx_OCREF_CLR_TIMy, in bits 9 to 12.
#[test]
fn a_comparator_that_syscfg_connects_clears_ocxref() {
    for (index, (base, pin, af)) in
        [(TIM1_BASE, "PA8", 2), (TIM2_BASE, "PA6", 1)].into_iter().enumerate()
    {
        for comparator in [1, 2] {
            for connected in 0..4 {
                let mut b = with_comparators(base);
                alternate(&mut b, pin, af);
                b.or(SYSCFG + 4, 1 << (9 + connected));
                b.set(reg::ARR, 99).set(reg::CCR1, 80);
                b.set(reg::CCMR1, oc1m(mode::PWM1) | timer::OC1CE).set(reg::CCER, CC1E);
                if base == TIM1_BASE {
                    b.set(reg::BDTR, MOE);
                }
                b.at(1100).set(reg::CR1, CEN).at(1120);
                let net = b.mcu.pad(pin).unwrap();
                assert_eq!(b.mcu.nets().level(net), Level::High);
                compare(&mut b, comparator, 3.0);
                b.at(1130);
                let clears = connected == index + 2 * (comparator - 1);
                let expected = if clears { Level::Low } else { Level::High };
                let level = b.mcu.nets().level(net);
                assert_eq!(level, expected, "{base:#x} {comparator} {connected}");
            }
        }
    }
}

/// RM section 10.1.1, ETR_SRC_TIM1 and ETR_SRC_TIM2: 01 is COMP1 and 10 COMP2.
/// 00 is the pin, which only TIM1 has, so
/// that TIM2 reads a floating input. Section 18.3.4, external clock mode 2:
/// the counter counts the rising edges of ETR.
#[test]
fn syscfg_selects_the_source_of_etr() {
    for (base, shift) in [(TIM1_BASE, 8), (TIM2_BASE, 12)] {
        for select in 0..3 {
            let mut b = with_comparators(base);
            alternate(&mut b, "PA12", 2);
            let driver = drive(&mut b, "PA12");
            b.or(SYSCFG, select << shift);
            // The input that TIM2 has no pin for floats.
            if (base, select) == (TIM2_BASE, 0) {
                b.mcu.sim.allow(FindingKind::FloatingInput);
            }
            b.at(1050).set(reg::SMCR, ECE).at(1100).set(reg::CR1, CEN);
            let floats = b.mcu.sim.findings().iter().any(|found| found.by.contains("ETR"));
            assert_eq!(floats, (base, select) == (TIM2_BASE, 0));
            let mut counts = Vec::new();
            for raised in 0..3 {
                match raised {
                    0 => b.mcu.drive(driver, Drive::High),
                    comparator => compare(&mut b, comparator, 3.0),
                }
                let now = b.mcu.cycles();
                counts.push(b.at(now + 10).read(reg::CNT));
            }
            let expected = match (select, base) {
                (0, TIM2_BASE) => [0, 0, 0],
                (0, _) => [1, 1, 1],
                (1, _) => [0, 1, 1],
                _ => [0, 0, 1],
            };
            assert_eq!(counts, expected, "{base:#x}, {select}");
        }
    }
}

/// RM section 10.1.1, TIM1_IC1_SRC and TIM2_IC4_SRC: 00 is the pin, 01 COMP1
/// and 10 COMP2.
#[test]
fn syscfg_selects_what_a_channel_captures() {
    let inputs = [(TIM1_BASE, "PA8", 2, 2, 1), (TIM2_BASE, "PB11", 2, 4, 4)];
    for (base, pin, af, shift, channel) in inputs {
        // CC1S and CC1E, or CC4S and CC4E.
        let (ccmr, input, enable) = match channel {
            1 => (reg::CCMR1, 0b01, CC1E),
            _ => (reg::CCMR2, 0b01 << 8, CC1E << 12),
        };
        for select in 0..3 {
            let mut b = with_comparators(base);
            alternate(&mut b, pin, af);
            let driver = drive(&mut b, pin);
            b.or(SYSCFG, select << shift);
            b.at(1050).set(ccmr, input).set(reg::CCER, enable).at(1100).set(reg::CR1, CEN);
            for raised in 0..3 {
                match raised {
                    0 => b.mcu.drive(driver, Drive::High),
                    comparator => compare(&mut b, comparator, 3.0),
                }
                let now = b.mcu.cycles();
                b.at(now + 10);
                let captured = b.read(reg::SR) & ccif(channel) != 0;
                assert_eq!(captured, raised == select as usize, "{base:#x} {select} {raised}");
                b.read(reg::ccr(channel));
            }
        }
    }
}

/// RM section 10.1.3 numbers the DMA requests of the timers, and the bits of
/// TIMx_DIER enable each. The bits of TIMx_EGR make the events: sections
/// 18.4.6, 19.4.6 and 21.3.5.
#[test]
fn every_dma_request_of_a_timer_moves_an_item() {
    let compare = |x| (ccde(x), ccg(x));
    let (update, trigger, com) = ((UDE, UG), (TDE, TG), (COMDE, COMG));
    let requests = [
        (TIM1_BASE, compare(1)),
        (TIM1_BASE, compare(2)),
        (TIM1_BASE, compare(3)),
        (TIM1_BASE, compare(4)),
        (TIM1_BASE, com),
        (TIM1_BASE, update),
        (TIM1_BASE, trigger),
        (TIM2_BASE, compare(1)),
        (TIM2_BASE, compare(3)),
        (TIM2_BASE, compare(4)),
        (TIM2_BASE, trigger),
        (TIM2_BASE, update),
        (TIM2_BASE, compare(2)),
        (TIM16_BASE, compare(1)),
        (TIM16_BASE, update),
        (TIM17_BASE, compare(1)),
        (TIM17_BASE, update),
    ];
    for (number, (base, (enable, event))) in (FIRST_REQUEST..).zip(requests) {
        let mut b = chip(base);
        for (at, value) in [
            (SYSCFG + 8, 0x3F_3F00 | number),          // SYSCFG_CFGR3: DMA1_MAP
            (0x2000_0100, 0x1234_5678),                // The source
            (0x4002_0010, 0x2000_0100),                // DMA_CPAR1
            (0x4002_0014, 0x2000_0200),                // DMA_CMAR1
            (0x4002_000C, 2),                          // DMA_CNDTR1
            (0x4002_0008, 0b10 << 10 | 0b10 << 8 | 1), // DMA_CCR1: words, EN
        ] {
            b.mcu.write(at, Size::Word, value).unwrap();
        }
        if enable == COMDE {
            b.set(reg::CR2, CCPC);
        }
        b.set(reg::DIER, enable).at(100);
        let left = |b: &mut Chip| b.mcu.read(0x4002_000C, Size::Word).unwrap();
        assert_eq!(left(&mut b), 2, "request {number}");
        b.set(reg::EGR, event).at(150);
        assert_eq!(left(&mut b), 1, "request {number}");
        assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0x1234_5678), "request {number}");
    }
}

/// RM sections 18.4.1, 19.4.1 and 21.3.1, OPM: the counter stops at the next
/// update event. Section 20.4.1 has none for TIM14.
#[test]
fn a_one_pulse_counter_stops_at_the_update_event() {
    for (base, _) in TIMERS {
        let mut b = chip(base);
        if base == TIM14_BASE {
            let text = b.refused(reg::CR1, OPM);
            assert!(text.contains("reserved bit of TIMx_CR1"), "{text}");
            continue;
        }
        b.set(reg::ARR, 9).at(100).set(reg::CR1, OPM | CEN);
        assert_eq!((b.at(109).read(reg::CNT), b.read(reg::CR1)), (9, OPM | CEN), "{base:#x}");
        assert_eq!((b.at(150).read(reg::CNT), b.read(reg::CR1)), (0, OPM), "{base:#x}");
    }
}

/// RM section 20.4.11: TI1_RMP has TIM14 capture HSE/32 (10) or MCO (11).
#[test]
fn tim14_captures_the_clocks_of_rcc() {
    let mut b = chip(TIM14_BASE);
    let ends = ["PF0", "PF1"].map(|pad| b.mcu.pad(pad).unwrap());
    let settles = Some(Time::from_us(100));
    crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 24_000_000, settles);
    b.or(0x4002_1000, 1 << 16).at(40_000); // RCC_CR: HSEON
    // The HSI, 8 MHz, over 128 on MCO.
    b.or(RCC_CFGR, 0b111 << 28 | 0b011 << 24);
    for (source, expected) in [(0b10, 750_000.0), (0b11, 62_500.0)] {
        captures(&mut b, 8_000_000, source, expected);
    }
}

/// RM sections 18.4, 19.4, 20.4 and 21.3: bits and registers that the STM32's
/// or the PY32F040's timers of the same names have, and these do not.
#[test]
fn what_the_timers_lack_is_refused() {
    for (base, _) in TIMERS {
        let text = chip(base).refused(reg::CR1, UIFREMAP);
        assert!(text.contains("reserved bit of TIMx_CR1"), "{base:#x}: {text}");
        assert!(chip(base).mcu.read(base + 0x60, Size::Word).is_err(), "{base:#x}: TIMx_AF1");
        assert!(chip(base).mcu.read(base + 0x68, Size::Word).is_err(), "{base:#x}: TIMx_TISEL");
    }
    for (base, offset, value, why) in [
        // Combined and asymmetric PWM.
        (TIM1_BASE, reg::CCMR1, 1 << 16 | 0b100 << 4, "a reserved TIMx_CCMRx OCxM value"),
        (TIM1_BASE, reg::CCMR1, 1 << 16 | 0b110 << 4, "a reserved TIMx_CCMRx OCxM value"),
        (TIM1_BASE, reg::CCER, 1 << 15, "TIMx_CCER"),
        (TIM2_BASE, reg::SMCR, SMS_3, "reserved bit of TIMx_SMCR"),
        (TIM2_BASE, reg::CCMR1, 1 << 16, "a reserved bit of TIMx_CCMRx"),
        (TIM2_BASE, reg::CR2, ois(1), "reserved bit of TIMx_CR2"),
        (TIM2_BASE, reg::RCR, 0, "0x30"),
        (TIM14_BASE, reg::DIER, UDE, "reserved bit of TIMx_DIER"),
        (TIM14_BASE, reg::CCMR1, 1 << 16, "a reserved bit of TIMx_CCMRx"),
        (TIM16_BASE, reg::CR1, DIR, "reserved bit of TIMx_CR1"),
        (TIM16_BASE, reg::CR2, timer::CCUS, "reserved bit of TIMx_CR2"),
        (TIM16_BASE, reg::DIER, TDE, "reserved bit of TIMx_DIER"),
        (TIM16_BASE, reg::CCMR1, 1 << 16, "a reserved bit of TIMx_CCMRx"),
    ] {
        let text = chip(base).refused(offset, value);
        assert!(text.to_lowercase().contains(&why.to_lowercase()), "{base:#x}: {text}");
    }
}

/// RM sections 18.4, 19.4, 20.4 and 21.3.
#[test]
fn a_timer_lists_the_registers_its_capabilities_name() {
    for (caps, registers) in [
        (model::TIM1, TIM1_REGISTERS),
        (model::TIM2, TIM3_REGISTERS),
        (model::TIM14, TIM14_REGISTERS),
        (model::TIM16, TIM16_REGISTERS),
    ] {
        lists(&caps, registers);
    }
}
