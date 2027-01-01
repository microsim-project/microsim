//! Tests of the PY32L090's timers against the PY32L090 Reference Manual
//! (Chinese) V0.2 ("RM"). The pins are those of the PY32L090 Datasheet V1.4
//! tables 3-3 to 3-6. What the timers share with the PY32F032's, the
//! PY32F040's and the STM32G0's is tested there.

use microsim_core::sim::net::{DriverId, SourceId};
use microsim_stm32::timer::{COMDE, COMG, DIR, ECE, MMS_3, SBIF, SMS_3, TDE, TG, TIE, ccof};

use super::f040::{SYSCFG, TIM2_BASE, alternate, drive};
use super::*;
use crate::adc::f032::reg as adc;
use crate::py32l090;
use crate::testing::Bench as Chip;
use crate::timer::{f032, f040, l090 as model};

pub(crate) const TIM6_BASE: u32 = 0x4000_1000;
pub(crate) const TIM7_BASE: u32 = 0x4000_1400;
pub(crate) const TIM15_BASE: u32 = 0x4001_4000;
/// Every timer, its first interrupt and its TIMx_ARR after reset: RM section
/// 10.1.3, and sections 17.4.12, 18.4.11, 19.4.11, 20.3.10 and 21.4.8.
const TIMERS: [(u32, u32, u32); 8] = [
    (TIM1_BASE, 13, 0xFFFF),
    (TIM2_BASE, 15, 0xFFFF_FFFF),
    (TIM3_BASE, 16, 0xFFFF),
    (TIM6_BASE, 17, 0xFFFF),
    (TIM7_BASE, 18, 0xFFFF),
    (TIM15_BASE, 20, 0xFFFF),
    (TIM16_BASE, 21, 0xFFFF),
    (TIM17_BASE, 22, 0xFFFF),
];

const TISEL: u32 = 0x5C;
const AF1: u32 = 0x60;
const AF2: u32 = 0x64;
const DCR: u32 = 0x3DC;
const DMAR: u32 = 0x3E0;

/// The chip at 5 V with its ports, SYSCFG, the DMA, PWR and the timers clocked,
/// for a test of the timer at `base`.
pub(crate) fn chip(base: u32) -> Chip {
    let mut b = Chip::with(Config::new(py32l090::device()), base);
    b.mcu.volts_set(5.0);
    b.or(0x4002_1034, 0xF) // RCC_IOPENR
        .or(0x4002_1038, 1) // RCC_AHBENR: DMA
        .or(0x4002_103C, 1 << 28 | 1 << 6 | 0b11 << 4 | 0b11) // RCC_APBENR1: PWR, PWM and timers
        .or(0x4002_1040, 1 | 1 << 11 | 0b111 << 16); // RCC_APBENR2: SYSCFG and the others
    b
}

/// The changes on `pin` from cycle 100 on.
pub(crate) fn history(b: &Chip, pin: &str) -> Vec<(u64, Level)> {
    let clock = b.mcu.chip.clock();
    let history = b.mcu.nets().history(b.mcu.pad(pin).unwrap()).iter();
    let changes = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
    changes.filter(|&(cycle, _)| cycle >= 100).collect()
}

/// Have `pin` be an input from outside on `af`, low so far.
pub(crate) fn input(b: &mut Chip, pin: &str, af: u32) -> DriverId {
    alternate(b, pin, af);
    drive(b, pin)
}

/// The comparators with an input each that a test moves, PC15 of COMP1 and PB14
/// of COMP2, both below 2 V so far.
pub(crate) struct Comparators([SourceId; 2]);

impl Comparators {
    pub(crate) fn on(b: &mut Chip) -> Comparators {
        let gnd = b.mcu.rails.gnd;
        let mut source = |pin, volts| {
            let net = b.mcu.pad(pin).unwrap();
            b.mcu.sim.source_add(net, gnd, volts)
        };
        let inputs = [source("PC15", 1.0), source("PB14", 1.0)];
        source("PA1", 2.0);
        source("PB15", 2.0);
        b.or(0x4002_1040, 0b11 << 21 | 1); // COMP1EN, COMP2EN and SYSCFGEN in RCC_APBENR2
        for (address, value) in [
            (SYSCFG + 0x40, 1 << 1), // PA_ANA2EN to PC_ANA2EN
            (SYSCFG + 0x44, 0b11 << 14),
            (SYSCFG + 0x48, 1 << 15),
            (0x4001_0200, 2 << 5 | 1 << 2 | 1), // INPSEL, INMSEL and EN
            (0x4001_0210, 2 << 5 | 1 << 2 | 1),
        ] {
            b.mcu.write(address, Size::Word, value).unwrap();
        }
        Comparators(inputs)
    }

    /// Have the output of COMP1, 0, or COMP2 be `high` at cycle `at`.
    pub(crate) fn switch(&self, b: &mut Chip, which: usize, high: bool, at: u64) {
        b.at(at - 1);
        let now = b.mcu.now();
        b.mcu.nets_mut().source_set(self.0[which], if high { 3.0 } else { 1.0 }, now);
        b.at(at);
        let net = b.mcu.nets().find(["COMP1_TIM", "COMP2_TIM"][which]).unwrap();
        assert_eq!(b.mcu.nets().level(net) == Level::High, high);
    }
}

/// RM section 10.1.3 has the positions of the interrupts, and section 17.3.2:
/// the counter starts one clock cycle after CEN is set.
#[test]
fn every_timer_counts_and_requests_its_update_interrupt() {
    for (base, irq, arr) in TIMERS {
        let mut b = chip(base);
        assert_eq!(b.read(reg::ARR), arr, "{base:#x}");
        b.set(reg::ARR, 9).set(reg::DIER, UIE).at(100).set(reg::CR1, CEN);
        assert_eq!((b.at(109).read(reg::CNT), b.read(reg::SR) & UIF), (9, 0), "{base:#x}");
        assert_eq!((b.at(110).read(reg::CNT), b.read(reg::SR) & UIF), (0, UIF), "{base:#x}");
        let requests = b.at(111).mcu.chip.io.interrupts(111).low();
        assert_eq!(requests >> 13 & 0x3FF, 1 << (irq - 13), "{base:#x}");
    }
}

/// RM sections 18.1 and 21.1: TIM2 and TIM6 have 32-bit counters, and TIM3 and
/// TIM7 ones of 16. Sections 17.1, 19.1 and 20.1 have 16 for the others.
#[test]
fn tim2_and_tim6_count_with_32_bits() {
    for (base, ..) in TIMERS {
        let mut b = chip(base);
        if ![TIM2_BASE, TIM6_BASE].contains(&base) {
            for offset in [reg::CNT, reg::ARR] {
                let text = chip(base).refused(offset, 0x1_0000);
                assert!(text.contains("reserved bit"), "{base:#x}: {text}");
            }
            continue;
        }
        b.set(reg::ARR, 0x1_0005).set(reg::CNT, 0xFFFF).at(100).set(reg::CR1, CEN);
        assert_eq!((b.at(104).read(reg::CNT), b.read(reg::SR) & UIF), (0x1_0003, 0), "{base:#x}");
        assert_eq!((b.at(107).read(reg::CNT), b.read(reg::SR) & UIF), (0, UIF), "{base:#x}");
    }
}

/// RM section 17.3.13: in PWM mode 1 the output is active while CNT < CCRx. The
/// timers with a break need MOE too.
#[test]
fn every_channel_drives_its_pin_with_pwm() {
    for (base, channel, pin, af) in [
        (TIM1_BASE, 1, "PA7", 8),
        (TIM1_BASE, 2, "PC13", 12),
        (TIM1_BASE, 3, "PA0", 1),
        (TIM1_BASE, 4, "PA1", 0),
        (TIM2_BASE, 1, "PA3", 0),
        (TIM2_BASE, 2, "PB3", 9),
        (TIM2_BASE, 3, "PB1", 0),
        (TIM2_BASE, 4, "PC14", 1),
        (TIM3_BASE, 1, "PD2", 1),
        (TIM3_BASE, 2, "PD3", 1),
        (TIM3_BASE, 3, "PB15", 11),
        (TIM3_BASE, 4, "PC0", 11),
        (TIM15_BASE, 1, "PC15", 2),
        (TIM15_BASE, 2, "PA15", 12),
        (TIM16_BASE, 1, "PA15", 0),
        (TIM17_BASE, 1, "PB12", 13),
    ] {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        let ccmr = if channel < 3 { reg::CCMR1 } else { reg::CCMR2 };
        b.set(reg::ARR, 9).set(reg::ccr(channel), 3);
        b.set(ccmr, oc1m(mode::PWM1) << (8 * ((channel - 1) % 2)));
        if ![TIM2_BASE, TIM3_BASE].contains(&base) {
            b.set(reg::BDTR, MOE);
        }
        b.set(reg::CCER, 1 << (4 * (channel - 1))).at(100).set(reg::CR1, CEN).at(122);
        let expected =
            [(103, Level::Low), (110, Level::High), (113, Level::Low), (120, Level::High)];
        assert!(history(&b, pin).ends_with(&expected), "{base:#x}, channel {channel}");
    }
}

/// RM section 17.3.14: the complementary output has a dead-time of DTG after
/// the change of the reference. Chapters 19 and 20 have it for TIM15 to TIM17.
#[test]
fn the_complementary_outputs_follow_with_a_dead_time() {
    for (base, pins) in [
        (TIM1_BASE, [("PA7", 8), ("PB13", 1)]),
        (TIM15_BASE, [("PC15", 2), ("PD0", 1)]),
        (TIM16_BASE, [("PA15", 0), ("PB0", 0)]),
        (TIM17_BASE, [("PB12", 13), ("PD10", 1)]),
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

/// RM sections 17.4.5 and 18.4.5: ICxIR, bits 18, 19, 24 and 25, is set if the
/// rising edge triggers the capture, and ICxIF, bits 26 to 29, if the falling
/// one does. Reading TIMx_CCRx clears them. Sections 19.4.5 and 20.3.4 have
/// none for TIM15 to TIM17.
#[test]
fn the_status_shows_which_edge_a_channel_of_tim1_to_tim3_captured() {
    for (base, channel, pin, af, flags) in [
        (TIM1_BASE, 1, "PA7", 8, [1 << 18, 1 << 26]),
        (TIM1_BASE, 2, "PC13", 12, [1 << 19, 1 << 27]),
        (TIM1_BASE, 3, "PA0", 1, [1 << 24, 1 << 28]),
        (TIM1_BASE, 4, "PA1", 0, [1 << 25, 1 << 29]),
        (TIM2_BASE, 2, "PB3", 9, [1 << 19, 1 << 27]),
        (TIM3_BASE, 3, "PB15", 11, [1 << 24, 1 << 28]),
        (TIM15_BASE, 1, "PC15", 2, [0, 0]),
        (TIM15_BASE, 2, "PA15", 12, [0, 0]),
        (TIM16_BASE, 1, "PA15", 0, [0, 0]),
        (TIM17_BASE, 1, "PB12", 13, [0, 0]),
    ] {
        let mut b = chip(base);
        let driver = input(&mut b, pin, af);
        let ccmr = if channel < 3 { reg::CCMR1 } else { reg::CCMR2 };
        b.at(50).set(ccmr, 0b01 << (8 * ((channel - 1) % 2)));
        b.set(reg::CCER, 0b1011 << (4 * (channel - 1))).at(100).set(reg::CR1, CEN);
        let all = ccif(channel) | ccof(channel) | 0xFFFF << 16;
        for (level, flag) in [(Drive::High, flags[0]), (Drive::Low, flags[1])] {
            b.mcu.drive(driver, level);
            let cycle = b.mcu.cycles() + 10;
            let status = b.at(cycle).read(reg::SR) & all;
            assert_eq!(status, ccif(channel) | flag, "{base:#x}, channel {channel}");
            b.read(reg::ccr(channel));
            assert_eq!(b.read(reg::SR) & all, 0, "{base:#x}, channel {channel}");
        }
    }
}

/// RM tables 17-2 and 19-1 and those of section 18.4.3. They have the second
/// row, TIM16's and TIM17's OC1, at TS 100 and 101, which are TI1F_ED and
/// TI1FP1 in the field TS. The test takes that and Puya's HAL, whose ITR4 and
/// ITR5 are TS 01000 and 01001. No hardware test has settled it. The masters
/// send CNT_EN with MMS 001.
#[test]
fn the_timers_start_each_other_by_their_internal_triggers() {
    let [one, two, three, fifteen] = [TIM1_BASE, TIM2_BASE, TIM3_BASE, TIM15_BASE].map(Some);
    let outputs = [Some(TIM16_BASE), Some(TIM17_BASE)];
    for (slave, masters) in [
        (TIM1_BASE, [None, two, three, fifteen]),
        (TIM2_BASE, [one, None, three, fifteen]),
        (TIM3_BASE, [one, two, None, fifteen]),
        (TIM15_BASE, [one, two, three, None]),
    ] {
        for (trigger, master) in (0..).zip(masters.into_iter().chain(outputs)) {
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
            let by_output = [TIM16_BASE, TIM17_BASE].contains(&master);
            if by_output {
                write(reg::CCR1, 10);
                write(reg::CCMR1, oc1m(mode::PWM2));
                write(reg::BDTR, MOE);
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

/// The timers with a break, and a pin with BKIN of each.
const BREAKS: [(u32, &str, u32); 4] = [
    (TIM1_BASE, "PB9", 3),
    (TIM15_BASE, "PA2", 2),
    (TIM16_BASE, "PA1", 2),
    (TIM17_BASE, "PB14", 13),
];

/// RM section 17.3.15: a break clears MOE. Sections 17.4.20, 19.4.17 and
/// 20.3.15: BKINE, bit 0 of TIMx_AF1 and set after reset, connects BKIN, and
/// BKINP, bit 9, inverts it.
#[test]
fn bkin_breaks_the_four_timers_as_af1_connects_it() {
    for (base, pin, af) in BREAKS {
        for (af1, breaks) in [(1, true), (0, false), (1 | 1 << 9, false)] {
            let mut b = chip(base);
            let driver = input(&mut b, pin, af);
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

/// RM sections 17.4.18, 17.4.20, 19.4.17 and 20.3.15: LOCK level 1 protects
/// TIMx_AF1.
#[test]
fn lock_level_1_keeps_af1() {
    for (base, ..) in BREAKS {
        let mut b = chip(base);
        b.set(reg::BDTR, 0b01 << 8).set(AF1, 0);
        assert_eq!(b.read(AF1), 1, "{base:#x}");
    }
}

/// RM section 8.1.2, PVDL, connects the voltage detector to the breaks. Section
/// 17.4.5: SBIF of TIM1 tells that it is active, and by figure 17-39 whatever
/// BKE says. Sections 19.4.5 and 20.3.4 have none.
#[test]
fn the_voltage_detector_breaks_the_four_timers_with_pvdl() {
    for (base, pin, af) in BREAKS {
        for (locked, bke) in [(true, BKE), (true, 0), (false, BKE)] {
            let mut b = chip(base);
            input(&mut b, pin, af);
            b.mcu.write(0x4000_7004, Size::Word, 0b111 << 4 | 1).unwrap(); // PWR_CR2: PVDT and PVDE
            b.mcu.write(SYSCFG + 4, Size::Word, u32::from(locked) << 2).unwrap();
            b.at(4000).set(reg::BDTR, MOE | bke | BKP).at(4100);
            assert_eq!(b.read(reg::BDTR) & MOE, MOE, "{base:#x}");
            b.mcu.volts_set(3.9);
            b.at(8000);
            let broken = locked && bke != 0;
            assert_eq!(b.read(reg::BDTR) & MOE == 0, broken, "{base:#x}");
            assert_eq!(b.read(reg::SR) & BIF != 0, broken, "{base:#x}");
            assert_eq!(b.read(reg::SR) & SBIF != 0, locked && base == TIM1_BASE, "{base:#x}");
        }
    }
}

/// RM sections 17.4.3, 18.4.3 and 19.4.3, external clock mode 2: the counter
/// counts the rising edges of ETR, which is a pin with ETRSEL 0000. Section
/// 18.4.17: with 0101 it is TIM3's pin on TIM2 and TIM2's on TIM3.
#[test]
fn etr_clocks_the_four_timers_with_one() {
    for (base, etrsel, pin, af) in [
        (TIM1_BASE, 0, "PC5", 1),
        (TIM2_BASE, 0, "PA1", 11),
        (TIM2_BASE, 0b0101, "PD1", 1),
        (TIM3_BASE, 0, "PD1", 1),
        (TIM3_BASE, 0b0101, "PA1", 11),
        (TIM15_BASE, 0, "PC9", 1),
    ] {
        let mut b = chip(base);
        let driver = input(&mut b, pin, af);
        if etrsel != 0 {
            b.set(AF1, etrsel << 14);
        }
        b.at(50).set(reg::SMCR, ECE).at(100).set(reg::CR1, CEN);
        for count in 1..4 {
            b.mcu.drive(driver, Drive::High);
            let now = b.mcu.cycles();
            assert_eq!(b.at(now + 10).read(reg::CNT), count, "{base:#x}, {etrsel}");
            b.mcu.drive(driver, Drive::Low);
            b.at(now + 20);
        }
    }
}

/// Have channel 1 of the DMA move two words on request `number`, from
/// 0x2000_0100 to 0x2000_0200. Then what is left in DMA_CNDTR1 tells the
/// requests.
pub(crate) fn dma_on(b: &mut Chip, number: u32) {
    for (at, value) in [
        (SYSCFG + 8, 0x3F3F_3F00 | number),     // SYSCFG_CFGR3: DMA1_MAP
        (0x2000_0100, 0x1234_5678),             // The source
        (0x4002_0010, 0x2000_0100),             // DMA_CPAR1
        (0x4002_0014, 0x2000_0200),             // DMA_CMAR1
        (0x4002_000C, 2),                       // DMA_CNDTR1
        (0x4002_0008, 0b10 << 14 | 0b10 << 12), // DMA_CCR1: words
        (0x4002_0008, 0b10 << 14 | 0b10 << 12 | 1),
    ] {
        b.mcu.write(at, Size::Word, value).unwrap();
    }
}

/// RM section 8.1.3 numbers the DMA requests of the timers, and the bits of
/// TIMx_DIER enable each. The bits of TIMx_EGR make the events.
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
        (0x1A, TIM2_BASE, compare(1)),
        (0x1B, TIM2_BASE, compare(2)),
        (0x1C, TIM2_BASE, compare(3)),
        (0x1D, TIM2_BASE, compare(4)),
        (0x1E, TIM2_BASE, update),
        (0x1F, TIM2_BASE, trigger),
        (0x20, TIM3_BASE, compare(1)),
        (0x21, TIM3_BASE, compare(2)),
        (0x22, TIM3_BASE, compare(3)),
        (0x23, TIM3_BASE, compare(4)),
        (0x24, TIM3_BASE, update),
        (0x25, TIM3_BASE, trigger),
        (0x26, TIM6_BASE, update),
        (0x27, TIM7_BASE, update),
        (0x28, TIM15_BASE, compare(1)),
        (0x29, TIM15_BASE, compare(2)),
        (0x2A, TIM15_BASE, update),
        (0x2B, TIM15_BASE, trigger),
        (0x2C, TIM15_BASE, com),
        (0x2D, TIM16_BASE, compare(1)),
        (0x2E, TIM16_BASE, update),
        (0x2F, TIM17_BASE, compare(1)),
        (0x30, TIM17_BASE, update),
    ];
    for (number, base, (enable, event)) in requests {
        let mut b = chip(base);
        dma_on(&mut b, number);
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

/// RM sections 17.4.22, 18.4.19, 19.4.18 and 20.3.16: TIMx_DCR is at 0x3DC and
/// TIMx_DMAR at 0x3E0, and DBA counts registers from TIMx_CR1.
#[test]
fn a_dma_burst_reaches_the_registers_from_dba_on() {
    for (base, number) in [
        (TIM1_BASE, 0x19),
        (TIM2_BASE, 0x1E),
        (TIM3_BASE, 0x24),
        (TIM15_BASE, 0x2A),
        (TIM16_BASE, 0x2E),
        (TIM17_BASE, 0x30),
    ] {
        let mut b = chip(base);
        // TIMx_PSC and TIMx_ARR, registers 10 and 11.
        b.set(DCR, 1 << 8 | 10);
        for (at, value) in [
            (SYSCFG + 8, 0x3F3F_3F00 | number),
            (0x2000_0100, 11),
            (0x2000_0104, 22),
            (0x4002_0010, base + DMAR),
            (0x4002_0014, 0x2000_0100),
            (0x4002_000C, 2),
            // Words, MINC and DIR, from memory.
            (0x4002_0008, 0b10 << 14 | 0b10 << 12 | 1 << 10 | 1 << 5),
            (0x4002_0008, 0b10 << 14 | 0b10 << 12 | 1 << 10 | 1 << 5 | 1),
        ] {
            b.mcu.write(at, Size::Word, value).unwrap();
        }
        b.set(reg::DIER, UDE).at(100).set(reg::EGR, UG).at(200);
        assert_eq!((b.read(reg::PSC), b.read(reg::ARR)), (11, 22), "{base:#x}");
    }
}

/// RM section 21.4.2: with MMS 010 the update event of TIM6 or TIM7 is its
/// TRGO, for the DAC.
#[test]
fn tim6_and_tim7_send_their_updates_as_trgo() {
    for (base, signal) in [(TIM6_BASE, "TIM6_TRGO"), (TIM7_BASE, "TIM7_TRGO")] {
        let mut b = chip(base);
        b.set(reg::ARR, 9).set(reg::CR2, 0b010 << 4).at(100).set(reg::CR1, CEN).at(135);
        let net = b.mcu.nets().find(signal).unwrap();
        let rises = b.mcu.nets().history(net).iter().filter(|(_, level)| *level == Level::High);
        assert_eq!(rises.count(), 3, "{signal}");
    }
}

/// RM sections 17.4.1, 18.4.1, 19.4.1 and 21.4.1, OPM: the counter stops at the
/// next update event. Section 20.3.1 has none.
#[test]
fn a_one_pulse_counter_stops_at_the_update_event() {
    for (base, ..) in TIMERS {
        let mut b = chip(base);
        if [TIM16_BASE, TIM17_BASE].contains(&base) {
            let text = b.refused(reg::CR1, OPM);
            assert!(text.contains("reserved bit of TIMx_CR1"), "{text}");
            continue;
        }
        b.set(reg::ARR, 9).at(100).set(reg::CR1, OPM | CEN);
        assert_eq!((b.at(109).read(reg::CNT), b.read(reg::CR1)), (9, OPM | CEN), "{base:#x}");
        assert_eq!((b.at(150).read(reg::CNT), b.read(reg::CR1)), (0, OPM), "{base:#x}");
    }
}

/// RM section 20.3.14: TI1SEL has TIM16 and TIM17 capture MCO (0010), HSE/32
/// (0011) or the LSI (0110).
#[test]
fn tisel_has_tim16_and_tim17_capture_the_clocks_of_rcc() {
    for base in [TIM16_BASE, TIM17_BASE] {
        let mut b = chip(base);
        let ends = ["PA9", "PA10"].map(|pad| b.mcu.pad(pad).unwrap());
        let settles = Some(Time::from_us(100));
        crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 24_000_000, settles);
        b.or(0x4000_7000, 1 << 8).or(0x4002_105C, 1 << 26); // DBP, and LSION in RCC_BDCR
        b.or(0x4002_1000, 1 << 16).at(40_000); // RCC_CR: HSEON
        // The HSI, 8 MHz, over 128 on MCO.
        b.or(RCC_CFGR, 0b1110 << 28 | 0b0011 << 24);
        for (source, expected) in [(0b0010, 62_500.0), (0b0011, 750_000.0), (0b0110, 32_768.0)] {
            captures_at(&mut b, 8_000_000, (TISEL, source), expected);
        }
    }
}

/// TIM6, TIM7, TIM16 and TIM17 have no TIMx_SMCR (RM sections 20.3 and 21.4),
/// which Puya's HAL reads on every timer.
#[test]
fn the_place_of_smcr_takes_only_0() {
    for base in [TIM6_BASE, TIM7_BASE, TIM16_BASE, TIM17_BASE] {
        let mut b = chip(base);
        assert_eq!(b.set(reg::SMCR, 0).read(reg::SMCR), 0);
        assert!(b.refused(reg::SMCR, 1).contains("reserved bit of TIMx_SMCR"));
    }
}

/// RM sections 17.4, 18.4, 19.4, 20.3 and 21.4: what the manual reserves, and
/// what the model refuses by name.
#[test]
fn what_the_timers_lack_is_refused() {
    for (base, offset, value, why) in [
        (TIM1_BASE, reg::CR2, MMS_3, "encoder clock"),
        (TIM2_BASE, reg::CR2, MMS_3, "encoder clock"),
        (TIM3_BASE, reg::CR2, MMS_3, "encoder clock"),
        (TIM15_BASE, reg::CR2, MMS_3, "reserved bit of TIMx_CR2"),
        (TIM15_BASE, reg::CR2, 1 << 7, "reserved bit of TIMx_CR2"),
        // No channels 5 and 6.
        (TIM1_BASE, reg::CCER, 1 << 16, "reserved bit of TIMx_CCER"),
        (TIM1_BASE, reg::CCR1, 1 << 16, "reserved bit of TIMx_CCRx"),
        (TIM1_BASE, AF1, 1 << 20, "reserved bit of TIMx_AF1"),
        (TIM1_BASE, AF1, 1 << 18, "reserved bit of TIMx_AF1"),
        (TIM1_BASE, AF1, 0b0110 << 14, "reserved TIMx_AF1 ETRSEL value"),
        (TIM2_BASE, AF1, 0b0110 << 14, "reserved TIMx_AF1 ETRSEL value"),
        (TIM2_BASE, AF1, 1, "reserved bit of TIMx_AF1"),
        (TIM15_BASE, AF1, 0b0011 << 14, "reserved TIMx_AF1 ETRSEL value"),
        (TIM16_BASE, AF1, 0b0001 << 14, "reserved bit of TIMx_AF1"),
        (TIM1_BASE, AF2, 0b010 << 16, "reserved TIMx_AF2 OCRSEL value"),
        (TIM2_BASE, reg::SMCR, SMS_3, "reserved bit of TIMx_SMCR"),
        (TIM15_BASE, reg::SMCR, 1 << 3, "reserved bit of TIMx_SMCR"),
        (TIM15_BASE, reg::CR1, DIR, "reserved bit of TIMx_CR1"),
        (TIM15_BASE, reg::CCMR1, 1 << 7, "reserved bit of TIMx_CCMRx"),
        (TIM2_BASE, TISEL, 0b0011, "reserved"),
        (TIM15_BASE, TISEL, 0b0001, "the failure of the LSE"),
        (TIM15_BASE, TISEL, 0b0011 << 8, "reserved"),
        (TIM16_BASE, TISEL, 0b0001, "reserved"),
        (TIM16_BASE, TISEL, 0b0100, "the RTC's alarm"),
        (TIM17_BASE, TISEL, 0b0101, "the failure of the LSE"),
        (TIM6_BASE, reg::DIER, TIE, "reserved bit of TIMx_DIER"),
    ] {
        let text = chip(base).refused(offset, value);
        let found = text.to_lowercase().contains(&why.to_lowercase());
        assert!(found, "{base:#x} {offset:#x}: {text}");
    }
    for (base, offset) in [(TIM1_BASE, 0x48), (TIM15_BASE, AF2), (TIM16_BASE, AF2)] {
        assert!(chip(base).mcu.read(base + offset, Size::Word).is_err(), "{base:#x}");
    }
}

/// RM sections 17.4, 18.4, 19.4, 20.3 and 21.4.
#[test]
fn a_timer_lists_the_registers_its_capabilities_name() {
    for (caps, registers) in [
        (model::TIM1, model::TIM1_REGISTERS),
        (model::TIM2, model::TIM2_REGISTERS),
        (model::TIM3, f032::TIM3_REGISTERS),
        (model::TIM6, f040::TIM6_REGISTERS),
        (model::TIM7, f040::TIM6_REGISTERS),
        (model::TIM15, model::TIM15_REGISTERS),
        (model::TIM16, f032::TIM16_REGISTERS),
    ] {
        lists(&caps, registers);
    }
}

/// RM sections 17.4.19, 18.4.16 and 19.4.16: TIxSEL 0001 is COMP1 and 0010
/// COMP2 for each input of TIM1 to TIM3. Those of TIM15 are 0010 and 0011 for
/// TI1, and 0010 and 0001 for TI2.
#[test]
fn each_channel_captures_a_comparator() {
    let four = (1..=4).map(|channel| (channel, [1, 2]));
    let two = [(1, [2, 3]), (2, [2, 1])];
    let channels = [TIM1_BASE, TIM2_BASE, TIM3_BASE]
        .into_iter()
        .flat_map(|base| four.clone().map(move |channel| (base, channel)))
        .chain(two.map(|channel| (TIM15_BASE, channel)));
    for (base, (channel, selects)) in channels {
        for (which, select) in selects.into_iter().enumerate() {
            let mut b = chip(base);
            let comparators = Comparators::on(&mut b);
            let (ccmr, shift) =
                ([reg::CCMR1, reg::CCMR2][(channel - 1) / 2], 8 * ((channel - 1) % 2));
            b.set(TISEL, select << (8 * (channel - 1)));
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

/// RM sections 17.4.20, 18.4.17 and 19.4.17: ETRSEL 0001 is COMP1 and 0010
/// COMP2. The ADC's watchdog is 0101 on TIM1 and TIM15, where TIM2 and TIM3
/// have each other's pin.
#[test]
fn the_comparators_and_the_watchdog_clock_the_timers_as_etr() {
    for base in [TIM1_BASE, TIM2_BASE, TIM3_BASE, TIM15_BASE] {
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
    }
    for base in [TIM1_BASE, TIM15_BASE] {
        let mut b = chip(base);
        b.set(AF1, 0b0101 << 14).set(reg::SMCR, ECE).set(reg::CR1, CEN).at(200);
        let watchdog = b.mcu.nets().find("ADC_AWD_OUT").unwrap();
        // PA2 is channel 2 and above a window of 0 V, and the ADC converts it
        // with PCLK, once it has started.
        let (pa2, vrefp) = (b.mcu.pad("PA2").unwrap(), b.mcu.nets().find("VREFP").unwrap());
        let gnd = b.mcu.rails.gnd;
        b.mcu.sim.source_add(pa2, gnd, 1.0);
        b.mcu.sim.source_add(vrefp, gnd, 5.0);
        b.or(0x4002_1040, 1 << 20);
        const ADC: u32 = 0x4001_2400;
        for (offset, value) in [
            (adc::CCR, 0b11 << 16),
            (adc::SMPR[0], 0b001 << 6),
            (adc::SQR[0], 2 << 6),
            (adc::TR, 0),
            (adc::CFGR, 1 << 23),
            (adc::CR, 1),
        ] {
            b.mcu.write(ADC + offset, Size::Word, value).unwrap();
        }
        b.at(300).mcu.write(ADC + adc::CR, Size::Word, 1 << 2).unwrap();
        b.at(340);
        assert_eq!(b.mcu.nets().level(watchdog), Level::High, "{base:#x}");
        assert_eq!(b.read(reg::CNT), 1, "{base:#x}");
    }
}

/// RM sections 17.4.20, 19.4.17 and 20.3.15: BKCMP1E and BKCMP2E connect the
/// comparators to the break, and BKCMP1P and BKCMP2P invert them.
#[test]
fn either_comparator_breaks_the_four_timers() {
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
}

/// RM sections 17.4.21 and 18.4.18: OCRSEL 000 is COMP1 and 001 COMP2. Section
/// 17.4.7, OC1CE: OC1REF is cleared while the input is high.
#[test]
fn ocrsel_has_either_comparator_clear_an_output() {
    for (base, pin, af) in [(TIM1_BASE, "PA7", 8), (TIM2_BASE, "PA3", 0), (TIM3_BASE, "PD2", 1)] {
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
            comparators.switch(&mut b, which, false, 240);
            assert_eq!(level(b.at(255)), Level::High, "{base:#x}");
        }
    }
}
