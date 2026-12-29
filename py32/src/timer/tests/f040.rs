//! Tests of the PY32F040's timers against the PY32F040 Reference Manual V0.2
//! ("RM"). The pins are those of the PY32F040 Datasheet V1.1 tables 3-3 to 3-6.

use microsim_core::FindingKind;
use microsim_stm32::timer::{COMDE, COMG, ECE, TDE, TG, UIFREMAP, ccof, icif, icir};

use super::*;
use crate::py32f040;
use crate::testing::Bench as Chip;
use crate::timer::f040 as model;

pub(super) const TIM2_BASE: u32 = 0x4000_0000;
const TIM6_BASE: u32 = 0x4000_1000;
const TIM7_BASE: u32 = 0x4000_1400;
const TIM15_BASE: u32 = 0x4001_4000;
/// Every timer and its first interrupt: RM table 12-1.
const TIMERS: [(u32, u32); 9] = [
    (TIM1_BASE, 13),
    (TIM2_BASE, 15),
    (TIM3_BASE, 16),
    (TIM6_BASE, 17),
    (TIM7_BASE, 18),
    (TIM14_BASE, 19),
    (TIM15_BASE, 20),
    (TIM16_BASE, 21),
    (TIM17_BASE, 22),
];

/// The chip with its ports, SYSCFG, the DMA, PWR and the timers clocked, for a
/// test of the timer at `base`.
fn chip(base: u32) -> Chip {
    chip_of("pre-C", base)
}

/// The same of version `version`.
fn chip_of(version: &str, base: u32) -> Chip {
    clocked(Config::new(py32f040::device()).revision(version).unwrap(), base)
}

pub(super) fn clocked(config: Config, base: u32) -> Chip {
    let mut b = Chip::with(config, base);
    b.mcu.volts_set(3.3);
    b.or(0x4002_1034, 0b10_0111) // RCC_IOPENR
        .or(0x4002_1038, 1) // RCC_AHBENR: DMA
        .or(0x4002_103C, 1 << 28 | 0b11 << 4 | 0b11) // RCC_APBENR1: PWR, TIM2, 3, 6 and 7
        .or(0x4002_1040, 1 | 1 << 11 | 0b1111 << 15); // RCC_APBENR2: SYSCFG and the others
    b
}

/// Put `pin`, such as PA8, on alternate function `af`.
pub(super) fn alternate(b: &mut Chip, pin: &str, af: u32) {
    let port = u32::from(pin.as_bytes()[1] - b'A');
    let number: u32 = pin[2..].parse().unwrap();
    let gpio = 0x5000_0000 + 0x400 * port;
    b.or(gpio + 0x20 + 4 * (number / 8), af << (4 * (number % 8)));
    let moder = b.mcu.read(gpio, Size::Word).unwrap();
    let moder = moder & !(0b11 << (2 * number)) | 0b10 << (2 * number);
    b.mcu.write(gpio, Size::Word, moder).unwrap();
}

/// A driver outside the chip on `pin`, which holds it low.
pub(super) fn drive(b: &mut Chip, pin: &str) -> DriverId {
    let net = b.mcu.pad(pin).unwrap();
    let outside = b.mcu.sim.component_add("outside", None);
    b.mcu.sim.rails_set(outside, b.mcu.rails);
    let driver = b.mcu.nets_mut().driver_add(net, outside, Electrical::PLACEHOLDER);
    b.mcu.drive(driver, Drive::Low);
    driver
}

/// The changes on `pin` from cycle 100 on.
fn history(b: &Chip, pin: &str) -> Vec<(u64, Level)> {
    let clock = b.mcu.chip.clock();
    let history = b.mcu.nets().history(b.mcu.pad(pin).unwrap()).iter();
    let changes = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
    changes.filter(|&(cycle, _)| cycle >= 100).collect()
}

/// RM table 12-1 has the positions of the interrupts, and section 19.3.1: "the
/// counter starts counting 1 clock cycle after setting the CEN bit".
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

/// RM section 20.2: "16-bit (TIM3), 32-bit (TIM2) up, down, up/down auto-reload
/// counter".
#[test]
fn tim2_counts_with_32_bits() {
    let mut b = chip(TIM2_BASE);
    b.set(reg::ARR, 0xFFFF_FFFF).set(reg::CNT, 0xFFFF).set(reg::CCR4, 0x1_0005);
    b.at(100).set(reg::CR1, CEN);
    assert_eq!((b.at(104).read(reg::CNT), b.read(reg::SR) & ccif(4)), (0x1_0003, 0));
    assert_eq!(b.at(110).read(reg::SR) & (ccif(4) | UIF), ccif(4));
    b.set(reg::CNT, 0xFFFF_FFFE);
    b.at(120);
    assert_eq!(b.read(reg::SR) & UIF, UIF);
    assert!(b.read(reg::CNT) < 10);
    for offset in [reg::CNT, reg::ARR, reg::CCR1] {
        let text = chip(TIM3_BASE).refused(offset, 0x1_0000);
        assert!(text.contains("reserved bit"), "{text}");
    }
}

/// RM section 20.3.9: in PWM mode 1 the output is active while CNT < CCRx. The
/// timers with a break need MOE too (tables 19-3, 23-1 and 23-2).
#[test]
fn every_channel_drives_its_pin_with_pwm() {
    for (base, channel, pin, af) in [
        (TIM1_BASE, 1, "PA8", 2),
        (TIM1_BASE, 2, "PA9", 2),
        (TIM1_BASE, 3, "PA10", 2),
        (TIM1_BASE, 4, "PA11", 2),
        (TIM2_BASE, 1, "PA0", 2),
        (TIM2_BASE, 2, "PA1", 2),
        (TIM2_BASE, 3, "PA2", 2),
        (TIM2_BASE, 4, "PA3", 2),
        (TIM3_BASE, 1, "PA6", 1),
        (TIM3_BASE, 2, "PA7", 1),
        (TIM3_BASE, 3, "PB0", 1),
        (TIM3_BASE, 4, "PB1", 1),
        (TIM14_BASE, 1, "PA4", 4),
        (TIM15_BASE, 1, "PB14", 1),
        (TIM15_BASE, 2, "PB15", 1),
        (TIM16_BASE, 1, "PA6", 5),
        (TIM17_BASE, 1, "PA7", 5),
    ] {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        let ccmr = if channel < 3 { reg::CCMR1 } else { reg::CCMR2 };
        b.set(reg::ARR, 9).set(reg::ccr(channel), 3);
        b.set(ccmr, oc1m(mode::PWM1) << (8 * ((channel - 1) % 2)));
        if [TIM1_BASE, TIM15_BASE, TIM16_BASE, TIM17_BASE].contains(&base) {
            b.set(reg::BDTR, MOE);
        }
        b.set(reg::CCER, 1 << (4 * (channel - 1))).at(100).set(reg::CR1, CEN).at(122);
        let expected =
            [(103, Level::Low), (110, Level::High), (113, Level::Low), (120, Level::High)];
        assert!(history(&b, pin).ends_with(&expected), "{base:#x}, channel {channel}");
    }
}

/// RM sections 23.4.11 and 23.7.15: TIM15's channel 1 has a complementary
/// output, with a dead-time of DTG after the change of the reference.
#[test]
fn tim15_drives_a_complementary_pair_with_a_dead_time() {
    let mut b = chip(TIM15_BASE);
    alternate(&mut b, "PA2", 0);
    alternate(&mut b, "PA1", 5);
    b.set(reg::ARR, 9).set(reg::CCR1, 3).set(reg::CCMR1, oc1m(mode::PWM1));
    b.set(reg::BDTR, MOE | 2).set(reg::CCER, CC1E | CC1NE).at(100).set(reg::CR1, CEN).at(119);
    // The reference falls at 103 and rises at 110.
    let ch1 = [(103, Level::Low), (112, Level::High), (113, Level::Low)];
    assert!(history(&b, "PA2").ends_with(&ch1), "{:?}", history(&b, "PA2"));
    let ch1n = [(105, Level::High), (110, Level::Low), (115, Level::High)];
    assert!(history(&b, "PA1").ends_with(&ch1n), "{:?}", history(&b, "PA1"));
}

/// RM sections 19.4.5 and 20.4.5 and the register maps in sections 22.4.12,
/// 23.7.18 and 23.8.16: ICxIR is set if the rising edge triggers the capture,
/// and ICxIF if the falling one does. The tables of TIMx_SR of TIM14 to TIM17
/// reserve the bits. That of TIM14 in the Chinese manual V0.4 has them.
#[test]
fn the_status_shows_which_edge_each_channel_captured() {
    for (base, channel, pin, af) in [
        (TIM1_BASE, 1, "PA8", 2),
        (TIM2_BASE, 2, "PA1", 2),
        (TIM3_BASE, 3, "PB0", 1),
        (TIM14_BASE, 1, "PA4", 4),
        (TIM15_BASE, 1, "PB14", 1),
        (TIM15_BASE, 2, "PB15", 1),
        (TIM16_BASE, 1, "PA6", 5),
        (TIM17_BASE, 1, "PA7", 5),
    ] {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        let driver = drive(&mut b, pin);
        let ccmr = if channel < 3 { reg::CCMR1 } else { reg::CCMR2 };
        b.at(50).set(ccmr, 0b01 << (8 * ((channel - 1) % 2)));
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

/// RM tables 19-2 and 20-2 and the table of section 23.7.3 have the internal
/// triggers. The masters send CNT_EN with MMS 001.
#[test]
fn the_timers_start_each_other_by_their_internal_triggers() {
    for (slave, masters) in [
        (TIM1_BASE, [Some(TIM15_BASE), Some(TIM2_BASE), Some(TIM3_BASE)]),
        (TIM2_BASE, [Some(TIM1_BASE), Some(TIM15_BASE), Some(TIM3_BASE)]),
        (TIM3_BASE, [Some(TIM1_BASE), Some(TIM2_BASE), Some(TIM15_BASE)]),
        (TIM15_BASE, [None, None, Some(TIM3_BASE)]),
    ] {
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

/// RM tables 19-2 and 20-2 and the table of section 23.7.3: ITR3 is OC1 of
/// TIM17 for TIM1 and TIM15, and of TIM14 for TIM2 and TIM3.
#[test]
fn the_output_of_a_timer_without_trgo_starts_another() {
    for (slave, master) in [
        (TIM1_BASE, TIM17_BASE),
        (TIM15_BASE, TIM17_BASE),
        (TIM2_BASE, TIM14_BASE),
        (TIM3_BASE, TIM14_BASE),
    ] {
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
        // OC1REF rises at 110, and the counter runs from then.
        let count = b.at(150).read(reg::CNT);
        assert!((38..=40).contains(&count), "{slave:#x}: {count}");
    }
}

/// The timers with a break, and a pin with BKIN of each.
pub(super) const BREAKS: [(u32, &str, u32); 4] = [
    (TIM1_BASE, "PA6", 2),
    (TIM15_BASE, "PA9", 0),
    (TIM16_BASE, "PB5", 2),
    (TIM17_BASE, "PA10", 0),
];

/// RM section 10.1.2, PVD_LOCK: "1: PVD interrupt is connected to TIM1/15/16/17
/// break input". The break needs BKE.
#[test]
fn the_voltage_detector_breaks_the_four_timers_with_pvd_lock() {
    for (base, pin, af) in BREAKS {
        for (locked, bke, broken) in [(true, BKE, true), (false, BKE, false), (true, 0, false)] {
            let mut b = chip(base);
            // With BKP, BKIN is active high.
            alternate(&mut b, pin, af);
            drive(&mut b, pin);
            b.mcu.write(0x4000_7004, Size::Word, 0b111 << 4 | 1).unwrap(); // PWR_CR2: PVDT and PVDE
            b.mcu.write(0x4001_0004, Size::Word, u32::from(locked) << 2).unwrap(); // SYSCFG_CFGR2
            b.at(1000).set(reg::BDTR, MOE | bke | BKP).at(1100);
            assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (MOE, 0), "{base:#x}");
            b.mcu.volts_set(2.5);
            b.at(2000);
            let expected = if broken { (0, BIF) } else { (MOE, 0) };
            let found = (b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF);
            assert_eq!(found, expected, "{base:#x}, PVD_LOCK {locked}, BKE {bke:#x}");
        }
    }
}

/// RM section 19.3.12: a break clears MOE. BKIN of each timer is on a pin.
#[test]
fn bkin_breaks_the_four_timers() {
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

/// RM sections 19.3.4 and 20.3.3, external clock mode 2: the counter counts the
/// rising edges of ETR. AN1034E V1.7 section 13: "The ETR function of TIMER3 is
/// disabled. (This issue has been fixed in the C version.)".
#[test]
fn etr_clocks_tim1_and_tim2_and_from_version_c_on_tim3() {
    let inputs = [
        ("pre-C", TIM1_BASE, "PA12", 2),
        ("pre-C", TIM2_BASE, "PA0", 2),
        ("C", TIM1_BASE, "PA12", 2),
        ("C", TIM2_BASE, "PA0", 2),
        ("C", TIM3_BASE, "PF7", 0),
    ];
    for (version, base, pin, af) in inputs {
        let mut b = chip_of(version, base);
        alternate(&mut b, pin, af);
        let driver = drive(&mut b, pin);
        b.at(50).set(reg::SMCR, ECE).at(100).set(reg::CR1, CEN);
        for cycle in [110, 120, 130] {
            b.at(cycle).mcu.drive(driver, Drive::High);
            b.at(cycle + 5).mcu.drive(driver, Drive::Low);
        }
        assert_eq!(b.at(200).read(reg::CNT), 3, "{base:#x}");
    }
    let text = chip(TIM3_BASE).refused(reg::SMCR, ECE);
    assert!(text.contains("TIM3's ETR"), "{text}");
}

/// AN1034E V1.7 section 13: "When the polarity of PWM and the idle state are
/// the same, and the polarity of PWMN and the idle state are different, the
/// braking function must not be used", which version C fixes.
#[test]
fn a_break_with_a_pair_that_idles_apart_is_a_finding_before_version_c() {
    let both = CC1E | CC1NE;
    let apart = [(ois(1), 0), (oisn(1), 0), (0, CC1NP), (0, CC1P), (ois(1) | oisn(1), CC1P)];
    let alike = [(0, 0), (ois(1) | oisn(1), 0), (ois(1), CC1P), (0, CC1P | CC1NP)];
    let cases = apart.map(|case| (case, 1)).into_iter().chain(alike.map(|case| (case, 0)));
    for ((idle, polarity), findings) in cases {
        for base in [TIM1_BASE, TIM15_BASE, TIM16_BASE, TIM17_BASE] {
            for (version, breaks, enables, findings) in [
                ("pre-C", BKE, both, findings),
                ("pre-C", 0, both, 0),
                ("pre-C", BKE, CC1E, 0),
                ("C", BKE, both, 0),
            ] {
                let mut b = chip_of(version, base);
                b.mcu.sim.allow(FindingKind::Erratum);
                // No pin is BKIN.
                b.mcu.sim.allow(FindingKind::FloatingInput);
                b.set(reg::CR2, idle).set(reg::BDTR, breaks | BKP | MOE);
                b.at(50).set(reg::CCER, enables | polarity);
                let found = b.mcu.sim.findings().iter();
                let found = found.filter(|found| found.kind == FindingKind::Erratum).count();
                assert_eq!(found, findings, "{version} {base:#x} {idle:#x} {polarity:#x}");
            }
        }
    }
}

/// RM section 10.1.2: no comparator is connected to OCREF_CLR after reset, so
/// OCxCE with OCCS clear changes nothing.
#[test]
fn nothing_clears_ocref_without_a_comparator() {
    for (base, pin) in [(TIM1_BASE, "PA8"), (TIM2_BASE, "PA0")] {
        let mut b = chip(base);
        alternate(&mut b, pin, 2);
        b.set(reg::ARR, 9).set(reg::CCR1, 3).set(reg::CCMR1, oc1m(mode::PWM1) | timer::OC1CE);
        if base == TIM1_BASE {
            b.set(reg::BDTR, MOE);
        }
        b.set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN).at(112);
        assert!(history(&b, pin).ends_with(&[(103, Level::Low), (110, Level::High)]));
    }
}

/// RM section 10.1.3 numbers the DMA requests of the timers, and the bits of
/// TIMx_DIER enable each. The bits of TIMx_EGR make the events: sections
/// 19.4.6, 20.4.6, 21.4.5, 23.7.6 and 23.8.5.
#[test]
fn every_dma_request_of_a_timer_moves_an_item() {
    let channels = |first: u32, count| (first..).zip(1..=count).map(|(n, x)| (n, ccde(x), ccg(x)));
    let mut requests = Vec::new();
    let mut add = |base, list: Vec<_>| requests.extend(list.into_iter().map(|r| (base, r)));
    add(TIM1_BASE, channels(19, 4).collect());
    add(TIM1_BASE, vec![(23, COMDE, COMG), (24, TDE, TG), (25, UDE, UG)]);
    add(TIM2_BASE, channels(26, 4).collect());
    add(TIM2_BASE, vec![(30, UDE, UG), (31, TDE, TG)]);
    add(TIM3_BASE, channels(32, 4).collect());
    add(TIM3_BASE, vec![(36, UDE, UG), (37, TDE, TG)]);
    add(TIM6_BASE, vec![(38, UDE, UG)]);
    add(TIM7_BASE, vec![(39, UDE, UG)]);
    add(TIM15_BASE, channels(40, 2).collect());
    add(TIM15_BASE, vec![(42, UDE, UG), (43, TDE, TG), (44, COMDE, COMG)]);
    add(TIM16_BASE, vec![(45, ccde(1), ccg(1)), (46, UDE, UG)]);
    add(TIM17_BASE, vec![(47, ccde(1), ccg(1)), (48, UDE, UG)]);
    let numbers: Vec<_> = requests.iter().map(|&(_, (number, ..))| number).collect();
    assert_eq!(numbers, (19..=48).collect::<Vec<_>>());
    for (base, (number, enable, event)) in requests {
        let mut b = chip(base);
        for (at, value) in [
            (0x4001_0008, 0x3F3F_3F00 | number), // SYSCFG_CFGR3: DMA1_MAP
            (0x2000_0100, 0x1234_5678),          // The source
            (0x4002_0010, 0x2000_0100),          // DMA_CPAR1
            (0x4002_0014, 0x2000_0200),          // DMA_CMAR1
            (0x4002_000C, 2),                    // DMA_CNDTR1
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

/// RM sections 19.4.1, 20.4.1, 21.4.1, 23.7.1 and 23.8.1, OPM: the counter
/// stops at the next update event. The table of section 22.4.1 has none for
/// TIM14, though the register map in section 22.4.12 does.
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

/// RM section 22.4.11: TI1_RMP has TIM14 capture RTCCLK (01), HSE/32 (10) or
/// MCO (11).
#[test]
fn tim14_captures_the_clocks_of_rcc() {
    const RCC_BDCR: u32 = 0x4002_105C;
    let mut b = chip(TIM14_BASE);
    for (pads, hz) in [(HSE_PADS, 24_000_000), (["PC14", "PC15"], 32_768)] {
        let ends = pads.map(|pad| b.mcu.pad(pad).unwrap());
        crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, hz, Some(Time::from_us(100)));
    }
    // PWR_CR1's DBP and RCC_CR's HSEON.
    b.or(0x4000_7000, 1 << 8);
    b.or(0x4002_1000, 1 << 16).or(RCC_BDCR, 1);
    b.at(40_000).or(RCC_BDCR, 0b01 << 8).or(RCC_BDCR, 1 << 15);
    // The HSI, 8 MHz, over 128 on MCO.
    b.or(RCC_CFGR, 0b111 << 28 | 0b011 << 24);
    for (source, expected) in [(0b01, 32_768.0), (0b10, 750_000.0), (0b11, 62_500.0)] {
        captures(&mut b, 8_000_000, source, expected);
    }
}

/// RM sections 19.4, 20.4, 21.4, 22.4, 23.7 and 23.8: bits and registers that
/// the STM32's timers of the same names have, and these do not.
#[test]
fn what_the_timers_lack_is_refused() {
    for (base, _) in TIMERS {
        let text = chip(base).refused(reg::CR1, UIFREMAP);
        assert!(text.contains("reserved bit of TIMx_CR1"), "{base:#x}: {text}");
        assert!(chip(base).mcu.read(base + 0x60, Size::Word).is_err(), "{base:#x}: TIMx_AF1");
        assert!(chip(base).mcu.read(base + 0x68, Size::Word).is_err(), "{base:#x}: TIMx_TISEL");
    }
    for (base, offset, value, why) in [
        (TIM1_BASE, reg::SMCR, 1 << 16, "reserved bit of TIMx_SMCR"),
        (TIM1_BASE, reg::CCMR1, 1 << 16, "a reserved bit of TIMx_CCMRx"),
        (TIM1_BASE, reg::CCER, 1 << 15, "TIMx_CCER"),
        (TIM2_BASE, reg::SMCR, 1 << 16, "reserved bit of TIMx_SMCR"),
        (TIM2_BASE, reg::CR2, ois(1), "reserved bit of TIMx_CR2"),
        (TIM6_BASE, reg::CR2, CCDS, "reserved bit of TIMx_CR2"),
        (TIM6_BASE, reg::DIER, ccie(1), "reserved bit of TIMx_DIER"),
        (TIM7_BASE, reg::CCR1, 0, "0x34"),
        (TIM14_BASE, reg::DIER, UDE, "reserved bit of TIMx_DIER"),
        (TIM15_BASE, reg::CR1, DIR, "reserved bit of TIMx_CR1"),
        (TIM15_BASE, reg::CR2, TI1S, "reserved bit of TIMx_CR2"),
        (TIM15_BASE, reg::SMCR, ECE, "reserved bit of TIMx_SMCR"),
        (TIM15_BASE, reg::CCR3, 0, "0x3c"),
        (TIM16_BASE, reg::DIER, TDE, "reserved bit of TIMx_DIER"),
    ] {
        let text = chip(base).refused(offset, value);
        assert!(text.to_lowercase().contains(&why.to_lowercase()), "{base:#x}: {text}");
    }
}

/// RM section 20.4.19 has no TIMx_RCR for TIM2 and TIM3, which Puya's HAL
/// writes 0 to all the same (`TIM_Base_SetConfig` and
/// `IS_TIM_REPETITION_COUNTER_INSTANCE`).
#[test]
fn the_place_of_rcr_takes_only_0_on_tim2_and_tim3() {
    for base in [TIM2_BASE, TIM3_BASE] {
        let mut b = chip(base);
        assert_eq!(b.set(reg::RCR, 0).read(reg::RCR), 0);
        assert!(b.refused(reg::RCR, 1).contains("reserved bit of TIMx_RCR"));
    }
}

/// TIM6 and TIM7 have no TIMx_SMCR (RM section 21.4), which Puya's HAL reads as
/// it starts a timer.
#[test]
fn the_place_of_smcr_takes_only_0_on_tim6_and_tim7() {
    for base in [TIM6_BASE, TIM7_BASE] {
        let mut b = chip(base);
        assert_eq!(b.set(reg::SMCR, 0).read(reg::SMCR), 0);
        assert!(b.refused(reg::SMCR, 1).contains("reserved bit of TIMx_SMCR"));
    }
}

/// RM sections 19.4, 20.4, 21.4, 22.4, 23.7 and 23.8.
#[test]
fn a_timer_lists_the_registers_its_capabilities_name() {
    for (caps, registers) in [
        (model::TIM1, TIM1_REGISTERS),
        (model::TIM2, TIM3_REGISTERS),
        (model::TIM3, TIM3_REGISTERS),
        (model::TIM6, model::TIM6_REGISTERS),
        (model::TIM14, TIM14_REGISTERS),
        (model::TIM15, model::TIM15_REGISTERS),
        (model::TIM16, TIM16_REGISTERS),
    ] {
        lists(&caps, registers);
    }
}

// ---- the comparators ----

pub(super) const SYSCFG: u32 = 0x4001_0000;

/// The chip with both comparators low from cycle 200 on: PC0 and PB12 at 1 V
/// against PC4 and PC1 at 2 V. RM sections 16.4.1 and 16.4.3 have them as
/// COMP1's INPSEL 0 and INNSEL 8, and COMP2's INPSEL 9 and INNSEL 1.
fn chip_with_comparators(base: u32) -> Chip {
    with_comparators(chip(base))
}

fn with_comparators(mut b: Chip) -> Chip {
    let gnd = b.mcu.rails.gnd;
    for (pin, volts) in [("PC0", 1.0), ("PC4", 2.0), ("PB12", 1.0), ("PC1", 2.0)] {
        let net = b.mcu.pad(pin).unwrap();
        b.mcu.sim.source_add(net, gnd, volts);
    }
    b.or(0x4002_1040, 0b11 << 20); // RCC_APBENR2: COMP1 and COMP2
    b.or(0x4001_0200, 8 << 2 | 1).or(0x4001_0210, 9 << 6 | 1 << 2 | 1);
    b.at(200);
    b
}

/// Put the positive input of COMP1 or COMP2 at `volts`.
fn compare(b: &mut Chip, comparator: usize, volts: f64) {
    let (net, gnd) = (b.mcu.pad(["PC0", "PB12"][comparator - 1]).unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.nets().source_between(net, gnd).unwrap();
    b.mcu.sim.source_set(source, volts);
}

/// RM section 10.1.2, COMPx_BRK_TIMy: "COMP1 output is used as TIM1 break
/// input", and the same for COMP2, TIM15, TIM16 and TIM17. The table has TIM1
/// for bit 12, whose name is COMP1_BRK_TIM17.
#[test]
fn a_comparator_that_syscfg_connects_breaks_its_timer() {
    let bits = [[3, 4], [6, 7], [9, 10], [12, 13]];
    for (index, (base, pin, af)) in BREAKS.into_iter().enumerate() {
        for comparator in [1, 2] {
            for (connected, &bit) in bits.iter().flatten().enumerate() {
                let mut b = chip_with_comparators(base);
                alternate(&mut b, pin, af);
                drive(&mut b, pin);
                b.or(SYSCFG + 4, 1 << bit);
                b.set(reg::BDTR, MOE | BKE | BKP).at(300);
                assert_eq!(b.read(reg::BDTR) & MOE, MOE);
                compare(&mut b, comparator, 3.0);
                b.at(320);
                let broken = connected == 2 * index + comparator - 1;
                let expected = if broken { (0, BIF) } else { (MOE, 0) };
                let found = (b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF);
                assert_eq!(found, expected, "{base:#x}, COMP{comparator}, bit {bit}");
            }
        }
    }
}

/// RM section 10.1.2, COMPx_Ocref_CLR_TIMy: "COMP1 output is used as the TIM1
/// ocref_clr input", and the same for COMP2, TIM2 and TIM3.
#[test]
fn a_comparator_that_syscfg_connects_clears_ocxref() {
    let timers = [(TIM1_BASE, "PA8", 2), (TIM2_BASE, "PA0", 2), (TIM3_BASE, "PA6", 1)];
    for (index, (base, pin, af)) in timers.into_iter().enumerate() {
        for comparator in [1, 2] {
            for bit in 15..=20 {
                let mut b = chip_with_comparators(base);
                alternate(&mut b, pin, af);
                b.or(SYSCFG + 4, 1 << bit);
                b.set(reg::ARR, 99).set(reg::CCR1, 80);
                b.set(reg::CCMR1, oc1m(mode::PWM1) | timer::OC1CE).set(reg::CCER, CC1E);
                if base == TIM1_BASE {
                    b.set(reg::BDTR, MOE);
                }
                b.at(300).set(reg::CR1, CEN).at(320);
                let net = b.mcu.pad(pin).unwrap();
                assert_eq!(b.mcu.nets().level(net), Level::High);
                compare(&mut b, comparator, 3.0);
                b.at(330);
                let clears = bit as usize == 15 + index + 3 * (comparator - 1);
                let expected = if clears { Level::Low } else { Level::High };
                assert_eq!(b.mcu.nets().level(net), expected, "{base:#x} {comparator} {bit}");
                // Until the next period, once the comparator is low.
                compare(&mut b, comparator, 1.0);
                b.at(410);
                assert_eq!(b.mcu.nets().level(net), Level::High);
            }
        }
    }
}

/// RM section 10.1.1, TIM1_IC1_SRC, TIM2_IC4_SRC and TIM3_IC1_SRC: "00: from
/// TIM1_CH1 IO", "01: from comp 1", "10: from comp 2". The table calls TIM3
/// "TIM13".
#[test]
fn syscfg_selects_what_a_channel_captures() {
    let inputs =
        [(TIM1_BASE, "PA8", 2, 2, 1), (TIM2_BASE, "PA3", 2, 4, 4), (TIM3_BASE, "PA6", 1, 6, 1)];
    for (base, pin, af, shift, channel) in inputs {
        // CC1S and CC1E, or CC4S and CC4E.
        let (ccmr, input, enable) = match channel {
            1 => (reg::CCMR1, 0b01, CC1E),
            _ => (reg::CCMR2, 0b01 << 8, CC1E << 12),
        };
        for select in 0..3 {
            let mut b = chip_with_comparators(base);
            alternate(&mut b, pin, af);
            let driver = drive(&mut b, pin);
            b.or(SYSCFG, select << shift);
            b.at(250).set(ccmr, input).set(reg::CCER, enable).at(300).set(reg::CR1, CEN);
            for raised in 0..3 {
                match raised {
                    0 => b.mcu.drive(driver, Drive::High),
                    comparator => compare(&mut b, comparator, 3.0),
                }
                let now = b.mcu.cycles();
                b.at(now + 10);
                let captured = b.read(reg::SR) & ccif(channel) != 0;
                assert_eq!(captured, raised == select as usize, "{base:#x} {select} {raised}");
                b.read(reg::CCR1 + 4 * (channel as u32 - 1));
            }
        }
    }
}

/// RM section 10.1.1, ETR_SRC_TIM1, ETR_SRC_TIM2 and ETR_SRC_TIM3: "000: ETR
/// sourced from GPIO", "001: ETR originated from COMP1" and "010: ETR derived
/// from COMP2".
#[test]
fn syscfg_selects_the_source_of_etr() {
    let inputs = [(TIM1_BASE, "PA12", 2, 8), (TIM2_BASE, "PA0", 2, 12), (TIM3_BASE, "PF7", 0, 16)];
    for (base, pin, af, shift) in inputs {
        for select in 0..3 {
            let mut b = with_comparators(chip_of("C", base));
            alternate(&mut b, pin, af);
            let driver = drive(&mut b, pin);
            b.or(SYSCFG, select << shift);
            b.at(250).set(reg::SMCR, ECE).at(300).set(reg::CR1, CEN);
            let mut counts = Vec::new();
            for raised in 0..3 {
                match raised {
                    0 => b.mcu.drive(driver, Drive::High),
                    comparator => compare(&mut b, comparator, 3.0),
                }
                let now = b.mcu.cycles();
                counts.push(b.at(now + 10).read(reg::CNT));
            }
            let expected = [[1, 1, 1], [0, 1, 1], [0, 0, 1]][select as usize];
            assert_eq!(counts, expected, "{base:#x}, {select}");
        }
    }
}

/// RM section 11.3.4: a halfword written to the APB is copied into both halves
/// of the word. Section 19.4.5: bits 23 to 16 of TIM1_SR are ICxIR and ICxIF,
/// so a halfword of 0 clears them with the others.
#[test]
fn a_halfword_written_to_tim1_sr_clears_the_edge_flags_too() {
    let mut b = chip(TIM1_BASE);
    alternate(&mut b, "PA8", 2);
    let driver = drive(&mut b, "PA8");
    b.at(50).set(reg::CCMR1, 0b01).set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    b.mcu.drive(driver, Drive::High);
    let flags = ccif(1) | icir(1);
    assert_eq!(b.at(110).read(reg::SR) & flags, flags);
    b.mcu.write(TIM1_BASE + reg::SR, Size::Half, 0xFFFE).unwrap();
    assert_eq!(b.read(reg::SR) & flags, ccif(1), "bit 0 is 0, and so is its copy in IC1IR");
    b.mcu.write(TIM1_BASE + reg::SR, Size::Half, 0).unwrap();
    assert_eq!(b.read(reg::SR) & flags, 0);
}

/// AN1034E V1.7 section 13: TIM3's ETR is disabled before version C. A halfword
/// written to the upper half of TIMx_SMCR is copied to its bits (RM sections
/// 11.3.4 and 20.4.3).
#[test]
fn a_copy_in_the_bits_of_tim3s_disabled_etr_is_refused() {
    let write = |version| {
        chip_of(version, TIM3_BASE).mcu.write(TIM3_BASE + reg::SMCR + 2, Size::Half, 1 << 8)
    };
    let text = write("pre-C").unwrap_err().to_string();
    assert!(text.contains("TIM3's ETR"), "{text}");
}
