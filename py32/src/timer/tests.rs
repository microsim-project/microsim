//! Timer tests against the PY32F030 Reference Manual V1.6 ("RM"), of the PY32's
//! own registers, pins, interrupts and clock. What the timers share with the
//! STM32C0's is tested there.
//!
//! They run on a whole PY32F030 whose core sleeps while the test reads and
//! writes registers at chosen cycles, as a debugger would. A counter enabled at
//! cycle 100 with PSC = 0 steps at 101, 102 and so on. The pins are those of
//! the PY32F030 Datasheet V1.8 chapter 3.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::timer::{
    BIF, CC1E, CC1IF, CC1NE, CC1NP, CC1P, OC1PE, OSSR, UIF, ccif, ccnp, mode, oc1m, ocm,
};

use super::*;
use crate::py32f030::{Config, Standalone, device};
use crate::testing::{Bench as Chip, HSE_PADS, LSE_PADS, crystal_add};

mod f002b;
mod f002b_c;
mod f031;
mod f032;
pub(crate) mod f040;
mod f040_e;
mod f07x;
pub(crate) mod l090;
mod svd;

const TIM1_BASE: u32 = 0x4001_2C00;
const TIM3_BASE: u32 = 0x4000_0400;
const TIM14_BASE: u32 = 0x4000_2000;
const TIM16_BASE: u32 = 0x4001_4400;
const TIM17_BASE: u32 = 0x4001_4800;
const TIMERS: [u32; 5] = [TIM1_BASE, TIM3_BASE, TIM14_BASE, TIM16_BASE, TIM17_BASE];
const RCC_CFGR: u32 = 0x4002_1008;

struct Bench {
    mcu: Standalone,
    /// The timer under test.
    base: u32,
    /// Drivers from outside, by pin.
    drivers: Vec<(&'static str, DriverId)>,
}

/// A PY32F030 sleeping in a WFI loop, with GPIOA, SYSCFG, the DMA and the
/// timers clocked.
fn bench(base: u32) -> Bench {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let ahbenr = mcu.read(0x4002_1038, Size::Word).unwrap();
    for (addr, value) in [
        (0x4002_1034, 1),                               // RCC_IOPENR: GPIOA
        (0x4002_1038, ahbenr | 1),                      // RCC_AHBENR: DMA
        (0x4002_103C, 1 << 1),                          // RCC_APBENR1: TIM3
        (0x4002_1040, 1 | 1 << 11 | 1 << 15 | 3 << 17), // RCC_APBENR2: SYSCFG and the others
    ] {
        mcu.write(addr, Size::Word, value).unwrap();
    }
    Bench { mcu, base, drivers: Vec::new() }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    /// Put pin PAx, `pin`, on alternate function `af`.
    fn alternate(&mut self, pin: u32, af: u32) -> &mut Self {
        let afr = 0x5000_0020 + 4 * (pin / 8);
        let old = self.mcu.read(afr, Size::Word).unwrap();
        self.mcu.write(afr, Size::Word, old | af << (4 * (pin % 8))).unwrap();
        let moder = self.mcu.read(0x5000_0000, Size::Word).unwrap();
        let moder = moder & !(0b11 << (2 * pin)) | 0b10 << (2 * pin);
        self.mcu.write(0x5000_0000, Size::Word, moder).unwrap();
        self
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.mcu.write(self.base + offset, Size::Word, value).unwrap();
        self
    }

    /// The text of the fault that a write raises.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(self.base + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(self.base + offset, Size::Word).unwrap()
    }

    /// Drive a pin from outside at the edge of `cycle`.
    fn drive(&mut self, pin: &'static str, drive: Drive, cycle: u64) -> &mut Self {
        let known = self.drivers.iter().find(|&&(name, _)| name == pin).map(|&(_, driver)| driver);
        let driver = known.unwrap_or_else(|| {
            let net = self.mcu.pad(pin).unwrap();
            let outside = self.mcu.sim.component_add("outside", None);
            self.mcu.sim.rails_set(outside, self.mcu.rails);
            let driver = self.mcu.nets_mut().driver_add(net, outside, Electrical::PLACEHOLDER);
            self.drivers.push((pin, driver));
            driver
        });
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.driver_schedule(driver, drive, time);
        self
    }

    /// The timers' interrupts that are requested at `cycle`.
    fn requested(&self, cycle: u64) -> Vec<u32> {
        let requests = self.mcu.chip.io.interrupts(cycle).low();
        [13, 14, 16, 19, 21, 22].into_iter().filter(|irq| requests >> irq & 1 != 0).collect()
    }

    /// The changes on a pin from cycle 100 on.
    fn history(&self, pin: &str) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(self.mcu.pad(pin).unwrap()).iter();
        let changes = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
        changes.filter(|&(cycle, _)| cycle >= 100).collect()
    }

    /// The channel in PWM mode 1 with CCR1 = 3 and ARR = 9, started at cycle
    /// 100.
    fn pwm(&mut self, ccer: u32, bdtr: u32) -> &mut Self {
        self.set(reg::ARR, 9).set(reg::CCR1, 3).set(reg::CCMR1, oc1m(mode::PWM1));
        if bdtr != 0 {
            self.set(reg::BDTR, bdtr);
        }
        self.set(reg::CCER, ccer).at(100).set(reg::CR1, CEN)
    }
}

/// RM section 12.1.3: TIM1's update is at position 13, TIM3 at 16, TIM14 at 19,
/// TIM16 at 21 and TIM17 at 22. Section 17.3.1: "the counter starts counting 1
/// clock cycle after setting the CEN bit".
#[test]
fn every_timer_counts_and_requests_its_update_interrupt() {
    for (base, irq) in TIMERS.into_iter().zip([13, 16, 19, 21, 22]) {
        let mut b = bench(base);
        b.set(reg::ARR, 9).set(reg::DIER, UIE).at(100).set(reg::CR1, CEN);
        assert_eq!(b.at(100).read(reg::CNT), 0);
        assert_eq!(b.at(101).read(reg::CNT), 1);
        assert_eq!((b.at(109).read(reg::CNT), b.read(reg::SR) & UIF), (9, 0));
        assert_eq!((b.at(110).read(reg::CNT), b.read(reg::SR) & UIF), (0, UIF));
        assert_eq!(b.at(111).requested(111), [irq]);
    }
}

/// RM figure 8-1: `TIM_PCLK` is PCLK, "If(APB prescaler=1) x1, else x2".
#[test]
fn the_timer_clock_is_twice_a_divided_pclk() {
    for (ppre, count) in [(0b000, 40), (0b100, 40), (0b101, 20), (0b111, 5)] {
        let mut b = bench(TIM3_BASE);
        b.mcu.write(RCC_CFGR, Size::Word, ppre << 12).unwrap();
        b.at(160).set(reg::CR1, CEN).at(200);
        assert_eq!(b.read(reg::CNT), count, "PPRE {ppre:#05b}");
    }
}

/// RM section 18.3.9: in PWM mode 1 the output is active while CNT < CCR1. TIM1
/// and TIM16 need MOE too (tables 17-3 and 20-1).
#[test]
fn channel_1_drives_its_pin_with_pwm() {
    let moe = [(TIM1_BASE, 8, 2), (TIM16_BASE, 6, 5), (TIM17_BASE, 7, 5)];
    let plain = [(TIM3_BASE, 6, 1), (TIM14_BASE, 4, 4)];
    let timers = moe.map(|timer| (timer, MOE)).into_iter().chain(plain.map(|timer| (timer, 0)));
    for ((base, pin, af), bdtr) in timers {
        let mut b = bench(base);
        b.alternate(pin, af).pwm(CC1E, bdtr).at(125);
        let expected =
            [(103, Level::Low), (110, Level::High), (113, Level::Low), (120, Level::High)];
        let changes = b.history(&format!("PA{pin}"));
        assert_eq!(changes[..4], expected, "{base:#x}");
    }
}

/// RM section 17.3.11 and DTG in section 17.4.18: both outputs of a pair rise a
/// dead-time after the change of the reference that makes them.
#[test]
fn tim1_drives_a_complementary_pair_with_a_dead_time() {
    let mut b = bench(TIM1_BASE);
    b.alternate(8, 2).alternate(7, 2).pwm(CC1E | CC1NE, MOE | 2).at(119);
    // The reference falls at 103 and rises at 110.
    let ch1 = [(103, Level::Low), (112, Level::High), (113, Level::Low)];
    assert_eq!(b.history("PA8"), ch1);
    let ch1n = [(105, Level::High), (110, Level::Low), (115, Level::High)];
    assert_eq!(b.history("PA7"), ch1n);
}

/// RM section 17.4.18: with BKP the break input is active high, and "MOE … is
/// cleared … as soon as the break input is active". Section 12.1.3: the break
/// is at position 13.
#[test]
fn bkin_breaks_tim1() {
    let mut b = bench(TIM1_BASE);
    b.alternate(6, 2).alternate(8, 2).drive("PA6", Drive::Low, 10).at(50);
    b.set(reg::DIER, BIE).pwm(CC1E, MOE | BKE | BKP | OSSI);
    b.drive("PA6", Drive::High, 200).at(199);
    assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (MOE, 0));
    b.at(203);
    assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (0, BIF));
    assert_eq!(b.requested(203), [13]);
    b.set(reg::BDTR, MOE | BKE | BKP | OSSI);
    b.at(210);
    assert_eq!(b.read(reg::BDTR) & MOE, 0, "the break is still requested");
}

/// RM section 17.3.12 and figure 17-40: a break puts OC1 and OC1N at their
/// inactive levels, and at OIS1 and OIS1N "after a dead-time", which is "a bit
/// longer than usual (around 2 ck_tim clock cycles)".
#[test]
fn a_break_brings_the_idle_levels_after_a_dead_time() {
    let mut b = bench(TIM1_BASE);
    let main = b.alternate(8, 2).alternate(7, 2).mcu.pad("PA8").unwrap();
    let complement = b.mcu.pad("PA7").unwrap();
    b.set(reg::CR2, oisn(1)).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE));
    b.set(reg::CCER, CC1E | CC1NE).set(reg::BDTR, MOE | OSSI | 4);
    b.at(1000).set(reg::EGR, BG);
    for (cycle, idle) in [(1000, Level::Low), (1005, Level::Low), (1006, Level::High)] {
        let nets = b.at(cycle).mcu.nets();
        assert_eq!((nets.level(main), nets.level(complement)), (Level::Low, idle), "{cycle}");
    }
}

/// RM sections 17.4.18 and 20.3.13: LOCK level 1 protects DTG, BKE, BKP, AOE
/// and the idle levels, and level 2 also OSSR, OSSI and the polarities. "The
/// LOCK bits can be written only once after the reset."
#[test]
fn lock_protects_the_settings_of_tim1_tim16_and_tim17() {
    let first = DTG | BKP | AOE;
    for base in [TIM1_BASE, TIM16_BASE, TIM17_BASE] {
        for level in 0..4 {
            let mut b = bench(base);
            b.set(reg::BDTR, level << 8).at(100).set(reg::BDTR, first | OSSI | OSSR | LOCK);
            b.set(reg::CR2, ois(1) | oisn(1)).set(reg::CCER, CC1P | CC1NP).at(200);
            let (bdtr, idle, polarity) = match level {
                0 => (first | OSSI | OSSR, ois(1) | oisn(1), CC1P | CC1NP),
                1 => (OSSI | OSSR, 0, CC1P | CC1NP),
                _ => (0, 0, 0),
            };
            let read = (b.read(reg::BDTR), b.read(reg::CR2), b.read(reg::CCER));
            assert_eq!(read, (bdtr | level << 8, idle, polarity), "{base:#x}, level {level}");
        }
    }
}

/// A bench with VCC at 3.3 V, the voltage detector at 3.2 V on without its
/// filter, and both comparators on, all low. The timer at `base` has its BKIN
/// at the level that BKP makes inactive.
fn with_break_sources(base: u32, bkp: u32) -> Bench {
    let mut b = bench(base);
    b.mcu.volts_set(3.3);
    let gnd = b.mcu.rails.gnd;
    for (pin, volts) in [("PA1", 1.0), ("PB1", 2.0), ("PA3", 1.0), ("PA2", 2.0)] {
        let net = b.mcu.pad(pin).unwrap();
        b.mcu.sim.source_add(net, gnd, volts);
    }
    let apbenr2 = b.mcu.read(0x4002_1040, Size::Word).unwrap();
    for (addr, value) in [
        (0x4002_1034, 0b11),                   // RCC_IOPENR: GPIOA and GPIOB
        (0x4002_1040, apbenr2 | 0b11 << 21),   // RCC_APBENR2: COMP1 and COMP2
        (0x4002_103C, 1 << 28),                // RCC_APBENR1: PWR
        (0x4000_7004, 0b111 << 4 | 1),         // PWR_CR2: PVDT and PVDE
        (0x4001_0200, 0b10 << 8 | 6 << 4 | 1), // COMP1_CSR: PA1 above PB1
        (0x4001_0210, 0b10 << 8 | 8 << 4 | 1), // COMP2_CSR: PA3 above PA2
    ] {
        b.mcu.write(addr, Size::Word, value).unwrap();
    }
    let idle = if bkp == 0 { Drive::High } else { Drive::Low };
    match base {
        TIM1_BASE => b.alternate(6, 2).drive("PA6", idle, 10),
        TIM17_BASE => b.alternate(10, 5).drive("PA10", idle, 10),
        _ => {
            // PB5 on alternate function 2.
            b.mcu.write(0x5000_0420, Size::Word, 2 << 20).unwrap();
            b.mcu.write(0x5000_0400, Size::Word, !(1 << 10)).unwrap();
            b.drive("PB5", idle, 10)
        }
    };
    b.at(100);
    b
}

/// Have a break source of [`with_break_sources`] go high: the voltage detector,
/// COMP1 or COMP2.
fn raise(b: &mut Bench, source: usize) {
    if source == 0 {
        b.mcu.volts_set(3.0);
        return;
    }
    let (net, gnd) = (b.mcu.pad(["PA1", "PA3"][source - 1]).unwrap(), b.mcu.rails.gnd);
    let of_pin = b.mcu.nets().source_between(net, gnd).unwrap();
    b.mcu.sim.source_set(of_pin, 2.5);
}

/// RM section 10.1.2: PVD_LOCK, bit 2, connects the voltage detector to the
/// break of all three timers, and bits 3 to 8 connect COMP1 and COMP2 to those
/// of TIM1, TIM16 and TIM17. Figures 17-1 and 20-1: the internal sources join
/// BKIN after its polarity is selected, so BKP does not matter to them.
#[test]
fn syscfg_connects_the_internal_break_sources() {
    let timers = [(TIM1_BASE, 3), (TIM16_BASE, 5), (TIM17_BASE, 7)];
    for ((base, comp1), bkp) in timers.into_iter().flat_map(|timer| [(timer, 0), (timer, BKP)]) {
        for (source, bit) in [2, comp1, comp1 + 1].into_iter().enumerate() {
            for connected in [true, false] {
                let bits = if connected { 1 << bit } else { 0x1F8 & !(1 << bit) };
                let mut b = with_break_sources(base, bkp);
                b.mcu.write(0x4001_0018, Size::Word, bits).unwrap();
                b.set(reg::BDTR, MOE | BKE | bkp | OSSI).at(110);
                let state = |b: &mut Bench| (b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF);
                assert_eq!(state(&mut b), (MOE, 0), "{base:#x} source {source}");
                raise(&mut b, source);
                b.at(120);
                let expected = if connected { (0, BIF) } else { (MOE, 0) };
                assert_eq!(state(&mut b), expected, "{base:#x} source {source} {connected}");
            }
        }
    }
}

/// RM section 17.3.12, note: "The break inputs is acting on level. Thus, the
/// MOE cannot be set while the break input is active", and BIF not cleared.
/// Section 17.4.18: without BKE the break inputs are disabled.
#[test]
fn an_internal_break_holds_moe_clear_while_it_is_high() {
    let mut b = with_break_sources(TIM1_BASE, BKP);
    b.mcu.write(0x4001_0018, Size::Word, 1 << 3).unwrap();
    raise(&mut b, 1);
    b.at(110).set(reg::BDTR, MOE | BKP | OSSI).at(120);
    assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (MOE, 0), "without BKE");
    b.set(reg::BDTR, MOE | BKE | BKP | OSSI).at(130);
    b.set(reg::BDTR, MOE | BKE | BKP | OSSI).set(reg::SR, !BIF).at(140);
    assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (0, BIF));
    let (net, gnd) = (b.mcu.pad("PA1").unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.nets().source_between(net, gnd).unwrap();
    b.mcu.sim.source_set(source, 1.0);
    b.at(150).set(reg::BDTR, MOE | BKE | BKP | OSSI).set(reg::SR, !BIF).at(160);
    assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (MOE, 0));
}

/// RM section 12.1.3: TIM1's capture/compare interrupt is at position 14.
#[test]
fn tim1s_compare_has_an_interrupt_of_its_own() {
    let mut b = bench(TIM1_BASE);
    b.set(reg::DIER, ccie(4)).set(reg::CCR4, 5).at(100).set(reg::CR1, CEN).at(106);
    assert_eq!(b.read(reg::SR) & ccif(4), ccif(4));
    assert_eq!(b.requested(106), [14]);
}

/// RM section 18.3.5: an active edge on TI1 copies the counter to CCR1.
#[test]
fn tim3_captures_an_edge() {
    let mut b = bench(TIM3_BASE);
    b.alternate(6, 1).drive("PA6", Drive::Low, 10).at(50);
    b.set(reg::CCMR1, 0b01).set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    b.drive("PA6", Drive::High, 150).at(160);
    assert_eq!(b.read(reg::SR) & CC1IF, CC1IF);
    let captured = b.read(reg::CCR1);
    assert!((50..=52).contains(&captured), "{captured}");
}

/// RM section 17.4.5: CC1IF is set as CNT "matches the content of the TIMx_CCR1
/// register". The manual has no exception for a match at the overflow that
/// follows one at ARR.
#[test]
fn a_match_at_0_right_after_one_at_arr_counts() {
    let mut b = bench(TIM3_BASE);
    b.set(reg::ARR, 9).set(reg::CCR1, 9).set(reg::CCMR1, OC1PE | oc1m(mode::TOGGLE));
    b.set(reg::EGR, UG).set(reg::CCR1, 0).set(reg::SR, 0).at(100).set(reg::CR1, CEN | ARPE);
    assert_eq!(b.at(109).read(reg::SR) & CC1IF, CC1IF);
    b.set(reg::SR, 0);
    assert_eq!(b.at(110).read(reg::SR) & CC1IF, CC1IF);
}

/// RM section 10.1.3: TIM1_UP is DMA request 10000. An update writes the next
/// CCR1 from memory (section 17.4.4, UDE).
#[test]
fn an_update_requests_the_dma() {
    let mut b = bench(TIM1_BASE);
    for (addr, value) in [
        (0x4001_001C, 0b10000),                                // SYSCFG_CFGR3
        (0x2000_0100, 0x0007_0005),                            // two values for CCR1
        (0x4002_0010, TIM1_BASE + reg::CCR1),                  // DMA_CPAR1
        (0x4002_0014, 0x2000_0100),                            // DMA_CMAR1
        (0x4002_000C, 2),                                      // DMA_CNDTR1
        (0x4002_0008, 1 << 10 | 1 << 8 | 1 << 7 | 1 << 4 | 1), // DMA_CCR1
    ] {
        b.mcu.write(addr, Size::Word, value).unwrap();
    }
    b.set(reg::ARR, 49).set(reg::DIER, UDE).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(145).read(reg::CCR1), 0);
    assert_eq!(b.at(180).read(reg::CCR1), 5);
    assert_eq!(b.at(230).read(reg::CCR1), 7);
}

/// TIM14 on `b`'s chip, whose HCLK is `hz`, captures `expected` hertz, from
/// counts that are 2 ms apart.
#[track_caller]
fn captures(b: &mut Chip, hz: u64, source: u32, expected: f64) {
    captures_at(b, hz, (reg::OR, source), expected);
}

/// The same with the register, by its offset, that selects the source.
#[track_caller]
fn captures_at(b: &mut Chip, hz: u64, (register, source): (u32, u32), expected: f64) {
    b.set(reg::CCER, 0).set(register, source).set(reg::CCMR1, 0b01);
    b.set(reg::CR1, CEN).set(reg::CCER, CC1E);
    let mut wait = |time| {
        let until = b.mcu.now() + time;
        b.mcu.advance_to(until).unwrap();
        b.read(reg::CCR1)
    };
    let [first, last] = [Time::from_us(200), Time::from_ms(2)].map(&mut wait);
    let counts = f64::from(last.wrapping_sub(first) & 0xFFFF);
    let found = (counts * expected / hz as f64).round() * hz as f64 / counts;
    assert!((found / expected - 1.0).abs() < 2e-3, "{source:#04b}: {found} for {expected}");
}

/// RM section 19.4.11: TI1_RMP selects what TIM14's channel captures, the pin
/// (00), RTCCLK (01), HSE/32 (10) or MCO (11). Section 8.6.18: RTCSEL 01 is the
/// LSE and 11 the HSE over 128. Section 8.6.3: MCOSEL 011 is the HSI, 8 MHz,
/// which MCOPRE 111 divides by 128.
#[test]
fn tim14_captures_the_clocks_of_rcc() {
    const RCC_BDCR: u32 = 0x4002_105C;
    for (rtcsel, rtcclk) in [(0b01, 32_768.0), (0b11, 24e6 / 128.0)] {
        let mut b = Chip::new(TIM14_BASE).enable(0x4002_1040, 1 << 15);
        let us = Time::from_us;
        for (pads, hz) in [(HSE_PADS, 24_000_000), (LSE_PADS, 32_768)] {
            let ends = pads.map(|pad| b.mcu.pad(pad).unwrap());
            crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, hz, Some(us(100)));
        }
        // PWREN and DBP, RCC_ECSCR's HSE_FREQ and HSEON.
        b.or(0x4002_103C, 1 << 28).or(0x4000_7000, 1 << 8);
        b.or(0x4002_1010, 0b11 << 2).or(0x4002_1000, 1 << 16).or(RCC_BDCR, 1);
        b.at(8_000).or(RCC_BDCR, rtcsel << 8).or(RCC_BDCR, 1 << 15);
        b.or(RCC_CFGR, 0b111 << 28 | 0b011 << 24);
        for (source, expected) in [(0b01, rtcclk), (0b10, 750_000.0), (0b11, 62_500.0)] {
            captures(&mut b, 8_000_000, source, expected);
        }
        assert!(b.refused(reg::OR, 1 << 2).contains("reserved bit of TIMx_OR"));
    }
}

/// RM section 19.4.6: CC1NP and CC1P 00 select the rising edges of TIM14's pin,
/// and section 19.4.3 has CC1IF set as the counter is captured. PA7 is TIM14's
/// CH1 in AF4.
#[test]
fn tim14_captures_an_edge() {
    let mut b = bench(TIM14_BASE);
    b.alternate(7, 4).drive("PA7", Drive::Low, 10).at(50);
    b.set(reg::CCMR1, 0b01).set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    b.drive("PA7", Drive::High, 150).at(149);
    assert_eq!(b.read(reg::SR) & CC1IF, 0);
    b.at(150);
    assert_eq!(b.read(reg::SR) & CC1IF, CC1IF);
    assert_eq!(b.read(reg::CCR1), 50);
}

/// TIM14, TIM16 and TIM17 have no TIMx_SMCR (RM sections 19.4.12 and 20.3.16),
/// which Puya's HAL reads and writes 0 to all the same.
#[test]
fn the_place_of_smcr_takes_only_0() {
    for base in [TIM14_BASE, TIM16_BASE, TIM17_BASE] {
        let mut b = bench(base);
        assert_eq!(b.set(reg::SMCR, 0).read(reg::SMCR), 0);
        assert!(b.refused(reg::SMCR, 1).contains("reserved bit of TIMx_SMCR"));
    }
}

/// RM chapters 17 to 20: what the STM32C0's timers have beyond the PY32's is
/// reserved here.
#[test]
fn what_the_timers_do_not_have_is_refused() {
    for (base, offset, value, what) in [
        (TIM1_BASE, reg::CR1, 1 << 11, "reserved bit of TIMx_CR1"),
        (TIM1_BASE, reg::CR2, ois(5), "reserved bit of TIMx_CR2"),
        (TIM1_BASE, reg::CCER, ccnp(4), "reserved bit of TIMx_CCER"),
        (TIM1_BASE, reg::EGR, 1 << 8, "reserved bit of TIMx_EGR"),
        (TIM1_BASE, reg::RCR, 0x100, "reserved bit of TIMx_RCR"),
        (TIM1_BASE, reg::BDTR, 1 << 16, "reserved bit of TIMx_BDTR"),
        (TIM1_BASE, reg::CCMR1, ocm(1, 0b1000), "reserved bit of TIMx_CCMRx"),
        (TIM1_BASE, reg::AF1, 0, "0x60"),
        (TIM3_BASE, reg::SMCR, 1 << 14, "reserved bit of TIMx_SMCR"),
        (TIM3_BASE, reg::RCR, 0, "0x30"),
        (TIM14_BASE, reg::CR1, OPM, "reserved bit of TIMx_CR1"),
        (TIM14_BASE, reg::CR2, 0, "0x4"),
        (TIM16_BASE, reg::CR2, timer::CCUS, "reserved bit of TIMx_CR2"),
        (TIM16_BASE, reg::CCMR1, ocm(1, 0b1100), "reserved bit of TIMx_CCMRx"),
        (TIM17_BASE, reg::CCMR1, 0b10, "reserved TIMx_CCMR1 CC1S"),
    ] {
        let text = bench(base).refused(offset, value);
        assert!(text.contains(what), "{text}");
    }
}

/// Check that `registers` are those that `caps` names.
fn lists(caps: &Capabilities, registers: &[ModelledRegister]) {
    let place = |offset| caps.generation.register(offset);
    let has = |known| registers.iter().any(|register| place(register.offset) == Some(known));
    assert_eq!(has(reg::CR2), caps.cr2 != 0);
    assert_eq!(has(reg::SMCR), caps.smcr != 0);
    assert_eq!(has(reg::RCR), caps.rcr != 0);
    assert_eq!(has(reg::BDTR), caps.bdtr != 0);
    assert_eq!(has(reg::DCR) && has(reg::DMAR), caps.burst);
    assert_eq!(has(reg::OR), !caps.ti1_rmp.is_empty());
    for channel in 1..=6 {
        assert_eq!(has(reg::ccr(channel)), channel <= caps.channels);
    }
}

/// Each table names the registers that its list has.
#[test]
fn a_timer_lists_the_registers_its_capabilities_name() {
    for (caps, registers) in [
        (TIM1, TIM1_REGISTERS),
        (TIM3, TIM3_REGISTERS),
        (TIM14, TIM14_REGISTERS),
        (TIM14_F002B, TIM14_REGISTERS),
        (TIM16, TIM16_REGISTERS),
    ] {
        lists(&caps, registers);
    }
}

/// RM tables 17-2 and 18-2: TIM3's trigger output is TIM1's ITR2, and TIM1's
/// is TIM3's ITR0. TIM14's and TIM17's OC1 are their ITR3.
#[test]
fn the_timers_start_each_other_by_their_internal_triggers() {
    for (master, slave, trigger) in [(TIM1_BASE, TIM3_BASE, 0), (TIM3_BASE, TIM1_BASE, 2)] {
        let mut b = bench(slave);
        b.mcu.write(master + reg::CR2, Size::Word, 0b001 << 4).unwrap(); // MMS: enable
        b.set(reg::SMCR, trigger << 4 | 0b110).at(100);
        b.mcu.write(master + reg::CR1, Size::Word, CEN).unwrap();
        assert_eq!(b.at(150).read(reg::CNT), 50);
    }
    let missing = "internal trigger that the timer does not have";
    for (base, triggers) in [(TIM1_BASE, [0, 1]), (TIM3_BASE, [1, 2])] {
        for trigger in triggers {
            let text = bench(base).refused(reg::SMCR, trigger << 4 | 0b110);
            assert!(text.contains(missing), "{text}");
        }
        assert_eq!(bench(base).set(reg::SMCR, 3 << 4 | 0b110).read(reg::SMCR), 3 << 4 | 0b110);
    }
}

/// RM section 17.4.3: SMS has three bits, without the STM32C0's combined reset
/// and trigger mode.
#[test]
fn there_is_no_combined_reset_and_trigger_mode() {
    let text = bench(TIM3_BASE).refused(reg::SMCR, 1 << 16);
    assert!(text.contains("reserved bit of TIMx_SMCR"), "{text}");
}

/// RM section 17.3.5, external clock mode 2: TIM1 counts the rising edges of
/// ETR, which is on PA12 (AF2).
#[test]
fn etr_clocks_tim1() {
    let mut b = bench(TIM1_BASE);
    b.alternate(12, 2).drive("PA12", Drive::Low, 10).at(50);
    b.set(reg::SMCR, timer::ECE).at(100).set(reg::CR1, CEN);
    for rise in [110, 120, 130] {
        b.drive("PA12", Drive::High, rise).drive("PA12", Drive::Low, rise + 5);
    }
    assert_eq!(b.at(200).read(reg::CNT), 3);
}

/// RM section 17.3.13: a high ETRF drives OCxREF low while OCxCE is set. TIM3
/// has no ETR, and what the OCREF_CLR input is no manual says.
#[test]
fn etr_clears_tim1s_outputs() {
    let clear = timer::OC1CE;
    let mut b = bench(TIM1_BASE);
    b.alternate(8, 2).alternate(12, 2).drive("PA12", Drive::Low, 10).at(50);
    b.set(reg::SMCR, OCCS).set(reg::ARR, 9).set(reg::CCR1, 5);
    b.set(reg::CCMR1, oc1m(mode::PWM1) | clear).set(reg::BDTR, MOE).set(reg::CCER, CC1E);
    b.at(100).set(reg::CR1, CEN);
    b.drive("PA12", Drive::High, 112).drive("PA12", Drive::Low, 114).at(124);
    let expected = [(105, Level::Low), (110, Level::High), (112, Level::Low), (120, Level::High)];
    assert_eq!(b.history("PA8"), expected);

    let text = bench(TIM1_BASE).refused(reg::CCMR1, clear);
    assert!(text.contains("undocumented OCREF_CLR input"), "{text}");
    let text = bench(TIM3_BASE).set(reg::SMCR, OCCS).refused(reg::CCMR1, clear);
    assert!(text.contains("ETR, which the timer does not have"), "{text}");
}

/// RM section 10.1.2: ETR_SRC_TIM1 makes COMP1 or COMP2 the source of TIM1's
/// ETR, instead of the pin. Section 17.3.13: "the ETR signal can be connected
/// to the output of a comparator to be used for current handling".
#[test]
fn a_comparator_limits_the_current_cycle_by_cycle() {
    for (source, selected, cleared) in [(1, 1, true), (2, 2, true), (1, 2, false), (1, 0, false)] {
        let mut b = with_break_sources(TIM1_BASE, BKP);
        b.alternate(8, 2).alternate(12, 2).drive("PA12", Drive::Low, 110);
        b.mcu.write(0x4001_0018, Size::Word, selected << 9).unwrap();
        b.at(120).set(reg::SMCR, OCCS).set(reg::ARR, 99).set(reg::CCR1, 50);
        b.set(reg::CCMR1, oc1m(mode::PWM1) | timer::OC1CE).set(reg::BDTR, MOE);
        b.set(reg::CCER, CC1E).at(200).set(reg::CR1, CEN).at(220);
        raise(&mut b, source);
        b.at(245);
        let changes = b.history("PA8").into_iter().filter(|&(cycle, _)| cycle >= 220);
        let changes: Vec<_> = changes.collect();
        assert_eq!(!changes.is_empty(), cleared, "COMP{source}, ETR_SRC_TIM1 {selected}");
        assert!(changes.iter().all(|&(_, level)| level == Level::Low));
    }
}

/// RM sections 17.4.1, 18.4.1 and 20.3.1: with OPM set, "Counter stops counting
/// at the next update event (clearing the bit CEN)". TIM14 has no OPM.
#[test]
fn a_one_pulse_counter_stops_at_the_update_event() {
    for base in [TIM1_BASE, TIM3_BASE, TIM16_BASE, TIM17_BASE] {
        let mut b = bench(base);
        b.set(reg::ARR, 9).at(100).set(reg::CR1, OPM | CEN);
        assert_eq!((b.at(109).read(reg::CNT), b.read(reg::CR1)), (9, OPM | CEN), "{base:#x}");
        assert_eq!((b.at(150).read(reg::CNT), b.read(reg::CR1)), (0, OPM), "{base:#x}");
    }
}

/// RM section 17.3.18: with TI1 the XOR of the three pins and TI1F_ED resetting
/// the counter, "each time one of the 3 inputs toggles, the counter restarts
/// counting from 0", and channel 1 captures "the time elapsed between 2 changes
/// on the inputs" from TRC.
#[test]
fn hall_sensors_are_timed_between_their_changes() {
    let mut b = bench(TIM1_BASE);
    for (pin, name) in [(8, "PA8"), (9, "PA9"), (10, "PA10")] {
        b.alternate(pin, 2).drive(name, Drive::Low, 80);
    }
    b.at(90).set(reg::CR2, TI1S).set(reg::CCMR1, 0b11);
    b.set(reg::SMCR, 0b100 << 4 | 0b100).set(reg::CCER, CC1E);
    b.at(100).set(reg::CR1, CEN);
    b.drive("PA8", Drive::High, 150).drive("PA10", Drive::High, 180).drive("PA9", Drive::High, 220);
    let captured = [155, 185, 225].map(|cycle| b.at(cycle).read(reg::CCR1));
    assert_eq!(captured, [50, 30, 40]);
}

/// RM sections 17.3.14 and 17.4.2: with CCPC and CCUS, the next step's CCxE and
/// OCxM act at a rising edge of TRGI. Table 17-2: TIM3's TRGO is TIM1's ITR2.
/// Table 11-3: TIM1_COM and TIM1_TRIG are DMA requests of their own.
#[test]
fn a_trigger_commutates_tim1() {
    let mut b = bench(TIM1_BASE);
    b.alternate(8, 2).set(reg::BDTR, MOE).set(reg::SMCR, 2 << 4);
    b.set(reg::CR2, CCPC | timer::CCUS).set(reg::DIER, timer::COMDE);
    b.set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE)).set(reg::CCER, CC1E).at(100);
    b.mcu.write(TIM3_BASE + reg::EGR, Size::Word, UG).unwrap();
    b.at(110);
    assert_eq!(b.history("PA8"), [(100, Level::High)]);
    assert_eq!(b.read(reg::SR) & (timer::COMIF | timer::TIF), timer::COMIF);
    let level = |b: &Bench, name| b.mcu.nets().level(b.mcu.nets().find(name).unwrap());
    let requests = ["TIM1_COM_DMA", "TIM1_TRGI_DMA"].map(|name| level(&b, name));
    assert_eq!(requests, [Level::High, Level::Low]);
}

/// No document says what a timer's registers do with the clock off in RCC. A
/// register that holds 0 reads as 0 in any case, which the time driver of the
/// Rust crate py32-hal needs. The rest is a fault.
#[test]
fn without_its_clock_a_timer_register_that_holds_0_can_be_read() {
    const RCC_APBENR2: u32 = 0x4002_1040;
    let mut b = bench(TIM1_BASE);
    let enabled = b.mcu.read(RCC_APBENR2, Size::Word).unwrap();
    b.mcu.write(RCC_APBENR2, Size::Word, enabled & !(1 << 11)).unwrap();
    assert_eq!((b.read(reg::CNT), b.read(reg::SR)), (0, 0));
    let unreadable = |b: &mut Bench, offset, size| {
        let text = b.mcu.read(TIM1_BASE + offset, size).unwrap_err().to_string();
        assert!(text.contains("a timer with its clock disabled"), "{text}");
    };
    unreadable(&mut b, reg::ARR, Size::Word);
    unreadable(&mut b, reg::CNT, Size::Byte);
    unreadable(&mut b, reg::DMAR, Size::Word);
    assert!(b.refused(reg::CNT, 0).contains("a timer with its clock disabled"));
    b.mcu.write(RCC_APBENR2, Size::Word, enabled).unwrap();
    b.set(reg::CNT, 5);
    b.mcu.write(RCC_APBENR2, Size::Word, enabled & !(1 << 11)).unwrap();
    unreadable(&mut b, reg::CNT, Size::Word);
}

/// RM section 11.3.4: a halfword written to the APB is copied into both halves
/// of the word. The upper halves of the PY32F030's timer registers are reserved
/// (chapters 14 to 18), where the copy has no effect.
#[test]
fn registers_are_written_by_halfword() {
    for base in [TIM1_BASE, TIM16_BASE] {
        let mut b = bench(base);
        let values = [(reg::BDTR, MOE | OSSR), (reg::CCMR1, oc1m(mode::PWM1)), (reg::CCER, CC1E)];
        for (offset, value) in values {
            b.mcu.write(base + offset, Size::Half, value).unwrap();
            let cycle = b.mcu.cycles();
            b.at(cycle + 50);
            assert_eq!(b.read(offset), value, "{base:#x} {offset:#x}");
        }
        b.set(reg::PSC, 7).mcu.write(base + reg::PSC + 2, Size::Half, 0).unwrap();
        assert_eq!(b.read(reg::PSC), 0, "the copy in the low half");
    }
}
