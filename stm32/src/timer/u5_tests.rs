//! Tests of the timers of the STM32U545, on the whole chip, for what differs
//! from the other series: RM0456 rev 7 chapters 54 to 57.

use microsim_core::{ComponentFault, Fault, Lines};

use super::*;

mod clocks;
mod comparator;
mod dead_time;
mod dithering;
mod encoder;
mod pulse;

use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, SRAM4, channel};
use crate::dma::u5::{DINC, DREQ, SINC};
use crate::rcc::u5::pll_tests::at_160_mhz;
use crate::rcc::u5::tests::{chip, pass, refusal_of};
use crate::stm32u545::Standalone;

const RCC: u32 = 0x4602_0C00;
const RCC_CFGR2: u32 = RCC + 0x20;
/// RCC_APB1ENR1 and its bits, section 11.8.33.
const APB1ENR1: u32 = 0x9C;

/// A timer, by its base (table 6), the offset and the bit of its RCC enable
/// bit (sections 11.8.33 and 11.8.35) and its first interrupt (table 186).
#[derive(Clone, Copy)]
struct Timer {
    name: &'static str,
    base: u32,
    enable: (u32, u32),
    irq: u32,
}

const fn timer(name: &'static str, base: u32, enable: (u32, u32), irq: u32) -> Timer {
    Timer { name, base, enable, irq }
}

const TIM6: Timer = timer("TIM6", 0x4000_1000, (APB1ENR1, 4), 49);
const TIM7: Timer = timer("TIM7", 0x4000_1400, (APB1ENR1, 5), 50);

impl Timer {
    /// Clock the timer.
    fn enable(self, mcu: &mut Standalone) {
        let (offset, bit) = self.enable;
        let enabled = mcu.read(RCC + offset, Size::Word).unwrap();
        mcu.write(RCC + offset, Size::Word, enabled | 1 << bit).unwrap();
    }

    fn write(self, mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
        mcu.write(self.base + offset, Size::Word, value)
    }

    fn set(self, mcu: &mut Standalone, registers: &[(u32, u32)]) {
        for &(offset, value) in registers {
            self.write(mcu, offset, value).unwrap();
        }
    }

    fn read(self, mcu: &mut Standalone, offset: u32) -> u32 {
        mcu.read(self.base + offset, Size::Word).unwrap()
    }

    /// Whether the timer refuses `value` at `offset` with `what`.
    #[track_caller]
    fn refuses(self, mcu: &mut Standalone, offset: u32, value: u32, what: &'static str) {
        assert_eq!(self.write(mcu, offset, value), refusal_of(self.name, what), "{value:#x}");
    }
}

fn interrupts(mcu: &mut Standalone) -> Lines {
    *mcu.chip.io.interrupts(mcu.cycles())
}

/// RM0456 rev 7 sections 57.3.4 and 57.3.11, and table 186.
#[test]
fn the_basic_timers_of_the_u545_interrupt_at_160_mhz() {
    for timer in [TIM6, TIM7] {
        let mut mcu = at_160_mhz();
        timer.enable(&mut mcu);
        // 160 MHz / 16 / 1000 is 10 kHz.
        timer.set(
            &mut mcu,
            &[
                (reg::PSC, 15),
                (reg::ARR, 999),
                (reg::EGR, UG),
                (reg::SR, 0),
                (reg::DIER, UIE),
                (reg::CR1, CEN),
            ],
        );
        for _ in 0..3 {
            pass(&mut mcu, Time::from_us(99));
            assert_eq!(interrupts(&mut mcu), Lines::NONE);
            pass(&mut mcu, Time::from_us(1) + Time::from_ns(100));
            assert_eq!(interrupts(&mut mcu), Lines::line(timer.irq));
            timer.set(&mut mcu, &[(reg::SR, 0)]);
        }
    }
}

/// RM0456 rev 7 section 11.4.15: with an APB prescaler other than 1, the timer
/// clock is "twice (×2) the APB domain frequency".
#[test]
fn a_timer_of_the_u545_runs_at_twice_a_divided_pclk1() {
    // PPRE1, section 11.8.9, and the timer's clock in kHz.
    for (ppre1, khz) in [(0, 4000), (0b100, 4000), (0b101, 2000), (0b110, 1000), (0b111, 500)] {
        let mut mcu = chip();
        mcu.write(RCC_CFGR2, Size::Word, ppre1 << 4).unwrap();
        TIM6.enable(&mut mcu);
        TIM6.set(&mut mcu, &[(reg::CR1, CEN)]);
        pass(&mut mcu, Time::from_ms(1));
        assert!(TIM6.read(&mut mcu, reg::CNT).abs_diff(khz) <= 1, "{ppre1:03b}");
    }
}

/// RM0456 rev 7 section 11.4.24: without its clock, "read or write accesses to
/// the peripheral registers are not supported". Embassy reads the counter of
/// its time driver so, for a timestamp before it starts, and takes the 0.
#[test]
fn a_register_of_a_timer_of_the_u545_that_holds_0_reads_so_without_its_clock() {
    let mut mcu = chip();
    let what = "a timer with its clock disabled in RCC";
    for (timer, name) in [(TIM5, "TIM5"), (TIM1, "TIM1"), (TIM6, "TIM6"), (TIM16, "TIM16")] {
        assert_eq!(mcu.read(timer.base + reg::CNT, Size::Word), Ok(0));
        let arr = mcu.read(timer.base + reg::ARR, Size::Word);
        assert_eq!(arr, refusal_of(name, what), "it holds its reset value");
        assert_eq!(mcu.write(timer.base + reg::CNT, Size::Word, 0), refusal_of(name, what));
    }
}

/// RM0456 rev 7 section 57.4: "The peripheral registers can be accessed by
/// half-words (16-bit) or words (32-bit)." The bridge copies a half word into
/// bits 31:16 (section 2.1.12), of which ARR has none without dithering: "The
/// ARR\[19:16\] bits are reserved" (section 57.4.8).
#[test]
fn a_timer_of_the_u545_takes_half_words() {
    let mut mcu = chip();
    TIM6.enable(&mut mcu);
    for (offset, value) in
        [(reg::PSC, 0x1234), (reg::CNT, 0x4321), (reg::CR1, ARPE), (reg::ARR, 0x5678)]
    {
        mcu.write(TIM6.base + offset, Size::Half, value).unwrap();
        assert_eq!(TIM6.read(&mut mcu, offset), value);
    }
}

/// Give `pad` the alternate function `af`, and return its net.
fn alternate(mcu: &mut Standalone, pad: &str, af: u32) -> NetId {
    let port = u32::from(pad.as_bytes()[1] - b'A');
    let pin: u32 = pad[2..].parse().unwrap();
    let gpio = 0x4202_0000 + 0x400 * port;
    let mut set = |addr: u32, mask: u32, value: u32| {
        let old = mcu.read(addr, Size::Word).unwrap();
        mcu.write(addr, Size::Word, old & !mask | value).unwrap();
    };
    // RCC_AHB2ENR1, section 11.8.30.
    set(RCC + 0x8C, 0, 1 << port);
    set(gpio + 0x20 + pin / 8 * 4, 0xF << (pin % 8 * 4), af << (pin % 8 * 4));
    set(gpio, 0b11 << (2 * pin), 0b10 << (2 * pin));
    mcu.pad(pad).unwrap()
}

/// The changes of `net` after `start`, by the cycle of HCLK.
fn edges(mcu: &Standalone, net: NetId, start: Time) -> Vec<(u64, Level)> {
    let clock = mcu.chip.clock();
    let history = mcu.nets().history(net).iter();
    history
        .filter(|&&(time, _)| time > start)
        .map(|&(time, level)| (clock.edge_at_or_after(time), level))
        .collect()
}

/// How many cycles each level but the first and the last of `net` lasted after
/// `start`.
fn widths(mcu: &Standalone, net: NetId, start: Time) -> Vec<(u64, Level)> {
    let edges = edges(mcu, net, start);
    edges.windows(2).map(|pair| (pair[1].0 - pair[0].0, pair[0].1)).collect()
}

/// Set channel `n` up for PWM mode 1 with preload, high for `ccr` cycles, and
/// enable its output with `ccer`.
fn pwm(timer: Timer, mcu: &mut Standalone, n: usize, ccr: u32, ccer: u32) {
    let shift = if n % 2 == 1 { 0 } else { 8 };
    timer.set(
        mcu,
        &[
            (reg::ccr(n), ccr),
            (reg::ccmr(n), (oc1m(mode::PWM1) | OC1PE) << shift),
            (reg::CCER, ccer << (4 * (n - 1))),
        ],
    );
}

/// Check that `net` is high for `high` cycles of a period of `period`, three
/// times and more over 10 µs.
#[track_caller]
fn assert_pwm(mcu: &mut Standalone, net: NetId, high: u64, period: u64) {
    let start = mcu.sim.now();
    pass(mcu, Time::from_us(10));
    let widths = widths(mcu, net, start);
    assert!(widths.len() > 6, "{widths:?}");
    for (width, level) in widths {
        let expected = if level == Level::High { high } else { period - high };
        assert_eq!(width, expected, "{level:?}");
    }
}

const TIM2: Timer = timer("TIM2", 0x4000_0000, (APB1ENR1, 0), 45);
const TIM3: Timer = timer("TIM3", 0x4000_0400, (APB1ENR1, 1), 46);
const TIM4: Timer = timer("TIM4", 0x4000_0800, (APB1ENR1, 2), 47);
const TIM5: Timer = timer("TIM5", 0x4000_0C00, (APB1ENR1, 3), 48);

/// RM0456 rev 7 section 55.4.10, with the pins and alternate functions of
/// DS14216 rev 5 table 28.
#[test]
fn tim2_to_tim5_of_the_u545_give_pwm_at_160_mhz() {
    for (timer, n, pad, af) in [
        (TIM2, 1, "PA0", 1),
        (TIM2, 4, "PA3", 1),
        (TIM3, 1, "PA6", 2),
        (TIM4, 2, "PB7", 2),
        (TIM5, 3, "PA2", 2),
    ] {
        let mut mcu = at_160_mhz();
        timer.enable(&mut mcu);
        let net = alternate(&mut mcu, pad, af);
        timer.set(&mut mcu, &[(reg::ARR, 159)]);
        pwm(timer, &mut mcu, n, 40, CC1E);
        timer.set(&mut mcu, &[(reg::EGR, UG), (reg::CR1, ARPE | CEN)]);
        assert_pwm(&mut mcu, net, 40, 160);
    }
}

/// RM0456 rev 7 table 556: TIM2 to TIM5 are all 32 bits. Table 186 has their
/// interrupts.
#[test]
fn tim2_to_tim5_of_the_u545_count_32_bits() {
    for timer in [TIM2, TIM3, TIM4, TIM5] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        assert_eq!(timer.read(&mut mcu, reg::ARR), 0xFFFF_FFFF);
        timer.set(
            &mut mcu,
            &[
                (reg::CCR1, 0x0001_0000),
                (reg::CNT, 0x0000_FFF0),
                (reg::SR, 0),
                (reg::DIER, CC1IE),
                (reg::CR1, CEN),
            ],
        );
        pass(&mut mcu, Time::from_us(3));
        assert_eq!(interrupts(&mut mcu), Lines::NONE);
        pass(&mut mcu, Time::from_us(2));
        assert_eq!(interrupts(&mut mcu), Lines::line(timer.irq));
        assert!((0x1_0000..0x1_0010).contains(&timer.read(&mut mcu, reg::CNT)));
    }
}

/// RM0456 rev 7 table 563, with TS of section 55.5.3: ITR4 is 01000. `master`
/// updates every 10 cycles and clocks `slave`.
#[test]
fn a_timer_of_the_u545_follows_the_internal_triggers_past_itr3() {
    for (slave, ts, master) in [
        (TIM2, 0b00000, None),
        (TIM2, 0b00010, Some(TIM3)),
        (TIM2, 0b01000, Some(TIM5)),
        (TIM3, 0b01000, Some(TIM5)),
        (TIM4, 0b01000, Some(TIM5)),
        (TIM5, 0b00011, Some(TIM4)),
    ] {
        let mut mcu = chip();
        slave.enable(&mut mcu);
        let ts = (ts & 0b111) << 4 | (ts >> 3) << 20;
        slave.set(&mut mcu, &[(reg::SMCR, ts), (reg::SMCR, ts | 0b111), (reg::CR1, CEN)]);
        if let Some(master) = master {
            master.enable(&mut mcu);
            master.set(&mut mcu, &[(reg::ARR, 9), (reg::CR2, 0b010 << 4), (reg::CR1, CEN)]);
        }
        pass(&mut mcu, Time::from_us(251));
        let expected = if master.is_some() { 100 } else { 0 };
        assert_eq!(slave.read(&mut mcu, reg::CNT), expected, "{} {ts:#x}", slave.name);
    }
}

/// RM0456 rev 7 table 563: these inputs are reserved.
#[test]
fn a_reserved_internal_trigger_of_the_u545_is_refused() {
    for (timer, ts) in [(TIM2, 1 << 4), (TIM3, 2 << 4), (TIM4, 3 << 4)] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        let what = "an internal trigger that the timer does not have (TIMx_SMCR TS)";
        timer.refuses(&mut mcu, reg::SMCR, ts | 0b111, what);
    }
    // ITR4 of TIM5, and ITR12.
    for (timer, ts) in [(TIM5, 1 << 20), (TIM2, 2 << 20)] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        timer.refuses(&mut mcu, reg::SMCR, ts | 0b111, "a reserved TIMx_SMCR TS value");
    }
}

/// RM0456 rev 7 section 55.5.9: "the OCREF level changes [...] when the output
/// compare mode switches from “force active/inactive” mode to “PWM” mode."
#[test]
fn a_channel_of_the_u545_leaves_a_forced_level_for_pwm_at_once() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    let net = alternate(&mut mcu, "PA0", 1);
    TIM2.set(&mut mcu, &[(reg::CCR1, 100), (reg::CCER, CC1E)]);
    for (force, pwm, level) in [
        (mode::FORCE_INACTIVE, mode::PWM1, Level::High),
        (mode::FORCE_ACTIVE, mode::PWM2, Level::Low),
    ] {
        TIM2.set(&mut mcu, &[(reg::CCMR1, oc1m(force))]);
        pass(&mut mcu, Time::from_us(1));
        assert_ne!(mcu.nets().level(net), level);
        TIM2.set(&mut mcu, &[(reg::CCMR1, oc1m(pwm))]);
        pass(&mut mcu, Time::from_us(1));
        assert_eq!(mcu.nets().level(net), level);
    }
}

/// RM0456 rev 7 sections 55.5.1 to 55.5.25: what the second generation adds
/// and the model does not have, by the offsets of table 575.
#[test]
fn what_the_timers_of_the_u545_add_is_refused_by_name() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    for (offset, value, what) in [
        (0x04, 1 << 25 | 1 << 4, "a reserved TIMx_CR2 MMS value"),
        (0x08, 1 << 16 | 0b001, "timer combined gated and reset mode (TIMx_SMCR SMS)"),
        (
            0x08,
            1 << 25,
            "the preload of a timer's slave mode until an index event (TIMx_SMCR SMSPS)",
        ),
        (0x0C, 1 << 20, "a timer's index or index error interrupt (TIMx_DIER)"),
        (0x0C, 1 << 22, "a timer's index or index error interrupt (TIMx_DIER)"),
        (0x18, 1 << 16 | 0b010 << 4, "a reserved TIMx_CCMRx OCxM value"),
        (0x18, 1 << 24 | 0b011 << 12, "a reserved TIMx_CCMRx OCxM value"),
        (0x58, 1 << 8, "a reserved bit of TIMx_ECR"),
        (0x58, 1, "a timer's index input (TIMx_ECR)"),
        (0x5C, 6, "a reserved TIMx_TISEL value"),
        (0x60, 0b0110 << 14, "a reserved TIMx_AF1 ETRSEL value"),
        (0x64, 1 << 16, "a reserved TIMx_AF2 OCRSEL value"),
        (0x3DC, 0b0110 << 16, "a reserved DBSS value in TIMx_DCR"),
        (0x3DC, 26 << 8, "a reserved DBL value in TIMx_DCR"),
    ] {
        TIM2.refuses(&mut mcu, offset, value, what);
        TIM2.set(&mut mcu, &[(offset, 0)]);
        assert_eq!(TIM2.read(&mut mcu, offset), 0, "{offset:#x}");
    }
}

/// RM0456 rev 7 table 575: 0x048 and 0x04C, where other series have the
/// registers of the bursts, are reserved.
#[test]
fn an_offset_without_a_register_is_a_fault_that_names_it() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    for offset in [0x48, 0x4C, 0x50, 0x54, 0x68] {
        let fault = PeripheralFault::NoModel { register: None, offset };
        let Err(Fault::Component { fault: found, .. }) = mcu.read(TIM2.base + offset, Size::Word)
        else {
            panic!("{offset:#x} reads");
        };
        let peripheral = "TIM2".into();
        assert_eq!(found, ComponentFault::Peripheral { peripheral, fault });
    }
}

/// RCC_APB2ENR, section 11.8.35.
const APB2ENR: u32 = 0xA4;
const TIM15: Timer = timer("TIM15", 0x4001_4000, (APB2ENR, 16), 69);
const TIM16: Timer = timer("TIM16", 0x4001_4400, (APB2ENR, 17), 70);
const TIM17: Timer = timer("TIM17", 0x4001_4800, (APB2ENR, 18), 71);

/// Check the two outputs of channel `n` of `timer` at 160 MHz with a dead-time
/// of 16 cycles: `high` of `period` cycles of OCxREF lose it at each start.
fn gives_complementary_pwm(timer: Timer, n: usize, main: (&str, u32), complement: (&str, u32)) {
    let mut mcu = at_160_mhz();
    timer.enable(&mut mcu);
    let nets = [main, complement].map(|(pad, af)| alternate(&mut mcu, pad, af));
    timer.set(&mut mcu, &[(reg::ARR, 159)]);
    pwm(timer, &mut mcu, n, 40, CC1E | CC1NE);
    timer.set(&mut mcu, &[(reg::BDTR, 16 | MOE), (reg::EGR, UG), (reg::CR1, ARPE | CEN)]);
    pass(&mut mcu, Time::from_us(1));
    assert_pwm(&mut mcu, nets[0], 40 - 16, 160);
    assert_pwm(&mut mcu, nets[1], 120 - 16, 160);
}

/// RM0456 rev 7 sections 56.4.10 and 56.4.12, with the pins and alternate
/// functions of DS14216 rev 5 table 29.
#[test]
fn tim15_to_tim17_of_the_u545_give_complementary_pwm_at_160_mhz() {
    gives_complementary_pwm(TIM15, 1, ("PA2", 14), ("PA1", 14));
    gives_complementary_pwm(TIM16, 1, ("PA6", 14), ("PB6", 14));
    gives_complementary_pwm(TIM17, 1, ("PA7", 14), ("PB7", 14));
}

/// RM0456 rev 7 section 56.4.13 and table 186: a low BKIN clears MOE and
/// interrupts.
#[test]
fn a_break_of_the_u545_releases_the_outputs() {
    for (timer, pad, brk) in [(TIM15, "PA2", "PA9"), (TIM16, "PA6", "PB5"), (TIM17, "PA7", "PA10")]
    {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        let net = alternate(&mut mcu, pad, 14);
        let brk = alternate(&mut mcu, brk, 14);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let driver = mcu.nets_mut().driver_add(brk, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::High);
        pwm(timer, &mut mcu, 1, 1000, CC1E);
        timer.set(&mut mcu, &[(reg::DIER, BIE), (reg::BDTR, BKE | MOE), (reg::EGR, UG)]);
        timer.set(&mut mcu, &[(reg::CR1, CEN)]);
        pass(&mut mcu, Time::from_us(5));
        assert_eq!(mcu.nets().level(net), Level::High);
        assert_eq!(interrupts(&mut mcu), Lines::NONE);
        mcu.drive(driver, Drive::Low);
        pass(&mut mcu, Time::from_us(5));
        assert_eq!(mcu.nets().level(net), Level::Floating);
        assert_eq!(interrupts(&mut mcu), Lines::line(timer.irq));
        assert_eq!(timer.read(&mut mcu, reg::BDTR), BKE);
    }
}

/// RM0456 rev 7 table 580: TIM16's OC1 is ITR7 of TIM15, whose TS is 01011.
#[test]
fn tim15_of_the_u545_counts_the_periods_of_tim16() {
    let mut mcu = chip();
    TIM15.enable(&mut mcu);
    TIM16.enable(&mut mcu);
    let ts = 0b011 << 4 | 1 << 20;
    TIM15.set(&mut mcu, &[(reg::SMCR, ts), (reg::SMCR, ts | 0b111), (reg::CR1, CEN)]);
    TIM16.set(&mut mcu, &[(reg::ARR, 9), (reg::BDTR, MOE)]);
    pwm(TIM16, &mut mcu, 1, 5, CC1E);
    TIM16.set(&mut mcu, &[(reg::EGR, UG), (reg::CR1, CEN)]);
    pass(&mut mcu, Time::from_us(251));
    assert!(TIM15.read(&mut mcu, reg::CNT).abs_diff(100) <= 1);
}

/// RM0456 rev 7 sections 56.7 and 56.8, by the offsets of tables 590 and 592.
#[test]
fn what_tim15_and_tim16_of_the_u545_add_is_refused_by_name() {
    let breaks = "a timer break input other than its pin and the comparators (BKCMP3E to BKCMP8E, \
                  BK2CMP3E to BK2CMP8E)";
    let absent = "a comparator that the chip does not have as a timer break input (BKCMPxE, \
                  BK2CMPxE)";
    for (timer, offset, value, what) in [
        (TIM15, 0x08, 0b0011, "a reserved TIMx_SMCR SMS value"),
        (TIM15, 0x08, 1 << 25, "a reserved bit of TIMx_SMCR"),
        (TIM15, 0x04, 1 << 25, "a reserved bit of TIMx_CR2"),
        (TIM15, 0x0C, 1 << 10, "a reserved bit of TIMx_DIER"),
        (TIM15, 0x38, 1 << 16, "bits 19:16 of TIMx_CCRx, which a timer uses for dithering alone"),
        (TIM15, 0x54, 1 << 18, "a reserved bit of TIMx_DTR2"),
        (TIM15, 0x5C, 3, "a reserved TIMx_TISEL value"),
        (TIM15, 0x60, 1 << 2, absent),
        (TIM16, 0x5C, 10, "a reserved TIMx_TISEL value"),
        (TIM16, 0x5C, 1, "a reserved TIMx_TISEL value"),
        (TIM16, 0x60, 1 << 8, breaks),
        (TIM15, 0x3DC, 0b0011 << 16, "a reserved DBSS value in TIMx_DCR"),
        (TIM16, 0x3DC, 0b0111 << 16, "a reserved DBSS value in TIMx_DCR"),
        (TIM17, 0x3DC, 18 << 8, "a reserved DBL value in TIMx_DCR"),
    ] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        timer.refuses(&mut mcu, offset, value, what);
        timer.set(&mut mcu, &[(offset, 0)]);
    }
}

/// Table 186 has TIM1's interrupts from 41 and TIM8's from 51 on: the break,
/// the update, the trigger and commutation, and the capture and compare.
const TIM1: Timer = timer("TIM1", 0x4001_2C00, (APB2ENR, 11), 41);
const TIM8: Timer = timer("TIM8", 0x4001_3400, (APB2ENR, 13), 51);

/// RM0456 rev 7 sections 54.3.10 and 54.3.17, with the pins and alternate
/// functions of DS14216 rev 5 table 28. The fourth channel has a complementary
/// output too.
#[test]
fn tim1_and_tim8_of_the_u545_give_complementary_pwm_at_160_mhz() {
    gives_complementary_pwm(TIM1, 1, ("PA8", 1), ("PB13", 1));
    gives_complementary_pwm(TIM8, 4, ("PC9", 3), ("PB2", 3));
    gives_complementary_pwm(TIM8, 2, ("PC7", 3), ("PB14", 3));
}

/// RM0456 rev 7 section 54.6.2: OIS4N is CR2's bit 15, the level "after a
/// dead-time when MOE = 0", which LOCK level 1 protects.
#[test]
fn the_fourth_complementary_output_of_the_u545_has_an_idle_level() {
    let mut mcu = chip();
    TIM8.enable(&mut mcu);
    let net = alternate(&mut mcu, "PB2", 3);
    TIM8.set(&mut mcu, &[(reg::CCER, (CC1E | CC1NE) << 12), (reg::BDTR, OSSI)]);
    pass(&mut mcu, Time::from_us(5));
    assert_eq!(mcu.nets().level(net), Level::Low);
    TIM8.set(&mut mcu, &[(reg::CR2, 1 << 15)]);
    pass(&mut mcu, Time::from_us(5));
    assert_eq!(mcu.nets().level(net), Level::High);
    // The first write of BDTR froze LOCK, so another chip has it.
    let mut mcu = chip();
    TIM8.enable(&mut mcu);
    TIM8.set(&mut mcu, &[(reg::BDTR, 1 << 8), (reg::CR2, 1 << 15)]);
    assert_eq!(TIM8.read(&mut mcu, reg::CR2), 0);
}

/// RM0456 rev 7 table 186.
#[test]
fn tim1_and_tim8_of_the_u545_have_four_interrupts() {
    for timer in [TIM1, TIM8] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        timer.set(&mut mcu, &[(reg::DIER, UIE | CC1IE | TIE | BIE)]);
        for (event, line) in [(BG, 0), (UG, 1), (TG, 2), (CC1G, 3)] {
            timer.set(&mut mcu, &[(reg::EGR, event)]);
            pass(&mut mcu, Time::from_us(1));
            assert_eq!(interrupts(&mut mcu), Lines::line(timer.irq + line), "{event:#x}");
            timer.set(&mut mcu, &[(reg::SR, 0)]);
        }
    }
}

/// RM0456 rev 7 sections 54.6.21 to 54.6.23: channel 5 and its CCMR3 are at
/// 0x48 and 0x50, and GC5C1 ANDs OC5REF with channel 1's.
#[test]
fn channel_5_of_the_u545_shortens_channel_1() {
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    let net = alternate(&mut mcu, "PA8", 1);
    TIM1.set(&mut mcu, &[(reg::ARR, 9), (0x50, oc1m(mode::PWM1)), (0x48, GC5C1 | 3)]);
    pwm(TIM1, &mut mcu, 1, 6, CC1E);
    TIM1.set(&mut mcu, &[(reg::BDTR, MOE), (reg::EGR, UG), (reg::CR1, ARPE | CEN)]);
    pass(&mut mcu, Time::from_us(5));
    assert_pwm(&mut mcu, net, 3, 10);
    assert_eq!(TIM1.read(&mut mcu, 0x48), GC5C1 | 3);
}

/// RM0456 rev 7 table 538: ITR0 of TIM1 and ITR5 of TIM8 are reserved.
#[test]
fn tim1_and_tim8_of_the_u545_trigger_each_other() {
    for (slave, ts, master) in [(TIM1, 0b001 << 4 | 1 << 20, TIM8), (TIM8, 0, TIM1)] {
        let mut mcu = chip();
        slave.enable(&mut mcu);
        master.enable(&mut mcu);
        slave.set(&mut mcu, &[(reg::SMCR, ts), (reg::SMCR, ts | 0b111), (reg::CR1, CEN)]);
        master.set(&mut mcu, &[(reg::ARR, 9), (reg::CR2, 0b010 << 4), (reg::CR1, CEN)]);
        pass(&mut mcu, Time::from_us(251));
        assert_eq!(slave.read(&mut mcu, reg::CNT), 100, "{}", slave.name);
    }
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    TIM8.enable(&mut mcu);
    let what = "an internal trigger that the timer does not have (TIMx_SMCR TS)";
    TIM1.refuses(&mut mcu, reg::SMCR, 0b111, what);
    let what = "a reserved TIMx_SMCR TS value";
    TIM8.refuses(&mut mcu, reg::SMCR, 0b001 << 4 | 1 << 20 | 0b111, what);
}

/// RM0456 rev 7 section 54.6.20: LOCK level 1 leaves OSSI, OSSR and the disarm
/// bits writable, and level 2 protects OSSI and OSSR.
#[test]
fn lock_of_the_u545_protects_the_off_states_from_level_2() {
    for (level, value) in [(1, OSSI | OSSR), (2, 0)] {
        let mut mcu = chip();
        TIM1.enable(&mut mcu);
        let lock = level << LOCK.trailing_zeros();
        TIM1.set(&mut mcu, &[(reg::BDTR, lock), (reg::BDTR, lock | OSSI | OSSR)]);
        assert_eq!(TIM1.read(&mut mcu, reg::BDTR), lock | value);
    }
}

/// RM0456 rev 7 section 54.6, by the offsets of table 555.
#[test]
fn what_tim1_of_the_u545_adds_is_refused_by_name() {
    let dithered = "bits 19:16 of TIMx_CCRx, which a timer uses for dithering alone";
    let breaks = "a timer break input other than its pin, the comparators and MDF1 (BKCMP3E to \
                  BKCMP6E, BKCMP8E, BK2CMP3E to BK2CMP6E, BK2CMP8E)";
    let absent = "a comparator that the chip does not have as a timer break input (BKCMPxE, \
                  BK2CMPxE)";
    for (offset, value, what) in [
        (0x34, 1 << 16, dithered),
        (0x4C, 1 << 19, dithered),
        (0x54, 1 << 8, "a reserved bit of TIMx_DTR2"),
        (0x58, 1, "a timer's index input (TIMx_ECR)"),
        (0x60, 1 << 8, breaks),
        (0x64, 1 << 2, absent),
        (0x64, 1 << 16, "a reserved TIMx_AF2 OCRSEL value"),
        (0x3DC, 0b1000 << 16, "a reserved DBSS value in TIMx_DCR"),
    ] {
        let mut mcu = chip();
        TIM1.enable(&mut mcu);
        TIM1.refuses(&mut mcu, offset, value, what);
    }
}

/// Set `timer` up for the example of RM0456 rev 7 section 54.3.32, with DBSS at
/// `source`: DBA is that of TIMx_CCR2, and DBL three transfers. The DMA moves
/// six half words from SRAM4 with `request`.
fn burst(timer: Timer, mcu: &mut Standalone, source: u32, dier: u32, request: u32) {
    for (i, value) in (0..).zip([11, 12, 13, 21, 22, 23]) {
        mcu.write(SRAM4 + 2 * i, Size::Half, value).unwrap();
    }
    timer.enable(mcu);
    timer.set(mcu, &[(0x3DC, source << 16 | 2 << 8 | 0xE), (reg::DIER, dier)]);
    // CxTR1 for half words, and REQSEL with DREQ.
    let halves = 0b01 | 0b01 << 16 | SINC;
    channel(mcu, GPDMA, 0, [halves, request | DREQ, 12, SRAM4, timer.base + 0x3E0]).unwrap();
}

/// RM0456 rev 7 section 54.3.32: "on the first update DMA request, data1 is
/// transferred to CCR2, data2 is transferred to CCR3, data3 is transferred to
/// CCR4 and on the second update DMA request, data4 is transferred to CCR2".
/// Section 54.6.29: DBSS is 0001 for the update and 0010 for channel 1. The
/// bridge copies a half word into bits 31:16 (section 2.1.12), of which
/// TIM1_CCRx takes nothing without dithering: "The CCR2\[19:16\] bits are
/// reset".
#[test]
fn an_event_that_dbss_selects_has_the_dma_write_a_burst() {
    for (timer, source, dier, event, request) in [
        (TIM1, 0b0001, UDE, UG, 46),
        (TIM1, 0b0010, ccde(1), ccg(1), 42),
        (TIM2, 0b0001, UDE, UG, 60),
    ] {
        let mut mcu = at_160_mhz();
        burst(timer, &mut mcu, source, dier, request);
        let ccrs = [reg::CCR2, reg::CCR3, reg::CCR4];
        let each = |value: u32| if timer.name == "TIM2" { value * 0x1_0001 } else { value };
        for values in [[0; 3], [11, 12, 13], [21, 22, 23], [21, 22, 23]] {
            assert_eq!(ccrs.map(|ccr| timer.read(&mut mcu, ccr)), values.map(each));
            timer.set(&mut mcu, &[(reg::EGR, event)]);
            pass(&mut mcu, Time::from_us(2));
        }
    }
}

/// Section 54.6.29: DBSS 0000 is reserved, so an access to TIMx_DMAR has no
/// burst.
#[test]
fn a_burst_without_a_source_is_refused() {
    let mut mcu = chip();
    burst(TIM1, &mut mcu, 0, UDE, 46);
    TIM1.set(&mut mcu, &[(reg::EGR, UG)]);
    let time = mcu.sim.now() + Time::from_us(5);
    let fault = mcu.advance_to(time).unwrap_err().to_string();
    assert!(fault.contains("without an event for the burst (TIMx_DCR DBSS)"), "{fault}");
}

/// The registers from TIMx_CR1 on, by the offsets of table 555: 26 transfers
/// from DBA 0 end with TIM1_AF2, at 0x64.
#[test]
fn a_burst_of_tim1_reaches_the_registers_of_the_second_generation() {
    let mut mcu = at_160_mhz();
    TIM1.enable(&mut mcu);
    TIM1.set(&mut mcu, &[(reg::RCR, 3), (0x48, 0x55), (0x4C, 0x66)]);
    TIM1.set(&mut mcu, &[(0x3DC, 0b0001 << 16 | 25 << 8), (reg::DIER, UDE)]);
    channel(&mut mcu, GPDMA, 0, [FIXED_WORDS | DINC, 46, 104, TIM1.base + 0x3E0, SRAM4]).unwrap();
    TIM1.set(&mut mcu, &[(reg::EGR, UG)]);
    pass(&mut mcu, Time::from_us(5));
    let mut word = |i: u32| mcu.read(SRAM4 + 4 * i, Size::Word).unwrap();
    assert_eq!(
        [0x2C, 0x30, 0x48, 0x4C, 0x60, 0x64].map(|offset| word(offset / 4)),
        [0xFFFF, 3, 0x55, 0x66, BKINE, BK2INE]
    );
}

/// RM0456 rev 7 section 2.1.12: the APB bridge copies a half word into both
/// halves of the word. With DITHEN set, bits 19:16 of TIMx_ARR are there
/// (section 57.4.8), and the copy reaches them.
#[test]
fn a_half_word_reaches_the_dithering_bits_with_dithen_set() {
    let mut mcu = chip();
    TIM6.enable(&mut mcu);
    mcu.write(TIM6.base + reg::CR1, Size::Half, DITHEN).unwrap();
    assert_eq!(TIM6.read(&mut mcu, reg::CR1), DITHEN);
    mcu.write(TIM6.base + reg::ARR, Size::Half, 0x1234).unwrap();
    assert_eq!(TIM6.read(&mut mcu, reg::ARR), 0x4_1234);
}

/// RM0456 rev 7 sections 54.6.29 and 2.1.12: the copy of a half word reaches
/// DBSS, in bits 19:16 of TIMx_DCR.
#[test]
fn a_half_word_to_dcr_reaches_dbss() {
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    mcu.write(TIM1.base + 0x3DC, Size::Half, 1).unwrap();
    assert_eq!(TIM1.read(&mut mcu, 0x3DC), 0x1_0001);
}

/// RM0456 rev 7 section 56.8.20: HSE32EN is bit 1 of TIMx_OR1.
#[test]
fn a_half_word_to_or1_sets_hse32en() {
    let mut mcu = chip();
    TIM16.enable(&mut mcu);
    mcu.write(TIM16.base + 0x68, Size::Half, HSE32EN).unwrap();
    assert_eq!(TIM16.read(&mut mcu, 0x68), HSE32EN);
}
