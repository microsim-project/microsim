//! Tests of the timers of the STM32U545, on the whole chip, for what differs
//! from the other series: RM0456 rev 7 chapters 54 to 57.

use microsim_core::{ComponentFault, Fault, Lines};

use super::*;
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

/// RM0456 rev 7 section 57.3.4: DITHEN has "the actual ARR value slightly
/// changed" over 16 periods, and only then is ARR 20 bits (section 57.4.8).
#[test]
fn dithering_is_refused() {
    let mut mcu = chip();
    TIM6.enable(&mut mcu);
    TIM6.refuses(&mut mcu, reg::CR1, 1 << 12, "a timer's dithering mode (TIMx_CR1 DITHEN)");
    let what = "bits 19:16 of TIMx_ARR, which a timer uses for dithering alone";
    TIM6.refuses(&mut mcu, reg::ARR, 1 << 16, what);
}

/// RM0456 rev 7 section 57.4: "The peripheral registers can be accessed by
/// half-words (16-bit) or words (32-bit)." What the bridge makes of the upper
/// half of ARR, which has bits for dithering, is not said.
#[test]
fn a_timer_of_the_u545_takes_half_words_where_the_upper_half_is_reserved() {
    let mut mcu = chip();
    TIM6.enable(&mut mcu);
    for (offset, value) in [(reg::PSC, 0x1234), (reg::CNT, 0x4321), (reg::CR1, ARPE)] {
        mcu.write(TIM6.base + offset, Size::Half, value).unwrap();
        assert_eq!(TIM6.read(&mut mcu, offset), value);
    }
    let half = mcu.write(TIM6.base + reg::ARR, Size::Half, 0x1234);
    assert_eq!(half, refusal_of("TIM6", HALF_OF_32_BITS));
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
        (0x00, 1 << 12, "a timer's dithering mode (TIMx_CR1 DITHEN)"),
        (0x04, 1 << 25, "a timer's encoder clock as its trigger output (TIMx_CR2 MMS)"),
        (0x08, 0b0001, "a timer's encoder modes (TIMx_SMCR SMS)"),
        (0x08, 0b0011, "a timer's encoder modes (TIMx_SMCR SMS)"),
        (0x08, 1 << 16 | 0b010, "a timer's encoder modes (TIMx_SMCR SMS)"),
        (0x08, 1 << 16 | 0b111, "a timer's encoder modes (TIMx_SMCR SMS)"),
        (0x08, 1 << 16 | 0b001, "timer combined gated and reset mode (TIMx_SMCR SMS)"),
        (0x08, 1 << 24, "the preload of a timer's slave mode (TIMx_SMCR SMSPE)"),
        (
            0x0C,
            1 << 21,
            "a timer's index, direction change or transition error interrupt (TIMx_DIER)",
        ),
        (0x1C, 1 << 16 | 0b010 << 4, "a timer's pulse on compare (TIMx_CCMR2 OCxM 1010)"),
        (0x1C, 1 << 24 | 0b011 << 12, "a timer's direction output (TIMx_CCMR2 OCxM 1011)"),
        (0x18, 1 << 16 | 0b010 << 4, "a reserved TIMx_CCMRx OCxM value"),
        (0x58, 1, "a timer's index input or pulse generator (TIMx_ECR)"),
        (0x5C, 1, "COMP1 as an input of the timer (TIMx_TISEL TIxSEL)"),
        (0x5C, 6, "a reserved TIMx_TISEL value"),
        (0x60, 0b0001 << 14, "COMP1 as the timer's ETR source (TIMx_AF1 ETRSEL)"),
        (0x60, 0b0110 << 14, "a reserved TIMx_AF1 ETRSEL value"),
        (0x64, 1 << 16, "a source of the timer's OCREF clear other than COMP1 (TIMx_AF2 OCRSEL)"),
        (0x3DC, 1 << 16, "a timer's DMA bursts, which DBSS starts (TIMx_DCR)"),
    ] {
        TIM2.refuses(&mut mcu, offset, value, what);
        TIM2.set(&mut mcu, &[(offset, 0)]);
        assert_eq!(TIM2.read(&mut mcu, offset), 0, "{offset:#x}");
    }
    let clear = "COMP1 as the source of the timer's OCREF clear (TIMx_AF2 OCRSEL)";
    TIM2.refuses(&mut mcu, reg::CCMR1, OC1CE, clear);
}

/// RM0456 rev 7 table 575: TIMx_DMAR is at 0x3E0, and 0x048 and 0x04C, where
/// other series have the registers of the bursts, are reserved.
#[test]
fn an_offset_without_a_model_is_a_fault_that_names_it() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    for (offset, register) in [
        (0x3E0, Some("DMAR")),
        (0x48, None),
        (0x4C, None),
        (0x50, None),
        (0x54, None),
        (0x68, None),
    ] {
        let fault = PeripheralFault::NoModel { register: register.map(Into::into), offset };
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
        let bench = mcu.sim.add_component("bench", None);
        mcu.sim.set_rails(bench, mcu.rails);
        let driver = mcu.nets_mut().add_driver(brk, bench, Electrical::PLACEHOLDER);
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
    let breaks = "a comparator or MDF1 as a timer break input (BKCMPxE, BK2CMPxE)";
    for (timer, offset, value, what) in [
        (TIM15, 0x00, 1 << 12, "a timer's dithering mode (TIMx_CR1 DITHEN)"),
        (TIM15, 0x08, 0b0011, "a reserved TIMx_SMCR SMS value"),
        (TIM15, 0x08, 1 << 24, "the preload of a timer's slave mode (TIMx_SMCR SMSPE)"),
        (TIM15, 0x0C, 1 << 10, "a reserved bit of TIMx_DIER"),
        (TIM15, 0x38, 1 << 16, "bits 19:16 of TIMx_CCRx, which a timer uses for dithering alone"),
        (TIM15, 0x54, 1 << 16, "a timer's asymmetric or preloaded dead-time (TIMx_DTR2)"),
        (TIM15, 0x5C, 2, "COMP1 as an input of the timer (TIMx_TISEL TIxSEL)"),
        (TIM15, 0x60, 1 << 1, breaks),
        (TIM16, 0x5C, 6, "a clock as the timer's TI1 input (TIMx_TISEL TI1SEL)"),
        (TIM16, 0x5C, 1, "a reserved TIMx_TISEL value"),
        (TIM16, 0x60, 1 << 8, breaks),
        (TIM17, 0x68, 1 << 1, "the HSE divided by 32 for a timer (TIMx_OR1 HSE32EN)"),
        (TIM17, 0x3DC, 1 << 16, "a timer's DMA bursts, which DBSS starts (TIMx_DCR)"),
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
    let breaks = "a comparator or MDF1 as a timer break input (BKCMPxE, BK2CMPxE)";
    for (offset, value, what) in [
        (0x34, 1 << 16, dithered),
        (0x4C, 1 << 19, dithered),
        (0x54, 1, "a timer's asymmetric or preloaded dead-time (TIMx_DTR2)"),
        (0x58, 1, "a timer's index input or pulse generator (TIMx_ECR)"),
        (0x60, 1 << 7, breaks),
        (0x64, 1 << 1, breaks),
        (0x64, 1 << 16, "a source of the timer's OCREF clear other than COMP1 (TIMx_AF2 OCRSEL)"),
        (0x3DC, 1, "a timer's DMA bursts, which DBSS starts (TIMx_DCR)"),
    ] {
        let mut mcu = chip();
        TIM1.enable(&mut mcu);
        TIM1.refuses(&mut mcu, offset, value, what);
    }
}
