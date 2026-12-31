//! Timer tests against the CH32V003 Reference Manual V1.9 ("RM"), at the pins
//! of a whole chip whose core runs a loop.
//!
//! What the timers share with the STM32's is tested there. HCLK, and so CK_INT,
//! is 8 MHz.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_stm32::timer::{
    BG, BIE, BIF, CC1E, CC1IE, CC1NE, CC1NP, CC1P, COMG, COMIE, COMIF, OC1PE, TG, TIE, TIF, UG,
    UIE, UIF, ccif, ccof, mode, oc1m, ocm,
};

use super::*;
use crate::ch32v003::{Config, Standalone, device};
use crate::testing::*;

const TIM1_BASE: u32 = 0x4001_2C00;
const TIM2_BASE: u32 = 0x4000_0000;
const RCC_APB1PCENR: u32 = 0x4002_101C;

/// GPIOx_CFGLR's four bits of a pin.
const FLOATING: u32 = 0b0100;
const MULTIPLEXED: u32 = 0b1011;

/// The lowest bits of TIM1_RM and TIM2_RM in AFIO_PCFR1.
const TIM1_RM: u32 = 6;
const TIM2_RM: u32 = 8;
/// SWCFG at 100 in AFIO_PCFR1, which frees PD1.
const PD1_FREE: u32 = 0b100 << 24;

/// The settings of an input that captures: CCxS at 01.
const CAPTURES_TI: u32 = 0b01;

/// A cycle of HCLK.
const CYCLE: Time = Time::from_ns(125);

fn cycles(count: u64) -> Time {
    Time::from_ns(125 * count)
}

/// A chip with the clocks of both timers on, and PA1, PA2, PD1 and PD7 free for
/// them.
fn timers() -> Standalone {
    let mut mcu = chip_of(Config::new(device()).option("RST_MODE", 0b11));
    set(&mut mcu, RCC_APB2PCENR, 1 << 11 | 0b11_0101);
    set(&mut mcu, RCC_APB1PCENR, 1);
    set(&mut mcu, AFIO_PCFR1, PD1_FREE);
    mcu
}

fn set_up(mcu: &mut Standalone, pad: &str, field: u32) {
    let port = match &pad[..2] {
        "PA" => GPIOA,
        "PC" => GPIOC,
        _ => GPIOD,
    };
    pins_set_up(mcu, port, &[pad[2..].parse().unwrap()], field);
}

/// Make `pad` an input with a driver that holds it low.
fn input(mcu: &mut Standalone, pad: &str) -> DriverId {
    set_up(mcu, pad, FLOATING);
    let driver = bench(mcu, pad);
    mcu.drive(driver, Drive::Low);
    driver
}

/// Set registers of the timer at `base`, by their offsets.
#[track_caller]
fn write_all(mcu: &mut Standalone, base: u32, values: &[(u32, u32)]) {
    for &(offset, value) in values {
        set(mcu, base + offset, value);
    }
}

/// The changes of `pad` since `start`, as the level and how long after the
/// change before, or after `start`, each came.
fn changes(mcu: &Standalone, pad: &str, start: Time) -> Vec<(Level, Time)> {
    let history = mcu.nets().history(mcu.pad(pad).unwrap()).iter();
    let mut last = start;
    let changes = history.filter(|&&(time, _)| time > start).map(|&(time, level)| {
        let after = time - last;
        last = time;
        (level, after)
    });
    changes.collect()
}

/// How long `pad` was high and low in a whole period after `start`.
#[track_caller]
fn duty(mcu: &Standalone, pad: &str, start: Time) -> (Time, Time) {
    let changes = changes(mcu, pad, start);
    let rise = changes.iter().skip(1).position(|&(level, _)| level == Level::High);
    let rise = 1 + rise.unwrap_or_else(|| panic!("{pad} does not rise: {changes:?}"));
    (changes[rise + 1].1, changes[rise].1)
}

fn requested(mcu: &Standalone) -> Vec<u32> {
    let requests = mcu.chip.io.interrupts(mcu.cycles());
    (0..39).filter(|bit| requests.low() >> bit & 1 != 0).collect()
}

/// RM table 7-8 and section 10.3.5: in PWM mode 1 a channel is high while the
/// counter is below its CHxCVR, and OCxN is its inverse.
#[test]
fn tim1s_channels_make_pwm_on_the_pins_of_each_mapping() {
    let mappings = [
        ["PD2", "PA1", "PC3", "PC4", "PD0", "PA2", "PD1"],
        ["PC6", "PC7", "PC0", "PD3", "PC3", "PC4", "PD1"],
        ["PD2", "PA1", "PC3", "PC4", "PD0", "PA2", "PD1"],
        ["PC4", "PC7", "PC5", "PD4", "PC3", "PD2", "PC6"],
    ];
    for (remap, pads) in (0..).zip(mappings) {
        let mut mcu = timers();
        set(&mut mcu, AFIO_PCFR1, PD1_FREE | remap << TIM1_RM);
        pads.iter().for_each(|pad| set_up(&mut mcu, pad, MULTIPLEXED));
        let pwm = |n| ocm(n, mode::PWM1);
        let start = mcu.now();
        write_all(
            &mut mcu,
            TIM1_BASE,
            &[
                (reg::ARR, 99),
                (reg::CCR1, 10),
                (reg::CCR2, 20),
                (reg::CCR3, 30),
                (reg::CCR4, 40),
                (reg::CCMR1, pwm(1) | pwm(2)),
                (reg::CCMR2, pwm(3) | pwm(4)),
                (reg::CCER, 0x1555),
                (reg::BDTR, MOE),
                (reg::CR1, CEN),
            ],
        );
        wait(&mut mcu, cycles(400));
        for (n, pad) in (1..).zip(&pads[..4]) {
            let expected = (cycles(10 * n), cycles(100 - 10 * n));
            assert_eq!(duty(&mcu, pad, start), expected, "channel {n}, TIM1_RM {remap}");
        }
        for (n, pad) in (1..).zip(&pads[4..]) {
            let expected = (cycles(100 - 10 * n), cycles(10 * n));
            assert_eq!(duty(&mcu, pad, start), expected, "channel {n}N, TIM1_RM {remap}");
        }
    }
}

/// RM table 7-9 and section 11.3.5.
#[test]
fn tim2s_channels_make_pwm_on_the_pins_of_each_mapping() {
    let mappings = [
        ["PD4", "PD3", "PC0", "PD7"],
        ["PC5", "PC2", "PD2", "PC1"],
        ["PC1", "PD3", "PC0", "PD7"],
        ["PC1", "PC7", "PD6", "PD5"],
    ];
    for (remap, pads) in (0..).zip(mappings) {
        let mut mcu = timers();
        set(&mut mcu, AFIO_PCFR1, PD1_FREE | remap << TIM2_RM);
        pads.iter().for_each(|pad| set_up(&mut mcu, pad, MULTIPLEXED));
        let pwm = |n| ocm(n, mode::PWM1);
        let start = mcu.now();
        write_all(
            &mut mcu,
            TIM2_BASE,
            &[
                (reg::ARR, 99),
                (reg::CCR1, 10),
                (reg::CCR2, 20),
                (reg::CCR3, 30),
                (reg::CCR4, 40),
                (reg::CCMR1, pwm(1) | pwm(2)),
                (reg::CCMR2, pwm(3) | pwm(4)),
                (reg::CCER, 0x1111),
                (reg::CR1, CEN),
            ],
        );
        wait(&mut mcu, cycles(400));
        for (n, pad) in (1..).zip(pads) {
            let expected = (cycles(10 * n), cycles(100 - 10 * n));
            assert_eq!(duty(&mcu, pad, start), expected, "channel {n}, TIM2_RM {remap}");
        }
    }
}

/// RM tables 7-8 and 7-9: ETR is on PC5, PD4, PC2, and PD4, PC5, PC1. Section
/// 10.2.2.3: with ECE the counter counts the rising edges of ETR.
#[test]
fn a_timer_counts_the_edges_of_etr_on_the_pin_of_each_mapping() {
    for (base, low, pads) in [
        (TIM1_BASE, TIM1_RM, ["PC5", "PC5", "PD4", "PC2"]),
        (TIM2_BASE, TIM2_RM, ["PD4", "PC5", "PC1", "PC1"]),
    ] {
        for (remap, pad) in (0..).zip(pads) {
            let mut mcu = timers();
            set(&mut mcu, AFIO_PCFR1, PD1_FREE | remap << low);
            let etr = input(&mut mcu, pad);
            write_all(&mut mcu, base, &[(reg::SMCR, timer::ECE), (reg::CR1, CEN)]);
            pulses(&mut mcu, etr, 5);
            assert_eq!(read(&mut mcu, base + reg::CNT), 5, "{pad}");
        }
    }
}

/// Put `count` pulses of 1 us on the net of `driver`, and wait until the timer
/// has seen them.
fn pulses(mcu: &mut Standalone, driver: DriverId, count: u32) {
    for _ in 0..count {
        mcu.drive(driver, Drive::High);
        wait(mcu, Time::from_us(1));
        mcu.drive(driver, Drive::Low);
        wait(mcu, Time::from_us(1));
    }
}

/// RM tables 7-8 and 7-9: PC0 is CH3 of TIM1 with TIM1_RM at 01, and of TIM2
/// with TIM2_RM at 00.
///
/// No document says what a pin does that two timers drive.
#[test]
fn a_pin_that_both_timers_drive_is_at_an_unknown_level() {
    let mut mcu = timers();
    set(&mut mcu, AFIO_PCFR1, 0b01 << TIM1_RM);
    set_up(&mut mcu, "PC0", MULTIPLEXED);
    let high = ocm(3, mode::FORCE_ACTIVE);
    let on = 1 << 8;
    write_all(&mut mcu, TIM2_BASE, &[(reg::CCMR2, high), (reg::CCER, on)]);
    assert_eq!(level(&mcu, "PC0"), Level::High);
    write_all(&mut mcu, TIM1_BASE, &[(reg::CCMR2, high), (reg::CCER, on), (reg::BDTR, MOE)]);
    assert_eq!(level(&mcu, "PC0"), Level::Unknown);
    set(&mut mcu, TIM2_BASE + reg::CCER, 0);
    assert_eq!(level(&mcu, "PC0"), Level::High);
}

/// RM sections 10.4.11 to 10.4.13: the counter runs at CK_INT / (PSC + 1) up to
/// ATRLR, and the update comes after RPTCR + 1 overflows.
#[test]
fn tim1_updates_after_the_repetitions_of_rptcr() {
    let mut mcu = timers();
    let setup = [(reg::PSC, 7), (reg::ARR, 9), (reg::RCR, 2), (reg::EGR, UG), (reg::SR, 0)];
    write_all(&mut mcu, TIM1_BASE, &setup);
    set(&mut mcu, TIM1_BASE + reg::CR1, CEN);
    wait(&mut mcu, Time::from_us(29));
    assert_eq!(read(&mut mcu, TIM1_BASE + reg::SR) & UIF, 0);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(read(&mut mcu, TIM1_BASE + reg::SR) & UIF, UIF);
}

/// RM section 10.3.6: with both outputs of a channel on, each rises a dead-time
/// after the other falls. Section 10.4.18: DTG below 128 is in cycles of tDTS,
/// which is CK_INT's with CKD at 0.
#[test]
fn complementary_outputs_have_the_dead_time_of_dtg() {
    let mut mcu = timers();
    set_up(&mut mcu, "PD2", MULTIPLEXED);
    set_up(&mut mcu, "PD0", MULTIPLEXED);
    let start = mcu.now();
    write_all(
        &mut mcu,
        TIM1_BASE,
        &[
            (reg::ARR, 99),
            (reg::CCR1, 50),
            (reg::CCMR1, oc1m(mode::PWM1)),
            (reg::CCER, CC1E | CC1NE),
            (reg::BDTR, MOE | 8),
            (reg::CR1, CEN),
        ],
    );
    wait(&mut mcu, cycles(400));
    for pad in ["PD2", "PD0"] {
        assert_eq!(duty(&mcu, pad, start), (cycles(42), cycles(58)), "{pad}");
    }
}

/// RM section 10.3.7: the level that BKP selects at BKIN clears MOE, and the
/// outputs go to OISx. BIF is set and requests the interrupt with BIE. Table
/// 7-8: BKIN is on PC2 or PC1.
#[test]
fn a_break_at_bkin_takes_the_outputs_to_their_idle_levels() {
    for (remap, pad, output) in [(0b00, "PC2", "PD2"), (0b01, "PC1", "PC6"), (0b11, "PC1", "PC4")] {
        let mut mcu = timers();
        set(&mut mcu, AFIO_PCFR1, PD1_FREE | remap << TIM1_RM);
        set_up(&mut mcu, output, MULTIPLEXED);
        let brake = input(&mut mcu, pad);
        write_all(
            &mut mcu,
            TIM1_BASE,
            &[
                (reg::CCMR1, oc1m(mode::FORCE_ACTIVE)),
                (reg::CCER, CC1E),
                (reg::DIER, BIE),
                (reg::BDTR, BKE | BKP | OSSI),
                (reg::BDTR, BKE | BKP | OSSI | MOE),
            ],
        );
        wait(&mut mcu, cycles(4));
        assert_eq!((level(&mcu, output), requested(&mcu)), (Level::High, vec![]), "{pad}");
        mcu.drive(brake, Drive::High);
        wait(&mut mcu, cycles(8));
        assert_eq!((level(&mcu, output), requested(&mcu)), (Level::Low, vec![34]), "{pad}");
        assert_eq!(read(&mut mcu, TIM1_BASE + reg::BDTR) & MOE, 0);
        assert_eq!(read(&mut mcu, TIM1_BASE + reg::SR) & BIF, BIF);
    }
}

/// RM section 6.3: TIM1's interrupts are 34 (BRK), 35 (UP), 36 (TRG and COM)
/// and 37 (CC), and TIM2 has 38.
#[test]
fn each_event_requests_its_interrupt() {
    for (event, enable, flag, irq) in [
        (BG, BIE, BIF, 34),
        (UG, UIE, UIF, 35),
        (TG, TIE, TIF, 36),
        (COMG, COMIE, COMIF, 36),
        (0b10, CC1IE, ccif(1), 37),
    ] {
        let mut mcu = timers();
        // COMG is only valid with CCPC.
        write_all(&mut mcu, TIM1_BASE, &[(reg::CR2, CCPC), (reg::EGR, event)]);
        wait(&mut mcu, CYCLE);
        assert_eq!(requested(&mcu), []);
        assert_ne!(read(&mut mcu, TIM1_BASE + reg::SR) & flag, 0, "{irq}");
        set(&mut mcu, TIM1_BASE + reg::DIER, enable);
        assert_eq!(requested(&mcu), [irq]);
        set(&mut mcu, TIM1_BASE + reg::SR, 0);
        assert_eq!(requested(&mcu), []);
    }
    for (event, enable) in [(UG, UIE), (TG, TIE), (0b10, CC1IE)] {
        let mut mcu = timers();
        write_all(&mut mcu, TIM2_BASE, &[(reg::DIER, enable), (reg::EGR, event)]);
        wait(&mut mcu, CYCLE);
        assert_eq!(requested(&mcu), [38]);
    }
}

/// RM section 10.3.1: an edge captures the counter in CHxCVR and sets CCxIF,
/// and CCxOF if it is still set. Reading CHxCVR clears CCxIF.
#[test]
fn an_edge_captures_the_counter() {
    for (base, pad) in [(TIM1_BASE, "PD2"), (TIM2_BASE, "PD4")] {
        let mut mcu = timers();
        let signal = input(&mut mcu, pad);
        write_all(
            &mut mcu,
            base,
            &[(reg::PSC, 7), (reg::EGR, UG), (reg::CCMR1, CAPTURES_TI), (reg::CCER, CC1E)],
        );
        write_all(&mut mcu, base, &[(reg::SR, 0), (reg::CR1, CEN)]);
        wait(&mut mcu, Time::from_us(100));
        mcu.drive(signal, Drive::High);
        wait(&mut mcu, Time::from_us(5));
        assert_eq!(read(&mut mcu, base + reg::SR) & (ccif(1) | ccof(1)), ccif(1), "{pad}");
        assert_eq!(read(&mut mcu, base + reg::CCR1), 100, "{pad}");
        assert_eq!(read(&mut mcu, base + reg::SR) & ccif(1), 0, "{pad}");
        pulses(&mut mcu, signal, 2);
        assert_eq!(read(&mut mcu, base + reg::SR) & ccof(1), 0, "a falling edge, {pad}");
        pulses(&mut mcu, signal, 1);
        assert_eq!(read(&mut mcu, base + reg::SR) & ccof(1), ccof(1), "{pad}");
    }
}

/// RM section 10.3.4: with both channels on TI1, on opposite edges, and the
/// reset mode, CH1CVR is the period and CH2CVR the high time.
#[test]
fn pwm_input_mode_measures_the_period_and_the_high_time() {
    let mut mcu = timers();
    let signal = input(&mut mcu, "PD2");
    write_all(
        &mut mcu,
        TIM1_BASE,
        &[
            (reg::PSC, 7),
            (reg::EGR, UG),
            (reg::CCMR1, 0b10 << 8 | CAPTURES_TI),
            (reg::CCER, CC1E | 0b11 << 4),
            // TS at TI1FP1 and SMS at the reset mode.
            (reg::SMCR, 0b101 << 4 | 0b100),
            (reg::CR1, CEN),
        ],
    );
    for _ in 0..3 {
        mcu.drive(signal, Drive::High);
        wait(&mut mcu, Time::from_us(30));
        mcu.drive(signal, Drive::Low);
        wait(&mut mcu, Time::from_us(70));
    }
    let [period, high] = [reg::CCR1, reg::CCR2].map(|ccr| read(&mut mcu, TIM1_BASE + ccr));
    // The reset comes some cycles of CK_INT after the edge.
    assert!((99..=100).contains(&period) && (29..=30).contains(&high), "{period} {high}");
}

/// RM table 10-1: in encoder mode 3 the counter counts each edge of both
/// inputs, up if TI1 leads TI2 and down if TI2 leads.
#[test]
fn encoder_mode_3_counts_every_edge_of_both_inputs() {
    for (base, pads) in [(TIM1_BASE, ["PD2", "PA1"]), (TIM2_BASE, ["PD4", "PD3"])] {
        let mut mcu = timers();
        let [ti1, ti2] = pads.map(|pad| input(&mut mcu, pad));
        write_all(&mut mcu, base, &[(reg::SMCR, 0b011), (reg::CNT, 0x8000), (reg::CR1, CEN)]);
        wait(&mut mcu, Time::from_us(1));
        let turn = |mcu: &mut Standalone, first, second| {
            for (driver, drive) in [
                (first, Drive::High),
                (second, Drive::High),
                (first, Drive::Low),
                (second, Drive::Low),
            ] {
                mcu.drive(driver, drive);
                wait(mcu, Time::from_us(1));
            }
        };
        (0..3).for_each(|_| turn(&mut mcu, ti1, ti2));
        assert_eq!(read(&mut mcu, base + reg::CNT), 0x8000 + 12);
        assert_eq!(read(&mut mcu, base + reg::CR1) & DIR, 0);
        (0..4).for_each(|_| turn(&mut mcu, ti2, ti1));
        assert_eq!(read(&mut mcu, base + reg::CNT), 0x8000 - 4);
        assert_eq!(read(&mut mcu, base + reg::CR1) & DIR, DIR);
    }
}

/// RM section 10.4.3: SMS 001 counts "at the edge of TI2FP2 depending on the
/// level of TI1FP1", and 010 at those of TI1FP1. ST's manuals have them the
/// other way round, and no test on hardware settles it.
#[test]
fn encoder_modes_1_and_2_are_refused() {
    for sms in [0b001, 0b010] {
        let mut mcu = timers();
        refused(&mut mcu, TIM1_BASE + reg::SMCR, sms, "encoder");
    }
}

/// RM section 10.3.8 and figure 10-5: a rising edge of TI2 starts the counter,
/// OC1 rises after CH1CVR and falls at the update, which stops it.
///
/// The manual does not say how long the trigger takes to act. The model has it
/// act at once, as on the STM32s.
#[test]
fn a_trigger_makes_one_pulse() {
    let mut mcu = timers();
    set_up(&mut mcu, "PD2", MULTIPLEXED);
    let trigger = input(&mut mcu, "PA1");
    write_all(
        &mut mcu,
        TIM1_BASE,
        &[
            (reg::ARR, 299),
            (reg::CCR1, 100),
            (reg::CCMR1, 0b01 << 8 | oc1m(mode::PWM2)),
            (reg::CCER, CC1E),
            (reg::BDTR, MOE),
            // TS at TI2FP2 and SMS at the trigger mode.
            (reg::SMCR, 0b110 << 4 | 0b110),
            (reg::CR1, OPM),
        ],
    );
    let start = mcu.now();
    pulses(&mut mcu, trigger, 1);
    wait(&mut mcu, cycles(1000));
    let pulse = changes(&mcu, "PD2", start);
    let [(Level::High, delay), (Level::Low, width)] = pulse[..] else { panic!("{pulse:?}") };
    assert_eq!((delay, width), (cycles(100), cycles(200)));
    assert_eq!(read(&mut mcu, TIM1_BASE + reg::CR1) & CEN, 0);
}

/// RM tables 10-2 and 11-2: TIM1's ITR1 is TIM2, and TIM2's ITR0 is TIM1. The
/// slave counts the updates of the master in external clock mode 1.
#[test]
fn each_timer_can_count_the_updates_of_the_other() {
    for (master, slave, ts) in [(TIM2_BASE, TIM1_BASE, 0b001), (TIM1_BASE, TIM2_BASE, 0b000)] {
        let mut mcu = timers();
        write_all(&mut mcu, slave, &[(reg::SMCR, ts << 4 | 0b111), (reg::CR1, CEN)]);
        write_all(&mut mcu, master, &[(reg::ARR, 99), (reg::CR2, 0b010 << 4), (reg::CR1, CEN)]);
        wait(&mut mcu, cycles(1050));
        assert_eq!(read(&mut mcu, slave + reg::CNT), 10);
    }
}

/// RM section 10.4.18: LOCK at 01 keeps DTG, BKE, BKP, AOE, OISx and OISxN.
#[test]
fn lock_level_1_keeps_the_dead_time_and_the_idle_levels() {
    let mut mcu = timers();
    set(&mut mcu, TIM1_BASE + reg::BDTR, 0b01 << 8 | 5);
    write_all(&mut mcu, TIM1_BASE, &[(reg::BDTR, 9 | BKE), (reg::CR2, ois(1))]);
    assert_eq!(read(&mut mcu, TIM1_BASE + reg::BDTR), 0b01 << 8 | 5);
    assert_eq!(read(&mut mcu, TIM1_BASE + reg::CR2), 0);
}

/// RM section 10.4.7: with OCxPE a new CHxCVR takes effect at the update.
#[test]
fn a_preloaded_compare_value_takes_effect_at_the_update() {
    let mut mcu = timers();
    set_up(&mut mcu, "PD4", MULTIPLEXED);
    write_all(
        &mut mcu,
        TIM2_BASE,
        &[
            (reg::ARR, 999),
            (reg::CCR1, 500),
            (reg::CCMR1, oc1m(mode::PWM1) | OC1PE),
            (reg::CCER, CC1E),
            (reg::EGR, UG),
            (reg::CR1, CEN),
        ],
    );
    wait(&mut mcu, cycles(100));
    set(&mut mcu, TIM2_BASE + reg::CCR1, 50);
    wait(&mut mcu, cycles(100));
    assert_eq!(level(&mcu, "PD4"), Level::High);
    wait(&mut mcu, cycles(900));
    assert_eq!(level(&mcu, "PD4"), Level::Low);
}

/// RM tables 10-3 and 11-3 give the registers names with R16. WCH's headers
/// have them as half-words.
#[test]
fn a_register_takes_a_half_word_and_no_byte() {
    let mut mcu = timers();
    for base in [TIM1_BASE, TIM2_BASE] {
        mcu.write(base + reg::ARR, Size::Half, 0x1234).unwrap();
        assert_eq!(mcu.read(base + reg::ARR, Size::Half), Ok(0x1234));
        assert!(mcu.write(base + reg::ARR, Size::Byte, 0).is_err());
    }
}

/// RM sections 10.4 and 11.4: reserved bits, the bits that TIM2 does not have,
/// and what has no model.
#[test]
fn what_is_not_modelled_is_refused_by_name() {
    let mut mcu = timers();
    for base in [TIM1_BASE, TIM2_BASE] {
        for (offset, value, text) in [
            (reg::CR1, 1 << 14, "CAPOV"),
            (reg::CR1, 1 << 15, "CAPLVL"),
            (reg::CR1, 1 << 11, "a reserved bit of TIMx_CR1"),
            (reg::SMCR, 1 << 3, "TIMx_SMCR"),
            (reg::CCER, 1 << 15, "TIMx_CCER"),
        ] {
            refused(&mut mcu, base + offset, value, text);
        }
    }
    for (offset, value) in [(reg::CCER, CC1NE), (reg::CCER, CC1NP), (reg::RCR, 1), (reg::BDTR, MOE)]
    {
        assert!(mcu.write(TIM2_BASE + offset, Size::Word, value).is_err(), "{offset:#x}");
    }
    refused(&mut mcu, AFIO_PCFR1, 1 << 23, "TIM1_IREMAP");
}

/// RM sections 3.4.7 and 3.4.8: TIM1EN is in RCC_APB2PCENR, and TIM2EN in
/// RCC_APB1PCENR.
#[test]
fn a_timer_without_its_clock_is_a_fault() {
    let mut mcu = chip();
    refused(&mut mcu, TIM1_BASE, 0, "clock");
    refused(&mut mcu, TIM2_BASE, 0, "clock");
}

/// RM section 10.4.9: CC1P makes OC1 active low.
#[test]
fn cc1p_inverts_the_output() {
    let mut mcu = timers();
    set_up(&mut mcu, "PD4", MULTIPLEXED);
    write_all(&mut mcu, TIM2_BASE, &[(reg::CCMR1, oc1m(mode::FORCE_ACTIVE)), (reg::CCER, CC1E)]);
    assert_eq!(level(&mcu, "PD4"), Level::High);
    set(&mut mcu, TIM2_BASE + reg::CCER, CC1E | CC1P);
    assert_eq!(level(&mcu, "PD4"), Level::Low);
}
