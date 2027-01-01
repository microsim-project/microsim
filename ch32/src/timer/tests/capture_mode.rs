//! Tests of CAPOV and CAPLVL, and of the LSI on channel 1 of TIM1, against the
//! CH32V003 Reference Manual V1.9 ("RM").

use microsim_core::sim::net::Square;
use microsim_core::units::Frequency;
use microsim_stm32::mco;

use super::*;

const RCC_RSTSCKR: u32 = 0x4002_1024;
const IWDG_CTLR: u32 = 0x4000_3000;
const TIM1_IREMAP: u32 = 1 << 23;
/// CC1P with CC1NP selects both edges.
const BOTH_EDGES: u32 = CC1E | CC1P | CC1NP;
const LEVEL1: u32 = 1 << 16;

/// The chip with the timer at `base` counting microseconds up to `reload`, and
/// channel 1 capturing at what `ccer` selects. The driver holds the pin low.
fn capturing(
    base: u32,
    cr1: u32,
    reload: u32,
    ccer: u32,
) -> (Standalone, impl Fn(&mut Standalone, bool)) {
    let mut mcu = timers();
    let signal = input(&mut mcu, if base == TIM1_BASE { "PD2" } else { "PD4" });
    write_all(
        &mut mcu,
        base,
        &[
            (reg::PSC, 7),
            (reg::ARR, reload),
            (reg::EGR, UG),
            (reg::CCMR1, CAPTURES_TI),
            (reg::CCER, ccer),
            (reg::CR1, cr1 | CEN),
        ],
    );
    (mcu, move |mcu, high| mcu.drive(signal, if high { Drive::High } else { Drive::Low }))
}

fn after(mcu: &mut Standalone, us: u64) {
    wait(mcu, Time::from_us(us));
}

/// The capture at a rising edge now.
fn captured(mcu: &mut Standalone, base: u32, drive: &impl Fn(&mut Standalone, bool)) -> u32 {
    drive(mcu, true);
    after(mcu, 2);
    drive(mcu, false);
    after(mcu, 2);
    read(mcu, base + reg::CCR1)
}

/// The fault of reading the capture at an edge now.
#[track_caller]
fn capture_fault(
    mcu: &mut Standalone,
    base: u32,
    drive: &impl Fn(&mut Standalone, bool),
) -> String {
    drive(mcu, true);
    let until = mcu.now() + Time::from_us(2);
    let run = mcu.advance_to(until).map_err(|error| error.to_string());
    let read = mcu.read(base + reg::CCR1, Size::Word).map_err(|error| error.to_string());
    run.err().or(read.err()).expect("the capture is a fault")
}

/// RM sections 10.4.1 and 11.4.1, CAPOV: "1: The CHxCVR value is 0xFFFF when a
/// counter overflow is generated before capture; 0: The capture value is the
/// value of the actual counter."
#[test]
fn with_capov_a_capture_after_an_overflow_is_0xffff() {
    for base in [TIM1_BASE, TIM2_BASE] {
        for (cr1, overflowed) in [(CAPOV, 0xFFFF), (0, 50)] {
            let (mut mcu, drive) = capturing(base, cr1, 99, CC1E);
            after(&mut mcu, 40);
            let first = captured(&mut mcu, base, &drive);
            assert!((40..=42).contains(&first), "{first}");
            after(&mut mcu, 106);
            let second = captured(&mut mcu, base, &drive);
            assert!(second == overflowed || cr1 == 0 && (50..=52).contains(&second), "{second}");
            after(&mut mcu, 6);
            let third = captured(&mut mcu, base, &drive);
            assert!((60..=63).contains(&third), "no overflow since the last: {third}");
        }
    }
}

/// RM section 10.4.1 does not say when an overflow ends to count, whether an
/// underflow does, nor what a turn in centre-aligned mode does.
#[test]
fn with_capov_a_capture_whose_overflow_is_in_doubt_is_refused() {
    let what = "CAPOV set in TIMx_CTLR1 after the counter";
    for (offset, value) in [(reg::CNT, 5), (reg::EGR, UG)] {
        let (mut mcu, drive) = capturing(TIM1_BASE, CAPOV, 99, CC1E);
        after(&mut mcu, 120);
        set(&mut mcu, TIM1_BASE + offset, value);
        let fault = capture_fault(&mut mcu, TIM1_BASE, &drive);
        assert!(fault.contains(what), "{fault}");
    }
    for mode in [DIR, 0b01 << 5] {
        let (mut mcu, drive) = capturing(TIM1_BASE, CAPOV | mode, 99, CC1E);
        after(&mut mcu, 120);
        let fault = capture_fault(&mut mcu, TIM1_BASE, &drive);
        assert!(fault.contains(what), "{fault}");
    }
}

/// RM sections 10.3.4 and 10.4.1: with the reset mode, the period that does not
/// fit in the counter is 0xFFFF and the next one is right again.
#[test]
fn with_capov_a_period_too_long_to_measure_is_0xffff() {
    let (mut mcu, drive) = capturing(TIM1_BASE, CAPOV, 99, CC1E);
    // TS at TI1FP1 and SMS at the reset mode.
    set(&mut mcu, TIM1_BASE + reg::SMCR, 0b101 << 4 | 0b100);
    captured(&mut mcu, TIM1_BASE, &drive);
    after(&mut mcu, 246);
    assert_eq!(captured(&mut mcu, TIM1_BASE, &drive), 0xFFFF);
    after(&mut mcu, 56);
    let period = captured(&mut mcu, TIM1_BASE, &drive);
    assert!((59..=61).contains(&period), "{period}");
}

/// RM section 10.4.1, CAPOV: a clock has each capture go by the one before it,
/// also when firmware reads only the last.
#[test]
fn with_capov_the_captures_of_a_clock_go_by_the_one_before() {
    for (hz, expected) in [(20_000, 0..=99), (5_000, 0xFFFF..=0xFFFF)] {
        let mut mcu = timers();
        let signal = input(&mut mcu, "PD2");
        write_all(
            &mut mcu,
            TIM1_BASE,
            &[
                (reg::PSC, 7),
                (reg::ARR, 99),
                (reg::EGR, UG),
                (reg::CCMR1, CAPTURES_TI),
                (reg::CCER, CC1E),
                (reg::CR1, CAPOV | CEN),
            ],
        );
        let start = mcu.now() + Time::from_us(10);
        mcu.drive(signal, Drive::Clock(Square::new(Frequency::from_hz(hz), start)));
        // The last of the rising edges is 10 us ago, and the last overflow 20
        // us or so, or on the slower clock at the edge's own period.
        after(&mut mcu, 10 + 2_000 + 75);
        let value = read(&mut mcu, TIM1_BASE + reg::CCR1);
        assert!(expected.contains(&value), "{hz} Hz: {value}");
    }
}

/// RM sections 10.4.1 and 10.4.14: with CAPLVL, in double-edge capture mode,
/// bit 16 of CHxCVR is the level that belongs to the capture. The manual does
/// not say which, and the model has that after the edge.
#[test]
fn with_caplvl_bit_16_has_the_level_of_a_captured_edge() {
    for (caplvl, expected) in [(CAPLVL, [LEVEL1, 0]), (0, [0, 0])] {
        let (mut mcu, drive) = capturing(TIM1_BASE, caplvl, 0xFFFF, BOTH_EDGES);
        for (n, high) in [true, false, true, false].into_iter().enumerate() {
            after(&mut mcu, 20);
            drive(&mut mcu, high);
            after(&mut mcu, 2);
            let value = read(&mut mcu, TIM1_BASE + reg::CCR1);
            let count = value & 0xFFFF;
            assert_eq!(value & !0xFFFF, expected[usize::from(!high)], "high {high}");
            assert!((20 + 22 * n as u32..=24 + 22 * n as u32).contains(&count), "{count}");
        }
    }
}

/// RM section 10.4.14: the level is beside the 16 bits that CAPOV sets.
#[test]
fn caplvl_and_capov_work_together() {
    let (mut mcu, drive) = capturing(TIM1_BASE, CAPLVL | CAPOV, 99, BOTH_EDGES);
    after(&mut mcu, 120);
    for (high, expected) in [(true, LEVEL1 | 0xFFFF), (false, 0xFFFF)] {
        drive(&mut mcu, high);
        after(&mut mcu, 120);
        assert_eq!(read(&mut mcu, TIM1_BASE + reg::CCR1), expected);
    }
}

/// RM section 10.4.1 has CAPLVL for the double-edge capture mode, and does not
/// say what it does to another capture.
#[test]
fn caplvl_refuses_a_capture_other_than_at_both_edges() {
    let what = "CAPLVL set in TIMx_CTLR1 other than at both edges";
    let (mut mcu, drive) = capturing(TIM1_BASE, CAPLVL, 99, CC1E);
    let fault = capture_fault(&mut mcu, TIM1_BASE, &drive);
    assert!(fault.contains(what), "{fault}");
    let (mut mcu, _) = capturing(TIM1_BASE, CAPLVL, 99, BOTH_EDGES);
    // CC1G.
    set(&mut mcu, TIM1_BASE + reg::EGR, 1 << 1);
    let until = mcu.now() + Time::from_us(2);
    let fault = mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains(what), "{fault}");
}

/// The chip with the LSI on and TIM1 capturing each eighth period of it,
/// in cycles.
fn on_the_lsi() -> Standalone {
    let mut mcu = timers();
    set(&mut mcu, RCC_RSTSCKR, 1);
    wait(&mut mcu, Time::from_ms(1));
    set(&mut mcu, AFIO_PCFR1, PD1_FREE | TIM1_IREMAP);
    wait(&mut mcu, Time::from_us(2));
    write_all(
        &mut mcu,
        TIM1_BASE,
        &[(reg::CCMR1, 0b11 << 2 | CAPTURES_TI), (reg::CCER, CC1E), (reg::CR1, CEN)],
    );
    mcu
}

/// The cycles between two captures in a row.
#[track_caller]
fn cycles_between_captures(mcu: &mut Standalone) -> u32 {
    let mut next = || {
        for _ in 0..1000 {
            wait(mcu, Time::from_us(1));
            if read(mcu, TIM1_BASE + reg::SR) & ccif(1) != 0 {
                return read(mcu, TIM1_BASE + reg::CCR1);
            }
        }
        panic!("no capture");
    };
    let (first, second) = (next(), next());
    second.wrapping_sub(first) & 0xFFFF
}

/// RM section 7.3.2.1, TIM1_IREMAP: "1: Select internal LSI clock". The LSI has
/// 128 kHz typically (datasheet V1.8 table 3-12), and HCLK 8 MHz.
#[test]
fn tim1_measures_the_lsi_on_channel_1() {
    let mut mcu = on_the_lsi();
    assert_eq!(cycles_between_captures(&mut mcu), 8 * 8_000_000 / 128_000);
}

/// RM section 4.2.1: the IWDG has the LSI run too.
#[test]
fn the_lsi_that_the_watchdog_started_reaches_tim1() {
    let mut mcu = timers();
    set(&mut mcu, IWDG_CTLR, 0xCCCC);
    wait(&mut mcu, Time::from_ms(1));
    let nets = mcu.nets();
    let net = nets.ids().find(|&net| nets.name(net).ends_with(mco::LSI)).unwrap();
    assert!(nets.wave(net).clock().is_some());
}

/// An LSI that is off gives TIM1 a level that nobody knows, which is a finding.
#[test]
fn capturing_an_lsi_that_is_off_is_a_finding() {
    let mut mcu = timers();
    set(&mut mcu, AFIO_PCFR1, PD1_FREE | TIM1_IREMAP);
    wait(&mut mcu, Time::from_us(2));
    set(&mut mcu, TIM1_BASE + reg::CCMR1, CAPTURES_TI);
    let finding = mcu.write(TIM1_BASE + reg::CCER, Size::Word, CC1E).unwrap_err();
    let finding = format!("{finding:?}");
    assert!(finding.contains("UnknownInput") && finding.contains("input capture"), "{finding}");
}

/// RM section 7.2.11.1, the note under table 7-8: the pins of TIM1_CH1 need
/// TIM1_IREMAP clear.
#[test]
fn with_the_lsi_selected_channel_1_is_on_no_pin() {
    let mut mcu = on_the_lsi();
    let signal = input(&mut mcu, "PD2");
    for _ in 0..3 {
        mcu.drive(signal, Drive::High);
        wait(&mut mcu, Time::from_us(3));
        mcu.drive(signal, Drive::Low);
        wait(&mut mcu, Time::from_us(3));
    }
    assert_eq!(cycles_between_captures(&mut mcu), 500, "the pin adds no edge");
    // Back on the pin, TIM1 captures its edges again, each eighth.
    set(&mut mcu, AFIO_PCFR1, PD1_FREE);
    wait(&mut mcu, Time::from_us(50));
    read(&mut mcu, TIM1_BASE + reg::CCR1);
    wait(&mut mcu, Time::from_us(100));
    assert_eq!(read(&mut mcu, TIM1_BASE + reg::SR) & ccif(1), 0);
    for _ in 0..8 {
        mcu.drive(signal, Drive::High);
        wait(&mut mcu, Time::from_us(1));
        mcu.drive(signal, Drive::Low);
        wait(&mut mcu, Time::from_us(1));
    }
    assert_ne!(read(&mut mcu, TIM1_BASE + reg::SR) & ccif(1), 0);

    // As an output, the pin is at a level that nobody knows.
    let mut mcu = timers();
    set_up(&mut mcu, "PD2", MULTIPLEXED);
    set(&mut mcu, TIM1_BASE + reg::CCER, CC1E);
    set(&mut mcu, TIM1_BASE + reg::BDTR, MOE);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(level(&mcu, "PD2"), Level::Low);
    set(&mut mcu, AFIO_PCFR1, PD1_FREE | TIM1_IREMAP);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(level(&mcu, "PD2"), Level::Unknown);
}
