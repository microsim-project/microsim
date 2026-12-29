//! Tests of the encoder modes of the STM32U545's timers, and of the preload of
//! the slave mode.

use microsim_core::FindingKind;
use microsim_core::sim::net::DriverId;

use super::*;
use crate::timer::slave::{sms, ts};

/// The timers with the encoder modes, and the pins of TI1 and TI2.
const TIMERS: [(Timer, [(&str, u32); 2]); 5] = [
    (TIM1, [("PA8", 1), ("PA9", 1)]),
    (TIM2, [("PA0", 1), ("PA1", 1)]),
    (TIM3, [("PA6", 2), ("PA7", 2)]),
    (TIM4, [("PB6", 2), ("PB7", 2)]),
    (TIM8, [("PC6", 3), ("PC7", 3)]),
];

/// CC1S and CC2S for TI1 and TI2.
const INPUTS: u32 = 0b01 << 8 | 0b01;

/// SMS in its two parts.
fn smcr(mode: u32) -> u32 {
    mode & 0b111 | (mode & 0b1000) << 13
}

/// A timer with an encoder, both of whose inputs the test drives.
struct Encoder {
    mcu: Standalone,
    timer: Timer,
    drivers: [DriverId; 2],
    levels: [bool; 2],
}

/// `timer` counting from 6 up to 11 with an encoder in the mode `mode`, whose
/// inputs are at `levels`.
fn encoder(
    (timer, pins): (Timer, [(&str, u32); 2]),
    mode: u32,
    ccer: u32,
    levels: [bool; 2],
) -> Encoder {
    let mut mcu = chip();
    timer.enable(&mut mcu);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let drivers = pins.map(|(pad, af)| {
        let net = alternate(&mut mcu, pad, af);
        mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
    });
    let mut encoder = Encoder { mcu, timer, drivers, levels };
    for (index, high) in levels.into_iter().enumerate() {
        encoder.drive(index, high);
    }
    pass(&mut encoder.mcu, Time::from_us(1));
    let settings = [
        (reg::CCMR1, INPUTS),
        (reg::CCER, ccer),
        (reg::SMCR, smcr(mode)),
        (reg::ARR, 11),
        (reg::CNT, 6),
        (reg::CR1, CEN),
    ];
    timer.set(&mut encoder.mcu, &settings);
    encoder
}

impl Encoder {
    fn drive(&mut self, index: usize, high: bool) {
        self.levels[index] = high;
        let drive = if high { Drive::High } else { Drive::Low };
        self.mcu.drive(self.drivers[index], drive);
    }

    /// Have the input `index` change, and return the counter with DIR.
    fn turn(&mut self, index: usize) -> (u32, bool) {
        self.drive(index, !self.levels[index]);
        pass(&mut self.mcu, Time::from_us(5));
        self.counter()
    }

    fn counter(&mut self) -> (u32, bool) {
        let down = self.timer.read(&mut self.mcu, reg::CR1) & DIR != 0;
        (self.timer.read(&mut self.mcu, reg::CNT), down)
    }

    fn flags(&mut self) -> u32 {
        self.timer.read(&mut self.mcu, reg::SR) & (DIRF | TERRF)
    }
}

/// The counts after each edge of a quadrature signal, six forward, of which TI1
/// has the first, and six back.
fn quadrature(which: (Timer, [(&str, u32); 2]), mode: u32) -> Vec<u32> {
    let mut encoder = encoder(which, mode, 0, [false; 2]);
    let inputs = [0, 1, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0];
    let mut counts = Vec::new();
    for (step, index) in inputs.into_iter().enumerate() {
        let (count, down) = encoder.turn(index);
        assert_eq!(down, step >= 6, "mode {mode:#06b}, step {step}");
        counts.push(count);
    }
    counts
}

/// RM0456 rev 7 table 549. DIR "is calculated at each transition on any input",
/// also on one that does not count.
#[test]
fn the_quadrature_modes_count_as_table_549_has_them() {
    for which in TIMERS {
        for (mode, counts) in [
            (sms::ENCODER_3, [7, 8, 9, 10, 11, 0, 11, 10, 9, 8, 7, 6]),
            // TI1 rises, falls and rises, and back.
            (sms::ENCODER_1, [7, 7, 8, 8, 9, 9, 9, 8, 8, 7, 7, 6]),
            (sms::ENCODER_2, [6, 7, 7, 8, 8, 9, 8, 8, 7, 7, 6, 6]),
            // An edge of TI1 with TI2 high: the fall forward, the rise back.
            (sms::ENCODER_1_X1, [6, 6, 7, 7, 7, 7, 7, 7, 7, 6, 6, 6]),
            // An edge of TI2 with TI1 high: the rise forward, the fall back.
            (sms::ENCODER_2_X1, [6, 7, 7, 7, 7, 8, 7, 7, 7, 7, 6, 6]),
        ] {
            assert_eq!(quadrature(which, mode), counts, "{} {mode:#06b}", which.0.name);
        }
    }
}

/// RM0456 rev 7 section 54.3.25: in modes 1010 and 1011 TI2 is the clock, and
/// CC2P selects its edge in the latter. TI1 is the direction, "up-counting when
/// tim_ti1 is high" with CC1P clear, and when it is low with CC1P set.
#[test]
fn a_clock_and_a_direction_count_as_figure_572_has_it() {
    let (x2, x1) = (sms::CLOCK_DIRECTION_X2, sms::CLOCK_DIRECTION_X1);
    for (mode, ccer, up, down) in [
        (x2, 0, [7, 8, 9, 10], [9, 8, 7, 6]),
        (x2, ccp(2), [7, 8, 9, 10], [9, 8, 7, 6]),
        (x1, 0, [7, 7, 8, 8], [7, 7, 6, 6]),
        (x1, ccp(2), [6, 7, 7, 8], [8, 7, 7, 6]),
    ] {
        for inverted in [false, true] {
            let ccer = ccer | if inverted { CC1P } else { 0 };
            let mut encoder = encoder(TIMERS[1], mode, ccer, [!inverted, false]);
            for count in up {
                assert_eq!(encoder.turn(1), (count, false), "{mode:#06b} {ccer:#x}");
            }
            // The direction counts nothing.
            assert_eq!(encoder.turn(0), (up[3], true));
            for count in down {
                assert_eq!(encoder.turn(1), (count, true), "{mode:#06b} {ccer:#x}");
            }
        }
    }
}

/// RM0456 rev 7 table 550 and figures 573 and 574: TI2 clocks upwards and TI1
/// downwards. With CCxP clear the clocks idle high, and mode 1101 counts their
/// falling edges, with CCxP set they idle low and it counts the rising ones.
#[test]
fn a_directional_clock_counts_as_table_550_has_it() {
    let (x2, x1) = (sms::DIRECTIONAL_CLOCK_X2, sms::DIRECTIONAL_CLOCK_X1);
    for (mode, up, down) in [(x2, [7, 8, 9, 10], [9, 8, 7, 6]), (x1, [7, 7, 8, 8], [7, 7, 6, 6])] {
        for (ccer, idle) in [(0, true), (ccp(1) | ccp(2), false)] {
            let mut encoder = encoder(TIMERS[1], mode, ccer, [idle; 2]);
            for count in up {
                assert_eq!(encoder.turn(1), (count, false), "{mode:#06b} {ccer:#x}");
            }
            for count in down {
                assert_eq!(encoder.turn(0), (count, true), "{mode:#06b} {ccer:#x}");
            }
            // Away from its idle level, the other clock's edges do not count.
            encoder.turn(1);
            let before = encoder.counter();
            assert_eq!([encoder.turn(0), encoder.turn(0)], [before; 2]);
        }
    }
}

/// RM0456 rev 7 section 54.3.25: "The direction change sets the DIRF interrupt
/// flag", which DIRIE has interrupt. Table 186: that is TIM1's interrupt 43 and
/// TIM8's 53, with the trigger's.
#[test]
fn a_change_of_direction_sets_dirf() {
    for (which, irq) in [(TIMERS[0], 43), (TIMERS[1], 45), (TIMERS[4], 53)] {
        let mut encoder = encoder(which, sms::ENCODER_3, 0, [false; 2]);
        encoder.turn(0);
        encoder.turn(1);
        assert_eq!(encoder.flags(), 0);
        encoder.turn(1);
        assert_eq!(encoder.flags(), DIRF);
        assert_eq!(interrupts(&mut encoder.mcu), Lines::NONE);
        which.0.set(&mut encoder.mcu, &[(reg::DIER, DIRF)]);
        pass(&mut encoder.mcu, Time::from_us(1));
        assert_eq!(interrupts(&mut encoder.mcu), Lines::line(irq));
        which.0.set(&mut encoder.mcu, &[(reg::SR, !DIRF)]);
        pass(&mut encoder.mcu, Time::from_us(1));
        assert_eq!((encoder.flags(), interrupts(&mut encoder.mcu)), (0, Lines::NONE));
        encoder.turn(1);
        assert_eq!(encoder.flags(), DIRF);
        assert_eq!(interrupts(&mut encoder.mcu), Lines::line(irq));
    }
}

/// RM0456 rev 7 section 54.3.25, figure 589: "A single bit is expected to
/// change at once. An erroneous transition sets the TERRF interrupt flag", for
/// "configurations where two quadrature signals are available". Table 186: that
/// is TIM1's interrupt 41, with the break's. The count after it is unclear,
/// which is a finding.
#[test]
fn both_inputs_changing_at_once_set_terrf() {
    for (which, irq) in [(TIMERS[0], 41), (TIMERS[1], 45), (TIMERS[4], 51)] {
        for (mode, flag) in [
            (sms::ENCODER_3, TERRF),
            (sms::ENCODER_1, TERRF),
            (sms::ENCODER_2_X1, TERRF),
            (sms::CLOCK_DIRECTION_X2, 0),
            (sms::DIRECTIONAL_CLOCK_X2, 0),
        ] {
            let mut encoder = encoder(which, mode, 0, [false; 2]);
            encoder.mcu.sim.allow(FindingKind::SetupTime);
            which.0.set(&mut encoder.mcu, &[(reg::DIER, TERRF)]);
            encoder.drive(0, true);
            encoder.drive(1, true);
            pass(&mut encoder.mcu, Time::from_us(5));
            assert_eq!(encoder.flags() & TERRF, flag, "{mode:#06b}");
            assert_eq!(encoder.mcu.sim.findings().len(), 1);
            let lines = if flag != 0 { Lines::line(irq) } else { Lines::NONE };
            assert_eq!(interrupts(&mut encoder.mcu), lines, "{} {mode:#06b}", which.0.name);
        }
    }
}

/// RM0456 rev 7 section 54.3.25: with MMS at 1000, "The timer can output the
/// encoder clock information on the tim_trgo output", here to TIM3, which
/// counts it. TIM2's prescaler does not divide it.
#[test]
fn trgo_can_be_the_clock_of_an_encoder() {
    for (mode, clocks) in [(sms::ENCODER_3, 8), (sms::ENCODER_1, 4), (sms::ENCODER_1_X1, 2)] {
        let mut encoder = encoder(TIMERS[1], mode, 0, [false; 2]);
        TIM2.set(&mut encoder.mcu, &[(reg::CR2, MMS_3), (reg::PSC, 3)]);
        assert_eq!(TIM2.read(&mut encoder.mcu, reg::CR2), MMS_3);
        TIM3.enable(&mut encoder.mcu);
        // ITR1 is TIM2's TRGO (table 563).
        let itr1 = 0b001 << 4;
        TIM3.set(&mut encoder.mcu, &[(reg::SMCR, itr1), (reg::SMCR, itr1 | sms::EXTERNAL_CLOCK)]);
        TIM3.set(&mut encoder.mcu, &[(reg::CR1, CEN)]);
        for _ in 0..4 {
            encoder.turn(0);
            encoder.turn(1);
        }
        assert_eq!(TIM3.read(&mut encoder.mcu, reg::CNT), clocks, "{mode:#06b}");
    }
}

/// RM0456 rev 7 section 54.3.25 has the encoder clock with an encoder mode
/// alone: "Any other SMS\[3:0\] code is not allowed".
#[test]
fn the_clock_of_an_encoder_as_trgo_needs_an_encoder() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    TIM2.set(&mut mcu, &[(reg::CR2, MMS_3)]);
    let what = "a timer's encoder clock as its trigger output (TIMx_CR2 MMS) without an encoder \
                mode";
    TIM2.refuses(&mut mcu, reg::SMCR, sms::RESET, what);
    let mut encoder = encoder(TIMERS[1], sms::ENCODER_3, 0, [false; 2]);
    TIM2.set(&mut encoder.mcu, &[(reg::CR1, 0), (reg::CR2, MMS_3)]);
    encoder.drive(0, true);
    let time = encoder.mcu.sim.now() + Time::from_us(5);
    let what = "a timer's encoder clock as its trigger output (TIMx_CR2 MMS) while the counter is \
                off";
    assert_eq!(encoder.mcu.advance_to(time).map(drop), refusal_of("TIM2", what));
}

/// RM0456 rev 7 section 54.3.25, figure 592: with SMSPE set and SMSPS clear,
/// "the transfer is triggered by the update event (UEV) occurring when the
/// counter overflows when upcounting, and underflows when downcounting".
#[test]
fn a_preloaded_slave_mode_waits_for_the_update_event() {
    for down in [false, true] {
        let mut encoder = encoder(TIMERS[1], sms::ENCODER_3, 0, [false; 2]);
        let preload = SMSPE | sms::ENCODER_1;
        TIM2.set(&mut encoder.mcu, &[(reg::SMCR, SMSPE | sms::ENCODER_3), (reg::SMCR, preload)]);
        assert_eq!(TIM2.read(&mut encoder.mcu, reg::SMCR), preload);
        let first = usize::from(down);
        let inputs = (0..).map(|step| (first + step) % 2);
        let counts: Vec<_> = inputs.take(10).map(|index| encoder.turn(index).0).collect();
        // x4 mode up to the overflow at the sixth or the underflow at the
        // seventh edge, and TI1's edges alone from then on.
        if down {
            assert_eq!(counts, [5, 4, 3, 2, 1, 0, 11, 10, 10, 9]);
        } else {
            assert_eq!(counts, [7, 8, 9, 10, 11, 0, 1, 1, 2, 2]);
        }
    }
}

/// Without SMSPE, SMS acts at once, and a cleared SMSPE ends the wait.
#[test]
fn a_slave_mode_without_preload_acts_at_once() {
    for wait in [false, true] {
        let mut encoder = encoder(TIMERS[1], sms::ENCODER_3, 0, [false; 2]);
        if wait {
            let settings = [SMSPE | sms::ENCODER_3, SMSPE | sms::ENCODER_1];
            TIM2.set(&mut encoder.mcu, &settings.map(|smcr| (reg::SMCR, smcr)));
        }
        TIM2.set(&mut encoder.mcu, &[(reg::SMCR, sms::ENCODER_1)]);
        assert_eq!([encoder.turn(0).0, encoder.turn(1).0], [7, 7]);
    }
}

/// The preload takes a timer that counts its own clock into a slave mode and
/// out of it. TIM15 has it too (RM0456 rev 7 section 56.7.3).
#[test]
fn a_preloaded_slave_mode_starts_and_ends_with_an_update_event() {
    let mut mcu = chip();
    TIM15.enable(&mut mcu);
    let itr = |mode: u32| SMSPE | 0b001 << 4 | mode;
    // TIM3's TRGO, which stays low (table 580).
    TIM15.set(&mut mcu, &[(reg::ARR, 99), (reg::SMCR, itr(0)), (reg::SMCR, itr(sms::GATED))]);
    TIM15.set(&mut mcu, &[(reg::CR1, CEN)]);
    pass(&mut mcu, Time::from_us(10));
    assert!((38..=45).contains(&TIM15.read(&mut mcu, reg::CNT)));
    pass(&mut mcu, Time::from_us(100));
    assert!(TIM15.read(&mut mcu, reg::CNT) <= 1);
}

/// The manual leaves open whether an update event by software ends the wait,
/// and what a write does that sets SMSPE and changes SMS.
#[test]
fn an_unclear_end_of_the_wait_for_an_update_event_is_a_fault() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    let what = "setting TIMx_SMCR SMSPE and changing SMS at once";
    TIM2.refuses(&mut mcu, reg::SMCR, SMSPE | sms::RESET, what);
    TIM2.set(&mut mcu, &[(reg::SMCR, SMSPE), (reg::EGR, UG), (reg::SMCR, SMSPE | sms::RESET)]);
    let what = "an update event other than by the counter with a preloaded slave mode waiting \
                (TIMx_SMCR SMSPE)";
    TIM2.refuses(&mut mcu, reg::EGR, UG, what);
    TIM2.set(&mut mcu, &[(reg::CR1, UDIS), (reg::EGR, UG)]);

    let resets = ts::TI1FP1 << 4 | sms::RESET;
    for udis in [0, UDIS] {
        let mut encoder = encoder(TIMERS[1], sms::ENCODER_3, 0, [false; 2]);
        let settings = [0, resets, SMSPE | resets, SMSPE | ts::TI1FP1 << 4];
        TIM2.set(&mut encoder.mcu, &settings.map(|smcr| (reg::SMCR, smcr)));
        TIM2.set(&mut encoder.mcu, &[(reg::CR1, udis | CEN)]);
        encoder.drive(0, true);
        let time = encoder.mcu.sim.now() + Time::from_us(5);
        let expected = if udis == 0 { refusal_of("TIM2", what) } else { Ok(()) };
        assert_eq!(encoder.mcu.advance_to(time).map(drop), expected);
    }
}
