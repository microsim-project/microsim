//! Tests of the dead-times of the STM32U545's timers, with TIMx_DTR2.

use super::*;

const DTR2: u32 = 0x54;

/// The timers with complementary outputs, and the pins of their first channel.
const PAIRS: [(Timer, [(&str, u32); 2]); 5] = [
    (TIM1, [("PA8", 1), ("PA7", 1)]),
    (TIM8, [("PC6", 3), ("PA5", 3)]),
    (TIM15, [("PA2", 14), ("PA1", 14)]),
    (TIM16, [("PA6", 14), ("PB6", 14)]),
    (TIM17, [("PA7", 14), ("PB7", 14)]),
];

/// PWM on the first channel of `timer`, high for `high` of `period` cycles,
/// with both outputs. The caller starts it.
fn pair(
    mcu: &mut Standalone,
    (timer, pins): (Timer, [(&str, u32); 2]),
    [high, period]: [u32; 2],
) -> [NetId; 2] {
    timer.enable(mcu);
    let nets = pins.map(|(pad, af)| alternate(mcu, pad, af));
    timer.set(mcu, &[(reg::ARR, period - 1)]);
    pwm(timer, mcu, 1, high, CC1E | CC1NE);
    nets
}

/// RM0456 rev 7 section 54.3.15, figure 553: with DTAE set, "the rising
/// edge-referred deadtime is defined by the DTG\[7:0\] bitfield", which delays
/// OCx, "while the falling edge-referred is defined by the DTGF\[7:0\]
/// bitfield", which delays OCxN. Section 54.6.24: without DTAE, DTG gives both.
#[test]
fn dtae_has_a_dead_time_for_each_edge() {
    for with_pins in PAIRS {
        for (dtr2, fall) in [(DTAE | 40, 40), (DTAE, 0), (40, 16)] {
            let mut mcu = at_160_mhz();
            let nets = pair(&mut mcu, with_pins, [40, 160]);
            let timer = with_pins.0;
            timer.set(&mut mcu, &[(DTR2, dtr2), (reg::BDTR, 16 | MOE), (reg::EGR, UG)]);
            timer.set(&mut mcu, &[(reg::CR1, ARPE | CEN)]);
            assert_eq!(timer.read(&mut mcu, DTR2), dtr2);
            pass(&mut mcu, Time::from_us(1));
            assert_pwm(&mut mcu, nets[0], 40 - 16, 160);
            assert_pwm(&mut mcu, nets[1], 120 - fall, 160);
        }
    }
}

/// RM0456 rev 7 section 54.6.24: DTGF\[7:5\] gives the unit, as DTG does.
#[test]
fn dtgf_has_the_ranges_of_dtg() {
    for (dtgf, cycles) in [(0x7F, 127), (0x81, 130), (0xC1, 264), (0xE1, 528)] {
        let mut mcu = at_160_mhz();
        let nets = pair(&mut mcu, PAIRS[0], [100, 800]);
        TIM1.set(&mut mcu, &[(DTR2, DTAE | dtgf), (reg::BDTR, 1 | MOE), (reg::EGR, UG)]);
        TIM1.set(&mut mcu, &[(reg::CR1, ARPE | CEN)]);
        let start = mcu.sim.now() + Time::from_us(5);
        pass(&mut mcu, Time::from_us(20));
        for (net, high) in nets.into_iter().zip([99, 700 - cycles]) {
            let widths = widths(&mcu, net, start);
            assert_eq!(widths[..2].iter().map(|&(width, _)| width).sum::<u64>(), 800);
            assert!(widths.contains(&(high, Level::High)), "{dtgf:#x}: {widths:?}");
        }
    }
}

/// RM0456 rev 7 section 54.3.15: "The deadtime bitfield DTG\[7:0\] and
/// DTGF\[7:0\] are preloaded when the DTPE bit is set", and "The preload value
/// is loaded in the active register on the next update event". Without it, they
/// act at once.
#[test]
fn dtpe_has_the_dead_times_wait_for_the_update_event() {
    for (dtpe, dtr2_last, first) in [(DTPE, false, 492), (0, false, 460), (0, true, 460)] {
        let mut mcu = chip();
        let nets = pair(&mut mcu, PAIRS[0], [500, 1000]);
        TIM1.set(&mut mcu, &[(DTR2, DTAE | 8), (reg::BDTR, 4 | MOE)]);
        TIM1.set(&mut mcu, &[(DTR2, dtpe | DTAE | 8), (reg::EGR, UG)]);
        let start = mcu.sim.now();
        TIM1.set(&mut mcu, &[(reg::CR1, ARPE | CEN)]);
        pass(&mut mcu, Time::from_us(50));
        let mut settings = [(DTR2, dtpe | DTAE | 40), (reg::BDTR, 20 | MOE)];
        if dtr2_last {
            settings.reverse();
        }
        TIM1.set(&mut mcu, &settings);
        assert_eq!(TIM1.read(&mut mcu, DTR2), dtpe | DTAE | 40);
        assert_eq!(TIM1.read(&mut mcu, reg::BDTR), 20 | MOE);
        pass(&mut mcu, Time::from_us(600));
        let highs = |net| {
            let highs = widths(&mcu, net, start).into_iter();
            highs.filter(|&(_, level)| level == Level::High).map(|(width, _)| width)
        };
        assert_eq!(highs(nets[0]).next_back(), Some(480));
        assert_eq!(highs(nets[1]).take(2).collect::<Vec<_>>(), [first, 460]);
    }
}

/// RM0456 rev 7 section 54.3.15: "The DTAE bit must be written before enabling
/// the counter and must not be modified while CEN = 1." What a change of DTPE
/// does then is not clear.
#[test]
fn dtae_and_dtpe_stay_while_the_counter_runs() {
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    TIM1.set(&mut mcu, &[(DTR2, DTAE | 3), (reg::CR1, CEN)]);
    TIM1.refuses(&mut mcu, DTR2, 3, "changing TIMx_DTR2 DTAE while the counter runs");
    let what = "changing TIMx_DTR2 DTPE while the counter runs";
    TIM1.refuses(&mut mcu, DTR2, DTPE | DTAE | 3, what);
    TIM1.set(&mut mcu, &[(DTR2, DTAE | 5), (reg::CR1, 0), (DTR2, DTPE)]);
    assert_eq!(TIM1.read(&mut mcu, DTR2), DTPE);
}

/// RM0456 rev 7 section 54.6.24, of each field: "can not be modified as long as
/// LOCK level 1, 2 or 3 has been programmed".
#[test]
fn lock_protects_tim1_dtr2() {
    for level in 1..=3 {
        let mut mcu = chip();
        TIM1.enable(&mut mcu);
        TIM1.set(&mut mcu, &[(DTR2, DTAE | 3), (reg::BDTR, level << 8), (DTR2, DTPE | 9)]);
        assert_eq!(TIM1.read(&mut mcu, DTR2), DTAE | 3, "{level}");
    }
}

/// RM0456 rev 7 section 54.3.16 has the outputs go to their idle levels "after
/// a dead-time", and not after which of the two.
#[test]
fn an_active_idle_level_after_an_asymmetric_dead_time_is_a_fault() {
    let what = "a timer's active idle level (OISx, OISxN) after an asymmetric dead-time (TIMx_DTR2 \
                DTAE)";
    let both = CC1E | CC1NE;
    for (cr2, dtgf, ccer, faults) in [
        (ois(1), 9, both, true),
        (oisn(1), 9, both, true),
        (0, 9, both, false),
        (ois(1), 4, both, false),
        (ois(1), 9, 0, false),
    ] {
        let mut mcu = chip();
        pair(&mut mcu, PAIRS[0], [500, 1000]);
        TIM1.set(&mut mcu, &[(reg::CCER, ccer), (reg::CR2, cr2), (DTR2, DTAE | dtgf)]);
        TIM1.set(&mut mcu, &[(reg::EGR, UG)]);
        TIM1.set(&mut mcu, &[(reg::BDTR, 4 | OSSI | MOE), (reg::CR1, CEN)]);
        pass(&mut mcu, Time::from_us(5));
        let time = mcu.sim.now() + Time::from_us(5);
        let result = TIM1.write(&mut mcu, reg::BDTR, 4 | OSSI);
        let result = result.and_then(|()| mcu.advance_to(time).map(drop));
        let expected = if faults { refusal_of("TIM1", what) } else { Ok(()) };
        assert_eq!(result, expected, "{cr2:#x} {dtgf} {ccer:#x}");
    }
}
