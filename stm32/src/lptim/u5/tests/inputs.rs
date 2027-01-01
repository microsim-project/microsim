//! The inputs of the LPTIMs: external triggers, Input1 and Input2, and the
//! input captures.
//!
//! HCLK is the kernel clock too, unless a test says otherwise. The test changes
//! a pin on one of its edges, and the next is the first that samples the
//! change.

use microsim_core::sim::net::Electrical;

use super::*;
use crate::comp::tests::{output_set, output_set_of};
use crate::dma::u5 as dma;
use crate::rcc::u5::outputs::tests::with_all_clocks;
use crate::stm32u585;

const RISING: u32 = 0b01 << 17;
const FALLING: u32 = 0b10 << 17;
const BOTH_EDGES: u32 = 0b11 << 17;
/// CKPOL for falling edges, and for both.
const DOWNWARD: u32 = 0b01 << 1;
const EITHER: u32 = 0b10 << 1;

/// The pins of the inputs, all of them low, with the alternate functions of
/// DS14216 rev 5 table 28.
pub(super) fn pin(mcu: &mut Standalone, pad: &str, af: u32) -> DriverId {
    let net = alternate(mcu, pad, af);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    driver
}

pub(super) fn etr(mcu: &mut Standalone) -> DriverId {
    pin(mcu, "PB6", 1)
}

fn in1(mcu: &mut Standalone) -> DriverId {
    pin(mcu, "PB5", 1)
}

fn in2(mcu: &mut Standalone) -> DriverId {
    pin(mcu, "PB7", 1)
}

fn put(mcu: &mut Standalone, pin: DriverId, high: bool) {
    mcu.drive(pin, if high { Drive::High } else { Drive::Low });
}

/// `count` pulses on `pin` that are high and low for `cycles` each.
pub(super) fn pulses(mcu: &mut Standalone, pin: DriverId, count: u32, cycles: u64) {
    for _ in 0..count {
        put(mcu, pin, true);
        step(mcu, cycles);
        put(mcu, pin, false);
        step(mcu, cycles);
    }
}

fn count(mcu: &mut Standalone) -> u32 {
    LPTIM1.read(mcu, reg::CNT)
}

fn flags(mcu: &mut Standalone) -> u32 {
    LPTIM1.read(mcu, reg::ISR)
}

/// LPTIM1 with LPTIM_ARR at 99, and `command` arrived.
fn started(mcu: &mut Standalone, cfgr: u32, command: u32) {
    LPTIM1.prepare(mcu, cfgr, &[(reg::ARR, 99), (reg::CCR1, 49), (reg::CCR2, 49)]);
    LPTIM1.set(mcu, reg::CR, ENABLE | command);
    step(mcu, 3);
}

// ---- external triggers ----

/// RM0456 rev 7 section 58.4.7: "After a trigger detection, a two-counter-clock
/// period latency is needed before the timer starts running". Section 58.7.2:
/// EXTTRIG is set by "a valid edge on the selected external trigger input".
#[test]
fn a_trigger_starts_the_counter_after_two_counter_clocks() {
    for (presc, prescaler) in [(0, 1), (2, 4)] {
        let mut mcu = asleep();
        let etr = etr(&mut mcu);
        started(&mut mcu, RISING | presc << 9, CNTSTRT);
        step(&mut mcu, 40);
        assert_eq!((count(&mut mcu), flags(&mut mcu)), (0, 0));
        assert_eq!(LPTIM1.read(&mut mcu, reg::CR), ENABLE);
        put(&mut mcu, etr, true);
        step(&mut mcu, 1);
        assert_eq!(flags(&mut mcu), EXTTRIG);
        step(&mut mcu, 2 * prescaler + prescaler - 1);
        assert_eq!(count(&mut mcu), 0);
        step(&mut mcu, 1);
        assert_eq!(count(&mut mcu), 1);
    }
}

/// RM0456 rev 7 section 58.7.10, TRIGEN: "01: Rising edge is the active edge",
/// "10: Falling edge", "11: Both edges".
#[test]
fn trigen_selects_the_edge_of_the_trigger() {
    for (trigen, by_rise, by_fall) in
        [(RISING, true, false), (FALLING, false, true), (BOTH_EDGES, true, true)]
    {
        for (high, starts) in [(true, by_rise), (false, by_fall)] {
            let mut mcu = asleep();
            let etr = etr(&mut mcu);
            put(&mut mcu, etr, !high);
            started(&mut mcu, trigen, CNTSTRT);
            put(&mut mcu, etr, high);
            step(&mut mcu, 10);
            assert_eq!(count(&mut mcu) == 7, starts, "{trigen:#x} {high}");
        }
    }
}

/// RM0456 rev 7 section 58.4.7: "If a new trigger event occurs when the timer
/// is already started it is ignored", and EXTTRIG is not set then (section
/// 58.7.2).
#[test]
fn a_trigger_while_the_counter_runs_is_ignored() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    started(&mut mcu, RISING, CNTSTRT);
    pulses(&mut mcu, etr, 1, 5);
    LPTIM1.set(&mut mcu, reg::ICR, EXTTRIG);
    pulses(&mut mcu, etr, 2, 5);
    assert_eq!((count(&mut mcu), flags(&mut mcu)), (27, 0));
}

/// Without SNGSTRT or CNTSTRT a trigger starts nothing (RM0456 rev 7 section
/// 58.7.11: "as soon as an external trigger is detected" after they are set).
#[test]
fn a_trigger_before_the_start_bit_starts_nothing() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    started(&mut mcu, RISING, 0);
    pulses(&mut mcu, etr, 1, 5);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 10);
    assert_eq!(count(&mut mcu), 0);
    pulses(&mut mcu, etr, 1, 5);
    assert_eq!(count(&mut mcu), 7);
}

/// RM0456 rev 7 section 58.4.9: "The first trigger event starts the timer, any
/// successive trigger event resets the LPTIM counter and the repetition counter
/// and the timer restarts."
#[test]
fn with_timout_each_trigger_resets_the_counters() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    LPTIM1.prepare(&mut mcu, RISING | TIMOUT, &[(reg::ARR, 9), (reg::RCR, 1)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 3);
    // It overflows once between two triggers, 15 cycles apart.
    for _ in 0..4 {
        put(&mut mcu, etr, true);
        step(&mut mcu, 4);
        assert_eq!(count(&mut mcu), 1);
        assert_eq!(flags(&mut mcu) & EXTTRIG, EXTTRIG);
        LPTIM1.set(&mut mcu, reg::ICR, EXTTRIG);
        put(&mut mcu, etr, false);
        step(&mut mcu, 11);
        assert_eq!(count(&mut mcu), 2);
        assert_eq!(flags(&mut mcu) & (UE | ARRM), ARRM);
    }
    step(&mut mcu, 10);
    assert_eq!(flags(&mut mcu) & UE, UE);
}

/// A trigger while the start of the last one is under way is ignored, and with
/// TIMOUT the counter starts two counter clocks after the last.
#[test]
fn a_second_trigger_may_come_before_the_counter_starts() {
    for (timout, set, after) in [(0, 0, 1), (TIMOUT, EXTTRIG, 0)] {
        let mut mcu = asleep();
        let etr = etr(&mut mcu);
        // With a prescaler of 4 the counter starts 9 cycles after the trigger.
        started(&mut mcu, RISING | timout | 2 << 9, CNTSTRT);
        pulses(&mut mcu, etr, 1, 3);
        LPTIM1.set(&mut mcu, reg::ICR, EXTTRIG);
        put(&mut mcu, etr, true);
        step(&mut mcu, 1);
        assert_eq!(flags(&mut mcu), set);
        step(&mut mcu, 6);
        assert_eq!(count(&mut mcu), after);
        step(&mut mcu, 6);
        assert_eq!(count(&mut mcu), 2 * after + u32::from(timout != 0));
    }
}

/// RM0456 rev 7 section 58.4.8: in one-shot mode "each external trigger event
/// arriving after the SNGSTRT bit is set, and after the repetition counter has
/// stopped" starts "a new one-shot counting cycle", with the repetitions
/// loaded again (figure 739).
#[test]
fn a_one_shot_starts_again_with_each_trigger() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    LPTIM1.prepare(&mut mcu, RISING, &[(reg::ARR, 9), (reg::RCR, 1)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
    step(&mut mcu, 10);
    assert_eq!(count(&mut mcu), 0);
    for _ in 0..3 {
        // The second pulse of each two is ignored.
        pulses(&mut mcu, etr, 2, 5);
        assert_eq!(count(&mut mcu), 7);
        assert_eq!(flags(&mut mcu) & (UE | ARRM), ARRM);
        step(&mut mcu, 20);
        assert_eq!((count(&mut mcu), flags(&mut mcu) & UE), (0, UE));
        LPTIM1.set(&mut mcu, reg::ICR, UE | ARRM);
    }
}

/// RM0456 rev 7 section 58.4.8 and figure 740: in set-once mode "the counter is
/// only started once following the first trigger, and any subsequent trigger
/// event is discarded".
#[test]
fn set_once_mode_takes_the_first_trigger_only() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    started(&mut mcu, RISING | WAVE, SNGSTRT);
    pulses(&mut mcu, etr, 1, 60);
    let net = LPTIM1.output(&mcu, 0);
    assert_eq!((count(&mut mcu), mcu.nets().level(net)), (0, Level::High));
    LPTIM1.set(&mut mcu, reg::ICR, EXTTRIG | ARRM);
    pulses(&mut mcu, etr, 2, 5);
    assert_eq!((count(&mut mcu), flags(&mut mcu) & (EXTTRIG | ARRM)), (0, 0));
}

/// RM0456 rev 7 section 58.4.8: the mode changes "on the fly", also of a
/// counter that a trigger started.
#[test]
fn a_triggered_one_shot_changes_to_continuous_counting() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    started(&mut mcu, RISING, SNGSTRT);
    pulses(&mut mcu, etr, 1, 5);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 100);
    assert_eq!(count(&mut mcu), 7);
}

/// The mode that changes while the counter runs is that of the next trigger's
/// start too.
#[test]
fn a_changed_mode_holds_for_the_next_trigger() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    started(&mut mcu, RISING, CNTSTRT);
    pulses(&mut mcu, etr, 1, 5);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
    for _ in 0..2 {
        step(&mut mcu, 150);
        assert_eq!(count(&mut mcu), 0);
        pulses(&mut mcu, etr, 1, 5);
        assert_eq!(count(&mut mcu), 7);
    }
}

/// With TIMOUT a trigger restarts the one cycle of set-once mode while that
/// runs, and nothing after it.
#[test]
fn a_timeout_restarts_a_set_once_cycle() {
    let mut mcu = asleep();
    let etr = etr(&mut mcu);
    started(&mut mcu, RISING | WAVE | TIMOUT, SNGSTRT);
    pulses(&mut mcu, etr, 3, 20);
    assert_eq!(count(&mut mcu), 37);
    step(&mut mcu, 100);
    pulses(&mut mcu, etr, 1, 5);
    assert_eq!(count(&mut mcu), 0);
}

/// RM0456 rev 7 section 58.7.11: clearing ENABLE disables the LPTIM, so that a
/// start under way, or one that waits for a trigger, is forgotten.
#[test]
fn a_disabled_lptim_forgets_its_trigger() {
    for (cycles, cfgr) in [(1, 0), (0, 0), (150, WAVE)] {
        let mut mcu = asleep();
        let etr = etr(&mut mcu);
        started(&mut mcu, RISING | cfgr, SNGSTRT);
        if cycles > 0 {
            put(&mut mcu, etr, true);
            step(&mut mcu, cycles);
        }
        LPTIM1.set(&mut mcu, reg::CR, 0);
        put(&mut mcu, etr, false);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE);
        step(&mut mcu, 10);
        pulses(&mut mcu, etr, 1, 5);
        assert_eq!(count(&mut mcu), 0, "{cycles}");
        // And it starts again as after a reset.
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
        step(&mut mcu, 3);
        pulses(&mut mcu, etr, 1, 5);
        assert_eq!(count(&mut mcu), 7, "{cycles}");
    }
}

/// LPTIM2 on PCLK1 samples a change between two edges of HCLK at the next, as
/// it does one that falls on an edge. PC3 is LPTIM2_ETR (DS14216 rev 5 table
/// 28).
#[test]
fn pclk1_samples_a_trigger_between_two_of_its_edges() {
    let mut mcu = asleep();
    let etr = pin(&mut mcu, "PC3", 14);
    LPTIM2.prepare(&mut mcu, RISING, &[(reg::ARR, 99)]);
    let start = mcu.time_of_cycle(mcu.cycles());
    mcu.advance_to(start + Time::from_ns(100)).unwrap();
    put(&mut mcu, etr, true);
    mcu.advance_to(start + Time::from_ns(250)).unwrap();
    assert_eq!(LPTIM2.read(&mut mcu, reg::ISR), EXTTRIG);
}

/// RM0456 rev 7 section 58.7.10, TRGFLT: a level "must be stable for at least"
/// 2, 4 or 8 clock periods, while with 00 "any trigger active level change is
/// considered as a valid trigger".
#[test]
fn the_trigger_filter_takes_a_level_after_samples_in_a_row() {
    for (trgflt, samples) in [(0, 1), (1, 2), (2, 4), (3, 8)] {
        let mut mcu = asleep();
        let etr = etr(&mut mcu);
        started(&mut mcu, RISING | trgflt << 6, CNTSTRT);
        if samples > 1 {
            pulses(&mut mcu, etr, 1, samples - 1);
            step(&mut mcu, 20);
            assert_eq!(flags(&mut mcu), 0, "{samples}");
        }
        put(&mut mcu, etr, true);
        step(&mut mcu, samples - 1);
        assert_eq!(flags(&mut mcu), 0, "{samples}");
        step(&mut mcu, 1);
        assert_eq!(flags(&mut mcu), EXTTRIG, "{samples}");
        step(&mut mcu, 5);
        assert_eq!(count(&mut mcu), 3, "{samples}");
    }
}

/// RM0456 rev 7 section 58.7.10, TRGFLT = 00: a pulse shorter than a period of
/// the kernel clock is a trigger too, here of the LSI.
#[test]
fn a_short_trigger_counts_without_a_filter() {
    let mut mcu = asleep();
    lse_start(&mut mcu);
    lsi_start(&mut mcu);
    mcu.write(RCC + 0xE8, Size::Word, 0b01 << 10).unwrap();
    let etr = etr(&mut mcu);
    LPTIM1.prepare(&mut mcu, RISING, &[(reg::ARR, 99)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    pass(&mut mcu, Time::from_us(200));
    pulses(&mut mcu, etr, 1, 2);
    pass(&mut mcu, Time::from_ms(1));
    // 32 periods, of which the detection and the start take 3.
    assert!((28..=30).contains(&count(&mut mcu)));
}

/// RM0456 rev 7 table 604: `gpdma_ch0_tc` is LPTIM2's trigger 4, and
/// `lpdma_ch1_tc` LPTIM3's.
#[test]
fn the_end_of_a_dma_transfer_is_a_trigger() {
    // RCC_AHB1ENR and RCC_AHB3ENR, sections 11.8.29 and 11.8.32, and the bases
    // of table 6.
    let gpdma = (RCC + 0x88, 1 << 0, 0x4002_0000);
    let lpdma = (RCC + 0x94, 1 << 9, 0x4602_5080);
    for (lptim, (enr, bit, base)) in [(LPTIM2, gpdma), (LPTIM3, lpdma)] {
        let mut mcu = asleep();
        let old = mcu.read(enr, Size::Word).unwrap();
        mcu.write(enr, Size::Word, old | bit).unwrap();
        lptim.prepare(&mut mcu, RISING | 4 << 13, &[(reg::ARR, 999)]);
        lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 20);
        assert_eq!(lptim.read(&mut mcu, reg::CNT), 0);
        for (offset, value) in [
            (dma::reg::TR2, dma::SWREQ),
            (dma::reg::BR1, 4),
            (dma::reg::SAR, 0x2800_0000),
            (dma::reg::DAR, 0x2800_0010),
            (dma::reg::CR, dma::EN),
        ] {
            mcu.write(base + offset, Size::Word, value).unwrap();
        }
        step(&mut mcu, 100);
        assert_eq!(lptim.read(&mut mcu, reg::ISR) & EXTTRIG, EXTTRIG, "{}", lptim.name);
        assert!((60..100).contains(&lptim.read(&mut mcu, reg::CNT)));
    }
}

/// RM0456 rev 7 tables 604 and 607: COMP2 is trigger 7 of each LPTIM, and
/// source 2 of input capture 1 of LPTIM1 to LPTIM3.
#[test]
fn comp2_triggers_and_is_captured() {
    for lptim in ALL {
        let name = lptim.name;
        let mut mcu = asleep_on(stm32u585::device());
        lptim.prepare(&mut mcu, RISING | 7 << 13, &[(reg::ARR, 99)]);
        lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 10);
        assert_eq!(lptim.read(&mut mcu, reg::CNT), 0, "{name}");
        output_set_of(&mut mcu, 2, true);
        step(&mut mcu, 30);
        assert_eq!(lptim.read(&mut mcu, reg::CNT), 27, "{name}");
        if name == "LPTIM4" {
            continue;
        }

        let mut mcu = asleep_on(stm32u585::device());
        lptim.prepare(&mut mcu, 0, &[]);
        step(&mut mcu, 3);
        lptim.set(&mut mcu, reg::CCMR1, 0);
        lptim.set(&mut mcu, reg::CFGR2, 2 << 16);
        step(&mut mcu, 10);
        lptim.set(&mut mcu, reg::CCMR1, CC1SEL | CC1E);
        step(&mut mcu, 10);
        assert_eq!(lptim.read(&mut mcu, reg::ISR) & CC1IF, 0, "{name}");
        output_set_of(&mut mcu, 2, true);
        step(&mut mcu, 10);
        assert_eq!(lptim.read(&mut mcu, reg::ISR) & CC1IF, CC1IF, "{name}");
    }
}

/// RM0456 rev 7 tables 605 and 606: COMP1 is source 1 of Input1, and COMP2 of
/// Input2, of LPTIM1 and LPTIM2, whose encoder they turn.
#[test]
fn the_two_comparators_turn_an_encoder() {
    for lptim in &ALL[..2] {
        let mut mcu = asleep_on(stm32u585::device());
        lptim.prepare(&mut mcu, 0, &[(reg::ARR, 99)]);
        step(&mut mcu, 3);
        lptim.set(&mut mcu, reg::CR, 0);
        step(&mut mcu, 10);
        lptim.set(&mut mcu, reg::CFGR2, 1 << 4 | 1);
        lptim.set(&mut mcu, reg::CFGR, ENC | EITHER);
        lptim.set(&mut mcu, reg::CR, ENABLE);
        step(&mut mcu, 5);
        lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 10);
        for (number, high) in [(1, true), (2, true), (1, false), (2, false), (1, true)] {
            output_set_of(&mut mcu, number, high);
            step(&mut mcu, 5);
        }
        assert_eq!(lptim.read(&mut mcu, reg::CNT), 5, "{}", lptim.name);
    }
}

/// RM0456 rev 7 tables 604, 605 and 607: COMP1 is trigger 6 and source 1 of
/// Input1 of each LPTIM, and of input capture 1 of LPTIM1 to LPTIM3.
#[test]
fn comp1_triggers_clocks_and_is_captured() {
    for lptim in ALL {
        let name = lptim.name;
        let edges = |mcu: &mut Standalone| {
            for high in [true, false, true, false, true, false] {
                output_set(mcu, high);
                step(mcu, 5);
            }
        };
        let mut mcu = asleep();
        lptim.prepare(&mut mcu, RISING | 6 << 13, &[(reg::ARR, 99)]);
        lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 10);
        assert_eq!(lptim.read(&mut mcu, reg::CNT), 0, "{name}");
        edges(&mut mcu);
        assert_eq!(lptim.read(&mut mcu, reg::CNT), 27, "{name}");

        let mut mcu = asleep();
        lptim.prepare(&mut mcu, 0, &[(reg::ARR, 99)]);
        step(&mut mcu, 3);
        lptim.set(&mut mcu, reg::CR, 0);
        step(&mut mcu, 10);
        lptim.set(&mut mcu, reg::CFGR2, 1);
        lptim.set(&mut mcu, reg::CFGR, COUNTMODE);
        lptim.set(&mut mcu, reg::CR, ENABLE);
        step(&mut mcu, 5);
        lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 10);
        let before = lptim.read(&mut mcu, reg::CNT);
        edges(&mut mcu);
        assert_eq!(lptim.read(&mut mcu, reg::CNT) - before, 3, "{name}");
        if name == "LPTIM4" {
            continue;
        }

        let mut mcu = asleep();
        lptim.prepare(&mut mcu, 0, &[]);
        step(&mut mcu, 3);
        lptim.set(&mut mcu, reg::CCMR1, 0);
        lptim.set(&mut mcu, reg::CFGR2, 1 << 16);
        step(&mut mcu, 10);
        lptim.set(&mut mcu, reg::CCMR1, CC1SEL | CC1E);
        step(&mut mcu, 10);
        assert_eq!(lptim.read(&mut mcu, reg::ISR) & CC1IF, 0, "{name}");
        edges(&mut mcu);
        assert_eq!(lptim.read(&mut mcu, reg::ISR) & CC1IF, CC1IF, "{name}");
    }
}

/// RM0456 rev 7 tables 604 to 610: the sources without a model.
#[test]
fn a_source_without_a_model_is_refused_as_it_comes_to_use() {
    let trigger = "a trigger of an LPTIM that is reserved or from TAMP (LPTIM_CFGR TRIGSEL)";
    let input = "a reserved input of an LPTIM (LPTIM_CFGR2 IN1SEL, IN2SEL, IC1SEL and IC2SEL)";
    for lptim in ALL {
        let mut mcu = asleep();
        lptim.clock(&mut mcu, true).unwrap();
        for select in [3, 7].into_iter().skip(usize::from(lptim.name == "LPTIM4")) {
            lptim.set(&mut mcu, reg::CFGR, RISING | select << 13);
            lptim.refuses(&mut mcu, reg::CR, ENABLE, trigger);
        }
        lptim.set(&mut mcu, reg::CFGR, COUNTMODE);
        lptim.set(&mut mcu, reg::CFGR2, 2);
        lptim.refuses(&mut mcu, reg::CR, ENABLE, input);
    }
    for (lptim, select) in [(LPTIM1, 3), (LPTIM3, 1), (LPTIM3, 2), (LPTIM3, 3)] {
        let mut mcu = asleep();
        lptim.prepare(&mut mcu, 0, &[]);
        step(&mut mcu, 3);
        lptim.set(&mut mcu, reg::CCMR1, 0);
        lptim.set(&mut mcu, reg::CFGR2, select << 20);
        step(&mut mcu, 10);
        lptim.refuses(&mut mcu, reg::CCMR1, (CC1SEL | CC1E) << 16, input);
    }
}

/// RM0456 rev 7 tables 608 and 609: IC2SEL has channel 2 of LPTIM1 capture the
/// LSI or the LSE, and that of LPTIM2 the HSI16 over 256, the MSIS over 1024 or
/// over 4. The kernel clocks are the MSIK and PCLK1, both at 4 MHz.
#[test]
fn ic2sel_has_channel_2_capture_a_clock() {
    let mut mcu = with_all_clocks();
    // TIMICSEL.
    mcu.write(RCC + 0xE0, Size::Word, 0b100 << 29).unwrap();
    for (lptim, rows) in
        [(LPTIM1, [(1, 125), (2, 122)].as_slice()), (LPTIM2, &[(1, 64), (2, 1024), (3, 4)])]
    {
        lptim.prepare(&mut mcu, 0, &[(reg::ARR, 0xFFFF)]);
        pass(&mut mcu, Time::from_us(10));
        for ccmr1 in [0, CC1SEL << 16] {
            lptim.set(&mut mcu, reg::CCMR1, ccmr1);
            pass(&mut mcu, Time::from_us(10));
        }
        lptim.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        for &(select, cycles) in rows {
            pass(&mut mcu, Time::from_us(10));
            lptim.set(&mut mcu, reg::CFGR2, select << 20);
            lptim.set(&mut mcu, reg::CCMR1, (CC1SEL | CC1E) << 16);
            pass(&mut mcu, Time::from_ms(1));
            let mut captures = vec![lptim.read(&mut mcu, reg::CCR2)];
            while captures.len() < 3 {
                pass(&mut mcu, Time::from_ns(250));
                let last = lptim.read(&mut mcu, reg::CCR2);
                if *captures.last().unwrap() != last {
                    captures.push(last);
                }
            }
            let found = captures[2].wrapping_sub(captures[1]) & 0xFFFF;
            // The LSE has 122.07 cycles.
            let jitter = u32::from(cycles == 122);
            assert!(
                (cycles..=cycles + jitter).contains(&found),
                "{} {select}: {found}",
                lptim.name
            );
            lptim.set(&mut mcu, reg::CCMR1, CC1SEL << 16);
        }
    }
}

/// A clock that is off is at a level nobody knows.
#[test]
fn a_capture_of_a_clock_that_is_off_is_a_finding() {
    let mut mcu = asleep();
    LPTIM1.prepare(&mut mcu, 0, &[]);
    step(&mut mcu, 3);
    LPTIM1.set(&mut mcu, reg::CCMR1, 0);
    LPTIM1.set(&mut mcu, reg::CFGR2, 1 << 20);
    step(&mut mcu, 10);
    let fault = LPTIM1.write(&mut mcu, reg::CCMR1, (CC1SEL | CC1E) << 16).unwrap_err().to_string();
    assert!(fault.contains("RCC_LSI") && fault.contains("an LPTIM input"), "{fault}");
}

/// A floating trigger input is a finding, as it is at any input that the
/// firmware uses.
#[test]
fn a_floating_input_is_a_finding() {
    let mut mcu = asleep();
    alternate(&mut mcu, "PB6", 1);
    LPTIM1.prepare(&mut mcu, 0, &[]);
    LPTIM1.set(&mut mcu, reg::CR, 0);
    LPTIM1.set(&mut mcu, reg::CFGR, RISING);
    let fault = LPTIM1.write(&mut mcu, reg::CR, ENABLE).unwrap_err().to_string();
    assert!(fault.contains("an LPTIM input"), "{fault}");
}

// ---- counting Input1 ----

/// RM0456 rev 7 section 58.4.12: with COUNTMODE set the counter counts Input1's
/// "rising edge, falling edge or both edges depending on the value written to
/// the CKPOL[1:0] bits".
#[test]
fn countmode_counts_the_edges_of_input1() {
    for (ckpol, per_pulse) in [(0, 1), (DOWNWARD, 1), (EITHER, 2)] {
        let mut mcu = asleep();
        let in1 = in1(&mut mcu);
        started(&mut mcu, COUNTMODE | ckpol, CNTSTRT);
        step(&mut mcu, 20);
        assert_eq!(count(&mut mcu), 0);
        put(&mut mcu, in1, true);
        step(&mut mcu, 1);
        assert_eq!(count(&mut mcu), u32::from(ckpol != DOWNWARD));
        put(&mut mcu, in1, false);
        step(&mut mcu, 1);
        assert_eq!(count(&mut mcu), per_pulse);
        pulses(&mut mcu, in1, 9, 3);
        assert_eq!(count(&mut mcu), 10 * per_pulse);
    }
}

/// RM0456 rev 7 sections 58.4.16 and 58.4.19: the matches, the output and the
/// update event are those of the counter, one count after CNT has the value.
#[test]
fn the_flags_and_the_output_follow_the_count_of_input1() {
    let mut mcu = asleep();
    let in1 = in1(&mut mcu);
    LPTIM1.prepare(&mut mcu, COUNTMODE, &[(reg::ARR, 4), (reg::CCR1, 2), (reg::RCR, 1)]);
    LPTIM1.set(&mut mcu, reg::ICR, REPOK);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 3);
    let net = LPTIM1.output(&mcu, 0);
    LPTIM1.set(&mut mcu, reg::ICR, CC2IF);
    for (cnt, set, level) in [
        (1, CC2IF, Level::Low),
        (2, 0, Level::Low),
        (3, CC1IF, Level::High),
        (4, 0, Level::High),
        (0, ARRM, Level::Low),
        (1, CC2IF, Level::Low),
        (2, 0, Level::Low),
        (3, CC1IF, Level::High),
        (4, 0, Level::High),
        (0, ARRM | UE, Level::Low),
    ] {
        pulses(&mut mcu, in1, 1, 2);
        assert_eq!((count(&mut mcu), flags(&mut mcu), mcu.nets().level(net)), (cnt, set, level));
        LPTIM1.set(&mut mcu, reg::ICR, set);
    }
}

/// RM0456 rev 7 section 58.4.10: in set-once mode the output stays high, also
/// of a counter that counts Input1.
#[test]
fn the_set_once_output_stays_high_as_input1_is_counted() {
    let mut mcu = asleep();
    let in1 = in1(&mut mcu);
    LPTIM1.prepare(&mut mcu, COUNTMODE | WAVE, &[(reg::ARR, 4), (reg::CCR1, 2)]);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 3);
    let net = LPTIM1.output(&mcu, 0);
    pulses(&mut mcu, in1, 2, 2);
    assert_eq!(mcu.nets().level(net), Level::Low);
    for _ in 0..9 {
        pulses(&mut mcu, in1, 1, 2);
        assert_eq!(mcu.nets().level(net), Level::High);
    }
}

/// A new LPTIM_CCRx without PRELOAD changes the output at once also between the
/// edges of Input1 (RM0456 rev 7 section 58.4.19), and COUNTRST resets the
/// count.
#[test]
fn the_registers_act_between_the_edges_of_input1() {
    let mut mcu = asleep();
    let in1 = in1(&mut mcu);
    started(&mut mcu, COUNTMODE, CNTSTRT);
    pulses(&mut mcu, in1, 5, 2);
    let net = LPTIM1.output(&mcu, 0);
    assert_eq!(mcu.nets().level(net), Level::Low);
    LPTIM1.set(&mut mcu, reg::CCR1, 4);
    step(&mut mcu, 3);
    assert_eq!(mcu.nets().level(net), Level::High);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | COUNTRST);
    step(&mut mcu, 3);
    assert_eq!((count(&mut mcu), mcu.nets().level(net)), (0, Level::Low));
}

/// RM0456 rev 7 section 58.4.12: "The LPTIM external Input1 is sampled with the
/// internal clock", so that a pulse between two samples is not seen. Section
/// 58.7.10, CKFLT: a filter wants 2, 4 or 8 samples in a row.
#[test]
fn input1_is_sampled_and_filtered() {
    for (ckflt, samples) in [(1, 2), (2, 4), (3, 8)] {
        let mut mcu = asleep();
        let in1 = in1(&mut mcu);
        started(&mut mcu, COUNTMODE | ckflt << 3, CNTSTRT);
        pulses(&mut mcu, in1, 5, samples - 1);
        step(&mut mcu, 10);
        assert_eq!(count(&mut mcu), 0, "{samples}");
        put(&mut mcu, in1, true);
        step(&mut mcu, samples - 1);
        assert_eq!(count(&mut mcu), 0, "{samples}");
        step(&mut mcu, 1);
        assert_eq!(count(&mut mcu), 1, "{samples}");
    }
    let mut mcu = asleep();
    let in1 = in1(&mut mcu);
    started(&mut mcu, COUNTMODE, CNTSTRT);
    let start = mcu.time_of_cycle(mcu.cycles());
    put(&mut mcu, in1, true);
    mcu.advance_to(start + Time::from_ns(100)).unwrap();
    put(&mut mcu, in1, false);
    mcu.advance_to(start + Time::from_us(1)).unwrap();
    assert_eq!(count(&mut mcu), 0);
}

/// RM0456 rev 7 section 58.4.12: clocked by Input1 "the first five active edges
/// on the LPTIM external Input1 (after LPTIM is enable) are lost", and no
/// internal clock is needed. A write of a register arrives with those edges.
#[test]
fn clocked_by_input1_the_first_five_edges_are_lost() {
    for ckpol in [0, DOWNWARD] {
        let mut mcu = asleep();
        // The LSI, which is off.
        mcu.write(RCC + 0xE8, Size::Word, 0b01 << 10).unwrap();
        let in1 = in1(&mut mcu);
        LPTIM1.clock(&mut mcu, true).unwrap();
        LPTIM1.set(&mut mcu, reg::CFGR, CKSEL | ckpol);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE);
        LPTIM1.set(&mut mcu, reg::ARR, 9);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 100);
        pulses(&mut mcu, in1, 4, 3);
        assert_eq!((count(&mut mcu), flags(&mut mcu)), (0, 0));
        pulses(&mut mcu, in1, 1, 3);
        assert_eq!((count(&mut mcu), flags(&mut mcu)), (0, ARROK));
        for edges in 1..=9 {
            pulses(&mut mcu, in1, 1, 3);
            assert_eq!(count(&mut mcu), edges);
        }
        pulses(&mut mcu, in1, 1, 3);
        assert_eq!((count(&mut mcu), flags(&mut mcu) & ARRM), (0, ARRM));
    }
}

/// Clocked by Input1, a trigger is sampled by the next of its edges, also if
/// both change within one cycle of HCLK.
#[test]
fn an_edge_of_input1_samples_the_trigger_before_it() {
    for (trigger_first, detected) in [(true, EXTTRIG), (false, 0)] {
        let mut mcu = asleep();
        let (in1, etr) = (in1(&mut mcu), etr(&mut mcu));
        LPTIM1.clock(&mut mcu, true).unwrap();
        LPTIM1.set(&mut mcu, reg::CFGR, CKSEL | RISING);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE);
        let start = mcu.time_of_cycle(mcu.cycles());
        let (first, second) = if trigger_first { (etr, in1) } else { (in1, etr) };
        mcu.advance_to(start + Time::from_ns(50)).unwrap();
        put(&mut mcu, first, true);
        mcu.advance_to(start + Time::from_ns(100)).unwrap();
        put(&mut mcu, second, true);
        mcu.advance_to(start + Time::from_us(1)).unwrap();
        assert_eq!(flags(&mut mcu), detected);
    }
}

/// RM0456 rev 7 section 58.4.6: the prescaler divides Input1 as it does any
/// clock of the counter.
#[test]
fn the_prescaler_divides_input1() {
    let mut mcu = asleep();
    let in1 = in1(&mut mcu);
    LPTIM1.clock(&mut mcu, true).unwrap();
    LPTIM1.set(&mut mcu, reg::CFGR, CKSEL | 1 << 9);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE);
    LPTIM1.set(&mut mcu, reg::ARR, 9);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    pulses(&mut mcu, in1, 7, 1);
    assert_eq!((count(&mut mcu), flags(&mut mcu)), (0, ARROK));
    pulses(&mut mcu, in1, 7, 1);
    assert_eq!(count(&mut mcu), 3);
}

/// RM0456 rev 7 section 58.7.17: LPTIM_CCMR1 takes another write "PRESC × 3"
/// cycles of the kernel clock after the last, here edges of Input1.
#[test]
fn ccmr1_waits_for_the_edges_of_input1() {
    let mut mcu = asleep();
    let in1 = in1(&mut mcu);
    LPTIM1.clock(&mut mcu, true).unwrap();
    LPTIM1.set(&mut mcu, reg::CFGR, CKSEL);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1E);
    pulses(&mut mcu, in1, 2, 100);
    mcu.sim.allow(FindingKind::Busy);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1E);
    assert_eq!(busy(&mcu), 1);
    pulses(&mut mcu, in1, 3, 100);
    LPTIM1.set(&mut mcu, reg::CCMR1, 0);
    // Enabled again, there is no write to wait for.
    LPTIM1.set(&mut mcu, reg::CR, 0);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1E);
    assert_eq!(busy(&mcu), 1);
}

/// RM0456 rev 7 sections 58.4.4, 58.4.5, 58.4.12 and 58.4.15: the modes that do
/// not go together, or that the model does not have.
#[test]
fn modes_that_do_not_go_together_are_refused() {
    let presc = "an LPTIM counting the edges of its inputs with a prescaler (LPTIM_CFGR PRESC)";
    let filter = "the digital filter of an input of an LPTIM clocked through Input1 (LPTIM_CFGR \
                  CKSEL)";
    let encoder = "the LPTIM encoder mode with LPTIM_CFGR's CKSEL or COUNTMODE";
    let both = "an LPTIM clocked by both edges of Input1 (LPTIM_CFGR CKSEL and CKPOL)";
    let mut mcu = asleep();
    let _inputs = (in1(&mut mcu), in2(&mut mcu));
    LPTIM1.clock(&mut mcu, true).unwrap();
    for (cfgr, what) in [
        (COUNTMODE | 1 << 9, presc),
        (ENC | 1 << 9, presc),
        (CKSEL | 1 << 3, filter),
        (CKSEL | RISING | 1 << 6, filter),
        (ENC | CKSEL, encoder),
        (ENC | COUNTMODE, encoder),
        (CKSEL | EITHER, both),
    ] {
        LPTIM1.set(&mut mcu, reg::CFGR, cfgr);
        LPTIM1.refuses(&mut mcu, reg::CR, ENABLE, what);
    }
    LPTIM1.set(&mut mcu, reg::CFGR, ENC);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE);
    let what = "the LPTIM encoder mode in one-shot mode (LPTIM_CR SNGSTRT)";
    LPTIM1.refuses(&mut mcu, reg::CR, ENABLE | SNGSTRT, what);
}

/// The gate of an LPTIM may not close while it uses an input.
#[test]
fn an_lptim_that_uses_an_input_keeps_its_clock() {
    let mut mcu = asleep();
    let pin = pin(&mut mcu, "PB1", 14);
    LPTIM2.prepare(&mut mcu, COUNTMODE, &[]);
    pulses(&mut mcu, pin, 1, 5);
    let what = "stopping the clock of an enabled LPTIM that uses an input";
    assert_eq!(LPTIM2.clock(&mut mcu, false), refusal(what));
    LPTIM2.set(&mut mcu, reg::CR, 0);
    LPTIM2.clock(&mut mcu, false).unwrap();
}

// ---- the encoder ----

/// What an edge on an input does to the count by RM0456 rev 7 table 612, by
/// CKPOL: whether it is on Input1, whether it rises, and the level of the
/// other input.
fn table_612(ckpol: u32, on_input1: bool, rises: bool, other: bool) -> i32 {
    let counted = match ckpol {
        0 => rises,
        DOWNWARD => !rises,
        _ => true,
    };
    let up = match (on_input1, rises, other) {
        (true, true, high) | (false, false, high) => !high,
        (true, false, high) | (false, true, high) => high,
    };
    match (counted, up) {
        (false, _) => 0,
        (true, true) => 1,
        (true, false) => -1,
    }
}

/// RM0456 rev 7 table 612, for each of its rows and columns.
#[test]
fn the_encoder_counts_by_table_612() {
    for ckpol in [0, DOWNWARD, EITHER] {
        for on_input1 in [true, false] {
            for rises in [true, false] {
                for other in [true, false] {
                    let mut mcu = asleep();
                    let (in1, in2) = (in1(&mut mcu), in2(&mut mcu));
                    let (moves, stays) = if on_input1 { (in1, in2) } else { (in2, in1) };
                    put(&mut mcu, moves, !rises);
                    put(&mut mcu, stays, other);
                    started(&mut mcu, ENC | ckpol, CNTSTRT);
                    put(&mut mcu, moves, rises);
                    step(&mut mcu, 1);
                    let by = table_612(ckpol, on_input1, rises, other);
                    let expected = [99, 0, 1][(by + 1) as usize];
                    let what = format!("{ckpol} {on_input1} {rises} {other}");
                    assert_eq!(count(&mut mcu), expected, "{what}");
                    assert_eq!(flags(&mut mcu) & (UP | DOWN), if by < 0 { DOWN } else { 0 });
                }
            }
        }
    }
}

/// RM0456 rev 7 section 58.4.15: "the counter just counts continuously between
/// 0 and the auto-reload value", either way, and UP and DOWN tell of a change
/// of the direction.
#[test]
fn the_encoder_follows_a_turn_both_ways_past_zero() {
    let mut mcu = asleep();
    let (in1, in2) = (in1(&mut mcu), in2(&mut mcu));
    started(&mut mcu, ENC | EITHER, CNTSTRT);
    let turn = |mcu: &mut Standalone, quarters: std::ops::Range<i32>, by: i32| {
        for quarter in quarters {
            let phase = (quarter * by).rem_euclid(4);
            put(mcu, in1, phase == 1 || phase == 2);
            put(mcu, in2, phase == 2 || phase == 3);
            step(mcu, 4);
        }
    };
    turn(&mut mcu, 1..99, 1);
    assert_eq!((count(&mut mcu), flags(&mut mcu) & (UP | DOWN | ARRM)), (98, 0));
    turn(&mut mcu, 99..105, 1);
    assert_eq!((count(&mut mcu), flags(&mut mcu) & (UP | DOWN | ARRM)), (4, ARRM));
    // At phase 0, the way back.
    turn(&mut mcu, 1..7, -1);
    assert_eq!((count(&mut mcu), flags(&mut mcu) & (UP | DOWN)), (98, DOWN));
    LPTIM1.set(&mut mcu, reg::ICR, DOWN | ARRM);
    turn(&mut mcu, -1..2, 1);
    assert_eq!((count(&mut mcu), flags(&mut mcu) & (UP | DOWN)), (1, UP));
}

/// Enabled again, the encoder counts up at first, as after a reset.
#[test]
fn a_disabled_encoder_forgets_its_direction() {
    let mut mcu = asleep();
    let (_, in2) = (in1(&mut mcu), in2(&mut mcu));
    started(&mut mcu, ENC | EITHER, CNTSTRT);
    for _ in 0..2 {
        put(&mut mcu, in2, true);
        step(&mut mcu, 2);
        assert_eq!((count(&mut mcu), flags(&mut mcu) & (UP | DOWN)), (99, DOWN));
        LPTIM1.set(&mut mcu, reg::CR, 0);
        LPTIM1.set(&mut mcu, reg::ICR, DOWN);
        put(&mut mcu, in2, false);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE);
        step(&mut mcu, 10);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 3);
    }
}

/// An update event of the encoder at 0, going down, is not in RM0456 rev 7, nor
/// is what both inputs do that change at once, as table 612 assumes that they
/// "do not switch at the same time".
#[test]
fn what_the_manual_leaves_open_of_the_encoder_is_refused() {
    let mut mcu = asleep();
    let (in1, in2) = (in1(&mut mcu), in2(&mut mcu));
    started(&mut mcu, ENC | EITHER, CNTSTRT);
    put(&mut mcu, in1, true);
    put(&mut mcu, in2, true);
    let what = "Input1 and Input2 of an LPTIM's encoder changing at one edge of its kernel \
                clock, which gives no direction";
    let until = mcu.sim.now() + Time::from_us(5);
    assert_eq!(mcu.advance_to(until).map(|_| ()), refusal_of("LPTIM1", what));

    let what = "the update event of an LPTIM whose encoder counts down from 0 (UEIE, LPTIM_RCR \
                and PRELOAD)";
    for (cfgr, offset, value) in
        [(0, reg::DIER, UE), (0, reg::RCR, 1), (PRELOAD, reg::ARR, 8), (PRELOAD, reg::CCR1, 1)]
    {
        let mut mcu = asleep();
        let (_, in2) = (self::in1(&mut mcu), self::in2(&mut mcu));
        LPTIM1.prepare(&mut mcu, ENC | EITHER | cfgr, &[(reg::ARR, 9)]);
        if offset == reg::RCR {
            LPTIM1.set(&mut mcu, offset, value);
            step(&mut mcu, 10);
        }
        LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
        step(&mut mcu, 3);
        if offset != reg::RCR {
            LPTIM1.set(&mut mcu, offset, value);
            step(&mut mcu, 10);
        }
        put(&mut mcu, in2, true);
        let until = mcu.sim.now() + Time::from_us(5);
        assert_eq!(mcu.advance_to(until).map(|_| ()), refusal_of("LPTIM1", what), "{offset:#x}");
    }
}

// ---- input capture ----

/// Both channels of an LPTIM as inputs.
const INPUTS: u32 = CC1SEL << 16 | CC1SEL;

/// LPTIM1 counting up to 999, with its channel 1, on PB2, an input that
/// captures as `ccmr` says. CCxE is set last, after the counter has started
/// (section 58.4.18). Channel 2 is an input too, and does not capture.
pub(super) fn capture(mcu: &mut Standalone, cfgr: u32, ccmr: u32) -> DriverId {
    let ch1 = pin(mcu, "PB2", 1);
    let ccmr = INPUTS | ccmr;
    LPTIM1.clock(mcu, true).unwrap();
    LPTIM1.set(mcu, reg::CFGR, cfgr);
    LPTIM1.set(mcu, reg::CCMR1, ccmr);
    LPTIM1.set(mcu, reg::CR, ENABLE);
    LPTIM1.set(mcu, reg::ARR, 999);
    step(mcu, 1000);
    LPTIM1.set(mcu, reg::ICR, ARROK);
    LPTIM1.set(mcu, reg::CR, ENABLE | CNTSTRT);
    step(mcu, 3);
    LPTIM1.set(mcu, reg::CCMR1, ccmr | CC1E);
    ch1
}

/// RM0456 rev 7 table 613: the captured value is the counter's at the edge plus
/// an offset by PRESC and ICxF.
#[test]
fn a_capture_has_the_latency_of_table_613() {
    let table = [
        [2, 7, 9, 13],
        [3, 5, 6, 8],
        [2, 3, 4, 5],
        [2, 2, 3, 3],
        [2, 2, 2, 2],
        [2, 2, 2, 2],
        [2, 2, 2, 2],
        [2, 2, 2, 2],
    ];
    for (presc, row) in table.into_iter().enumerate() {
        for (filter, offset) in row.into_iter().enumerate() {
            let mut mcu = asleep();
            let ch1 = capture(&mut mcu, (presc as u32) << 9, (filter as u32) << 12);
            let prescaler = 1 << presc;
            // Somewhere within a count.
            step(&mut mcu, 20 * prescaler + prescaler / 2);
            let at = count(&mut mcu);
            assert_eq!(at, 20);
            put(&mut mcu, ch1, true);
            let left = offset * prescaler - prescaler / 2;
            step(&mut mcu, left - 1);
            assert_eq!(flags(&mut mcu) & CC1IF, 0, "{presc} {filter}");
            step(&mut mcu, 1);
            assert_eq!(flags(&mut mcu), CC1IF, "{presc} {filter}");
            let captured = LPTIM1.read(&mut mcu, reg::CCR1);
            assert_eq!(u64::from(captured), u64::from(at) + offset, "{presc} {filter}");
        }
    }
}

/// RM0456 rev 7 section 58.7.17, CCxP for an input: 00 for rising edges, 01 for
/// falling ones and 11 for both. ICxPSC captures "once every 2 events", 4 or 8.
#[test]
fn a_capture_takes_the_edges_that_ccmr1_selects() {
    let fall = 0b01 << 2;
    let both = 0b11 << 2;
    for (ccmr, captured) in [
        (0, vec![0, 2, 4, 6, 8, 10, 12, 14]),
        (fall, vec![1, 3, 5, 7, 9, 11, 13, 15]),
        (both, (0..16).collect()),
        (1 << 8, vec![2, 6, 10, 14]),
        (2 << 8, vec![6, 14]),
        (3 << 8, vec![14]),
    ] {
        let mut mcu = asleep();
        let ch1 = capture(&mut mcu, 0, ccmr);
        let mut found = Vec::new();
        for edge in 0..16 {
            put(&mut mcu, ch1, edge % 2 == 0);
            let at = count(&mut mcu);
            step(&mut mcu, 10);
            if flags(&mut mcu) & CC1IF != 0 {
                assert_eq!(LPTIM1.read(&mut mcu, reg::CCR1), at + 2);
                found.push(edge);
            }
        }
        assert_eq!(found, captured, "{ccmr:#x}");
    }
}

/// RM0456 rev 7 section 58.4.18: "If a capture occurs while the CCxIF flag was
/// already high, then the over-capture flag CCxOF is set." Reading LPTIM_CCRx
/// clears CCxIF, and only the clear bit CCxOF.
#[test]
fn a_capture_over_an_unread_one_sets_ccxof() {
    let mut mcu = asleep();
    let ch1 = capture(&mut mcu, 0, 0);
    LPTIM1.set(&mut mcu, reg::DIER, CC1OF);
    step(&mut mcu, 3);
    LPTIM1.set(&mut mcu, reg::ICR, DIEROK);
    pulses(&mut mcu, ch1, 1, 10);
    assert_eq!((flags(&mut mcu), interrupts(&mut mcu)), (CC1IF, Lines::NONE));
    let at = count(&mut mcu);
    pulses(&mut mcu, ch1, 1, 10);
    assert_eq!((flags(&mut mcu), interrupts(&mut mcu)), (CC1IF | CC1OF, Lines::line(LPTIM1.irq)));
    assert_eq!(LPTIM1.read(&mut mcu, reg::CCR1), at + 2);
    assert_eq!(flags(&mut mcu), CC1OF);
    LPTIM1.set(&mut mcu, reg::ICR, CC1OF);
    assert_eq!(flags(&mut mcu), 0);
}

/// RM0456 rev 7 section 58.7.17: CCxE clear is "Capture disabled", CCxP = 10 is
/// reserved, and the other fields change only while CCxE is clear.
#[test]
fn a_channel_captures_only_while_ccxe_is_set() {
    let mut mcu = asleep();
    let ch1 = capture(&mut mcu, 0, 0);
    let what = "writing LPTIM_CCRx of a channel that captures its input";
    LPTIM1.refuses(&mut mcu, reg::CCR1, 1, what);
    step(&mut mcu, 3);
    LPTIM1.set(&mut mcu, reg::CCMR1, INPUTS);
    step(&mut mcu, 3);
    pulses(&mut mcu, ch1, 2, 10);
    assert_eq!(flags(&mut mcu), 0);
    let what = "changing a channel between input and output (LPTIM_CCMR1 CCxSEL) while the \
                counter runs";
    LPTIM1.refuses(&mut mcu, reg::CCMR1, CC1SEL << 16, what);
    let what = "LPTIM_CCMR1 CCxP = 10 for an input, which is reserved";
    LPTIM1.refuses(&mut mcu, reg::CCMR1, INPUTS | 0b10 << 2, what);
}

/// The captured value is not one to compare with, whether the counter counts
/// its clock or Input1, and the output of a capturing channel is not driven.
#[test]
fn a_capturing_channel_compares_nothing() {
    for cfgr in [0, COUNTMODE] {
        let mut mcu = asleep();
        let in1 = in1(&mut mcu);
        let ch1 = capture(&mut mcu, cfgr, 0);
        pulses(&mut mcu, in1, 5, 1);
        let at = count(&mut mcu);
        pulses(&mut mcu, ch1, 1, 1);
        let captured = LPTIM1.read(&mut mcu, reg::CCR1);
        assert_eq!(captured, if cfgr == 0 { at + 2 } else { 5 });
        // Past the captured value in the next period too.
        pulses(&mut mcu, in1, 1010, 1);
        assert_eq!(flags(&mut mcu) & (CC1IF | ARRM), ARRM);
        assert_eq!(mcu.nets().level(LPTIM1.output(&mcu, 0)), Level::Floating);
    }
}

/// RM0456 rev 7 section 58.4.10 wants LPTIM_ARR above LPTIM_CCRx for the
/// waveforms only, not above a captured value.
#[test]
fn a_captured_value_may_be_above_arr() {
    let mut mcu = asleep();
    let ch1 = capture(&mut mcu, 0, 0);
    step(&mut mcu, 50);
    pulses(&mut mcu, ch1, 1, 5);
    LPTIM1.set(&mut mcu, reg::CR, 0);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE);
    LPTIM1.set(&mut mcu, reg::ARR, 9);
    step(&mut mcu, 10);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 6);
    assert_eq!((count(&mut mcu), LPTIM1.read(&mut mcu, reg::CCR1)), (3, 52));
}

/// ES0587 rev 6 section 2.12.2 is about the compare flags, which a capturing
/// channel does not have, whatever value it holds.
#[test]
fn a_capture_misses_no_compare_flag_of_a_one_shot() {
    let mut mcu = asleep();
    // PPRE3 divides by 16 (section 11.8.8).
    mcu.write(RCC + 0x24, Size::Word, 0b111 << 4).unwrap();
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 100), (reg::RCR, 1), (reg::DIER, CC1IF)]);
    LPTIM1.set(&mut mcu, reg::CR, 0);
    step(&mut mcu, 20);
    LPTIM1.set(&mut mcu, reg::CCMR1, 0);
    step(&mut mcu, 20);
    LPTIM1.set(&mut mcu, reg::CCMR1, INPUTS);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | SNGSTRT);
}

/// Clearing CCxE forgets the edges that ICxPSC has counted, and a capture under
/// way. So does ENABLE.
#[test]
fn a_capture_begins_anew_with_ccxe() {
    let mut mcu = asleep();
    let ch1 = capture(&mut mcu, 0, 1 << 8);
    pulses(&mut mcu, ch1, 1, 5);
    LPTIM1.set(&mut mcu, reg::CCMR1, INPUTS | 1 << 8);
    step(&mut mcu, 3);
    LPTIM1.set(&mut mcu, reg::CCMR1, INPUTS | 1 << 8 | CC1E);
    pulses(&mut mcu, ch1, 1, 5);
    assert_eq!(flags(&mut mcu), 0);
    put(&mut mcu, ch1, true);
    step(&mut mcu, 1);
    LPTIM1.set(&mut mcu, reg::CCMR1, INPUTS | 1 << 8);
    step(&mut mcu, 10);
    assert_eq!(flags(&mut mcu), 0);
    // The same with ENABLE.
    for edges in [1, 2] {
        LPTIM1.set(&mut mcu, reg::CCMR1, INPUTS | 1 << 8 | CC1E);
        put(&mut mcu, ch1, false);
        step(&mut mcu, 2);
        pulses(&mut mcu, ch1, edges - 1, 2);
        put(&mut mcu, ch1, true);
        step(&mut mcu, 1);
        LPTIM1.set(&mut mcu, reg::CR, 0);
        LPTIM1.set(&mut mcu, reg::CCMR1, INPUTS | 1 << 8 | CC1E);
        LPTIM1.set(&mut mcu, reg::CR, ENABLE);
        step(&mut mcu, 10);
        assert_eq!(flags(&mut mcu), 0);
    }
}

/// The other channel still gives its waveform, and channel 2 captures too:
/// LPTIM1_CH2 on PB4 (DS14216 rev 5 table 28), beside LPTIM1_CH1.
#[test]
fn channel_2_captures_while_channel_1_is_an_output() {
    let mut mcu = asleep();
    let ch2 = pin(&mut mcu, "PB4", 1);
    LPTIM1.prepare(&mut mcu, 0, &[(reg::ARR, 9), (reg::CCR1, 4)]);
    step(&mut mcu, 3);
    LPTIM1.set(&mut mcu, reg::CCMR1, 0);
    step(&mut mcu, 3);
    LPTIM1.set(&mut mcu, reg::CCMR1, CC1E | (CC1SEL | CC1E) << 16);
    let net = LPTIM1.output(&mcu, 0);
    LPTIM1.set(&mut mcu, reg::CR, ENABLE | CNTSTRT);
    step(&mut mcu, 6);
    put(&mut mcu, ch2, true);
    step(&mut mcu, 5);
    assert_eq!(LPTIM1.read(&mut mcu, reg::CCR2), 5);
    assert_eq!(flags(&mut mcu) & CC2IF, 0);
    assert_pwm(&mut mcu, net, Time::from_us(50), 5, 5);
}
