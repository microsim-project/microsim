//! What the counter's outputs do, a tick at a time. Section numbers are
//! DS40002204A's, and so are the figures.
//!
//! A string has the outputs at each tick, from the one that starts the counter:
//! `A` and `B` for the one that is on, `X` for both and `.` for none.

use super::*;

/// The compare values that most tests with two ramps use, with which a TCD
/// cycle is `..AAA..BB.`.
const TWO: [u16; 4] = [2, 5, 1, 3];

/// The same for four ramps: `..AAAA..BBB.`.
const FOUR: [u16; 4] = [2, 3, 1, 2];

/// The same for one ramp: `..AA..BBB.`.
const ONE: [u16; 4] = [2, 4, 6, 9];

fn values(compares: [u16; 4]) -> Values {
    Values { compares, ..Values::default() }
}

fn config(mode: Mode) -> Config {
    Config { mode, division: 1, inputs: [Setup::default(); 2] }
}

fn counter(mode: Mode, compares: [u16; 4]) -> Counter {
    Counter::new(config(mode), values(compares))
}

/// One whose input `input` does `action`.
fn with_input(mode: Mode, compares: [u16; 4], input: usize, action: Action) -> Counter {
    let mut config = config(mode);
    config.inputs[input].action = action;
    Counter::new(config, values(compares))
}

/// The outputs now.
fn outputs(counter: &Counter) -> char {
    let is_on = |output| counter.is_on(output) && !counter.is_stopped(output);
    match (is_on(0), is_on(1)) {
        (false, false) => '.',
        (true, false) => 'A',
        (false, true) => 'B',
        (true, true) => 'X',
    }
}

/// The outputs for `ticks`, from now on. The event of an input becomes active
/// or not right after the ticks in `events`, counted from now.
fn run(counter: &mut Counter, ticks: usize, events: &[(usize, usize, bool)]) -> String {
    let mut trace = String::new();
    for tick in 0..ticks {
        trace.push(outputs(counter));
        for &(_, input, is_active) in events.iter().filter(|&&(at, _, _)| at == tick) {
            counter.assert(input, is_active);
        }
        counter.tick().unwrap();
    }
    trace
}

/// The ticks of the next `count` ends of a TCD cycle, counted from now.
fn ends(counter: &mut Counter, count: usize) -> Vec<usize> {
    let ticks = (1..).filter(|_| counter.tick().unwrap().ended);
    ticks.take(count).collect()
}

// ---- waveforms ----

/// Section 22.3.3.2.1 and figure 22-3: a cycle is CMPBCLR + 1 counts.
#[test]
fn one_ramp_has_the_outputs_between_their_compare_values() {
    let mut counter = counter(Mode::OneRamp, ONE);
    assert_eq!(run(&mut counter, 20, &[]), "..AA..BBB...AA..BBB.");
    assert_eq!(ends(&mut counter, 3), [10, 20, 30]);
}

/// Section 22.3.3.2.1 and figure 22-4.
#[test]
fn one_ramp_can_have_overlapping_outputs() {
    assert_eq!(run(&mut counter(Mode::OneRamp, [4, 6, 2, 8]), 18, &[]), "..BBXXBB...BBXXBB.");
}

/// Section 22.3.3.2.1: "a match with CMPBCLR will always result in all outputs
/// being cleared". Values above it have no effect, and neither has a CMPACLR
/// below CMPASET.
#[test]
fn one_ramp_clears_all_outputs_at_cmpbclr() {
    assert_eq!(run(&mut counter(Mode::OneRamp, [4, 2, 9, 6]), 14, &[]), "....AA.....AA.");
    assert_eq!(run(&mut counter(Mode::OneRamp, [4, 9, 2, 6]), 14, &[]), "..BBXX...BBXX.");
}

/// Section 22.3.3.2.2 and figure 22-5: a cycle is CMPACLR + 1 + CMPBCLR + 1
/// counts.
#[test]
fn two_ramps_have_an_output_each() {
    let mut counter = counter(Mode::TwoRamp, TWO);
    assert_eq!(run(&mut counter, 20, &[]), "..AAA..BB...AAA..BB.");
    assert_eq!(ends(&mut counter, 2), [10, 20]);
}

/// Section 22.3.3.2.2: the counter "will never reach CMPASET/CMPBSET".
#[test]
fn two_ramps_have_no_output_with_the_set_above_the_clear() {
    assert_eq!(run(&mut counter(Mode::TwoRamp, [5, 2, 4, 4]), 16, &[]), "................");
}

/// Section 22.3.3.2.3 and figure 22-6: a cycle is CMPASET + 1 + CMPACLR + 1 +
/// CMPBSET + 1 + CMPBCLR + 1 counts.
#[test]
fn four_ramps_have_a_state_each() {
    let mut counter = counter(Mode::FourRamp, FOUR);
    assert_eq!(run(&mut counter, 24, &[]), "..AAAA..BBB...AAAA..BBB.");
    assert_eq!(ends(&mut counter, 2), [12, 24]);
}

/// Section 22.3.3.2.4 and figure 22-8: a cycle is 2 x CMPBCLR + 1 counts, and
/// in the first WOB starts with the count up.
#[test]
fn dual_slope_counts_down_and_up() {
    let mut counter = counter(Mode::DualSlope, [2, 0, 4, 6]);
    assert_eq!(run(&mut counter, 26, &[]), "....AAAA..BBBBB..AAAA..BBB");
    assert_eq!(ends(&mut counter, 2), [13, 26]);
}

/// Section 22.3.3.2.4: "the outputs will overlap if CMPASET > CMPBSET".
#[test]
fn dual_slope_can_have_overlapping_outputs() {
    let mut counter = counter(Mode::DualSlope, [3, 0, 2, 4]);
    run(&mut counter, 9, &[]);
    assert_eq!(run(&mut counter, 9, &[]), "BXAAAAXBB");
}

/// Section 22.3.2 and 22.5.1: CNTPRES divides the clock of the counter.
#[test]
fn the_prescaler_divides_the_counts() {
    let config = Config { division: 4, ..config(Mode::OneRamp) };
    let mut counter = Counter::new(config, values([1, 2, 3, 4]));
    assert_eq!(run(&mut counter, 20, &[]), "....AAAA....BBBB....");
    assert_eq!(ends(&mut counter, 2), [20, 40]);
}

/// Section 22.5.5: RESTART starts the counter from dead time A.
#[test]
fn a_restart_begins_at_dead_time_a() {
    let mut counter = counter(Mode::TwoRamp, TWO);
    assert_eq!(run(&mut counter, 8, &[]), "..AAA..B");
    counter.restart().unwrap();
    assert_eq!(run(&mut counter, 10, &[]), "..AAA..BB.");
}

/// The counter stops at the values of CMPx alone, so that it would run away.
#[test]
fn new_values_below_the_counter_fault() {
    let mut counter = counter(Mode::OneRamp, ONE);
    run(&mut counter, 7, &[]);
    counter.load(values([1, 2, 3, 7])).unwrap();
    let fault = counter.load(values([1, 2, 3, 5])).unwrap_err();
    assert!(fault.to_string().contains("beyond the compare value"), "{fault}");
}

// ---- dithering ----

/// Section 22.3.3.5 and table 22-7: a cycle in which the accumulator of 4 bits
/// overflows is that much longer.
#[test]
fn dithering_makes_some_cycles_longer() {
    let table = [(Mode::OneRamp, [1, 1, 0, 0]), (Mode::TwoRamp, [1, 2, 0, 0])];
    let table = table.into_iter().chain([(Mode::FourRamp, [1, 2, 1, 2])]);
    for (mode, additional) in table {
        for (select, additional) in additional.into_iter().enumerate() {
            let values = Values { dither_select: select as u8, dither: 4, ..values([2, 4, 6, 9]) };
            let mut counter = Counter::new(config(mode), values);
            let plain = ends(&mut self::counter(mode, [2, 4, 6, 9]), 1)[0];
            let ends = ends(&mut counter, 8);
            let first = ends[0];
            assert_eq!(first, plain, "{mode:?}");
            // 4, 8, 12 and then 16, which overflows.
            let lengths = ends.windows(2).map(|ends| ends[1] - ends[0] - plain);
            let expected = [0, 0, 0, additional, 0, 0, 0];
            assert_eq!(lengths.collect::<Vec<_>>(), expected, "{mode:?} with {select}");
        }
    }
}

/// Section 22.3.3.5: "compensation is reached by shortening the following
/// output state".
#[test]
fn dithering_of_a_dead_time_shortens_the_on_time_after_it() {
    let values = Values { dither_select: 3, dither: 15, ..values(ONE) };
    let mut counter = Counter::new(config(Mode::OneRamp), values);
    assert_eq!(run(&mut counter, 30, &[]), "..AA..BBB...AA..BBB....A...BB.");
}

// ---- the delay and the events ----

/// The events at each of the next `ticks`.
fn events(counter: &mut Counter, ticks: usize) -> Vec<u32> {
    let event = |_| {
        let events = counter.events();
        counter.tick().unwrap();
        events
    };
    (0..ticks).map(event).collect()
}

/// Section 22.3.4: CMPBCLR, CMPASET and CMPBSET are pulses at the counter's
/// match.
#[test]
fn the_compare_matches_are_events() {
    let mut counter = counter(Mode::OneRamp, [1, 2, 3, 4]);
    assert_eq!(events(&mut counter, 6), [0, 0b010, 0, 0b100, 0b001, 0]);
}

/// Section 22.3.4.1: the delay is DLYVAL cycles of its clock from the match
/// that DLYTRIG selects.
#[test]
fn the_programmable_event_comes_after_the_delay() {
    for (delay_trigger, at) in ONE.into_iter().enumerate() {
        let delay = Delay::Event;
        let values = Values { delay, delay_trigger, delay_ticks: 3, ..values(ONE) };
        let mut counter = Counter::new(config(Mode::OneRamp), values);
        let events = events(&mut counter, 20);
        let pulses = events.iter().enumerate().filter(|&(_, events)| events >> 3 != 0);
        let first = usize::from(at) + 3;
        let expected: Vec<_> = [first, first + 10].into_iter().filter(|&at| at < 20).collect();
        assert_eq!(pulses.map(|(at, _)| at).collect::<Vec<_>>(), expected);
    }
}

/// Section 22.3.3.4.1: input A is masked out for the delay, input B is not.
#[test]
fn blanking_masks_input_a_for_the_delay() {
    for (input, expected) in [(0, "..AAAAAA....."), (1, "..AA..BBB....")] {
        let blanked = Values {
            delay: Delay::Blanking,
            delay_trigger: ASET,
            delay_ticks: 3,
            ..values(if input == 0 { [2, 11, 12, 12] } else { [2, 4, 6, 12] })
        };
        let mut config = config(Mode::OneRamp);
        config.inputs[input].action = Action::Frequency;
        let mut counter = Counter::new(config, blanked);
        let at = if input == 0 { 2 } else { 6 };
        assert_eq!(run(&mut counter, 13, &[(at, input, true)]), expected);
    }
}

// ---- inputs ----

/// Section 22.3.3.4: "a delay of two/three clock cycles on the TCD synchronizer
/// clock between receiving the input event, processing it, and overriding the
/// outputs".
#[test]
fn an_input_takes_three_ticks() {
    let mut counter = with_input(Mode::OneRamp, [0, 9, 9, 9], 0, Action::Frequency);
    assert_eq!(run(&mut counter, 10, &[(3, 0, true)]), "AAAAAA....");
}

/// Section 22.3.3.4.2: the filter takes four cycles of the counter's clock
/// more, and does not pass a pulse that is shorter.
#[test]
fn the_filter_takes_four_counts() {
    let mut config = config(Mode::OneRamp);
    config.inputs[0] = Setup { action: Action::Frequency, is_filtered: true, ..config.inputs[0] };
    let values = values([0, 19, 19, 19]);
    let mut counter = Counter::new(config, values);
    let trace = run(&mut counter, 20, &[(1, 0, true), (4, 0, false), (6, 0, true)]);
    assert_eq!(trace, "AAAAAAAAAAAA........");
    // With the counter's prescaler, its cycles are longer.
    let mut counter = Counter::new(Config { division: 4, ..config }, values);
    let trace = run(&mut counter, 24, &[(0, 0, true)]);
    assert_eq!(trace, "AAAAAAAAAAAAAAAAAA......");
}

/// Section 22.3.3.4.3: "the outputs have direct override while the counter flow
/// will be changed when the event is synchronized".
#[test]
fn an_asynchronous_input_overrides_the_output_at_once() {
    let mut config = config(Mode::TwoRamp);
    config.inputs[0] =
        Setup { action: Action::JumpWait, is_asynchronous: true, ..config.inputs[0] };
    let mut counter = Counter::new(config, values([1, 9, 1, 3]));
    assert_eq!(run(&mut counter, 4, &[]), ".AAA");
    assert_eq!(outputs(&counter), 'A');
    counter.assert(0, true);
    assert_eq!((outputs(&counter), counter.phase()), ('.', Phase::OnA));
    run(&mut counter, 2, &[(1, 0, false)]);
    assert_eq!(counter.phase(), Phase::OnA);
    counter.tick().unwrap();
    assert_eq!(counter.phase(), Phase::DeadB);
}

/// Table 22-5.
#[test]
fn some_input_modes_need_some_waveforms() {
    let valid = |mode: Mode| {
        (0..=10).filter(|&input| Action::of(input).unwrap().is_valid(mode)).collect::<Vec<_>>()
    };
    assert_eq!(valid(Mode::OneRamp), [0, 1, 4, 7, 8, 9, 10]);
    assert_eq!(valid(Mode::TwoRamp), (0..=10).collect::<Vec<_>>());
    assert_eq!(valid(Mode::FourRamp), (0..=10).collect::<Vec<_>>());
    assert_eq!(valid(Mode::DualSlope), [0, 4, 7]);
    assert!((11..16).all(|input| Action::of(input).is_none()));
}

/// Section 22.3.3.4.5 and figure 22-10.
#[test]
fn input_mode_0_does_nothing() {
    let mut counter = counter(Mode::TwoRamp, TWO);
    let events = [(0, 0, true), (5, 0, false), (6, 1, true), (9, 1, false)];
    assert_eq!(run(&mut counter, 20, &events), "..AAA..BB...AAA..BB.");
}

/// Section 22.3.3.4.5 and figure 22-11: the output stops, the counter waits,
/// and goes on at dead time B.
#[test]
fn input_mode_1_on_a_jumps_to_dead_time_b_and_waits() {
    let mut counter = with_input(Mode::TwoRamp, TWO, 0, Action::JumpWait);
    let trace = run(&mut counter, 22, &[(0, 0, true), (5, 0, false)]);
    assert_eq!(trace, format!("..A.....{}", ".BB...AAA..BB."));
    // It has no effect in the ramp B.
    let trace = run(&mut counter, 10, &[(3, 0, true), (6, 0, false)]);
    assert_eq!(trace, "..AAA..BB.");
}

/// The same, figure 22-12.
#[test]
fn input_mode_1_on_b_jumps_to_dead_time_a_and_waits() {
    let mut counter = with_input(Mode::FourRamp, FOUR, 1, Action::JumpWait);
    let trace = run(&mut counter, 24, &[(6, 1, true), (10, 1, false)]);
    assert_eq!(trace, format!("..AAAA..B....{}", "..AAAA..BBB"));
    let trace = run(
        &mut with_input(Mode::FourRamp, FOUR, 1, Action::JumpWait),
        12,
        &[(0, 1, true), (3, 1, false)],
    );
    assert_eq!(trace, "..AAAA..BBB.");
}

/// In one ramp the counter goes on from CMPACLR.
#[test]
fn input_mode_1_works_in_one_ramp() {
    let mut counter = with_input(Mode::OneRamp, ONE, 0, Action::JumpWait);
    let trace = run(&mut counter, 24, &[(0, 0, true), (3, 0, false)]);
    assert_eq!(trace, format!("..A...{}", "..BBB...AA..BBB..."));
}

/// Section 22.3.3.4.5 and figure 22-13: the other compare cycle runs once, then
/// the counter waits.
#[test]
fn input_mode_2_executes_the_opposite_cycle_and_waits() {
    let mut counter = with_input(Mode::TwoRamp, TWO, 0, Action::ExecuteWait);
    let trace = run(&mut counter, 20, &[(0, 0, true), (7, 0, false)]);
    assert_eq!(trace, format!("..A{}...{}", ".BB.", "..AAA..BB."));
    // Without a wait if the input is done before that.
    let mut counter = with_input(Mode::TwoRamp, TWO, 0, Action::ExecuteWait);
    let trace = run(&mut counter, 17, &[(0, 0, true), (2, 0, false)]);
    assert_eq!(trace, format!("..A{}{}", ".BB.", "..AAA..BB."));
    let mut counter = with_input(Mode::TwoRamp, TWO, 1, Action::ExecuteWait);
    let trace = run(&mut counter, 24, &[(5, 1, true), (13, 1, false)]);
    assert_eq!(trace, format!("..AAA..B{}..{}", "..AAA.", ".BB...AA"));
}

/// Section 22.3.3.4.5 and figures 22-15 and 22-16: the opposite cycle repeats
/// for as long as the input is active.
#[test]
fn input_mode_3_repeats_the_opposite_cycle() {
    let mut counter = with_input(Mode::TwoRamp, TWO, 0, Action::ExecuteFault);
    let trace = run(&mut counter, 21, &[(0, 0, true), (5, 0, false)]);
    assert_eq!(trace, format!("..A{0}{0}{1}", ".BB.", "..AAA..BB."));
    let mut counter = with_input(Mode::TwoRamp, TWO, 1, Action::ExecuteFault);
    let trace = run(&mut counter, 24, &[(5, 1, true), (14, 1, false)]);
    assert_eq!(trace, format!("..AAA..B{0}{0}{1}", "..AAA.", ".BB."));
}

/// Section 22.3.3.4.5 and figure 22-17: neither output, whichever the input.
#[test]
fn input_mode_4_keeps_the_frequency() {
    for input in 0..2 {
        for (mode, compares, expected) in [
            (Mode::TwoRamp, TWO, "..AA.............BB."),
            (Mode::OneRamp, ONE, "..AA............BBB."),
        ] {
            let mut counter = with_input(mode, compares, input, Action::Frequency);
            let trace = run(&mut counter, 20, &[(1, input, true), (12, input, false)]);
            assert_eq!(trace, expected);
            assert_eq!(ends(&mut counter, 1), [10]);
        }
    }
}

/// Section 22.3.3.4.5 and figure 22-18: "as long as the input event is active,
/// alternating dead times will occur".
#[test]
fn input_mode_5_executes_dead_times() {
    for input in 0..2 {
        // Dead time A is three counts here and dead time B two.
        let mut counter = with_input(Mode::FourRamp, FOUR, input, Action::ExecuteDeadTime);
        let trace = run(&mut counter, 24, &[(1, input, true), (8, input, false)]);
        // At 4 it leaves the on time A. The dead times end at 5, 7, 8 and 10,
        // and the one that ends at 11 is the first to do so after the input.
        assert_eq!(trace, format!("..AA.......{}", "BBB...AAAA..B"));
    }
}

/// Section 22.3.3.4.5 and figure 22-19: the counter waits after the dead time
/// or the on time, and goes on with the next dead time.
#[test]
fn input_mode_6_waits_for_the_input() {
    for input in 0..2 {
        let mut counter = with_input(Mode::TwoRamp, TWO, input, Action::Wait);
        let trace = run(&mut counter, 20, &[(1, input, true), (6, input, false)]);
        assert_eq!(trace, format!("..AA.....{}", ".BB...AAA.."));
        // One that comes in a dead time has that finish.
        let mut counter = with_input(Mode::TwoRamp, [5, 7, 1, 3], input, Action::Wait);
        let trace = run(&mut counter, 20, &[(0, input, true), (7, input, false)]);
        assert_eq!(trace, format!("..........{}", ".BB......A"));
    }
}

/// Section 22.3.3.4.5 and figure 22-20: RESTART alone has the counter go on, at
/// dead time A, and an input that is still active stops it again.
#[test]
fn input_mode_7_waits_for_a_restart() {
    let mut counter = with_input(Mode::TwoRamp, TWO, 0, Action::WaitSoftware);
    let trace = run(&mut counter, 20, &[(0, 0, true), (15, 0, false)]);
    assert_eq!(trace, "..A.................");
    counter.assert(0, true);
    run(&mut counter, 5, &[]);
    counter.restart().unwrap();
    assert_eq!(run(&mut counter, 10, &[(0, 0, false)]), "..........");
    counter.restart().unwrap();
    assert_eq!(run(&mut counter, 10, &[]), "..AAA..BB.");
}

/// Section 22.3.3.4.5 and figures 22-21 and 22-22: an edge alone acts, during
/// the on time of its output.
#[test]
fn input_mode_8_jumps_to_the_opposite_dead_time() {
    let mut counter = with_input(Mode::TwoRamp, TWO, 0, Action::EdgeTrigger);
    let trace = run(&mut counter, 17, &[(0, 0, true)]);
    assert_eq!(trace, format!("..A{}{}", ".BB.", "..AAA..BB."));
    let mut counter = with_input(Mode::TwoRamp, TWO, 1, Action::EdgeTrigger);
    let trace = run(&mut counter, 18, &[(5, 1, true)]);
    assert_eq!(trace, format!("..AAA..B{}", "..AAA..BB."));
    // An edge in the dead time does nothing.
    let mut counter = with_input(Mode::TwoRamp, [4, 6, 1, 3], 0, Action::EdgeTrigger);
    assert_eq!(run(&mut counter, 11, &[(0, 0, true)]), "....AA..BB.");
}

/// Section 22.3.3.4.5 and figures 22-23 and 22-24: the output is off for the
/// rest of its on time.
#[test]
fn input_mode_9_stops_the_output_on_an_edge() {
    let mut counter = with_input(Mode::TwoRamp, TWO, 0, Action::EdgeTriggerFrequency);
    assert_eq!(run(&mut counter, 20, &[(0, 0, true)]), "..A....BB...AAA..BB.");
    let mut counter = with_input(Mode::TwoRamp, TWO, 1, Action::EdgeTriggerFrequency);
    assert_eq!(run(&mut counter, 20, &[(5, 1, true)]), "..AAA..B....AAA..BB.");
}

/// Section 22.3.3.4.5 and figures 22-25 and 22-26: "if released during an on
/// time, it will be OFF for the rest of the on time".
#[test]
fn input_mode_10_stops_the_output_at_a_level() {
    let mut counter = with_input(Mode::TwoRamp, TWO, 0, Action::LevelTriggerFrequency);
    let trace = run(&mut counter, 30, &[(0, 0, true), (10, 0, false)]);
    assert_eq!(trace, "..A....BB........BB...AAA..BB.");
    let mut counter = with_input(Mode::TwoRamp, TWO, 1, Action::LevelTriggerFrequency);
    let trace = run(&mut counter, 20, &[(0, 1, true), (5, 1, false)]);
    assert_eq!(trace, "..AAA.......AAA..BB.");
}

/// No document says which of them goes first.
#[test]
fn inputs_that_disagree_fault() {
    let mut config = config(Mode::TwoRamp);
    config.inputs[0].action = Action::JumpWait;
    config.inputs[1].action = Action::WaitSoftware;
    let mut counter = Counter::new(config, values(TWO));
    counter.assert(0, true);
    counter.assert(1, true);
    let fault = (0..3).find_map(|_| counter.tick().err()).unwrap();
    assert!(fault.to_string().contains("inputs A and B"), "{fault}");
}

// ---- time ----

/// A counter that is told of its ticks at once does as one that has each.
#[test]
fn skipped_ticks_change_nothing() {
    let mut seed = 1_u32;
    let mut random = |below: u32| {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed % below
    };
    for round in 0..4000 {
        let mode =
            [Mode::OneRamp, Mode::TwoRamp, Mode::FourRamp, Mode::DualSlope][random(4) as usize];
        let mut compares = [0; 4].map(|_| random(20) as u16 + 1);
        compares.sort_unstable();
        let mut setup = || loop {
            let action = Action::of(random(11) as u8).unwrap();
            if action.is_valid(mode) {
                let kind = random(3);
                break Setup { action, is_filtered: kind == 1, is_asynchronous: kind == 2 };
            }
        };
        let inputs = [setup(), Setup::default()];
        let config = Config { mode, division: [1, 4, 32][random(3) as usize], inputs };
        let values = Values {
            compares,
            dither_select: random(4) as u8,
            dither: if mode == Mode::DualSlope { 0 } else { random(16) as u8 },
            delay: [Delay::Off, Delay::Blanking, Delay::Event][random(3) as usize],
            delay_trigger: random(4) as usize,
            delay_ticks: random(30),
        };
        let mut each = Counter::new(config, values);
        let mut all = each.clone();
        for _ in 0..8 {
            let is_active = random(2) != 0;
            each.assert(0, is_active);
            all.assert(0, is_active);
            let state = |counter: &Counter| (outputs(counter), counter.count(), counter.events());
            let mut left = random(200);
            while left > 0 {
                let quiet = all.quiet().unwrap_or(u32::MAX);
                assert_ne!(quiet, 0, "{round}: {config:?} {values:?}");
                let skipped = left.min(quiet - 1);
                for _ in 0..skipped {
                    let before = state(&each);
                    assert_eq!(
                        each.tick().unwrap(),
                        Outcome { count: each.count(), ..Outcome::default() }
                    );
                    assert_eq!((state(&each).0, state(&each).2), (before.0, before.2));
                }
                all.skip(skipped.into());
                assert_eq!(state(&each), state(&all), "{round}: {config:?} {values:?}");
                left -= skipped;
                if left > 0 {
                    assert_eq!(each.tick().unwrap(), all.tick().unwrap());
                    assert_eq!(state(&each), state(&all), "{round}: {config:?} {values:?}");
                    left -= 1;
                }
            }
        }
    }
}
