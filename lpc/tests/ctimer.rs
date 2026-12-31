//! The standard counters and timers of the LPC55S69 against the user manual,
//! UM11126 rev 2.8 chapter 24.

use Level::{High, Low};
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::{ANACTRL, Bench, SYSCON};

const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const CTIMERCLKSEL0: u32 = SYSCON + 0x26C;
const CLOCK_CTRL: u32 = SYSCON + 0xA18;
const TIMER0_BIT: u32 = 1 << 26;

/// The registers of table 538, by their offsets.
const IR: u32 = 0x00;
const TCR: u32 = 0x04;
const TC: u32 = 0x08;
const PR: u32 = 0x0C;
const PC: u32 = 0x10;
const MCR: u32 = 0x14;
const MR0: u32 = 0x18;
const MR1: u32 = 0x1C;
const MR2: u32 = 0x20;
const MR3: u32 = 0x24;
const CCR: u32 = 0x28;
const CR0: u32 = 0x2C;
const CR3: u32 = 0x38;
const EMR: u32 = 0x3C;
const CTCR: u32 = 0x70;
const PWMC: u32 = 0x74;
const MSR0: u32 = 0x78;

const CEN: u32 = 1;
const CRST: u32 = 1 << 1;
const MR0I: u32 = 1;
const MR0R: u32 = 1 << 1;
const MR0S: u32 = 1 << 2;
const MR3R: u32 = 1 << 10;
const MR0RL: u32 = 1 << 24;
const CAP0RE: u32 = 1;
const CAP0FE: u32 = 1 << 1;
const CAP0I: u32 = 1 << 2;
const CR0INT: u32 = 1 << 4;
const ENCC: u32 = 1 << 4;

const TIMERS: [u32; 5] = [0x4000_8000, 0x4000_9000, 0x4002_8000, 0x4002_9000, 0x4002_A000];
const IRQS: [u32; 5] = [10, 11, 36, 13, 37];
/// TIMERiCAPTSEL0 (table 371).
const CAPTSEL: [u32; 5] = [0x4000_6020, 0x4000_6040, 0x4000_6060, 0x4000_61A0, 0x4000_61C0];
const T0: u32 = TIMERS[0];

const DIGIMODE: u32 = 1 << 8;

fn us(count: u64) -> Time {
    Time::from_us(count)
}

fn iocon(pin: u32) -> u32 {
    0x4000_1000 + 4 * pin
}

/// `b` with the clocks of all timers, IOCON and INPUTMUX on.
fn clocked(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET0, 1 << 11 | 1 << 13);
    b.write(AHBCLKCTRLSET1, 1 << 22 | 3 << 26);
    b.write(AHBCLKCTRLSET2, 3 << 21);
    b
}

/// A chip whose timers count the 1 MHz FRO. The clock's edges are half a
/// microsecond from now.
fn timers() -> Bench {
    let mut b = clocked(Bench::new());
    b.write(CLOCK_CTRL, 1 << 6);
    for timer in 0..5 {
        b.write(CTIMERCLKSEL0 + 4 * timer, 4);
    }
    b.wait(Time::from_ns(500)).unwrap();
    b
}

/// Write the registers of CTIMER0.
fn set(b: &mut Bench, registers: &[(u32, u32)]) {
    for &(register, value) in registers {
        b.write(T0 + register, value);
    }
}

fn get<const N: usize>(b: &mut Bench, registers: [u32; N]) -> [u32; N] {
    registers.map(|register| b.read(T0 + register))
}

/// The microseconds from `start` to each change of `pad`, and its new level.
fn changes(b: &Bench, pad: &str, start: Time) -> Vec<(u64, Level)> {
    let changes = b.0.sim.nets().changes_in(b.0.pad(pad).unwrap(), start..);
    changes.map(|change| ((change.time - start).as_ps() / 1_000_000 + 1, change.to)).collect()
}

/// The time once the pins have the levels they were given last.
fn settled(b: &mut Bench) -> Time {
    b.wait(Time::from_ns(100)).unwrap();
    b.0.now()
}

/// A driver of the pin `pin`, which has CT_INP`input` by the function
/// `function`, and is the capture input 0 of CTIMER0.
fn captured(b: &mut Bench, pin: u32, function: u32, input: u32) -> DriverId {
    let driver = b.driver_add(&format!("PIO{}_{}", pin / 32, pin % 32));
    b.drive(driver, Drive::Low);
    b.write(iocon(pin), DIGIMODE | function);
    b.write(CAPTSEL[0], input);
    driver
}

/// Table 538.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = timers();
    for timer in TIMERS {
        for register in (IR..=EMR).step_by(4).chain((CTCR..=MSR0 + 0xC).step_by(4)) {
            assert_eq!(b.read(timer + register), 0, "{:#x}", timer + register);
        }
    }
}

/// Section 24.6.5: PC is reset at the clock after it reached PR, and TC is
/// incremented then.
#[test]
fn a_timer_counts_the_prescaled_clock() {
    let mut b = timers();
    set(&mut b, &[(PR, 2), (TCR, CEN)]);
    let mut seen = Vec::new();
    for _ in 0..8 {
        seen.push(get(&mut b, [TC, PC]));
        b.wait(us(1)).unwrap();
    }
    assert_eq!(seen, [[0, 0], [0, 1], [0, 2], [1, 0], [1, 1], [1, 2], [2, 0], [2, 1]]);
    b.wait(us(3000)).unwrap();
    set(&mut b, &[(TCR, 0)]);
    b.wait(us(100)).unwrap();
    assert_eq!(get(&mut b, [TC, PC]), [1002, 2]);
    // Both can be written.
    set(&mut b, &[(TC, 5), (PC, 1), (TCR, CEN)]);
    b.wait(us(2)).unwrap();
    assert_eq!(get(&mut b, [TC, PC]), [6, 0]);
}

/// Section 24.6.3: "count up through the value 0xFFFF FFFF and then wrap back
/// to the value 0x0000 0000".
#[test]
fn a_timer_wraps_around() {
    let mut b = timers();
    set(&mut b, &[(TC, 0xFFFF_FFFE), (TCR, CEN)]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [TC]), [0xFFFF_FFFF]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [TC, IR]), [0, 0]);
    b.wait(us(5)).unwrap();
    assert_eq!(get(&mut b, [TC]), [5]);
}

/// The match is half a million years away.
#[test]
fn a_timer_can_wait_for_longer_than_a_simulation_runs() {
    let mut b = timers();
    set(&mut b, &[(PR, !0), (MR0, !0), (MCR, MR0I), (TCR, CEN)]);
    b.wait(us(10)).unwrap();
    assert_eq!(get(&mut b, [TC, PC]), [0, 10]);
}

/// Table 540: "The counters remain reset until TCR[1] is returned to zero."
#[test]
fn crst_resets_the_counters_and_holds_them() {
    let mut b = timers();
    set(&mut b, &[(PR, 7), (TCR, CEN)]);
    b.wait(us(30)).unwrap();
    assert_eq!(get(&mut b, [TC, PC]), [3, 6]);
    set(&mut b, &[(TCR, CEN | CRST)]);
    assert_eq!(get(&mut b, [TC, PC, TCR]), [3, 6, CEN | CRST]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [TC, PC]), [0, 0]);
    b.wait(us(30)).unwrap();
    assert_eq!(get(&mut b, [TC, PC]), [0, 0]);
    set(&mut b, &[(TCR, CEN)]);
    b.wait(us(5)).unwrap();
    assert_eq!(get(&mut b, [TC, PC]), [0, 5]);
    // Within a period of the timer's clock.
    set(&mut b, &[(TCR, CEN | CRST), (TCR, CEN)]);
    b.wait(us(4)).unwrap();
    assert_eq!(get(&mut b, [TC, PC]), [0, 3]);
}

/// Figure 96: with PR = 2 and MRx = 6, the interrupt is a clock after TC
/// becomes 6, and TC is 6 for the full three clocks before it is reset.
#[test]
fn a_match_interrupts_in_the_next_clock_and_resets_after_a_full_count() {
    let mut b = timers();
    set(&mut b, &[(PR, 2), (MR0, 6), (MCR, MR0I | MR0R), (TCR, CEN)]);
    b.wait(us(18)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR]), [6, 0, 0]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR]), [6, 1, 1]);
    set(&mut b, &[(IR, 1)]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR]), [6, 2, 0]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR]), [0, 0, 0]);
    // A period is 21 clocks.
    b.wait(us(21 * 1000 + 18)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR]), [6, 0, 1]);
}

/// Section 24.7: "In the next clock after the timer reaches the match value,
/// the timer enable bit in TCR is cleared, and the interrupt [...] is
/// generated." Figure 97 has TCR[0] fall a clock after the interrupt. PC stays
/// 0 in it.
#[test]
fn a_match_can_stop_the_timer() {
    let mut b = timers();
    set(&mut b, &[(PR, 2), (MR0, 6), (MCR, MR0I | MR0S), (TCR, CEN)]);
    b.wait(us(18)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR, TCR]), [6, 0, 0, CEN]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR, TCR]), [6, 0, 1, 0]);
    b.wait(us(100)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR, TCR]), [6, 0, 1, 0]);
    // It goes on from there, without another match.
    set(&mut b, &[(IR, 1), (TCR, CEN)]);
    b.wait(us(4)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR, TCR]), [7, 1, 0, CEN]);
}

/// Table 544: "the TC will be reset if MR0 matches it" and "the TC and PC will
/// be stopped". The manual does not say what both do.
#[test]
fn a_match_that_stops_and_resets_leaves_tc_at_0() {
    let mut b = timers();
    set(&mut b, &[(MR0, 6), (MCR, MR0I | MR0R | MR0S), (TCR, CEN)]);
    b.wait(us(100)).unwrap();
    assert_eq!(get(&mut b, [TC, PC, IR, TCR]), [0, 0, 1, 0]);
}

/// Table 540: without CEN "the counters are disabled", and so are matches.
#[test]
fn a_stopped_timer_has_no_match() {
    let mut b = timers();
    set(&mut b, &[(MR0, 5), (MCR, MR0I), (EMR, 2 << 4)]);
    b.wait(us(1)).unwrap();
    set(&mut b, &[(TC, 5)]);
    b.wait(us(5)).unwrap();
    assert_eq!(get(&mut b, [IR, EMR]), [0, 2 << 4]);
    // Nor has one that starts from the 0 that it was reset to.
    b.write(PRESETCTRLSET1, TIMER0_BIT);
    b.write(PRESETCTRLCLR1, TIMER0_BIT);
    set(&mut b, &[(MCR, MR0I), (EMR, 2 << 4), (TCR, CEN)]);
    b.wait(us(5)).unwrap();
    assert_eq!(get(&mut b, [TC, IR, EMR]), [5, 0, 2 << 4]);
}

/// Section 24.6.7: with MRnRL a match register is reloaded from its shadow "on
/// the same clock edge that clocks the TC to zero", which CRST does too.
#[test]
fn a_match_register_is_reloaded_as_the_timer_is_reset() {
    let mut b = timers();
    set(&mut b, &[(MR0, 9), (MR1, 3), (MSR0, 19), (MSR0 + 4, 5), (MCR, MR0R | MR0RL), (TCR, CEN)]);
    b.wait(us(9)).unwrap();
    assert_eq!(get(&mut b, [TC, MR0]), [9, 9]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [TC, MR0, MR1]), [0, 19, 3]);
    b.wait(us(19)).unwrap();
    assert_eq!(get(&mut b, [TC]), [19]);
    set(&mut b, &[(MSR0, 100), (TCR, CRST)]);
    assert_eq!(get(&mut b, [MR0]), [19]);
    b.wait(us(1)).unwrap();
    assert_eq!(get(&mut b, [MR0]), [100]);
}

/// Table 548: a match clears, sets or toggles its output, or does nothing.
/// Table 340 has the pins.
#[test]
fn a_match_changes_its_output_as_emr_says() {
    let mut b = timers();
    // CT0MAT0 to 3, the third with the function 2.
    for (pin, function) in [(0, 3), (3, 2), (19, 3), (34, 3)] {
        b.write(iocon(pin), function);
    }
    let start = settled(&mut b);
    // Set, toggle, clear one that is high, and do nothing.
    let emr = 1 << 2 | 2 << 4 | 3 << 6 | 1 << 8;
    set(&mut b, &[(MR0, 5), (MR1, 7), (MR2, 9), (MR3, 11), (MCR, MR3R), (EMR, emr), (TCR, CEN)]);
    b.wait(us(30)).unwrap();
    assert_eq!(changes(&b, "PIO0_0", start), [(5, High)]);
    assert_eq!(changes(&b, "PIO0_3", start), [(7, High), (19, Low)]);
    assert_eq!(changes(&b, "PIO0_19", start)[1..], [(9, Low)]);
    assert_eq!(changes(&b, "PIO1_2", start), []);
    assert_eq!(get(&mut b, [EMR]), [emr & !0xF | 1]);
    set(&mut b, &[(EMR, 0b1010)]);
    let levels = ["PIO0_0", "PIO0_3", "PIO0_19", "PIO1_2"].map(|pad| b.level(pad));
    assert_eq!(levels, [Low, High, Low, High]);
}

/// Section 24.5.1: "Software can select from multiple pins".
#[test]
fn an_output_can_be_on_several_pins() {
    let mut b = timers();
    b.write(iocon(0), 3);
    b.write(iocon(30), 3);
    for level in [High, Low] {
        set(&mut b, &[(EMR, u32::from(level == High))]);
        assert_eq!([b.level("PIO0_0"), b.level("PIO0_30")], [level; 2]);
    }
    // One of them with its digital input.
    b.write(iocon(0), DIGIMODE | 3);
    set(&mut b, &[(EMR, 1)]);
    b.wait(us(1)).unwrap();
    assert_eq!([b.level("PIO0_0"), b.level("PIO0_30")], [High; 2]);
    b.write(iocon(0), 0);
    assert_eq!([b.level("PIO0_0"), b.level("PIO0_30")], [Level::Floating, High]);
}

/// Section 24.7.1 and figure 98: an output is low from the start of the cycle
/// to its match, and high after it. With the value of the cycle's length it is
/// high for a count.
#[test]
fn pwm_outputs_go_high_at_their_match_and_low_at_the_end_of_the_cycle() {
    let mut b = timers();
    for (pin, function) in [(0, 3), (3, 2), (19, 3)] {
        b.write(iocon(pin), function);
    }
    let start = settled(&mut b);
    set(&mut b, &[(MR0, 65), (MR1, 41), (MR2, 100), (MR3, 100), (MCR, MR3R), (PWMC, 7)]);
    set(&mut b, &[(TCR, CEN)]);
    b.wait(us(250)).unwrap();
    for (pad, at) in [("PIO0_0", 65), ("PIO0_3", 41), ("PIO0_19", 100)] {
        let cycles = [0, 101].map(|cycle| [(cycle + at, High), (cycle + 101, Low)]);
        assert_eq!(changes(&b, pad, start)[..4], cycles.concat(), "{pad}");
    }
}

/// Section 24.7.1 rule 5: a match register of 0 has the output "go to HIGH the
/// first time the timer goes back to zero" and stay so, and rule 2: one above
/// the cycle's length has it "continuously LOW".
#[test]
fn a_pwm_output_can_be_high_or_low_all_the_time() {
    let mut b = timers();
    for (pin, function) in [(0, 3), (3, 2)] {
        b.write(iocon(pin), function);
    }
    let start = settled(&mut b);
    set(&mut b, &[(MR1, 200), (MR3, 100), (MCR, MR3R), (PWMC, 3), (TCR, CEN)]);
    b.wait(us(500)).unwrap();
    assert_eq!(changes(&b, "PIO0_0", start), [(101, High)]);
    assert_eq!(changes(&b, "PIO0_3", start), []);
    // CRST sets the timer to 0 too.
    set(&mut b, &[(TCR, CRST)]);
    b.wait(us(5)).unwrap();
    assert_eq!(b.level("PIO0_0"), High);
    set(&mut b, &[(TCR, CEN)]);
    b.wait(us(10)).unwrap();
    // Rule 3: one that is high "will be cleared with the start of the next PWM
    // cycle".
    set(&mut b, &[(MR0, 200)]);
    b.wait(us(500)).unwrap();
    assert_eq!(changes(&b, "PIO0_0", start), [(101, High), (606, Low)]);
}

/// Table 546: the edges that load a capture register with TC, and its
/// interrupt.
#[test]
fn an_edge_of_a_capture_input_captures_the_count() {
    for (edges, at) in [(CAP0RE, [50, 50]), (CAP0FE, [0, 80]), (CAP0RE | CAP0FE, [50, 80])] {
        let mut b = timers();
        let input = captured(&mut b, 1, 3, 0);
        set(&mut b, &[(CCR, edges | CAP0I), (TCR, CEN)]);
        let mut seen = Vec::new();
        for (time, drive) in [(50, Drive::High), (30, Drive::Low)] {
            b.wait(us(time)).unwrap();
            b.drive(input, drive);
            b.wait(us(1)).unwrap();
            seen.push(get(&mut b, [CR0, IR]));
            set(&mut b, &[(IR, 0xFF)]);
            // The next is as long after the edge as after the start.
            set(&mut b, &[(TC, time as u32)]);
        }
        let expected = [at[0], if at[1] == 80 { 80 } else { at[0] }];
        assert_eq!(seen.iter().map(|&[captured, _]| captured).collect::<Vec<_>>(), expected);
        let flags = [edges & CAP0RE != 0, edges & CAP0FE != 0].map(|on| CR0INT * u32::from(on));
        assert_eq!(seen.iter().map(|&[_, flags]| flags).collect::<Vec<_>>(), flags);
    }
}

/// An input that was high before the timer uses it has no edge.
#[test]
fn a_capture_input_starts_from_its_level() {
    let mut b = timers();
    let input = captured(&mut b, 1, 3, 0);
    b.drive(input, Drive::High);
    set(&mut b, &[(CCR, CAP0RE | CAP0I), (TCR, CEN)]);
    b.wait(us(10)).unwrap();
    assert_eq!(get(&mut b, [IR]), [0]);
}

/// Table 546: "a CR0 load generates an interrupt".
#[test]
fn a_capture_requests_the_interrupt() {
    let mut b = clocked(Bench::counting(T0 + IR, 0xFF));
    b.write(CTIMERCLKSEL0, 0);
    let input = captured(&mut b, 1, 3, 0);
    set(&mut b, &[(CCR, CAP0RE | CAP0I), (TCR, CEN)]);
    for count in 1..4 {
        b.drive(input, Drive::High);
        b.wait(us(5)).unwrap();
        assert_eq!(b.interrupts(IRQS[0]), count);
        b.drive(input, Drive::Low);
        b.wait(us(5)).unwrap();
    }
}

/// Section 24.6.11: "After comparing two consecutive samples of this CAP
/// input".
#[test]
fn a_pulse_between_two_clock_edges_is_not_seen() {
    let mut b = timers();
    let input = captured(&mut b, 1, 3, 0);
    set(&mut b, &[(CCR, CAP0RE | CAP0I), (TCR, CEN)]);
    b.wait(us(10)).unwrap();
    b.drive(input, Drive::High);
    b.wait(Time::from_ns(200)).unwrap();
    b.drive(input, Drive::Low);
    b.wait(us(10)).unwrap();
    assert_eq!(get(&mut b, [IR]), [0]);
}

/// Section 24.6.11: clearing the timer "on the leading edge of an input pulse
/// and performing a capture on the trailing edge, permits direct pulse-width
/// measurement using a single capture input".
#[test]
fn an_edge_can_clear_the_timer_to_measure_a_pulse() {
    let mut b = timers();
    let input = captured(&mut b, 1, 3, 0);
    set(&mut b, &[(CTCR, ENCC), (CCR, CAP0FE), (TCR, CEN)]);
    b.wait(us(33)).unwrap();
    b.drive(input, Drive::High);
    b.wait(us(70)).unwrap();
    b.drive(input, Drive::Low);
    b.wait(us(50)).unwrap();
    // The capture takes the count before its edge.
    assert_eq!(get(&mut b, [CR0, TC]), [69, 119]);
    // The falling edge of the capture channel 0.
    set(&mut b, &[(CTCR, ENCC | 1 << 5)]);
    b.drive(input, Drive::High);
    b.wait(us(10)).unwrap();
    assert_eq!(get(&mut b, [TC]), [129]);
    b.drive(input, Drive::Low);
    b.wait(us(10)).unwrap();
    assert_eq!(get(&mut b, [TC]), [9]);
}

/// Table 549: TC is incremented on rising edges, on falling ones or on both.
#[test]
fn counter_mode_counts_the_edges_of_an_input() {
    for (mode, counts) in [(1, [1, 1, 5]), (2, [0, 1, 5]), (3, [1, 2, 10])] {
        let mut b = timers();
        let input = captured(&mut b, 1, 3, 0);
        set(&mut b, &[(CTCR, mode), (MR0, 4), (MCR, MR0I), (TCR, CEN)]);
        b.wait(us(10)).unwrap();
        assert_eq!(get(&mut b, [TC]), [0]);
        let mut seen = Vec::new();
        for n in 0..5 {
            for drive in [Drive::High, Drive::Low] {
                b.drive(input, drive);
                b.wait(us(2)).unwrap();
                if n == 0 {
                    seen.push(b.read(T0 + TC));
                }
            }
        }
        seen.push(b.read(T0 + TC));
        assert_eq!(seen, counts, "mode {mode}");
        assert_eq!(get(&mut b, [IR]), [1]);
        // Table 540: without CEN "the counters are disabled".
        set(&mut b, &[(TCR, 0)]);
        b.drive(input, Drive::High);
        b.wait(us(2)).unwrap();
        b.drive(input, Drive::Low);
        b.wait(us(2)).unwrap();
        assert_eq!(get(&mut b, [TC]), [counts[2]]);
    }
}

/// Table 373: the pins of CT_INP0 to CT_INP16, by table 340, at each of a
/// timer's four inputs.
#[test]
fn inputmux_gives_a_timer_its_capture_inputs() {
    let pins = [
        (1, 3),
        (14, 3),
        (32, 3),
        (33, 3),
        (16, 3),
        (43, 3),
        (45, 3),
        (47, 3),
        (24, 3),
        (25, 3),
        (10, 2),
        (28, 3),
        (4, 3),
        (6, 2),
        (26, 3),
        (20, 3),
        (15, 3),
    ];
    for (input, (pin, function)) in (0..).zip(pins) {
        let mut b = timers();
        let (timer, channel) = (input % 5, input as u32 % 4);
        let driver = b.driver_add(&format!("PIO{}_{}", pin / 32, pin % 32));
        b.drive(driver, Drive::Low);
        // PIO0_14 is in I2C mode without EGP.
        let egp = if pin == 14 { 1 << 14 } else { 0 };
        b.write(iocon(pin), DIGIMODE | egp | function);
        let select = CAPTSEL[timer] + 4 * channel;
        assert_eq!(b.read(select), 0x1F);
        b.write(select, input as u32);
        assert_eq!(b.read(select), input as u32);
        b.write(TIMERS[timer] + CCR, (CAP0RE | CAP0I) << (3 * channel));
        b.write(TIMERS[timer] + TCR, CEN);
        b.wait(us(20)).unwrap();
        b.drive(driver, Drive::High);
        b.wait(us(2)).unwrap();
        assert_eq!(b.read(TIMERS[timer] + IR), CR0INT << channel, "CT_INP{input}");
        assert_eq!(b.read(TIMERS[timer] + CR0 + 4 * channel), 20, "CT_INP{input}");
    }
}

/// Each timer has its registers, a pin by table 340 and its interrupt.
#[test]
fn the_five_timers_have_their_own_outputs_and_interrupts() {
    for (timer, pin) in [(0, 0), (1, 18), (2, 10), (3, 5), (4, 6)] {
        let base = TIMERS[timer];
        let mut b = clocked(Bench::counting(base + IR, 1));
        b.write(iocon(pin), 3);
        b.write(CTIMERCLKSEL0 + 4 * timer as u32, 0);
        for (register, value) in [(MR0, 1199), (MCR, MR0I | MR0R), (EMR, 3 << 4), (TCR, CEN)] {
            b.write(base + register, value);
        }
        b.wait(us(1050)).unwrap();
        assert_eq!(b.interrupts(IRQS[timer]), 10, "CTIMER{timer}");
        let changes = changes(&b, &format!("PIO0_{pin}"), us(50));
        assert!((9..=11).contains(&changes.len()), "CTIMER{timer}: {changes:?}");
        assert_eq!(changes[1].0 - changes[0].0, 100);
    }
}

/// Table 67.
#[test]
fn ctimerclksel_selects_the_function_clock() {
    for (select, counts) in [(0, 12_000), (3, 96_000), (4, 1000), (6, 32)] {
        let mut b = clocked(Bench::new());
        b.write(AHBCLKCTRLSET2, 1 << 27);
        b.write(ANACTRL + 0x10, 0x0080_D01A | 1 << 30);
        b.write(CLOCK_CTRL, 1 << 6);
        // The 32 kHz FRO, in PDRUNCFGCLR0.
        b.write(0x4002_0000 + 0xC8, 1 << 6);
        b.write(CTIMERCLKSEL0, select);
        assert_eq!(b.read(CTIMERCLKSEL0), select);
        set(&mut b, &[(TCR, CEN)]);
        b.wait(Time::from_ms(1)).unwrap();
        let count = b.read(T0 + TC);
        assert!(count.abs_diff(counts) <= counts / 1000 + 1, "{select}: {count}");
        assert_eq!(b.findings(), []);
        // It stands still without a clock.
        b.write(CTIMERCLKSEL0, 7);
        let count = b.read(T0 + TC);
        b.wait(Time::from_ms(1)).unwrap();
        assert_eq!(b.read(T0 + TC), count);
    }
}

/// Table 67: "No clock".
#[test]
fn a_timer_without_a_function_clock_is_a_finding() {
    for select in [2, 7] {
        let mut b = clocked(Bench::new());
        b.write(CTIMERCLKSEL0, select);
        set(&mut b, &[(PR, 5), (TCR, 0)]);
        assert_eq!(b.findings(), []);
        assert!(b.0.write(T0 + TCR, Size::Word, CEN).is_err());
        assert_eq!(b.findings(), [(FindingKind::ClockStopped, "CTIMER0")]);
    }
}

/// An input that is used reads its pin, which has to have a level.
#[test]
fn a_capture_input_without_a_level_is_a_finding() {
    // Without a pin.
    let mut b = timers();
    b.write(CAPTSEL[0], 0);
    assert!(b.0.write(T0 + CCR, Size::Word, CAP0RE).is_err());
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "CTIMER0")]);
    // With one that nothing drives.
    let mut b = timers();
    b.write(CAPTSEL[0], 0);
    b.write(iocon(1), DIGIMODE | 3);
    assert_eq!(b.findings(), []);
    assert!(b.0.write(T0 + CCR, Size::Word, CAP0RE).is_err());
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "CTIMER0")]);
    // Once.
    let mut b = timers();
    b.0.sim.allow(FindingKind::FloatingInput);
    b.write(CAPTSEL[0], 0);
    set(&mut b, &[(CCR, CAP0RE), (PR, 1), (PR, 2)]);
    assert_eq!(b.findings().len(), 1);
    // Table 373: "None".
    let mut b = timers();
    set(&mut b, &[(CCR, CAP0RE)]);
    assert_eq!(b.findings(), []);
}

/// Table 115: PRESETCTRL1 resets CTIMER0.
#[test]
fn a_reset_puts_a_timer_back() {
    let mut b = timers();
    b.write(iocon(0), 3);
    set(&mut b, &[(PR, 1), (EMR, 1), (TCR, CEN)]);
    b.wait(us(10)).unwrap();
    assert_eq!(b.level("PIO0_0"), High);
    b.write(PRESETCTRLSET1, TIMER0_BIT);
    assert_eq!(b.level("PIO0_0"), Low);
    b.write(PRESETCTRLCLR1, TIMER0_BIT);
    assert_eq!(get(&mut b, [TC, PC, PR, TCR, EMR]), [0; 5]);
}

/// Tables 539 to 550: "only zero should be written" to reserved bits. Section
/// 24.6.8: "If counter mode is selected for a particular CAP input in the CTCR,
/// the three bits for that input in this register should be programmed as 000".
#[test]
fn what_is_not_modelled_is_a_fault() {
    let cases: [&[(u32, u32)]; 11] = [
        &[(IR, 1 << 8)],
        &[(TCR, 1 << 2)],
        &[(MCR, 1 << 12)],
        &[(CCR, 1 << 12)],
        &[(EMR, 1 << 12)],
        &[(CTCR, 1 << 8)],
        &[(PWMC, 1 << 4)],
        &[(CR3, 0)],
        &[(0x40, 0)],
        &[(PR, 1), (CTCR, 1)],
        &[(CTCR, 1), (CCR, CAP0I)],
    ];
    for case in cases {
        let mut b = timers();
        let (last, before) = case.split_last().unwrap();
        set(&mut b, before);
        let fault = b.refusal(T0 + last.0, last.1);
        assert!(fault.contains("CTIMER0"), "{case:?}: {fault}");
    }
    for (value, what) in [(0x14, "a USB"), (0x18, "the I2S"), (0x20, "reserved")] {
        let fault = timers().refusal(CAPTSEL[0], value);
        assert!(fault.contains("INPUTMUX") && fault.contains(what), "{fault}");
    }
    let fault = timers().refusal(CTIMERCLKSEL0, 5);
    assert!(fault.contains("MCLK"), "{fault}");
}
