//! The SCTimer/PWM of the LPC55S69 against the user manual, UM11126 rev 2.8
//! chapter 23.

use Level::{High, Low};
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::{Bench, SYSCON};

const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLCLR1: u32 = SYSCON + 0x244;
const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const SCTCLKSEL: u32 = SYSCON + 0x2F0;
const SCTCLKDIV: u32 = SYSCON + 0x3B4;
const SCT_BIT: u32 = 1 << 2;
const SCT0_INMUX0: u32 = 0x4000_6000;
const SCT0: u32 = 0x4008_5000;
const IRQ: u32 = 12;

/// The registers of table 507, by their offsets.
const CONFIG: u32 = 0x00;
const CTRL: u32 = 0x04;
const LIMIT: u32 = 0x08;
const HALT: u32 = 0x0C;
const STOP: u32 = 0x10;
const START: u32 = 0x14;
const COUNT: u32 = 0x40;
const STATE: u32 = 0x44;
const INPUT: u32 = 0x48;
const REGMODE: u32 = 0x4C;
const OUTPUT: u32 = 0x50;
const OUTPUTDIRCTRL: u32 = 0x54;
const RES: u32 = 0x58;
const DMAREQ0: u32 = 0x5C;
const DMAREQ1: u32 = 0x60;
const EVEN: u32 = 0xF0;
const EVFLAG: u32 = 0xF4;
const CONEN: u32 = 0xF8;
const CONFLAG: u32 = 0xFC;

const fn matching(n: u32) -> u32 {
    0x100 + 4 * n
}
const fn reload(n: u32) -> u32 {
    0x200 + 4 * n
}
const fn ev_state(n: u32) -> u32 {
    0x300 + 8 * n
}
const fn ev_ctrl(n: u32) -> u32 {
    0x304 + 8 * n
}
const fn out_set(n: u32) -> u32 {
    0x500 + 8 * n
}
const fn out_clr(n: u32) -> u32 {
    0x504 + 8 * n
}

/// CONFIG (table 508).
const UNIFY: u32 = 1;
const SAMPLED: u32 = 1 << 1;
const NORELOAD_L: u32 = 1 << 7;
const INSYNC: u32 = 0xFF << 9;
const AUTOLIMIT_L: u32 = 1 << 17;
const AUTOLIMIT_H: u32 = 1 << 18;
/// The halves of CTRL (table 509).
const DOWN: u32 = 1;
const STOPPED: u32 = 1 << 1;
const HALTED: u32 = 1 << 2;
const CLRCTR: u32 = 1 << 3;
const BIDIR: u32 = 1 << 4;
const fn pre(value: u32) -> u32 {
    value << 5
}
/// EVn_CTRL (table 532), of which MATCHSEL is its lowest bits.
const HEVENT: u32 = 1 << 4;
const OUTSEL: u32 = 1 << 5;
const fn io(n: u32) -> u32 {
    n << 6
}
const LOW: u32 = 0;
const RISE: u32 = 1 << 10;
const FALL: u32 = 2 << 10;
const HIGH: u32 = 3 << 10;
const OR: u32 = 0;
const MATCH: u32 = 1 << 12;
const IO: u32 = 2 << 12;
const AND: u32 = 3 << 12;
const STATELD: u32 = 1 << 14;
const fn statev(value: u32) -> u32 {
    value << 15
}
const MATCHMEM: u32 = 1 << 20;
const UP_ONLY: u32 = 1 << 21;
const DOWN_ONLY: u32 = 2 << 21;
/// The state that the counters are in by default.
const ALWAYS: u32 = 1;

const DIGIMODE: u32 = 1 << 8;

fn iocon(pin: u32) -> u32 {
    0x4000_1000 + 4 * pin
}

fn clocked(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET0, 1 << 11 | 1 << 13);
    b.write(AHBCLKCTRLSET1, SCT_BIT);
    b
}

/// A chip with the SCT, which sleeps, as it stops at any clock then. It has the
/// output 0 on PIO0_2, 1 on PIO0_3 and 2 on
/// PIO0_15.
fn sct() -> Bench {
    let mut b = clocked(Bench::sleeping());
    b.write(iocon(2), 3);
    b.write(iocon(3), 3);
    b.write(iocon(15), 4);
    b.clocks(4);
    b
}

const PINS: [&str; 3] = ["PIO0_2", "PIO0_3", "PIO0_15"];

/// Registers and the values to write.
type Writes<'a> = &'a [(u32, u32)];

/// Write the registers of the SCT.
fn set(b: &mut Bench, registers: Writes) {
    for &(register, value) in registers {
        b.write(SCT0 + register, value);
    }
}

fn get(b: &mut Bench, register: u32) -> u32 {
    b.read(SCT0 + register)
}

/// Make the event `n` occur as `control` says, in state 0.
fn event(b: &mut Bench, n: u32, control: u32) {
    set(b, &[(ev_ctrl(n), control), (ev_state(n), ALWAYS)]);
}

/// Start the counters by `control`, and return the clock that this is at.
fn start(b: &mut Bench, control: u32) -> u64 {
    set(b, &[(CTRL, control)]);
    b.0.cycles()
}

/// The clocks from `start` to each change of `pad`, and its new level.
fn changes(b: &mut Bench, pad: &str, start: u64) -> Vec<(u64, Level)> {
    let (net, from) = (b.0.pad(pad).unwrap(), b.0.time_of_cycle(start));
    let period = (b.0.time_of_cycle(start + 1000) - from).as_ps();
    let changes = b.0.sim.nets().changes_in(net, from..);
    let clock = |time: Time| ((time - from).as_ps() * 1000 + period / 2) / period;
    changes.map(|change| (clock(change.time), change.to)).collect()
}

/// A driver of PIO0_0, which is low, as the input 0.
fn input(b: &mut Bench) -> DriverId {
    let driver = b.driver_add("PIO0_0");
    b.drive(driver, Drive::Low);
    b.write(iocon(0), DIGIMODE | 4);
    b.write(SCT0_INMUX0, 0);
    b.clocks(8);
    driver
}

/// The counts at the next `count` clocks.
fn counts(b: &mut Bench, count: usize) -> Vec<u32> {
    let mut next = || {
        b.clocks(1);
        get(b, COUNT)
    };
    (0..count).map(|_| next()).collect()
}

/// What writing `value` of `size` at `offset` stops the run with.
fn refused(b: &mut Bench, offset: u32, size: Size, value: u32) -> String {
    b.0.write(SCT0 + offset, size, value).unwrap_err().to_string()
}

const BUS_ERROR: &str = "bus error";

/// Table 507, and tables 508 and 509 for the two that are not 0.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = sct();
    assert_eq!([CONFIG, CTRL].map(|register| get(&mut b, register)), [0x1FE00, 0x0004_0004]);
    let zero = (LIMIT..=START)
        .chain(COUNT..=DMAREQ1)
        .chain(EVEN..=CONFLAG)
        .chain(0x100..0x140)
        .chain(0x200..0x240)
        .chain(0x300..0x380)
        .chain(0x500..0x550)
        .filter(|register| register % 4 == 0);
    for register in zero {
        assert_eq!(get(&mut b, register), 0, "{register:#x}");
    }
}

/// Section 23.6.8: UNIFY makes one counter of 32 bits of the two of 16, which
/// "count independently". Section 23.6.4: "Counting up to all ones [...] is
/// always equivalent to a limit event".
#[test]
fn the_counters_have_32_bits_or_16_each() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY), (COUNT, 0xFFFE), (CTRL, 0)]);
    assert_eq!(counts(&mut b, 3), [0xFFFF, 0x1_0000, 0x1_0001]);
    set(&mut b, &[(CTRL, HALTED), (COUNT, 0xFFFF_FFFE), (CTRL, 0)]);
    assert_eq!(counts(&mut b, 3), [0xFFFF_FFFF, 0, 1]);

    let mut b = sct();
    set(&mut b, &[(COUNT, 0x10_FFFE), (CTRL, 0)]);
    assert_eq!(counts(&mut b, 3), [0x11_FFFF, 0x12_0000, 0x13_0001]);
    set(&mut b, &[(CTRL, HALTED)]);
    assert_eq!(counts(&mut b, 2), [0x14_0001, 0x15_0001]);
}

/// Table 509: the counter clock is "the SCT clock divided by PRE_L+1".
#[test]
fn a_counter_has_a_prescaler() {
    let mut b = sct();
    start(&mut b, pre(2) | pre(3) << 16);
    let seen = counts(&mut b, 9);
    let expected = [(0, 0), (0, 0), (1, 0), (1, 1), (1, 1), (2, 1), (2, 1), (2, 2), (3, 2)];
    assert_eq!(seen, expected.map(|(low, high)| low | high << 16));
    let mut b = sct();
    start(&mut b, pre(255));
    b.clocks(256 * 7 + 255);
    assert_eq!(get(&mut b, COUNT) & 0xFFFF, 7);
    b.clocks(1);
    assert_eq!(get(&mut b, COUNT) & 0xFFFF, 8);
}

/// Section 23.6.20: "the value in the match register is the last value of the
/// counter before it is cleared to zero". Table 508: AUTOLIMIT has match 0 do
/// that, and sections 23.6.26 and 23.6.27: events set and clear the outputs.
#[test]
fn a_pwm_signal_has_a_period_of_match_0_and_a_clock() {
    let mut b = sct();
    set(
        &mut b,
        &[(CONFIG, UNIFY | AUTOLIMIT_L | NORELOAD_L), (matching(0), 99), (matching(1), 29)],
    );
    event(&mut b, 0, MATCH);
    event(&mut b, 1, MATCH | 1);
    set(&mut b, &[(out_set(0), 1), (out_clr(0), 2), (OUTPUT, 1), (CTRL, 0)]);
    let from = b.0.cycles();
    b.clocks(250);
    let seen = changes(&mut b, PINS[0], from);
    let expected = [(0, High), (30, Low), (100, High), (130, Low), (200, High), (230, Low)];
    assert_eq!(seen, expected);
}

/// Section 23.6.22: a match register is loaded from its reload register as the
/// counter is cleared, unless NORELOAD is set.
#[test]
fn the_match_registers_are_reloaded_at_a_limit() {
    for (config, second) in [(0, 9), (NORELOAD_L, 4)] {
        let mut b = sct();
        set(&mut b, &[(CONFIG, AUTOLIMIT_L | config), (matching(0), 4), (reload(0), 9)]);
        // There is no "write-through".
        assert_eq!(get(&mut b, matching(0)), 4);
        start(&mut b, 0);
        b.clocks(4);
        assert_eq!((get(&mut b, matching(0)), get(&mut b, COUNT) & 0xFFFF), (4, 4));
        b.clocks(1);
        assert_eq!((get(&mut b, matching(0)), get(&mut b, COUNT) & 0xFFFF), (second, 0));
        b.clocks(u64::from(second));
        assert_eq!(get(&mut b, COUNT) & 0xFFFF, second);
        b.clocks(1);
        assert_eq!(get(&mut b, COUNT) & 0xFFFF, 0);
    }
}

/// Section 23.6.11: REGMODE and the reloads are of each half.
#[test]
fn the_two_counters_have_match_registers_of_their_own() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, AUTOLIMIT_L | AUTOLIMIT_H)]);
    set(&mut b, &[(matching(0), 2 << 16 | 4), (reload(0), 6 << 16 | 5), (CTRL, 0)]);
    let seen = counts(&mut b, 8);
    let low = [1, 2, 3, 4, 0, 1, 2, 3];
    let high = [1, 2, 0, 1, 2, 3, 4, 5];
    assert_eq!(seen, std::array::from_fn::<_, 8, _>(|n| low[n] | high[n] << 16));
    assert_eq!(get(&mut b, matching(0)), 6 << 16 | 5);
}

/// Sections 23.6.3, 23.6.20 and 23.6.22: with BIDIR the counter counts up to
/// the limit, is "decremented if BIDIR is 1", and counts down to 0, where it
/// reloads.
#[test]
fn a_bidirectional_counter_goes_up_and_down() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, AUTOLIMIT_L), (matching(0), 3), (reload(0), 2), (CTRL, BIDIR)]);
    let mut seen = Vec::new();
    for _ in 0..12 {
        b.clocks(1);
        seen.push((get(&mut b, COUNT) & 0xFFFF, get(&mut b, CTRL) & DOWN));
    }
    let expected = [(1, 0), (2, 0), (3, 0), (2, 1), (1, 1), (0, 0)];
    let reloaded = [(1, 0), (2, 0), (1, 1), (0, 0), (1, 0), (2, 0)];
    assert_eq!(seen, [expected, reloaded].concat());
}

/// Section 23.6.13: with SETCLR "set and clear are reversed when counter L
/// [...] is counting down", for "center-aligned output waveforms without the
/// need to define additional events".
#[test]
fn one_event_makes_a_center_aligned_signal() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY | AUTOLIMIT_L | NORELOAD_L), (matching(0), 10)]);
    set(&mut b, &[(matching(1), 7), (out_set(0), 1), (out_set(1), 1), (OUTPUTDIRCTRL, 1)]);
    event(&mut b, 0, MATCH | 1);
    let from = start(&mut b, BIDIR);
    b.clocks(45);
    // The counter is at 7 after 7, 13, 27 and 33 clocks.
    let seen = changes(&mut b, PINS[0], from);
    assert_eq!(seen, [(8, High), (14, Low), (28, High), (34, Low)]);
    assert_eq!(changes(&mut b, PINS[1], from), [(8, High)]);
}

/// Table 532: DIRECTION has an event occur only while the counter counts up or
/// down, and is ignored without BIDIR.
#[test]
fn an_event_can_be_of_one_direction() {
    for (direction, seen) in [(0, [8, 14]), (UP_ONLY, [8, 28]), (DOWN_ONLY, [14, 34])] {
        let mut b = sct();
        set(&mut b, &[(CONFIG, UNIFY | AUTOLIMIT_L | NORELOAD_L), (matching(0), 10)]);
        set(&mut b, &[(matching(1), 7), (out_set(0), 1), (out_clr(0), 1), (RES, 3)]);
        event(&mut b, 0, MATCH | 1 | direction);
        let from = start(&mut b, BIDIR);
        b.clocks(36);
        let changes = changes(&mut b, PINS[0], from);
        assert_eq!(changes.iter().map(|change| change.0).take(2).collect::<Vec<_>>(), seen);
    }
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY), (matching(1), 7)]);
    event(&mut b, 0, MATCH | 1 | DOWN_ONLY);
    start(&mut b, 0);
    b.clocks(8);
    assert_eq!(get(&mut b, EVFLAG), 1);
}

/// Table 532: with MATCHMEM a match is active "whenever the counter value is
/// GREATER THAN OR EQUAL TO the value specified in the match register when
/// counting up, LESS THEN OR EQUAL TO the match value when counting down".
#[test]
fn a_match_can_last_beyond_its_value() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY | AUTOLIMIT_L | NORELOAD_L), (matching(0), 5), (matching(1), 3)]);
    event(&mut b, 0, MATCH | 1 | MATCHMEM);
    start(&mut b, BIDIR);
    let mut flags = Vec::new();
    for _ in 0..11 {
        b.clocks(1);
        flags.push(get(&mut b, EVFLAG));
        set(&mut b, &[(EVFLAG, 1)]);
    }
    // Before these clocks it was at 0 to 5, and 4 to 0.
    assert_eq!(flags, [0, 0, 0, 1, 1, 1, 0, 1, 1, 1, 0]);
}

/// Table 524: a flag is set as its event occurs, and cleared by writing 1.
/// Section 23.6.20: an event is in the clock in which the counter would be
/// incremented, which the prescaler puts off.
#[test]
fn a_match_sets_the_flag_of_its_event() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY), (matching(3), 5)]);
    event(&mut b, 7, MATCH | 3);
    start(&mut b, pre(1));
    b.clocks(11);
    assert_eq!((get(&mut b, COUNT), get(&mut b, EVFLAG)), (5, 0));
    b.clocks(1);
    assert_eq!((get(&mut b, COUNT), get(&mut b, EVFLAG)), (6, 1 << 7));
    set(&mut b, &[(EVFLAG, 1 << 6)]);
    assert_eq!(get(&mut b, EVFLAG), 1 << 7);
    set(&mut b, &[(EVFLAG, 1 << 7)]);
    assert_eq!(get(&mut b, EVFLAG), 0);
}

/// Section 23.7.6: the interrupt is requested by the flags that EVEN has.
#[test]
fn an_event_requests_the_interrupt() {
    for (enabled, interrupts) in [(1 << 7, 3), (1 << 6, 0)] {
        let mut b = clocked(Bench::counting(SCT0 + EVFLAG, 0xFFFF));
        set(&mut b, &[(CONFIG, UNIFY | AUTOLIMIT_L | NORELOAD_L), (matching(0), 999)]);
        event(&mut b, 7, MATCH);
        set(&mut b, &[(EVEN, enabled), (CTRL, 0)]);
        b.clocks(3500);
        assert_eq!(b.interrupts(IRQ), interrupts);
    }
}

/// Table 535: what the combinations of a match and a condition of an input
/// give, for an input that is high from the count 20 to the count 40.
#[test]
fn an_event_combines_a_match_and_an_input() {
    // The first clock with the event, by what it compares with.
    let expected = [
        (MATCH | LOW, 30, 31),
        (IO | LOW, 30, 1),
        (IO | RISE, 30, 24),
        (IO | FALL, 30, 44),
        (IO | HIGH, 30, 24),
        (OR | RISE, 30, 24),
        (OR | RISE, 10, 11),
        (OR | FALL, 30, 31),
        (AND | HIGH, 30, 31),
        (AND | LOW, 30, 0),
        (AND | LOW, 10, 11),
        (AND | HIGH, 10, 0),
        (AND | RISE, 23, 24),
        (AND | RISE, 24, 0),
        (AND | FALL, 43, 44),
    ];
    for (control, value, clock) in expected {
        let mut b = sct();
        let input = input(&mut b);
        set(&mut b, &[(CONFIG, UNIFY | INSYNC), (matching(0), value), (out_set(0), 1)]);
        event(&mut b, 0, control);
        let from = start(&mut b, 0);
        b.clocks(20);
        b.drive(input, Drive::High);
        b.clocks(20);
        b.drive(input, Drive::Low);
        b.clocks(20);
        let first = changes(&mut b, PINS[0], from).first().map_or(0, |change| change.0);
        assert_eq!(first, clock, "{control:#x} {value}");
    }
}

/// Table 535: an edge together with a match can occur "whenever HALT = 0", and
/// so while the prescaler does not let the counter count, or it is stopped. A
/// level cannot.
#[test]
fn an_edge_at_a_match_does_not_need_the_counter_to_count() {
    for (condition, flag) in [(RISE, 1), (HIGH, 0)] {
        let mut b = sct();
        let input = input(&mut b);
        set(&mut b, &[(CONFIG, UNIFY | INSYNC), (matching(0), 4), (COUNT, 4)]);
        event(&mut b, 0, AND | condition);
        start(&mut b, STOPPED);
        b.drive(input, Drive::High);
        b.clocks(8);
        assert_eq!(get(&mut b, EVFLAG), flag);
    }
}

/// Section 23.6.10: AIN is the input at the last clock edge, and SIN with
/// INSYNC "is delayed by three SCT clock cycles" from the input. Without it
/// SIN "is identical to the AIN bit value".
#[test]
fn input_has_the_level_and_the_synchronized_level() {
    for (config, seen) in [(INSYNC, [0, 1, 1, 0x1_0001]), (0, [0, 0x1_0001, 0x1_0001, 0x1_0001])] {
        let mut b = sct();
        let input = input(&mut b);
        set(&mut b, &[(CONFIG, config)]);
        assert_eq!(get(&mut b, INPUT), 0);
        b.drive(input, Drive::High);
        let mut inputs = vec![get(&mut b, INPUT)];
        for _ in 0..3 {
            b.clocks(1);
            inputs.push(get(&mut b, INPUT));
        }
        assert_eq!(inputs, seen);
    }
}

/// Section 23.6.23: the events of CAPCTRLn load CAPn with the count, here of
/// the edges of an input, whose pulse this measures.
#[test]
fn events_capture_the_counter() {
    let mut b = sct();
    let input = input(&mut b);
    set(&mut b, &[(CONFIG, UNIFY | INSYNC), (REGMODE, 0b110), (reload(1), 1), (reload(2), 2)]);
    event(&mut b, 0, IO | RISE);
    event(&mut b, 1, IO | FALL);
    start(&mut b, 0);
    for length in [100, 7, 70_000] {
        b.clocks(10);
        b.drive(input, Drive::High);
        b.clocks(length);
        b.drive(input, Drive::Low);
        b.clocks(10);
        let pulse = get(&mut b, matching(2)) - get(&mut b, matching(1));
        assert_eq!(u64::from(pulse), length);
    }
}

/// Figure 89: an event captures each counter by the half of CAPCTRL that is
/// for it. Section 23.6.11: REGMODE has a bit for each.
#[test]
fn an_event_can_capture_either_counter() {
    let mut b = sct();
    set(&mut b, &[(COUNT, 100 << 16), (REGMODE, 1 << 17 | 1 << 1), (reload(1), 1 << 16)]);
    set(&mut b, &[(REGMODE, 1 << 17), (matching(0), 5)]);
    event(&mut b, 0, MATCH);
    start(&mut b, 0);
    b.clocks(10);
    assert_eq!(get(&mut b, matching(1)), 105 << 16);
}

/// Sections 23.6.5 to 23.6.7. A halted counter has no events, and "a HALT
/// condition can only be removed when software clears the HALT bit". A stopped
/// one "remains at its current value", and its events go on.
#[test]
fn events_stop_start_and_halt_a_counter() {
    let mut b = sct();
    let input = input(&mut b);
    set(&mut b, &[(CONFIG, UNIFY | INSYNC), (matching(0), 20), (matching(1), 40)]);
    event(&mut b, 0, MATCH | MATCHMEM | 1);
    event(&mut b, 1, IO | RISE);
    event(&mut b, 2, IO | FALL);
    set(&mut b, &[(HALT, 1), (START, 2), (STOP, 4), (CTRL, STOPPED)]);
    b.clocks(10);
    assert_eq!(get(&mut b, COUNT), 0);
    b.drive(input, Drive::High);
    b.clocks(14);
    assert_eq!((get(&mut b, COUNT), get(&mut b, CTRL) & 0xFFFF), (10, 0));
    b.drive(input, Drive::Low);
    b.clocks(50);
    assert_eq!((get(&mut b, COUNT), get(&mut b, CTRL) & 0xFFFF), (13, STOPPED));
    b.drive(input, Drive::High);
    b.clocks(50);
    assert_eq!((get(&mut b, COUNT), get(&mut b, CTRL) & 0xFFFF), (40, HALTED));
    set(&mut b, &[(EVFLAG, 0xFFFF)]);
    b.drive(input, Drive::Low);
    b.clocks(10);
    assert_eq!(get(&mut b, EVFLAG), 0);
}

/// Section 23.6.4: "any of the events selected in this register" clear the
/// counter, and section 23.7.7: one "caused by an I/O signal can clear a
/// non-zero pre-scaler".
#[test]
fn an_input_can_limit_the_counter() {
    let mut b = sct();
    let input = input(&mut b);
    set(&mut b, &[(CONFIG, UNIFY | INSYNC), (LIMIT, 1)]);
    event(&mut b, 0, IO | RISE);
    start(&mut b, pre(9));
    b.clocks(95);
    b.drive(input, Drive::High);
    b.clocks(4);
    assert_eq!(get(&mut b, COUNT), 0);
    b.clocks(9);
    assert_eq!(get(&mut b, COUNT), 0);
    b.clocks(1);
    assert_eq!(get(&mut b, COUNT), 1);
}

/// Table 509: the bits but STOP and HALT can be written only while the counter
/// is stopped or halted, CLRCTR only works while it is halted and reads as 0,
/// and HALT clears STOP.
#[test]
fn control_bits_are_written_while_the_counter_does_not_run() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY)]);
    let control = |b: &mut Bench| get(b, CTRL) & 0xFFFF;
    set(&mut b, &[(CTRL, HALTED | STOPPED | BIDIR | pre(3) | DOWN)]);
    assert_eq!(control(&mut b), HALTED | BIDIR | pre(3));
    set(&mut b, &[(CTRL, 0)]);
    b.clocks(5);
    set(&mut b, &[(CTRL, BIDIR | pre(7) | CLRCTR)]);
    assert_eq!((control(&mut b), get(&mut b, COUNT)), (0, 5));
    set(&mut b, &[(CTRL, STOPPED)]);
    set(&mut b, &[(CTRL, STOPPED | pre(7) | CLRCTR)]);
    assert_eq!((control(&mut b), get(&mut b, COUNT)), (STOPPED | pre(7), 5));
    set(&mut b, &[(CTRL, HALTED)]);
    set(&mut b, &[(CTRL, HALTED | CLRCTR)]);
    assert_eq!((control(&mut b), get(&mut b, COUNT)), (HALTED, 0));
}

/// Sections 23.6.8, 23.6.9, 23.6.12 and 23.6.20: writes to these registers of
/// a counter that is not halted are bus errors, which table 526 has in
/// CONFLAG. "A word write to certain L and H registers can be half successful
/// and half unsuccessful."
#[test]
fn a_write_to_a_running_counter_is_a_bus_error() {
    const BUSERRL: u32 = 1 << 30;
    const BUSERRH: u32 = 1 << 31;
    let mut b = sct();
    for register in [COUNT, STATE, OUTPUT, matching(4)] {
        set(&mut b, &[(CTRL, HALTED | HALTED << 16), (register, 0), (CTRL, HALTED << 16)]);
        let fault = refused(
            &mut b,
            register,
            Size::Word,
            0x3_0003 & if register == OUTPUT { 3 } else { !0 },
        );
        assert!(fault.contains(BUS_ERROR), "{fault}");
        assert_eq!(get(&mut b, CONFLAG), BUSERRL, "{register:#x}");
        let value = get(&mut b, register);
        let expected = if register == OUTPUT { 0 } else { 3 };
        assert_eq!(value >> 16, expected, "{register:#x}");
    }
    set(&mut b, &[(CTRL, STOPPED << 16 | HALTED)]);
    refused(&mut b, COUNT, Size::Word, 0);
    assert_eq!(get(&mut b, CONFLAG), BUSERRH);
    set(&mut b, &[(CONFLAG, 0x3FF)]);
    assert_eq!(get(&mut b, CONFLAG), BUSERRH);
}

/// Section 23.6: the L registers "can also be written individually", and those
/// of H not (section 23.5.1). Sections 23.6.2 and 23.6.15: a half-word write
/// of CONFIG and DMAREQn is a bus error.
#[test]
fn the_lower_half_of_a_register_can_be_written_alone() {
    let mut b = sct();
    let halved = [LIMIT, HALT, STOP, START, COUNT, REGMODE, matching(5), reload(5)];
    for register in halved {
        set(&mut b, &[(register, 0x0007_0006)]);
        b.0.write(SCT0 + register, Size::Half, 0x1234).unwrap();
        assert_eq!(get(&mut b, register), 0x0007_1234, "{register:#x}");
        let halves = [0, 2].map(|half| b.0.read(SCT0 + register + half, Size::Half).unwrap());
        assert_eq!(halves, [0x1234, 7]);
        let fault = refused(&mut b, register + 2, Size::Half, 0);
        assert!(fault.contains("the upper half"), "{fault}");
        set(&mut b, &[(register, 0)]);
    }
    b.0.write(SCT0 + CTRL, Size::Half, 0).unwrap();
    assert_eq!(get(&mut b, CTRL), HALTED << 16);
    for register in [CONFIG, DMAREQ0, DMAREQ1] {
        let fault = refused(&mut b, register, Size::Half, 0);
        assert!(fault.contains(BUS_ERROR), "{fault}");
    }
}

/// Section 23.6.14: what an output does that is set and cleared at once, with
/// SETCLR of OUTPUTDIRCTRL too while the counter counts down. A change that is
/// not made sets NCFLAG, which CONEN has request the interrupt (section
/// 23.6.18).
#[test]
fn a_conflict_of_an_output_is_resolved() {
    for (resolution, reversed, levels) in [
        (0, 0, [Low, Low]),
        (1, 0, [High, High]),
        (1, 1, [High, Low]),
        (2, 1, [Low, High]),
        (3, 1, [High, Low]),
    ] {
        let mut b = sct();
        set(&mut b, &[(CONFIG, UNIFY | AUTOLIMIT_L | NORELOAD_L), (matching(0), 10)]);
        set(&mut b, &[(matching(1), 7), (out_set(0), 1), (out_clr(0), 1)]);
        set(&mut b, &[(RES, resolution), (OUTPUTDIRCTRL, reversed)]);
        event(&mut b, 0, MATCH | 1);
        start(&mut b, BIDIR);
        let seen = [10, 10].map(|clocks| {
            b.clocks(clocks);
            b.level(PINS[0])
        });
        assert_eq!(seen, levels, "{resolution} {reversed}");
        assert_eq!(get(&mut b, CONFLAG), u32::from(resolution == 0));
    }
    let mut b = clocked(Bench::counting(SCT0 + CONFLAG, 1 << 4));
    set(&mut b, &[(CONFIG, UNIFY), (matching(0), 10), (out_set(4), 1), (out_clr(4), 1)]);
    event(&mut b, 0, MATCH);
    set(&mut b, &[(CONEN, 1 << 4), (CTRL, 0)]);
    b.clocks(200);
    assert_eq!((b.interrupts(IRQ), get(&mut b, CONFLAG)), (1, 0));
}

/// Section 23.6.3: with two counters, "events can only modify the state of the
/// outputs when neither counter is halted".
#[test]
fn a_halted_counter_keeps_the_outputs_as_they_are() {
    for (high, level) in [(HALTED, Low), (STOPPED, High), (0, High)] {
        let mut b = sct();
        set(&mut b, &[(matching(0), 10), (out_set(0), 1)]);
        event(&mut b, 0, MATCH);
        start(&mut b, high << 16);
        b.clocks(20);
        assert_eq!((get(&mut b, EVFLAG), b.level(PINS[0])), (1, level));
    }
}

/// Table 532: "The detection of edges on outputs lag the conditions that
/// switch the outputs by one SCT clock."
#[test]
fn an_event_sees_an_output_a_clock_later() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY), (matching(0), 10), (out_set(0), 1), (out_set(1), 2)]);
    event(&mut b, 0, MATCH);
    event(&mut b, 1, IO | OUTSEL | io(0) | RISE);
    let from = start(&mut b, 0);
    b.clocks(20);
    assert_eq!(changes(&mut b, PINS[0], from), [(11, High)]);
    assert_eq!(changes(&mut b, PINS[1], from), [(12, High)]);
}

/// Section 23.7.13 with figure 93 and table 536: the input at the end of a
/// period selects which of two duty cycles the next ones have.
#[test]
fn the_state_selects_the_events_of_the_manuals_example() {
    let mut b = sct();
    let input = input(&mut b);
    b.drive(input, Drive::High);
    set(&mut b, &[(CONFIG, UNIFY | INSYNC | AUTOLIMIT_L)]);
    for (n, value) in (0..).zip([99, 20, 40, 60, 90]) {
        set(&mut b, &[(matching(n), value), (reload(n), value)]);
    }
    let events = [
        (MATCH | 1, 1),
        (MATCH | 2, 1),
        (AND | LOW | STATELD | statev(1), 1),
        (MATCH | 3, 2),
        (MATCH | 4, 2),
        (AND | HIGH | STATELD, 2),
    ];
    for (n, (control, states)) in (0..).zip(events) {
        set(&mut b, &[(ev_ctrl(n), control), (ev_state(n), states)]);
    }
    set(&mut b, &[(out_set(0), 1 << 0 | 1 << 3), (out_clr(0), 1 << 1 | 1 << 4)]);
    let from = start(&mut b, 0);
    b.clocks(150);
    b.drive(input, Drive::Low);
    b.clocks(100);
    assert_eq!(get(&mut b, STATE), 1);
    b.drive(input, Drive::High);
    b.clocks(100);
    assert_eq!(get(&mut b, STATE), 0);
    let seen = changes(&mut b, PINS[0], from);
    let clocks: Vec<_> = seen.iter().map(|change| change.0).collect();
    assert_eq!(clocks, [21, 41, 121, 141, 261, 291, 321, 341]);
}

/// Table 532: without STATELD STATEV "is added into STATE (the carry-out is
/// ignored)", and the highest of the events has its say. Section 23.7.5: in a
/// state beyond the 16 "all further events are ignored while the counter is
/// still running".
#[test]
fn a_state_beyond_the_masks_is_locked() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY | AUTOLIMIT_L | NORELOAD_L), (matching(0), 9)]);
    set(&mut b, &[(ev_ctrl(3), MATCH | statev(7)), (ev_state(3), 0xFFFF)]);
    set(&mut b, &[(ev_ctrl(2), MATCH | STATELD | statev(30)), (ev_state(2), 0xFFFF)]);
    set(&mut b, &[(STATE, 2), (CTRL, 0)]);
    let states = [0; 4].map(|_| {
        b.clocks(10);
        get(&mut b, STATE)
    });
    assert_eq!(states, [9, 16, 16, 16]);
    assert_eq!(get(&mut b, COUNT), 0);
    set(&mut b, &[(CTRL, HALTED), (ev_ctrl(3), MATCH | statev(30)), (STATE, 3), (CTRL, 0)]);
    b.clocks(10);
    assert_eq!(get(&mut b, STATE), 1);
}

/// Section 23.6.9: each counter has a state, which its events change, and by
/// table 531 which enables them.
#[test]
fn the_counters_have_states_of_their_own() {
    let mut b = sct();
    set(&mut b, &[(matching(0), 20 << 16 | 10)]);
    event(&mut b, 0, MATCH | STATELD | statev(3));
    event(&mut b, 1, MATCH | HEVENT | STATELD | statev(5));
    start(&mut b, 0);
    b.clocks(15);
    assert_eq!(get(&mut b, STATE), 3);
    b.clocks(15);
    assert_eq!(get(&mut b, STATE), 5 << 16 | 3);
}

/// Table 508: in CLKMODE 1 the counter and its prescaler count only "when the
/// designated edge is detected on the input selected by the CKSEL field".
#[test]
fn a_counter_can_count_the_edges_of_an_input() {
    for (select, seen) in [(0, [1, 1, 2, 2]), (1, [0, 1, 1, 2])] {
        let mut b = sct();
        let input = input(&mut b);
        set(&mut b, &[(CONFIG, UNIFY | INSYNC | SAMPLED | select << 3), (CTRL, 0)]);
        let counts = [Drive::High, Drive::Low, Drive::High, Drive::Low].map(|drive| {
            b.drive(input, drive);
            b.clocks(10);
            get(&mut b, COUNT)
        });
        assert_eq!(counts, seen);
    }
}

/// Table 372: the inputs come from the pins SCT_GPI0 to 7, MAT0 of the CTIMERs
/// and the comparator, and none is selected after reset.
#[test]
fn inputmux_selects_the_inputs() {
    let mut b = sct();
    let inmux = |n: u32| SCT0_INMUX0 + 4 * n;
    for n in 0..7 {
        assert_eq!(b.read(inmux(n)), 0x1F);
    }
    // SCT_GPI5 is on PIO0_5.
    let pin = b.driver_add("PIO0_5");
    b.drive(pin, Drive::High);
    b.write(iocon(5), DIGIMODE | 4);
    b.write(inmux(6), 5);
    b.write(inmux(1), 0xB);
    b.clocks(8);
    assert_eq!(get(&mut b, INPUT), 1 << 22 | 1 << 6);
    // CTIMER3 sets MAT0.
    b.write(SYSCON + 0x228, 1 << 21);
    b.write(0x4002_9000 + 0x3C, 1);
    b.clocks(8);
    assert_eq!(get(&mut b, INPUT), 0x42 << 16 | 0x42);
    assert_eq!(b.findings(), []);
    for (select, what) in [(0x0D, "an input of the SCTimer but from"), (0x20, "a reserved bit")] {
        let refused = b.refusal(inmux(0), select);
        assert!(refused.contains(what), "{refused}");
    }
}

/// An input whose level is not clear is a finding once an event uses it. One
/// that only a halted counter would use is none.
#[test]
fn an_input_that_floats_is_a_finding() {
    let mut b = sct();
    b.write(iocon(0), DIGIMODE | 4);
    b.write(SCT0_INMUX0, 0);
    event(&mut b, 0, IO | RISE);
    b.clocks(10);
    assert_eq!(b.findings(), []);
    assert!(b.0.write(SCT0 + CTRL, Size::Word, 0).is_err());
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "SCT0")]);
}

/// Sections 23.6.11 and 23.6.23: with UNIFY "only the _L bits are used", which
/// NXP's driver writes alone. COUNT and MATCH have 32 bits then.
#[test]
fn the_lower_half_can_be_written_for_the_unified_counter() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY)]);
    for register in [CTRL, LIMIT, REGMODE, reload(3)] {
        b.0.write(SCT0 + register, Size::Half, 4).unwrap();
        assert_eq!(get(&mut b, register) & 0xFFFF, 4, "{register:#x}");
    }
    for register in [COUNT, matching(0)] {
        let fault = refused(&mut b, register, Size::Half, 0);
        assert!(fault.contains("less than a word"), "{fault}");
    }
}

/// Table 508: INSYNC may be cleared for an input if "the SCT clock frequency
/// does not exceed 100 MHz".
#[test]
fn an_input_without_insync_is_a_finding_above_100_mhz() {
    for (insync, findings) in [(INSYNC, vec![]), (0, vec![(FindingKind::SpeedGrade, FAST)])] {
        let mut b = clocked(crate::pll::at_150_mhz());
        input(&mut b);
        set(&mut b, &[(CONFIG, UNIFY | insync)]);
        event(&mut b, 0, IO | RISE);
        assert_eq!(b.findings(), []);
        assert_eq!(b.0.write(SCT0 + CTRL, Size::Word, 0).is_ok(), insync != 0);
        assert_eq!(b.findings(), findings);
    }
}

const FAST: &str = "an input of the SCTimer without INSYNC above 100 MHz";

/// Section 23.6.15: an event requests a transfer, as DEV has, or a reload, with
/// DRL. DRQ stays until the DMA takes it.
#[test]
fn an_event_triggers_a_dma() {
    const DRL: u32 = 1 << 30;
    const DRQ: u32 = 1 << 31;
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY | AUTOLIMIT_L), (matching(0), 99), (reload(0), 199)]);
    event(&mut b, 5, MATCH);
    set(&mut b, &[(DMAREQ0, 1 << 5), (DMAREQ1, DRL), (CTRL, 0)]);
    b.clocks(99);
    assert_eq!([DMAREQ0, DMAREQ1].map(|register| get(&mut b, register)), [1 << 5, DRL]);
    b.clocks(1);
    let requests = [DMAREQ0, DMAREQ1].map(|register| get(&mut b, register));
    assert_eq!(requests, [DRQ | 1 << 5, DRQ | DRL]);

    use crate::dma::{
        CFGVALID, CLRTRIG, DMA0, DSTINC, ENABLESET, FROM, SRCINC, TO, WORDS, cfg, transfers,
        xfercfg,
    };
    for (input, register, value) in [(19, DMAREQ0, 1 << 5), (20, DMAREQ1, DRL)] {
        let mut b = sct();
        b.dma_on();
        set(&mut b, &[(CONFIG, UNIFY | AUTOLIMIT_L), (matching(0), 599), (reload(0), 599)]);
        event(&mut b, 5, MATCH);
        // Each trigger, of a rising edge, is good for one transfer.
        b.write(0x4000_60E0, input);
        b.write(FROM, 7);
        b.descriptor_set(0, FROM, TO, 0);
        b.write(DMA0 + cfg(0), 1 << 1 | 1 << 4 | 1 << 6);
        b.write(DMA0 + ENABLESET, 1);
        b.write(DMA0 + xfercfg(0), CFGVALID | CLRTRIG | WORDS | SRCINC | DSTINC | transfers(4));
        set(&mut b, &[(register, value), (CTRL, 0)]);
        for left in [3, 2, 1] {
            b.clocks(620);
            assert_eq!(b.transfers_left(0), left, "request {input}");
            assert_eq!(get(&mut b, register), value);
        }
    }
}

/// Without its clock the SCT stands still, and its reset by SYSCON is that of
/// the chip.
#[test]
fn the_sct_stops_without_its_clock_and_has_a_reset() {
    let mut b = sct();
    set(&mut b, &[(CONFIG, UNIFY), (OUTPUT, 1), (CTRL, 0)]);
    b.clocks(10);
    b.write(AHBCLKCTRLCLR1, SCT_BIT);
    b.clocks(100);
    b.write(AHBCLKCTRLSET1, SCT_BIT);
    let count = get(&mut b, COUNT);
    assert!((10..=12).contains(&count), "{count}");
    assert_eq!(b.level(PINS[0]), High);
    b.write(PRESETCTRLSET1, SCT_BIT);
    b.write(PRESETCTRLCLR1, SCT_BIT);
    b.clocks(2);
    assert_eq!([CONFIG, CTRL, COUNT].map(|n| get(&mut b, n)), [INSYNC, 0x0004_0004, 0]);
    assert_eq!(b.level(PINS[0]), Low);
}

/// Tables 89 and 109: the clock of the input 7 can be selected and divided.
/// Using it is a fault.
#[test]
fn the_clock_of_input_7_has_no_model() {
    let mut b = sct();
    assert_eq!((b.read(SCTCLKSEL), b.read(SCTCLKDIV)), (7, 1 << 30));
    assert_eq!(get(&mut b, INPUT), 0);
    b.write(SCTCLKDIV, 3);
    b.write(SCTCLKSEL, 3);
    let refused = b.0.read(SCT0 + INPUT, Size::Word).unwrap_err().to_string();
    assert!(refused.contains("the input 7 of the SCTimer"), "{refused}");
    assert!(b.refusal(SCTCLKSEL, 5).contains("the pin MCLK"));
}

#[test]
fn what_the_sct_has_no_model_for_is_a_fault() {
    let writes: [(Writes, u32, u32, &str); 14] = [
        (&[], CONFIG, 1 << 19, "a reserved bit"),
        (&[], CONFIG, 2 << 1, "a CLKMODE of the SCTimer"),
        (&[], CTRL, 1 << 13, "a reserved bit"),
        (&[], STATE, 1 << 5, "a reserved bit"),
        (&[], OUTPUT, 1 << 10, "a reserved bit"),
        (&[], INPUT, 0, "only read"),
        (&[], OUTPUTDIRCTRL, 3 << 4, "the reserved SETCLRn"),
        (&[], ev_ctrl(1), 3 << 21, "the reserved DIRECTION"),
        (&[(REGMODE, 1)], matching(0), 1, "a write to a capture register"),
        (&[(CTRL, 0)], CONFIG, UNIFY, "a change of the SCTimer's clock or UNIFY"),
        (&[(CONFIG, UNIFY), (ev_state(0), 1), (ev_ctrl(0), MATCH | HEVENT)], CTRL, 0, "with UNIFY"),
        (&[(CONFIG, UNIFY), (OUTPUTDIRCTRL, 2)], CTRL, 0, "with UNIFY"),
        (&[(REGMODE, 1), (ev_state(0), 1)], CTRL, 0, "that matches a capture register"),
        (&[(ev_state(0), 1), (ev_ctrl(0), IO | io(7))], CTRL, 0, "the input 7 of the SCTimer"),
    ];
    for (before, register, value, what) in writes {
        let mut b = sct();
        set(&mut b, before);
        let refused = b.refusal(SCT0 + register, value);
        assert!(refused.contains(what), "{refused}");
    }
}

/// What the manual does not say is a fault as it happens.
#[test]
fn what_the_manual_leaves_open_is_a_fault() {
    let cases: [(Writes, u32, &str); 3] = [
        (&[(START, 1), (STOP, 1)], 0, "a start and a stop"),
        (&[(LIMIT, 1)], STOPPED, "a limit of a stopped counter"),
        (&[(LIMIT, 1)], BIDIR, "turns at 0"),
    ];
    for (registers, control, what) in cases {
        let mut b = sct();
        set(&mut b, registers);
        set(&mut b, &[(CONFIG, UNIFY), (EVEN, 1)]);
        event(&mut b, 0, IO | LOW);
        start(&mut b, control);
        let fault = b.wait(Time::from_us(1)).unwrap_err().to_string();
        assert!(fault.contains(what), "{fault}");
    }
}
