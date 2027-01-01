//! What the CCL of an ATtiny1614 makes of its inputs. The test bench writes
//! its registers, as the program would, and drives the pins. Section numbers
//! are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::finding::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{self, High, HighZ, Low};
use microsim_core::sim::net::Level;

use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, assert_fault};

const CTRLA: u32 = 0x1C0;
const SEQCTRL0: u32 = 0x1C1;
const LUT0CTRLA: u32 = 0x1C5;
const LUT0CTRLB: u32 = 0x1C6;
const LUT0CTRLC: u32 = 0x1C7;
const TRUTH0: u32 = 0x1C8;
const LUT1CTRLA: u32 = 0x1C9;
const LUT1CTRLB: u32 = 0x1CA;
const LUT1CTRLC: u32 = 0x1CB;
const TRUTH1: u32 = 0x1CC;

const PORTA_OUT: u32 = 0x404;
const PORTA_PIN4CTRL: u32 = 0x414;
const ASYNCCH0: u32 = 0x182;
const ASYNCUSER2: u32 = 0x194;
const ASYNCUSER4: u32 = 0x196;
const EVOUT0: u32 = 0x19A;
const PORTMUX_CTRLA: u32 = 0x200;
const TCA0: u32 = 0xA00;
const TCB0: u32 = 0xA40;
const USART0: u32 = 0x800;
const SPI0: u32 = 0x820;
const SLPCTRL: u32 = 0x50;

const RUNSTDBY: u8 = 1 << 6;
const ENABLE: u8 = 1 << 0;
const DFF: u8 = 1;
const JK: u8 = 2;
const LATCH: u8 = 3;
const RS: u8 = 4;
const EDGEDET: u8 = 1 << 7;
const CLKSRC: u8 = 1 << 6;
const SYNCH: u8 = 1 << 4;
const FILTER: u8 = 2 << 4;
const OUTEN: u8 = 1 << 3;

const FEEDBACK: u8 = 1;
const LINK: u8 = 2;
const EVENT0: u8 = 3;
const IO: u8 = 5;

/// The tables of a LUT whose output is one of its inputs, or its inverse, and
/// one that is always 1.
const IN0: u8 = 0b1010_1010;
const NOT_IN0: u8 = 0b0101_0101;
const IN1: u8 = 0b1100_1100;
const IN2: u8 = 0b1111_0000;
const ONE: u8 = 0xFF;

/// LUT0's IN1 and IN2, and the LUTs' outputs.
const PIN1: &str = "PA1";
const PIN2: &str = "PA2";
const OUT0: &str = "PA4";
const OUT1: &str = "PA7";

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");
const SLEEP: &[u8] = avr_asm!(mcu = "attiny1614", "sleep\n rjmp .-2");

fn set(mcu: &mut Bench, writes: &[(u32, u8)]) {
    for &(addr, value) in writes {
        mcu.put(addr, value).unwrap();
    }
}

/// A chip with the program `elf`, which has run a little, with IN1 and IN2 low
/// and `writes` made. The CCL is on.
fn with(elf: &[u8], writes: &[(u32, u8)]) -> Bench {
    started(Bench::new(elf), writes)
}

fn started(mut mcu: Bench, writes: &[(u32, u8)]) -> Bench {
    mcu.pin(PIN1, Low);
    mcu.pin(PIN2, Low);
    mcu.run_to(9);
    set(&mut mcu, writes);
    set(&mut mcu, &[(CTRLA, ENABLE)]);
    mcu.run_for(11);
    mcu
}

fn bench(writes: &[(u32, u8)]) -> Bench {
    with(IDLE, writes)
}

/// LUT0 with IN1 as its output, and `ctrla`.
fn follower(ctrla: u8) -> [(u32, u8); 3] {
    [(LUT0CTRLB, IO << 4), (TRUTH0, IN1), (LUT0CTRLA, ctrla | OUTEN | ENABLE)]
}

/// Drive IN1 from the edge `cycle` on, and run past it.
fn input(mcu: &mut Bench, drive: Drive, cycle: u64) {
    mcu.pin_at(PIN1, drive, cycle);
    mcu.run_to(cycle);
}

/// The edges at which `pin` changed after `from`, counted from it.
fn edges(mcu: &Bench, pin: &str, from: u64) -> Vec<u64> {
    mcu.edges(pin).into_iter().filter(|&at| at > from).map(|at| at - from).collect()
}

/// Section 28.4: they are all 0 after a reset, and read back.
#[test]
fn the_registers_keep_their_bits() {
    let mut mcu = Bench::new(IDLE);
    for (addr, bits) in [
        (SEQCTRL0, RS),
        (LUT0CTRLB, 0x87),
        (LUT0CTRLC, 0x08),
        (TRUTH0, 0x5A),
        (LUT1CTRLB, 0x34),
        (LUT1CTRLC, 0x0D),
        (TRUTH1, 0xA5),
        (LUT0CTRLA, EDGEDET | CLKSRC | FILTER | OUTEN),
        (LUT1CTRLA, SYNCH),
        (CTRLA, RUNSTDBY),
    ] {
        assert_eq!(mcu.get(addr), 0);
        mcu.put(addr, bits).unwrap();
        assert_eq!(mcu.get(addr), bits);
    }
}

/// Table 28-2.
#[test]
fn the_truth_table_has_the_output_of_each_combination() {
    for truth in [0b1001_0110, 0b1000_0000, 0b0001_1101] {
        let lut = [(LUT0CTRLB, IO << 4), (LUT0CTRLC, IO), (TRUTH0, truth)];
        let mut mcu = bench(&lut);
        set(&mut mcu, &[(CTRLA, 0), (LUT0CTRLA, OUTEN | ENABLE), (CTRLA, ENABLE)]);
        for index in [0, 2, 4, 6] {
            mcu.pin(PIN1, if index & 2 != 0 { High } else { Low });
            mcu.pin(PIN2, if index & 4 != 0 { High } else { Low });
            mcu.run_for(2);
            let expected = if truth >> index & 1 != 0 { Level::High } else { Level::Low };
            assert_eq!(mcu.level(OUT0), expected, "{truth:#010b} {index}");
        }
    }
}

/// Section 28.3.2.4: "by default, the LUT output is a combinational function of
/// the LUT inputs".
#[test]
fn without_a_filter_the_output_follows_between_the_edges() {
    let mut mcu = bench(&follower(0));
    let between = mcu.time_of_cycle(25) + Time::from_ns(100);
    mcu.pin_from(PIN1, High, between);
    mcu.run_to(30);
    assert_eq!(mcu.changed(OUT0), between);
    assert_eq!(mcu.level(OUT0), Level::High);
}

/// Section 28.5.3: "the pin configuration of the PORT I/O Controller is
/// overridden".
#[test]
fn outen_makes_the_pin_an_output() {
    let mut mcu = bench(&[(PORTA_OUT, 1 << 4), (TRUTH0, 0), (LUT0CTRLA, OUTEN | ENABLE)]);
    assert_eq!(mcu.level(OUT0), Level::Low);
    // INVEN is still the port's.
    set(&mut mcu, &[(PORTA_PIN4CTRL, 1 << 7)]);
    mcu.run_for(4);
    assert_eq!(mcu.level(OUT0), Level::High);
    set(&mut mcu, &[(CTRLA, 0)]);
    mcu.run_for(4);
    assert_eq!(mcu.level(OUT0), Level::Floating);
}

/// Section 28.3.2.1: both the CCL and the LUT have an ENABLE.
#[test]
fn a_disabled_lut_leaves_its_pin_alone() {
    for ctrla in [OUTEN, ENABLE] {
        let mcu = bench(&[(TRUTH0, ONE), (LUT0CTRLA, ctrla)]);
        assert_eq!(mcu.level(OUT0), Level::Floating);
    }
}

/// Figure 28-5: SYNCH is the output of the second flip-flop.
#[test]
fn the_synchroniser_delays_by_two_cycles() {
    let mut mcu = bench(&follower(SYNCH));
    input(&mut mcu, High, 30);
    input(&mut mcu, Low, 40);
    mcu.run_to(50);
    assert_eq!(edges(&mcu, OUT0, 30), [2, 12]);
}

/// Figure 28-5, and section 28.3.2.4: "the output will be delayed by two to
/// five CLK cycles".
#[test]
fn the_filter_delays_by_four_cycles() {
    let mut mcu = bench(&follower(FILTER));
    input(&mut mcu, High, 30);
    input(&mut mcu, Low, 40);
    mcu.run_to(50);
    assert_eq!(edges(&mcu, OUT0, 30), [4, 14]);
}

/// Figure 28-5: the fourth flip-flop needs the second and the third to agree.
#[test]
fn the_filter_drops_a_pulse_of_one_cycle() {
    for (length, expected) in [(1, vec![]), (2, vec![4, 6])] {
        let mut mcu = bench(&follower(FILTER));
        input(&mut mcu, High, 30);
        input(&mut mcu, Low, 30 + length);
        mcu.run_to(50);
        assert_eq!(edges(&mcu, OUT0, 30), expected, "{length}");
    }
}

/// Figure 28-6, section 28.3.2.5: "a pulse when detecting a rising edge".
#[test]
fn the_edge_detector_gives_a_pulse_of_a_cycle() {
    for (filter, delay) in [(SYNCH, 2), (FILTER, 4)] {
        let mut mcu = bench(&follower(filter | EDGEDET));
        input(&mut mcu, High, 30);
        input(&mut mcu, Low, 40);
        mcu.run_to(60);
        assert_eq!(edges(&mcu, OUT0, 30), [delay, delay + 1]);
    }
}

/// Section 28.3.2.5: "to avoid unpredictable behavior, a valid filter option
/// must be enabled as well".
#[test]
fn an_edge_detector_without_a_filter_faults() {
    let mut mcu = Bench::new(IDLE);
    set(&mut mcu, &[(LUT0CTRLA, EDGEDET | ENABLE)]);
    assert_fault(&mcu.put(CTRLA, ENABLE).unwrap_err(), "CCL", "edge detector without a filter");
}

/// Section 28.3.2.7: IN\[2\] clocks the filter, and "is treated as MASKed (low)
/// in the truth table".
#[test]
fn clksrc_has_in2_clock_the_lut() {
    let mut mcu = bench(&[
        (LUT0CTRLB, IO << 4),
        (LUT0CTRLC, IO),
        // Only while IN2 is low.
        (TRUTH0, IN1 & !IN2),
        (LUT0CTRLA, CLKSRC | SYNCH | OUTEN | ENABLE),
    ]);
    input(&mut mcu, High, 30);
    for edge in [40, 50, 60] {
        mcu.pin_at(PIN2, High, edge);
        mcu.run_to(edge + 2);
        mcu.pin(PIN2, Low);
        mcu.run_to(edge + 4);
    }
    assert_eq!(edges(&mcu, OUT0, 30), [20]);
}

/// The two LUTs with `seqsel`, LUT0 with IN1 as its output, and LUT1 with
/// `truth`, which has IN1 as its event 0.
fn sequential(seqsel: u8, truth: u8) -> Vec<(u32, u8)> {
    let mut writes = vec![
        // The event of PA1.
        (ASYNCCH0, 0x0B),
        (ASYNCUSER2 + 1, 3),
        (SEQCTRL0, seqsel),
        (LUT1CTRLB, EVENT0),
        (TRUTH1, truth),
        (LUT1CTRLA, ENABLE),
    ];
    writes.extend(follower(0));
    writes
}

/// Table 28-3.
#[test]
fn a_d_flip_flop_takes_d_at_an_edge_with_g() {
    let mut mcu = bench(&sequential(DFF, ONE));
    let between = mcu.time_of_cycle(30) + Time::from_ns(100);
    mcu.pin_from(PIN1, High, between);
    mcu.run_to(40);
    assert_eq!(edges(&mcu, OUT0, 30), [1]);
    // G is IN1 too, so it holds what D was.
    let mut mcu = bench(&sequential(DFF, IN0));
    input(&mut mcu, High, 30);
    input(&mut mcu, Low, 40);
    mcu.run_to(50);
    assert_eq!(edges(&mcu, OUT0, 30), [1]);
}

/// Table 28-4.
#[test]
fn a_jk_flip_flop_sets_clears_and_toggles() {
    // K is the inverse of J.
    let mut mcu = bench(&sequential(JK, NOT_IN0));
    input(&mut mcu, High, 30);
    input(&mut mcu, Low, 40);
    mcu.run_to(50);
    assert_eq!(edges(&mcu, OUT0, 30), [1, 11]);
    // J and K are the same.
    let mut mcu = bench(&sequential(JK, IN0));
    input(&mut mcu, High, 30);
    input(&mut mcu, Low, 34);
    mcu.run_to(50);
    assert_eq!(edges(&mcu, OUT0, 30), [1, 2, 3, 4]);
}

/// Table 28-6. The latch has no clock.
#[test]
fn an_rs_latch_keeps_what_was_set() {
    let mut mcu = bench(&sequential(RS, 0));
    let between = mcu.time_of_cycle(30) + Time::from_ns(100);
    mcu.pin_from(PIN1, High, between);
    mcu.run_to(34);
    mcu.pin(PIN1, Low);
    mcu.run_to(40);
    assert_eq!(mcu.changed(OUT0), between);
    assert_eq!(mcu.level(OUT0), Level::High);
    // Section 28.3.2.6: "when the even LUT is disabled, the latch is
    // asynchronously cleared".
    set(&mut mcu, &[(LUT0CTRLA, OUTEN)]);
    mcu.run_for(2);
    set(&mut mcu, &[(LUT0CTRLA, OUTEN | ENABLE)]);
    mcu.run_for(2);
    assert_eq!(mcu.level(OUT0), Level::Low);
}

/// Table 28-6: S and R at once are a "forbidden state".
#[test]
fn an_rs_latch_that_is_set_and_reset_is_unknown() {
    let mut mcu = bench(&sequential(RS, IN0));
    assert_eq!(mcu.level(OUT0), Level::Low);
    input(&mut mcu, High, 30);
    mcu.run_to(32);
    assert_eq!(mcu.level(OUT0), Level::Unknown);
}

/// DS80000886C section 2.5.2.
#[test]
fn the_d_latch_faults() {
    let mut mcu = Bench::new(IDLE);
    assert_fault(&mcu.put(SEQCTRL0, LATCH).unwrap_err(), "CCL", "the D latch");
}

/// DS40002205A table 28-5: the latch has D while G is high, and holds while it
/// is low. It has no clock.
#[test]
fn without_the_erratum_a_d_latch_follows_d_while_g_is_high() {
    let latch = || Bench::without(Erratum::CclLatch, IDLE);
    let mut mcu = started(latch(), &sequential(LATCH, ONE));
    let between = mcu.time_of_cycle(30) + Time::from_ns(100);
    mcu.pin_from(PIN1, High, between);
    mcu.run_to(34);
    assert_eq!((mcu.changed(OUT0), mcu.level(OUT0)), (between, Level::High));
    input(&mut mcu, Low, 40);
    mcu.run_to(42);
    assert_eq!(mcu.level(OUT0), Level::Low);
    // Without G it stays cleared.
    let mut mcu = started(latch(), &sequential(LATCH, 0));
    input(&mut mcu, High, 30);
    mcu.run_to(34);
    assert_eq!(mcu.level(OUT0), Level::Low);
}

/// Section 28.3.2.3, figure 28-3.
#[test]
fn a_linked_lut_has_the_output_of_the_other() {
    let mut writes = follower(0).to_vec();
    writes.extend([(LUT1CTRLB, LINK), (TRUTH1, NOT_IN0), (LUT1CTRLA, OUTEN | ENABLE)]);
    let mut mcu = bench(&writes);
    assert_eq!(mcu.level(OUT1), Level::High);
    input(&mut mcu, High, 30);
    mcu.run_to(32);
    assert_eq!(mcu.level(OUT1), Level::Low);
}

/// DS80000886C section 2.5.1.
#[test]
fn a_link_to_a_lut_without_outen_faults() {
    let mut mcu = Bench::new(IDLE);
    set(&mut mcu, &[(LUT1CTRLA, ENABLE), (LUT0CTRLB, LINK), (TRUTH0, IN0)]);
    set(&mut mcu, &[(LUT0CTRLA, ENABLE), (CTRLA, ENABLE)]);
    assert_fault(&mcu.fault(), "CCL", "without OUTEN");
}

/// DS40002205A section 28.3.2.3 says nothing of OUTEN, and DS80000887C section
/// 2.4.1 has revision C without the erratum.
#[test]
fn without_the_erratum_a_link_needs_no_outen() {
    let mut writes = vec![(LUT0CTRLB, IO << 4), (TRUTH0, IN1), (LUT0CTRLA, ENABLE)];
    writes.extend([(LUT1CTRLB, LINK), (TRUTH1, NOT_IN0), (LUT1CTRLA, OUTEN | ENABLE)]);
    let mut mcu = started(Bench::without(Erratum::CclLink, IDLE), &writes);
    assert_eq!(mcu.level(OUT1), Level::High);
    input(&mut mcu, High, 30);
    mcu.run_to(32);
    assert_eq!(mcu.level(OUT1), Level::Low);
}

/// DS80000886C section 2.5.3.
#[test]
fn a_change_of_a_lut_while_the_ccl_is_enabled_is_a_finding() {
    let mut mcu = bench(&follower(0));
    set(&mut mcu, &[(LUT0CTRLA, OUTEN)]);
    let finding = mcu.put(TRUTH0, ONE).unwrap_err();
    let ComponentFault::Finding { kind, .. } = finding else { panic!("{finding}") };
    assert_eq!(kind, FindingKind::Erratum);
    assert_eq!(mcu.get(TRUTH0), IN1);
}

/// Section 28.3.1.
#[test]
fn an_enabled_lut_keeps_its_configuration() {
    let mut mcu = bench(&[]);
    set(&mut mcu, &[(CTRLA, 0)]);
    set(&mut mcu, &follower(0));
    set(&mut mcu, &[(TRUTH0, ONE), (LUT0CTRLB, 0), (LUT0CTRLC, IO), (SEQCTRL0, RS)]);
    assert_eq!(
        [TRUTH0, LUT0CTRLB, LUT0CTRLC, SEQCTRL0].map(|at| mcu.get(at)),
        [IN1, IO << 4, 0, 0]
    );
    // "But not at the same time as the ENABLE bit is written to '0'."
    set(&mut mcu, &[(LUT0CTRLA, FILTER | OUTEN | ENABLE)]);
    assert_eq!(mcu.get(LUT0CTRLA), OUTEN | ENABLE);
    set(&mut mcu, &[(LUT0CTRLA, FILTER)]);
    assert_eq!(mcu.get(LUT0CTRLA), OUTEN);
    // LUT1 is another.
    set(&mut mcu, &[(TRUTH1, ONE)]);
    assert_eq!(mcu.get(TRUTH1), ONE);
}

/// Section 28.3.2.3: FEEDBACK is the output of the sequential logic.
#[test]
fn feedback_has_the_output_of_the_sequential_logic() {
    // D is the inverse of the output, and G is 1.
    let mut mcu = bench(&[
        (SEQCTRL0, DFF),
        (LUT1CTRLB, 0),
        (TRUTH1, ONE),
        (LUT1CTRLA, ENABLE),
        (LUT0CTRLB, FEEDBACK),
        (TRUTH0, NOT_IN0),
        (LUT0CTRLA, OUTEN | ENABLE),
    ]);
    let before = mcu.edges(OUT0).len();
    mcu.run_for(10);
    assert_eq!(mcu.edges(OUT0).len() - before, 10);
}

#[test]
fn feedback_without_the_sequential_logic_faults() {
    let mut mcu = Bench::new(IDLE);
    set(&mut mcu, &[(LUT0CTRLB, FEEDBACK), (TRUTH0, IN0), (LUT0CTRLA, ENABLE), (CTRLA, ENABLE)]);
    assert_fault(&mcu.fault(), "CCL", "FEEDBACK without the sequential logic");
}

#[test]
fn a_loop_that_never_settles_faults() {
    let mut mcu = Bench::new(IDLE);
    set(&mut mcu, &[(LUT0CTRLB, LINK), (TRUTH0, NOT_IN0), (LUT0CTRLA, OUTEN | ENABLE)]);
    set(&mut mcu, &[(LUT1CTRLB, LINK), (TRUTH1, IN0), (LUT1CTRLA, OUTEN | ENABLE)]);
    set(&mut mcu, &[(CTRLA, ENABLE)]);
    assert_fault(&mcu.fault(), "CCL", "never settles");
}

/// Section 28.3.3, from LUT0 to its EVOUT0 pin PA2 with that an output.
#[test]
fn an_event_is_an_input_and_an_output() {
    let mut mcu = Bench::new(IDLE);
    mcu.pin(PIN1, Low);
    set(
        &mut mcu,
        &[
            (0x400, 1 << 2),
            // PA1 on channel 0 to LUT0's event 1, and LUT0 on channel 1.
            (ASYNCCH0, 0x0B),
            (ASYNCUSER4, 3),
            (ASYNCCH0 + 1, 1),
            (EVOUT0, 4),
            (PORTMUX_CTRLA, 1),
            (LUT0CTRLB, 4),
            (TRUTH0, NOT_IN0),
            (LUT0CTRLA, ENABLE),
            (CTRLA, ENABLE),
        ],
    );
    mcu.run_to(20);
    assert_eq!(mcu.level("PA2"), Level::High);
    let between = mcu.time_of_cycle(25) + Time::from_ns(100);
    mcu.pin_from(PIN1, High, between);
    mcu.run_to(30);
    assert_eq!(mcu.changed("PA2"), between);
    assert_eq!(mcu.level("PA2"), Level::Low);
}

/// Section 28.5.4. CMPnEN and CCMPEN only have the timers' waveforms be on
/// their pins (sections 20.5.2 and 21.5.2). Microchip's simulator has them so
/// too.
#[test]
fn the_waveforms_of_the_timers_are_inputs() {
    for cmpen in [0, 1 << 4] {
        // WO0 is high for 3 of 8 cycles.
        let mut mcu = bench(&[
            (TCA0 + 0x26, 7),
            (TCA0 + 0x27, 0),
            (TCA0 + 0x28, 3),
            (TCA0 + 0x29, 0),
            (TCA0 + 1, 3 | cmpen),
            (LUT0CTRLB, 8),
            (TRUTH0, IN0),
            (LUT0CTRLA, OUTEN | ENABLE),
            (TCA0, 1),
        ]);
        mcu.run_for(40);
        let edges = edges(&mcu, OUT0, 25);
        let lengths: Vec<_> = edges.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert!(lengths.len() > 6 && lengths.iter().sum::<u64>() >= 24, "{lengths:?}");
        assert!(lengths.windows(2).all(|pair| pair == [3, 5] || pair == [5, 3]), "{lengths:?}");
    }
    for ccmpen in [0, 1 << 4] {
        // High for 2 of 6 cycles.
        let mut mcu = bench(&[
            (TCB0 + 0xC, 5),
            (TCB0 + 0xD, 2),
            (TCB0 + 1, 7 | ccmpen),
            (LUT0CTRLB, 7),
            (TRUTH0, IN0),
            (LUT0CTRLA, OUTEN | ENABLE),
            (TCB0, 1),
        ]);
        mcu.run_for(40);
        let edges = edges(&mcu, OUT0, 25);
        let lengths: Vec<_> = edges.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert!(lengths.len() > 6, "{lengths:?}");
        assert!(lengths.windows(2).all(|pair| pair == [2, 4] || pair == [4, 2]), "{lengths:?}");
    }
}

/// Section 28.5.4: TXD is there once the transmitter is on, idle and so high.
/// Before, nobody knows its level.
#[test]
fn the_usarts_output_is_an_input() {
    let mut mcu = bench(&[(LUT0CTRLB, 0xA << 4), (TRUTH0, IN1), (LUT0CTRLA, OUTEN | ENABLE)]);
    assert_eq!(mcu.level(OUT0), Level::Unknown);
    set(&mut mcu, &[(0x420, 1 << 2), (USART0 + 6, 1 << 6)]);
    mcu.run_for(4);
    assert_eq!(mcu.level(OUT0), Level::High);
}

/// Section 28.5.4: SCK, which is high while idle in SPI mode 3.
#[test]
fn the_spis_clock_is_an_input() {
    let mut mcu = bench(&[(LUT0CTRLB, 0xB), (TRUTH0, IN0), (LUT0CTRLA, OUTEN | ENABLE)]);
    assert_eq!(mcu.level(OUT0), Level::Unknown);
    set(&mut mcu, &[(SPI0 + 1, 1 << 2 | 3), (SPI0, 1 << 5 | 1)]);
    mcu.run_for(4);
    assert_eq!(mcu.level(OUT0), Level::High);
}

/// Section 28.5.4. OUTEN of the comparator only has its output on the pin
/// (section 29.5.1).
#[test]
fn a_comparators_output_is_an_input() {
    let mut mcu = bench(&[
        (LUT0CTRLB, 6),
        (TRUTH0, IN0),
        (LUT0CTRLA, OUTEN | ENABLE),
        // INVERT, while it is off.
        (0x682, 1 << 7 | 2),
    ]);
    assert_eq!(mcu.level(OUT0), Level::Low);
    mcu.pin("PA7", Low);
    set(&mut mcu, &[(0x680, 1)]);
    mcu.run_for(400);
    assert_eq!(mcu.level(OUT0), Level::High);
}

#[test]
fn reserved_and_unmodelled_settings_fault() {
    let mut mcu = Bench::new(IDLE);
    for (addr, value, text) in [
        (SEQCTRL0, 5, "a reserved sequential logic"),
        (LUT0CTRLA, 3 << 4, "a reserved filter"),
        (LUT0CTRLB, 0xF, "a reserved input"),
        (LUT0CTRLB, 0xF0, "a reserved input"),
        (LUT0CTRLC, 0xA, "a reserved input"),
        (LUT0CTRLC, 0xB, "MISO"),
    ] {
        assert_fault(&mcu.put(addr, value).unwrap_err(), "CCL", text);
    }
}

/// LUT1's inputs are on PORTC, which the ATtiny1614 does not have.
#[test]
fn an_input_without_a_pin_faults() {
    let mut mcu = Bench::new(IDLE);
    set(&mut mcu, &[(LUT1CTRLB, IO), (TRUTH1, IN0), (LUT1CTRLA, ENABLE), (CTRLA, ENABLE)]);
    assert_fault(&mcu.fault(), "CCL", "does not have");
}

#[test]
fn a_floating_input_is_a_finding_if_the_output_depends_on_it() {
    let mut mcu = Bench::new(IDLE);
    mcu.pin(PIN1, HighZ);
    let lut = [(LUT0CTRLB, IO << 4), (LUT0CTRLC, IO), (TRUTH0, IN2)];
    set(&mut mcu, &lut);
    mcu.pin(PIN2, Low);
    set(&mut mcu, &[(LUT0CTRLA, OUTEN | ENABLE), (CTRLA, ENABLE)]);
    mcu.run_for(10);
    assert_eq!(mcu.level(OUT0), Level::Low);
    set(&mut mcu, &[(CTRLA, 0), (LUT0CTRLA, OUTEN), (TRUTH0, IN1)]);
    set(&mut mcu, &[(LUT0CTRLA, OUTEN | ENABLE)]);
    let fault = mcu.put(CTRLA, ENABLE).unwrap_err();
    let ComponentFault::Finding { kind, .. } = fault else { panic!("{fault}") };
    assert_eq!(kind, FindingKind::FloatingInput);
}

/// Section 16.5.11: INVEN inverts the input of a pin too. It has an effect at
/// once.
#[test]
fn an_inverted_pin_is_an_inverted_input() {
    let mut mcu = bench(&follower(0));
    assert_eq!(mcu.level(OUT0), Level::Low);
    set(&mut mcu, &[(PORTA_PIN4CTRL - 3, 1 << 7)]);
    mcu.run_for(2);
    assert_eq!(mcu.level(OUT0), Level::High);
}

/// Section 28.3.4.
#[test]
fn standby_mode_forces_a_clocked_lut_low() {
    for (ctrla, ccl, expected) in
        [(0, 0, Level::High), (SYNCH, 0, Level::Low), (SYNCH, RUNSTDBY, Level::High)]
    {
        let mut mcu = Bench::new(SLEEP);
        mcu.pin(PIN1, High);
        set(&mut mcu, &[(SLPCTRL, 1 << 1 | 1)]);
        set(&mut mcu, &follower(ctrla));
        set(&mut mcu, &[(CTRLA, ccl | ENABLE)]);
        mcu.run_for(40);
        assert!(mcu.sleeps());
        assert_eq!(mcu.level(OUT0), expected, "{ctrla:#x} {ccl:#x}");
    }
}

/// Section 28.3.4: "in Idle sleep mode, the truth table decoder will continue
/// operation".
#[test]
fn a_clocked_lut_goes_on_in_idle_mode() {
    let mut mcu = Bench::new(SLEEP);
    mcu.pin(PIN1, Low);
    set(&mut mcu, &[(SLPCTRL, 1)]);
    set(&mut mcu, &follower(SYNCH));
    set(&mut mcu, &[(CTRLA, ENABLE)]);
    mcu.run_to(40);
    assert!(mcu.sleeps());
    input(&mut mcu, High, 50);
    mcu.run_to(60);
    assert_eq!(edges(&mcu, OUT0, 50), [2]);
}
