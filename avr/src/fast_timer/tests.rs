//! Timer/Counter1 at its registers, from doc2586Q chapters 12 and 14.

use microsim_core::sim::net::{Electrical, Level, NetId};
use microsim_core::sim::{Effect, Sim, Time};

use super::*;
use crate::fast_pll::{CpuSource, FastPll};

const PWM: u8 = TCCR1_PWM;
const CTC: u8 = TCCR1_CTC;
// The outputs in a bench, as [`PINS`] has them.
const OC1A: usize = 0;
const OC1A_N: usize = 1;
const OC1B: usize = 2;
const OC1B_N: usize = 3;

/// Timer/Counter1 as on the ATtiny85 at 8 MHz from the RC oscillator, with what
/// the chip's peripherals share and a net for each output, in the order of
/// [`PINS`].
struct Bench {
    sim: Sim,
    clock: Clock,
    shared: Shared,
    pll: FastPll,
    timer: FastTimer,
    outputs: [NetId; 4],
}

const RC_HZ: u64 = 8_000_000;
/// Cycles of the CPU by which the PLL has locked and PCKE is set.
const LOCKED: u64 = 800;

fn bench() -> Bench {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", Some("ATtiny85-20PU"));
    sim.rails_set(u1, rails);
    let nets = sim.nets_mut();
    let outputs = ["OC1A", "/OC1A", "OC1B", "/OC1B"].map(|name| nets.add(name));
    let drivers = outputs.map(|net| Some(nets.driver_add(net, u1, Electrical::PLACEHOLDER)));
    let vectors = Vectors { compa: 3, ovf: 4, compb: 9 };
    let timer = FastTimer::placed(Layout::default(), vectors, drivers);
    let pll = FastPll::new(RC_HZ.into(), CpuSource::Rc, 0);
    Bench { sim, clock: Clock::new(RC_HZ), shared: Shared::default(), pll, timer, outputs }
}

/// A bench with PCKE set at [`LOCKED`], with PCK at 64 MHz.
fn bench_on_pck() -> Bench {
    let mut bench = bench();
    bench.pllcsr(0b010, 0).unwrap();
    bench.pllcsr(0b110, LOCKED).unwrap();
    bench
}

impl Bench {
    /// Act on the timer at `cycle`.
    fn at<T>(&mut self, cycle: u64, act: impl FnOnce(&mut FastTimer, &mut BusCx) -> T) -> T {
        let mut effects = Vec::new();
        let mut cx = BusCx::new(cycle, self.sim.nets(), &self.clock, &mut effects)
            .with_shared(&mut self.shared);
        let result = act(&mut self.timer, &mut cx);
        for effect in effects {
            if let Effect::Drive { driver, drive, time } = effect {
                self.sim.nets_mut().drive(driver, drive, time);
            }
        }
        result
    }

    /// Write PLLCSR at `cycle`, and poll the timer as the chip does when what
    /// the peripherals share changes.
    fn pllcsr(&mut self, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        self.pll.write(value, cycle, &self.clock, Some(5.0)).unwrap();
        self.shared.fast_clock = self.pll.timer_clock();
        self.at(cycle, |timer, cx| timer.catch_up(cycle, cx))
    }

    /// The changes of an output's net from `from` on, each with the clock edge
    /// it came at.
    fn output(&self, i: usize, from: u64) -> Vec<(u64, Level)> {
        let history = self.sim.nets().history(self.outputs[i]);
        let at = |time: Time| self.clock.edge_at_or_after(time);
        history
            .iter()
            .map(|&(time, level)| (at(time), level))
            .filter(|&(cycle, _)| cycle >= from)
            .collect()
    }

    fn level(&self, i: usize) -> Level {
        self.sim.nets().level(self.outputs[i])
    }

    fn read(&mut self, addr: u16, cycle: u64) -> u8 {
        self.at(cycle, |timer, cx| timer.register_read(addr, cx)).unwrap()
    }

    fn try_write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        self.at(cycle, |timer, cx| timer.register_write(addr, value, cx))
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) {
        self.try_write(addr, value, cycle).unwrap();
    }

    /// Run the timer to `cycle` as its `async` function does: catching up at
    /// each cycle it wakes for.
    fn run_to(&mut self, cycle: u64) {
        while let Some(wake) = self.timer.next_wake(self.timer.synced, &self.clock)
            && wake <= cycle
        {
            self.at(wake, |timer, cx| timer.catch_up(wake, cx)).unwrap();
        }
        self.at(cycle, |timer, cx| timer.catch_up(cycle, cx)).unwrap();
    }
}

fn is_undefined(result: Result<(), PeripheralFault>, about: &str) {
    match result {
        Err(PeripheralFault::Undefined { what }) => assert!(what.contains(about), "{what}"),
        other => panic!("{other:?}"),
    }
}

fn is_unmodelled(result: Result<(), PeripheralFault>, about: &str) {
    match result {
        Err(PeripheralFault::Unmodelled { what }) => assert!(what.contains(about), "{what}"),
        other => panic!("{other:?}"),
    }
}

/// Sections 12.3.1 to 12.3.8 and 14.1: 0, but for OCR1C at 0xFF.
#[test]
fn the_registers_reset_to_zero_but_ocr1c_to_0xff() {
    let mut bench = bench();
    for addr in [DTPS1, DT1B, DT1A, OCR1B, GTCCR, OCR1A, TCNT1, TCCR1, TIFR, TIMSK] {
        assert_eq!(bench.read(addr, 0), 0, "{addr:#x}");
    }
    assert_eq!(bench.read(OCR1C, 0), 0xFF);
}

/// Table 12-5, synchronous mode: CS13:0 = 1 counts every cycle of CK, and 2 to
/// 15 every 2 to 16384.
#[test]
fn the_clock_select_divides_ck_by_powers_of_two() {
    for cs in 1..=15u8 {
        let division = 1u64 << (cs - 1);
        let mut bench = bench();
        bench.write(TCCR1, cs, 0);
        assert_eq!(bench.read(TCNT1, 10 * division), 10, "CS1 = {cs}");
        assert_eq!(bench.read(TCNT1, 11 * division - 1), 10, "CS1 = {cs}");
    }
}

/// Table 12-5, asynchronous mode: the same divisions of PCK, which has 8 edges
/// in a cycle of 8 MHz.
#[test]
fn the_clock_select_divides_pck_by_powers_of_two() {
    for cs in 4..=15u8 {
        let cycles = 1u64 << (cs - 4);
        let mut bench = bench_on_pck();
        bench.write(TCCR1, cs, LOCKED);
        assert_eq!(bench.read(TCNT1, LOCKED + 10 * cycles), 10, "CS1 = {cs}");
    }
    let mut bench = bench_on_pck();
    bench.write(TCCR1, 1, LOCKED);
    assert_eq!(bench.read(TCNT1, LOCKED + 10), 80);
}

/// Section 12.3.2: PSR1 resets the prescaler, leaves TCNT1, and "will always
/// read as zero".
#[test]
fn psr1_resets_the_prescaler_and_reads_zero() {
    let mut bench = bench();
    bench.write(TCCR1, 4, 0);
    bench.write(GTCCR, GTCCR_PSR, 13);
    assert_eq!(bench.read(GTCCR, 13), 0);
    assert_eq!(bench.read(TCNT1, 20), 1);
    assert_eq!(bench.read(TCNT1, 21), 2);
}

/// Section 12.2: in normal mode TOV1 comes as the counter goes from $FF to $00,
/// and OCR1C does not clear the counter (section 12.3.1, CTC1).
#[test]
fn normal_mode_counts_to_0xff_whatever_ocr1c_is() {
    let mut bench = bench();
    bench.write(OCR1C, 100, 0);
    bench.write(TCCR1, 1, 0);
    assert_eq!(bench.read(TCNT1, 255), 255);
    assert_eq!(bench.read(TIFR, 255) & TOV, 0);
    assert_eq!(bench.read(TCNT1, 256), 0);
    assert_eq!(bench.read(TIFR, 256) & TOV, TOV);
}

/// Section 12.3.1: with CTC1 the counter "is reset to $00 in the CPU clock
/// cycle after a compare match with OCR1C". Outside PWM that is no overflow
/// (section 12.3.8), but where OCR1C is $FF.
#[test]
fn ctc1_clears_the_counter_after_ocr1c_without_an_overflow() {
    for (top, tov) in [(99, 0), (255, TOV)] {
        let mut bench = bench();
        bench.write(OCR1C, top, 0);
        bench.write(TCCR1, CTC | 1, 0);
        assert_eq!(bench.read(TCNT1, top.into()), top);
        assert_eq!(bench.read(TCNT1, u64::from(top) + 1), 0);
        assert_eq!(bench.read(TIFR, u64::from(top) + 1) & TOV, tov);
    }
}

/// Section 12.3.8: "In PWM mode (either PWM1A=1 or PWM1B=1) the bit TOV1 is set
/// (one) when compare match occurs between Timer/Counter1 and data value in
/// OCR1C".
#[test]
fn either_pwm_mode_clears_the_counter_after_ocr1c_with_an_overflow() {
    for (addr, bit) in [(TCCR1, PWM), (GTCCR, GTCCR_PWM)] {
        let mut bench = bench();
        bench.write(OCR1C, 99, 0);
        bench.write(addr, bit, 0);
        let tccr = bench.read(TCCR1, 0);
        bench.write(TCCR1, tccr | 1, 0);
        assert_eq!((bench.read(TCNT1, 99), bench.read(TIFR, 99) & TOV), (99, 0));
        assert_eq!((bench.read(TCNT1, 100), bench.read(TIFR, 100) & TOV), (0, TOV));
    }
}

/// Section 12.2: in PWM mode the overflow interrupt comes "either from $FF to
/// $00 or from OCR1C to $00".
#[test]
fn a_counter_past_ocr1c_overflows_at_0xff() {
    let mut bench = bench();
    bench.write(OCR1C, 99, 0);
    bench.write(TCNT1, 200, 0);
    bench.write(TCCR1, PWM | 1, 0);
    assert_eq!((bench.read(TCNT1, 55), bench.read(TIFR, 55) & TOV), (255, 0));
    assert_eq!((bench.read(TCNT1, 56), bench.read(TIFR, 56) & TOV), (0, TOV));
}

/// Sections 12.3.4 and 12.3.5: "A compare match will set the compare interrupt
/// flag". The model has it come with the count after the match, as the other
/// timers do.
#[test]
fn ocf1x_is_set_by_the_count_after_the_match() {
    let mut bench = bench();
    bench.write(OCR1A, 10, 0);
    bench.write(OCR1B, 20, 0);
    bench.write(TCCR1, 1, 0);
    assert_eq!([10, 11, 20, 21].map(|at| bench.read(TIFR, at)), [0, OCFA, OCFA, OCFA | OCFB]);
}

/// Section 12.3.4: "A compare match does only occur if Timer/Counter1 counts to
/// the OCR1A value. A software write that sets TCNT1 and OCR1A to the same
/// value does not generate a compare match." Sections 12.3.5 and 12.3.6 say so
/// of OCR1B and OCR1C.
#[test]
fn a_write_that_makes_the_counter_and_a_compare_register_equal_is_no_match() {
    for tcnt_last in [true, false] {
        let mut bench = bench();
        let (first, second) = if tcnt_last { (OCR1A, TCNT1) } else { (TCNT1, OCR1A) };
        bench.write(first, 50, 0);
        bench.write(second, 50, 0);
        bench.write(TCCR1, 1, 0);
        assert_eq!(bench.read(TIFR, 100), 0);
        assert_eq!(bench.read(TIFR, 257), OCFA | OCFB | TOV);
    }
    let mut bench = bench();
    bench.write(TCNT1, 50, 0);
    bench.write(OCR1C, 50, 0);
    bench.write(TCCR1, CTC | 1, 0);
    assert_eq!(bench.read(TCNT1, 1), 51);
}

/// Section 12.3.8: the flags are cleared "by writing a logic one to the flag",
/// or as the handler starts.
#[test]
fn a_flag_is_cleared_by_writing_one_or_by_its_handler() {
    let mut bench = bench();
    bench.write(TIMSK, 0xFF, 0);
    assert_eq!(bench.read(TIMSK, 0), FLAGS);
    bench.write(TCNT1, 0xFF, 0);
    bench.write(TCCR1, 1, 0);
    bench.run_to(1);
    assert_eq!(bench.timer.requests(1), 0, "the CPU sees the flag from the next edge on");
    bench.run_to(3);
    assert_eq!(bench.timer.requests(3), 1 << 4 | 1 << 3 | 1 << 9);
    assert!(bench.at(3, |timer, cx| Registers::acknowledge(timer, 4, cx)));
    assert_eq!(bench.read(TIFR, 3), OCFA | OCFB);
    bench.write(TIFR, OCFA, 3);
    assert_eq!(bench.read(TIFR, 3), OCFB);
}

/// Section 12.2.2: in PWM mode OCR1A and OCR1B are latched "when the
/// Timer/Counter reaches OCR1C", and read as last written.
#[test]
fn pwm_mode_takes_ocr1x_at_ocr1c() {
    let mut bench = bench();
    bench.write(OCR1A, 80, 0);
    bench.write(OCR1C, 99, 0);
    bench.write(TCCR1, PWM | 1, 0);
    bench.write(OCR1A, 40, 10);
    assert_eq!(bench.read(OCR1A, 10), 40);
    assert_eq!(bench.read(TIFR, 80) & OCFA, 0);
    assert_eq!(bench.read(TIFR, 81) & OCFA, OCFA);
    bench.write(TIFR, OCFA, 81);
    assert_eq!(bench.read(TIFR, 140) & OCFA, 0);
    assert_eq!(bench.read(TIFR, 141) & OCFA, OCFA);
}

/// Outside PWM mode OCR1A is not buffered.
#[test]
fn normal_mode_takes_ocr1x_at_once() {
    let mut bench = bench();
    bench.write(OCR1A, 80, 0);
    bench.write(TCCR1, 1, 0);
    bench.write(OCR1A, 40, 10);
    assert_eq!(bench.read(TIFR, 41) & OCFA, OCFA);
}

/// Table 12-4: COM1A = 1 toggles, 2 clears and 3 sets OC1A. "OC1A [inverted] is
/// not connected in normal mode."
#[test]
fn in_normal_mode_a_match_toggles_clears_or_sets_oc1x() {
    use Level::{High, Low};
    for (com, expected) in [(1, vec![(11, High), (267, Low)]), (2, vec![]), (3, vec![(11, High)])] {
        let mut bench = bench();
        bench.write(OCR1A, 10, 0);
        bench.write(TCCR1, com << COM_SHIFT | 1, 0);
        assert_eq!(bench.level(OC1A), Low);
        bench.run_to(300);
        assert_eq!(bench.output(OC1A, 1), expected, "COM1A = {com}");
        assert_eq!(bench.level(OC1A_N), Level::Floating);
    }
}

/// Tables 12-4 and 12-6: with COM1x = 0 the pin is the port's.
#[test]
fn com1x_0_leaves_the_pins_to_the_port() {
    let mut bench = bench();
    bench.write(TCCR1, 1, 0);
    bench.run_to(600);
    for output in [OC1A, OC1A_N, OC1B, OC1B_N] {
        assert_eq!(bench.level(output), Level::Floating);
    }
}

/// Section 12.3.2: a forced compare acts "as if a compare match had occurred,
/// but no interrupt is generated". COM1B "written in the same cycle as FOC1B"
/// counts, and the bits read as zero.
#[test]
fn a_forced_compare_changes_the_output_without_a_flag() {
    let mut bench = bench();
    bench.write(GTCCR, 3 << COM_SHIFT | GTCCR_FOC_B, 0);
    assert_eq!(bench.level(OC1B), Level::High);
    assert_eq!(bench.read(GTCCR, 0), 3 << COM_SHIFT);
    bench.write(TCCR1, 1 << COM_SHIFT, 1);
    bench.write(GTCCR, 3 << COM_SHIFT | GTCCR_FOC_A, 1);
    assert_eq!(bench.level(OC1A), Level::High);
    assert_eq!(bench.read(TIFR, 1), 0);
}

/// Section 12.3.2: "FOC1B is not in use if PWM1B bit is set."
#[test]
fn a_forced_compare_does_nothing_in_pwm_mode() {
    let mut bench = bench();
    bench.write(GTCCR, GTCCR_PWM | 3 << COM_SHIFT | GTCCR_FOC_B, 0);
    assert_eq!(bench.level(OC1B), Level::Low);
}

/// Table 12-1, and section 12.2.2: a period of OCR1C + 1 counts, 100 here. With
/// COM1x = 1 and 2 OC1x is set at 0 and cleared on a match, and with 3 the
/// other way round.
#[test]
fn pwm_mode_sets_oc1x_at_0_and_clears_it_on_a_match() {
    use Level::{High, Low};
    let edges = |com: u8| {
        let mut bench = bench();
        bench.write(OCR1A, 29, 0);
        bench.write(OCR1C, 99, 0);
        bench.write(TCCR1, PWM | com << COM_SHIFT | 1, 0);
        bench.run_to(299);
        [OC1A, OC1A_N].map(|output| bench.output(output, 100))
    };
    let high = vec![(100, High), (130, Low), (200, High), (230, Low)];
    let low = vec![(100, Low), (130, High), (200, Low), (230, High)];
    assert_eq!(edges(1), [high.clone(), low.clone()]);
    assert_eq!(edges(2), [high, vec![]]);
    assert_eq!(edges(3), [low, vec![]]);
}

/// Table 12-2: with OCR1x at $00 or at OCR1C the outputs are held.
#[test]
fn pwm_mode_holds_the_outputs_with_ocr1x_at_0_and_at_ocr1c() {
    use Level::{Floating, High, Low};
    for (com, ocr, expected) in [
        (1, 0, [Low, High]),
        (1, 99, [High, Low]),
        (2, 0, [Low, Floating]),
        (2, 99, [High, Floating]),
        (3, 0, [High, Floating]),
        (3, 99, [Low, Floating]),
    ] {
        let mut bench = bench();
        bench.write(OCR1B, ocr, 0);
        bench.write(OCR1C, 99, 0);
        bench.write(GTCCR, GTCCR_PWM | com << COM_SHIFT, 0);
        bench.write(TCCR1, 1, 0);
        bench.run_to(500);
        let outputs = [OC1B, OC1B_N];
        assert_eq!(outputs.map(|output| bench.level(output)), expected, "{com} {ocr}");
        for output in outputs {
            assert_eq!(bench.output(output, 101), [], "{com} {ocr}");
        }
    }
}

/// Section 14.1.2: DT1xH delays the rising edge of OC1x and DT1xL that of
/// /OC1x, in clocks of the dead time prescaler, which table 14-1 has divide by
/// 1, 2, 4 or 8.
#[test]
fn the_dead_times_delay_the_rising_edges_of_the_pair() {
    use Level::{High, Low};
    for dtps in 0..4u8 {
        let clock = 1 << dtps;
        let mut bench = bench();
        bench.write(OCR1A, 99, 0);
        bench.write(OCR1C, 199, 0);
        bench.write(DTPS1, dtps, 0);
        bench.write(DT1A, 0x35, 0);
        bench.write(TCCR1, PWM | 1 << COM_SHIFT | 1, 0);
        bench.run_to(399);
        assert_eq!(bench.output(OC1A, 200), [(200 + 3 * clock, High), (300, Low)]);
        assert_eq!(bench.output(OC1A_N, 200), [(200, Low), (300 + 5 * clock, High)]);
    }
}

/// Chapter 14: the dead time counter is loaded on each edge, so that a pulse
/// shorter than the dead time never ends it.
#[test]
fn a_pulse_shorter_than_the_dead_time_is_lost() {
    let mut bench = bench();
    bench.write(OCR1A, 4, 0);
    bench.write(OCR1C, 199, 0);
    bench.write(DT1A, 0x80, 0);
    bench.write(TCCR1, PWM | 1 << COM_SHIFT | 1, 0);
    bench.run_to(399);
    assert_eq!(bench.output(OC1A, 200), []);
    assert_eq!(bench.output(OC1A_N, 200), [(200, Level::Low), (205, Level::High)]);
}

/// Chapter 14: "a dedicated prescaler in front of the Dead Time Generator ...
/// can divide the Timer/Counter1 clock (PCK or CK)". On PCK 8 of its edges are
/// a cycle of the CPU.
#[test]
fn on_pck_the_dead_time_counts_pcks_edges() {
    let mut bench = bench_on_pck();
    let start = LOCKED;
    bench.write(OCR1A, 127, start);
    bench.write(DT1A, 0xF0, start);
    bench.write(DTPS1, 3, start);
    bench.write(TCCR1, PWM | 1 << COM_SHIFT | 1, start);
    bench.run_to(start + 63);
    // 256 counts are 32 cycles, and 15 x 8 edges 15.
    let edges = bench.output(OC1A, start + 32);
    assert_eq!(edges, [(start + 47, Level::High), (start + 48, Level::Low)]);
}

/// A flag raised by an edge of PCK is seen from the CPU's edge at or after it.
#[test]
fn a_flag_raised_on_pck_is_seen_from_the_cpus_edge_after() {
    let mut bench = bench_on_pck();
    bench.write(TIMSK, OCFA, LOCKED);
    bench.write(OCR1A, 16, LOCKED);
    bench.write(TCCR1, 1, LOCKED);
    // The 17th edge is in the third cycle.
    bench.run_to(LOCKED + 3);
    assert_eq!(bench.timer.requests(LOCKED + 3), 0);
    assert_eq!(bench.timer.next_wake(LOCKED + 3, &bench.clock), Some(LOCKED + 4));
    assert_eq!(bench.timer.requests(LOCKED + 4), 1 << 3);
}

/// Section 12.3.9: "It is highly recommended that Timer/Counter1 is stopped
/// whenever the LSM bit is changed", and section 12.2.1 sets PCKE before the
/// timer starts.
#[test]
fn changing_the_clock_of_a_running_timer_is_unmodelled() {
    let mut bench = bench();
    bench.pllcsr(0b010, 0).unwrap();
    bench.write(TCCR1, 1, 0);
    is_unmodelled(bench.pllcsr(0b110, LOCKED), "clock");
}

/// A change of the CPU's clock leaves PCK and a timer on it as they are.
#[test]
fn the_system_clocks_prescaler_does_not_disturb_a_timer_on_pck() {
    let mut bench = bench_on_pck();
    bench.write(TCCR1, 4, LOCKED);
    let cycle = LOCKED + 10;
    bench.pll.prescale(1, cycle + 1, &bench.clock);
    bench.shared.fast_clock = bench.pll.timer_clock();
    bench.at(cycle, |timer, cx| timer.catch_up(cycle, cx)).unwrap();
    assert_eq!(bench.read(TCNT1, cycle), 10);
    assert_eq!(bench.read(TCNT1, cycle + 1), 11);
    assert_eq!(bench.read(TCNT1, cycle + 6), 21);
}

/// The datasheet does not say how the two units share a counter where only one
/// makes a PWM waveform.
#[test]
fn an_output_outside_pwm_mode_beside_a_pwm_unit_is_undefined() {
    let mut bench = bench();
    bench.write(TCCR1, PWM | 1, 0);
    is_undefined(bench.try_write(GTCCR, 1 << COM_SHIFT, 0), "outside PWM");
    bench.write(GTCCR, GTCCR_PWM | 1 << COM_SHIFT, 0);
}

/// Chapter 14 gives dead times to "complementary output pairs" only.
#[test]
fn a_dead_time_without_the_complementary_output_is_unmodelled() {
    let mut bench = bench();
    bench.write(DT1A, 0x10, 0);
    is_unmodelled(bench.try_write(TCCR1, PWM | 2 << COM_SHIFT, 0), "dead time");
    bench.write(DT1A, 0x01, 0);
    bench.write(TCCR1, PWM | 2 << COM_SHIFT, 0);
    is_unmodelled(bench.try_write(DT1A, 0x10, 0), "dead time");
}

/// Table 7-1: clkPCK runs in idle mode only.
#[test]
fn a_sleep_mode_with_the_timer_on_pck_is_unmodelled() {
    let adc = Some(sleep::Mode::AdcNoiseReduction.code());
    let mut bench = bench_on_pck();
    assert_eq!(bench.at(LOCKED, |timer, cx| Registers::sleep(timer, adc, cx)), Ok(false));
    bench.write(TCCR1, 1, LOCKED);
    let slept = bench.at(LOCKED, |timer, cx| Registers::sleep(timer, adc, cx));
    is_unmodelled(slept.map(|_| ()), "sleep");
}

/// While PRR stops the timer, an access to the bits it has of a register that
/// it shares is undefined where it matters.
#[test]
fn a_stopped_timers_shared_bits_may_be_accessed_where_it_makes_no_difference() {
    let mut bench = bench();
    bench.at(0, |timer, cx| Registers::signal(timer, power::STOP, cx)).unwrap();
    assert_eq!([TIFR, TIMSK, GTCCR].map(|addr| bench.read(addr, 0)), [0; 3]);
    bench.write(GTCCR, 1, 0);
    is_undefined(bench.try_write(TIMSK, TOV, 0), "PRR");
    is_undefined(bench.try_write(GTCCR, GTCCR_PSR, 0), "PRR");
    bench.at(0, |timer, cx| Registers::signal(timer, power::START, cx)).unwrap();
    bench.write(TIMSK, TOV, 0);
}
