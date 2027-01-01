//! Comparator tests against the PY32F030 Reference Manual V1.6 ("RM") and the
//! PY32F030 Datasheet V1.8 ("DS"), on [`crate::testing`]'s bench.
//!
//! The chip is on 3.3 V, and VREFINT is 1.2 V. PCLK runs at 8 MHz, so a cycle
//! is 125 ns, and an output in high speed mode follows its inputs in the next.

use std::collections::BTreeMap;

use microsim_core::FindingKind;
use microsim_core::sim::Stop;
use microsim_core::sim::net::SourceId;

use super::*;
use crate::Param;
use crate::py32f030::{Config, device};
use crate::testing::{Bench as Chip, RCC_APBENR1, RCC_CCIPR, RCC_CSR, lsi_edge};

mod f002b;
mod f002b_c;
mod f031;
mod f032;
mod f040;
mod f040_e;
mod f07x;
mod f07x_e;
mod gate;
mod l090;
mod sensor;

const RCC_APBENR2: u32 = 0x4002_1040;
const RCC_APBRSTR2: u32 = 0x4002_1030;
const COMP1: u32 = 0x4001_0200;
const COMP2: u32 = 0x4001_0210;
const EXTI: u32 = 0x4002_1800;
/// The interrupt that the comparators share with the ADC. RM section 12.1.3.
const IRQ: u32 = 12;
/// The cycles until a comparator has started, by DS table 5-26: 5 µs in high
/// speed mode, 15 µs in medium speed mode, and 200 µs for VREFINT's scaler at
/// most, 100 µs typical.
const HIGH_SPEED_START: u64 = 40;
const MEDIUM_SPEED_START: u64 = 120;
const SCALER_START_CYCLES: u64 = 1600;
const SCALER_TYPICAL_CYCLES: u64 = 800;

/// INPSEL and INMSEL for PA1 and PB1 on COMP1, and for PB4 and PB3 on COMP2.
const PA1: u32 = 0b10 << 8;
const PB1: u32 = 6 << 4;
const PB4: u32 = 0;
const PB3: u32 = 6 << 4;

/// The chip with voltages on its pins.
struct Bench {
    chip: Chip,
    sources: BTreeMap<&'static str, SourceId>,
}

impl std::ops::Deref for Bench {
    type Target = Chip;
    fn deref(&self) -> &Chip {
        &self.chip
    }
}

impl std::ops::DerefMut for Bench {
    fn deref_mut(&mut self) -> &mut Chip {
        &mut self.chip
    }
}

/// The bench with the comparators' clocks on, from cycle 100, for register
/// offsets from COMP1's base.
fn bench() -> Bench {
    bench_with(Config::new(device()))
}

/// The same with `config`.
fn bench_with(config: Config) -> Bench {
    let mut chip = Chip::with(config, COMP1).enable(RCC_APBENR2, 0b11 << 21);
    chip.mcu.volts_set(3.3);
    chip.at(100);
    Bench { chip, sources: BTreeMap::new() }
}

impl Bench {
    fn now(&self) -> u64 {
        self.mcu.cycles()
    }

    #[track_caller]
    fn wait(&mut self, cycles: u64) -> &mut Self {
        let cycle = self.now() + cycles;
        self.at(cycle);
        self
    }

    /// Put `pin` at `volts` now.
    fn volts(&mut self, pin: &'static str, volts: f64) -> &mut Self {
        if let Some(&source) = self.sources.get(pin) {
            let now = self.mcu.now();
            self.mcu.nets_mut().source_set(source, volts, now);
        } else {
            let (net, gnd) = (self.mcu.pad(pin).unwrap(), self.mcu.rails.gnd);
            let source = self.mcu.sim.source_add(net, gnd, volts);
            self.sources.insert(pin, source);
        }
        self
    }

    #[track_caller]
    fn put(&mut self, address: u32, value: u32) -> &mut Self {
        self.mcu.write(address, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    fn get(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    /// COMP_OUT of the comparator at `base`.
    #[track_caller]
    fn out(&mut self, base: u32) -> bool {
        self.get(base) & COMP_OUT != 0
    }

    /// Clear `bits` of COMP1_CSR.
    #[track_caller]
    fn clear(&mut self, bits: u32) -> &mut Self {
        let csr = self.get(COMP1);
        self.put(COMP1, csr & !bits)
    }

    /// The cycles from now until COMP1's COMP_OUT changes, up to `most`.
    #[track_caller]
    fn changes_after(&mut self, most: u64) -> Option<u64> {
        let before = self.out(COMP1);
        (1..=most).find(|_| {
            self.wait(1);
            self.out(COMP1) != before
        })
    }

    fn kinds(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    /// Enable COMP1 with PA1 at 1 V against PB1 at 2 V, and the bits `extra`,
    /// and wait until it has started.
    #[track_caller]
    fn pair(&mut self, extra: u32) -> &mut Self {
        self.volts("PA1", 1.0).volts("PB1", 2.0);
        self.put(COMP1, PA1 | PB1 | extra | EN).wait(MEDIUM_SPEED_START)
    }
}

// ---- the comparison ----

/// RM section 15.4.1, INPSEL: PB8, PB2 and PA1. INMSEL: PB1 and PA0.
/// Section 15.4.3, INPSEL: PB4, PB6, PA3 and PF3. INMSEL: PB3, PB7 and PA2.
#[test]
fn each_comparator_compares_the_pins_that_its_register_selects() {
    let comp1: (&[_], &[_]) = (&[(0, "PB8"), (1, "PB2"), (2, "PA1")], &[(6, "PB1"), (8, "PA0")]);
    let comp2: (&[_], &[_]) =
        (&[(0, "PB4"), (1, "PB6"), (2, "PA3"), (3, "PF3")], &[(6, "PB3"), (7, "PB7"), (8, "PA2")]);
    for (base, (plus, minus)) in [(COMP1, comp1), (COMP2, comp2)] {
        let mut b = bench();
        for &(_, pin) in plus.iter().chain(minus) {
            b.volts(pin, 1.0);
        }
        for &(inpsel, high) in plus {
            for &(inmsel, low) in minus {
                b.put(base, 0).put(base, inpsel << 8 | inmsel << 4 | EN);
                b.volts(low, 1.5).wait(HIGH_SPEED_START + 2);
                assert!(!b.out(base), "{high} below {low}");
                b.volts(high, 2.0).wait(2);
                assert!(b.out(base), "{high} above {low}");
                b.volts(low, 2.5).wait(2);
                assert!(!b.out(base), "{high} below {low} again");
                b.volts(high, 1.0).volts(low, 1.0);
            }
        }
    }
}

/// RM section 15.4.1, INMSEL: "0000: 1/4 VREFINT", "0001: 1/2 VREFINT", "0010:
/// 3/4 VREFINT", "0011: VREFINT", "0100: VCC" and "Others: 1/4 VREFINT". For
/// COMP2 the table in section 15.4.3 has 0001 as 3/4 and 0010 as 1/2, where
/// Puya's HAL has one macro for both comparators, with COMP1's order, which the
/// model takes. DS table 5-28: VREFINT is 1.2 V.
#[test]
fn a_comparator_compares_with_the_parts_of_vrefint_and_vcc() {
    let inputs = [(0, 0.3), (1, 0.6), (2, 0.9), (3, 1.2), (4, 3.3), (9, 0.3), (15, 0.3)];
    for (base, pin) in [(COMP1, "PB8"), (COMP2, "PB4")] {
        let mut b = bench();
        b.put(COMP1, SCALER_EN).wait(SCALER_START_CYCLES);
        for (inmsel, threshold) in inputs {
            let shared = if base == COMP1 { SCALER_EN } else { 0 };
            b.put(base, shared).put(base, shared | inmsel << 4 | EN);
            b.volts(pin, threshold - 0.001).wait(HIGH_SPEED_START + 2);
            assert!(!b.out(base), "below {inmsel}");
            b.volts(pin, threshold + 0.001).wait(2);
            assert!(b.out(base), "above {inmsel}");
        }
        assert_eq!(b.kinds(), []);
    }
}

/// VCC is the supply's voltage, so a threshold at it follows it.
#[test]
fn a_comparison_with_vcc_follows_the_supply() {
    let mut b = bench();
    b.volts("PB8", 3.0).put(COMP1, 4 << 4 | EN).wait(100);
    assert!(!b.out(COMP1));
    b.mcu.volts_set(2.9);
    b.wait(2);
    assert!(b.out(COMP1));
}

/// RM section 15.3.5: "By enabling the WINMODE bit, the non-inverting (+ input)
/// of the two comparators can be connected together". Section 15.4.1: "1:
/// COMP2_INP signal of COMP2", and section 15.4.3 the other way round.
#[test]
fn a_window_comparator_compares_one_pin_with_two_thresholds() {
    for (first, second, pin) in [(WINMODE, 0, "PB4"), (0, WINMODE, "PA1")] {
        let mut b = bench();
        b.volts("PB1", 2.0).volts("PB3", 1.0).volts("PA1", 0.0).volts("PB4", 0.0);
        b.put(COMP1, PA1 | PB1 | first | EN).put(COMP2, PB4 | PB3 | second | EN).wait(100);
        for (volts, expected) in [(0.5, (false, false)), (1.5, (false, true)), (2.5, (true, true))]
        {
            b.volts(pin, volts).wait(2);
            assert_eq!((b.out(COMP1), b.out(COMP2)), expected, "{pin} at {volts} V");
        }
    }
}

/// The multiplexer of one comparator in the window is the other's INPSEL, even
/// if it changes while they run.
#[test]
fn a_window_follows_the_other_comparators_inpsel() {
    let mut b = bench();
    b.volts("PB1", 1.5).volts("PB4", 1.0).volts("PB6", 2.0);
    b.put(COMP1, PB1 | WINMODE | EN).wait(100);
    assert!(!b.out(COMP1));
    b.put(COMP2, 0b01 << 8).wait(2);
    assert!(b.out(COMP1));
}

/// RM section 15.3.6: "by enabling the HYST bit in COMP1_CSR, both COMP1 and
/// COMP2 hysteresis can be turned on". DS table 5-26: 20 mV, or none. Where
/// they lie around the threshold is not said: the model has them half above it.
#[test]
fn hysteresis_moves_the_thresholds_of_both_comparators_apart() {
    for (base, plus, minus, select) in
        [(COMP1, "PA1", "PB1", PA1 | PB1), (COMP2, "PB4", "PB3", PB4 | PB3)]
    {
        let mut b = bench();
        b.volts(plus, 0.5).volts(minus, 1.0).put(COMP1, HYST);
        b.put(base, select | EN | if base == COMP1 { HYST } else { 0 }).wait(100);
        for (volts, high) in
            [(1.009, false), (1.011, true), (0.991, true), (0.989, false), (1.009, false)]
        {
            b.volts(plus, volts).wait(3);
            assert_eq!(b.out(base), high, "{plus} at {volts} V");
        }
        b.clear(HYST).volts(plus, 1.001).wait(2);
        assert!(b.out(base));
        b.volts(plus, 0.999).wait(2);
        assert!(!b.out(base));
    }
}

/// An input that nobody drives has no voltage to compare.
#[test]
fn a_floating_input_is_a_finding() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.volts("PB1", 1.0).put(COMP1, PA1 | PB1 | EN).wait(100);
    assert_eq!(b.kinds(), [FindingKind::FloatingInput]);
    assert!(!b.out(COMP1));
    b.volts("PA1", 2.0).wait(2);
    assert!(b.out(COMP1));
}

// ---- timing ----

/// DS table 5-26: the propagation delay is 40 ns in high speed mode and 0.9 µs
/// in medium speed mode, typical, as the bench has them. RM section 15.4.1,
/// PWRMODE: 01 is medium speed, and the others high speed.
#[test]
fn an_output_follows_after_the_propagation_delay_of_its_mode() {
    for (mode, cycles) in [(0b00, 1), (0b01, 8), (0b10, 1), (0b11, 1)] {
        let mut b = bench();
        b.pair(mode << 18).volts("PA1", 3.0);
        assert_eq!(b.changes_after(20), Some(cycles), "PWRMODE {mode:#b}");
        b.volts("PA1", 1.0);
        assert_eq!(b.changes_after(20), Some(cycles), "PWRMODE {mode:#b}");
    }
}

/// The delay counts from the crossing, which may fall between two cycles: 50 ns
/// before a cycle, 40 ns have passed at the cycle, and 30 ns before it not.
#[test]
fn the_delay_counts_from_the_crossing() {
    for (before, cycles) in [(50, 0), (30, 1)] {
        let mut b = bench();
        b.pair(0);
        let cycle = b.now() + 10;
        let crossing = b.mcu.time_of_cycle(cycle) - Time::from_ns(before);
        assert_eq!(b.mcu.advance_to(crossing), Ok(Stop::Deadline));
        let source = b.sources["PA1"];
        b.mcu.nets_mut().source_set(source, 3.0, crossing);
        b.at(cycle);
        assert_eq!(b.out(COMP1), cycles == 0, "{before} ns before");
        b.wait(1);
        assert!(b.out(COMP1));
    }
}

/// The comparator does not follow what is shorter than its delay.
#[test]
fn a_pulse_shorter_than_the_delay_is_lost() {
    for (length, expected) in [(7, None), (8, Some(1))] {
        let mut b = bench();
        b.pair(MEDIUM_SPEED).volts("PA1", 3.0).wait(length);
        let high = b.out(COMP1);
        b.volts("PA1", 1.0);
        let seen = if high { Some(1) } else { b.changes_after(20) };
        assert_eq!(seen, expected, "{length} cycles");
    }
}

/// RM figure 15-3: "The filter response time is determined by the value set by
/// the FLTCNT register, and the response time is (FLTCNT+1)T".
#[test]
fn the_filter_passes_what_holds_for_fltcnt_plus_1_periods() {
    for fltcnt in [0, 1, 9] {
        let mut b = bench();
        b.put(COMP1 + reg::FR, fltcnt << 16 | FLTEN);
        b.pair(0).volts("PA1", 3.0);
        let response = u64::from(fltcnt) + 1;
        assert_eq!(b.changes_after(20), Some(1 + response), "FLTCNT {fltcnt}");
        // As many samples as the response time has periods.
        for (dip, passed) in [(response - 1, false), (response, true)] {
            b.volts("PA1", 1.0).wait(dip).volts("PA1", 3.0);
            assert_eq!(b.changes_after(20).is_some(), passed, "a dip of {dip} cycles");
            b.wait(20);
        }
    }
}

/// RM section 15.4.2, FLTEN1: "0: Disable digital filter function".
#[test]
fn fltcnt_does_nothing_without_flten() {
    let mut b = bench();
    b.put(COMP1 + reg::FR, 100 << 16);
    b.pair(0).volts("PA1", 3.0);
    assert_eq!(b.changes_after(20), Some(1));
}

/// RM section 15.3.3: the COMP clock is that of "the latch circuit of the
/// analog output, the glitch filter circuit". Section 8.6.17: COMP1SEL selects
/// the LSC, which is the LSI with RCC_BDCR's LSCOSEL at 0.
#[test]
fn on_the_lsi_the_output_changes_at_its_edges() {
    for (fr, periods) in [(0, 0), (3 << 16 | FLTEN, 4)] {
        let mut b = bench();
        b.put(RCC_CSR, 1).put(RCC_CCIPR, COMPSEL[0]).put(COMP1 + reg::FR, fr);
        b.pair(0);
        let before = lsi_edge(100, 20);
        b.at(before + 1);
        b.volts("PA1", 3.0);
        let expected = lsi_edge(100, 21 + periods);
        b.at(expected - 1);
        assert!(!b.out(COMP1), "{periods} periods");
        b.at(expected);
        assert!(b.out(COMP1), "{periods} periods");
    }
}

/// DS table 5-26: tSTART is up to 5 µs in high speed mode and 15 µs in medium
/// speed mode, and tSTART_SCALER up to 200 µs.
#[test]
fn a_comparator_is_low_until_it_has_started() {
    let refs = SCALER_EN | 3 << 4;
    for (csr, cycles) in [
        (PB1, HIGH_SPEED_START),
        (PB1 | MEDIUM_SPEED, MEDIUM_SPEED_START),
        (refs, SCALER_START_CYCLES),
        (refs | MEDIUM_SPEED, SCALER_START_CYCLES),
    ] {
        let config = Config::new(device()).param("tSTART_SCALER", Param::Maximum).unwrap();
        let mut b = bench_with(config);
        b.mcu.sim.allow(FindingKind::Busy);
        b.volts("PA1", 3.0).volts("PB1", 1.0).put(COMP1, PA1 | csr | EN);
        b.wait(cycles - 1);
        assert!(!b.out(COMP1), "{csr:#x}");
        assert_eq!(b.kinds(), [FindingKind::Busy], "{csr:#x}");
        b.wait(1 + 8);
        assert!(b.out(COMP1), "{csr:#x}");
        assert_eq!(b.kinds().len(), 1, "{csr:#x}");
    }
}

/// DS table 5-26: tSTART_SCALER is 100 µs typical, which a chip of that value
/// starts after. Reading COMP_OUT before the 200 µs at most is a finding still,
/// as another chip may not have started.
#[test]
fn a_comparator_starts_at_the_chips_own_start_up_time() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::Busy);
    b.volts("PA1", 3.0).put(COMP1, PA1 | SCALER_EN | 3 << 4 | EN);
    b.wait(SCALER_TYPICAL_CYCLES - 1);
    assert!(!b.out(COMP1));
    b.wait(1 + 8);
    assert!(b.out(COMP1));
    assert_eq!(b.kinds(), [FindingKind::Busy, FindingKind::Busy]);
    b.wait(SCALER_START_CYCLES - SCALER_TYPICAL_CYCLES);
    assert!(b.out(COMP1));
    assert_eq!(b.kinds().len(), 2);
}

/// DS table 5-26: tD is up to 70 ns in high speed mode and 2.3 µs in medium
/// speed mode, which a chip of those values follows after.
#[test]
fn an_output_follows_after_the_chips_own_propagation_delay() {
    for (mode, cycles) in [(0b00, 1), (0b01, 19)] {
        let config = Config::new(device()).param("tD(HS)", Param::Maximum).unwrap();
        let config = config.param("tD(MS)", Param::Maximum).unwrap();
        let mut b = bench_with(config);
        b.pair(mode << 18).volts("PA1", 3.0);
        assert_eq!(b.changes_after(30), Some(cycles), "PWRMODE {mode:#b}");
    }
}

// ---- the output ----

/// RM section 15.4.1: COMP_OUT "reflects the polarity-selected output level of
/// COMP1". Nothing says what it is with the comparator off: in the model, low
/// before POLARITY.
#[test]
fn polarity_reverses_the_output() {
    let mut b = bench();
    assert!(!b.out(COMP1));
    b.pair(POLARITY);
    assert!(b.out(COMP1));
    b.volts("PA1", 3.0).wait(2);
    assert!(!b.out(COMP1));
    b.clear(POLARITY);
    assert!(b.out(COMP1));
}

/// DS section 3.1: PA6 has COMP1_OUT as AF7, and PA7 COMP2_OUT.
#[test]
fn the_outputs_go_to_the_pins() {
    let mut b = bench();
    b.or(0x4002_1034, 1); // RCC_IOPENR: GPIOA
    b.put(0x5000_0020, 0x77 << 24); // GPIOA_AFRL: AF7 for PA6 and PA7
    let moder = b.get(0x5000_0000);
    b.put(0x5000_0000, moder & !(0b1111 << 12) | 0b1010 << 12);
    b.volts("PB4", 1.0).volts("PB3", 2.0).put(COMP2, PB4 | PB3 | POLARITY | EN);
    b.pair(0);
    let level = |b: &Bench, pin| b.mcu.nets().level(b.mcu.pad(pin).unwrap());
    assert_eq!((level(&b, "PA6"), level(&b, "PA7")), (Level::Low, Level::High));
    b.volts("PA1", 3.0).volts("PB4", 3.0).wait(3);
    assert_eq!((level(&b, "PA6"), level(&b, "PA7")), (Level::High, Level::Low));
}

/// RM section 15.3.9: "Each comparator has a separate EXTI line (17 and 18) and
/// can generate interrupts or events."
#[test]
fn each_output_raises_its_exti_line() {
    for (base, plus, minus, select, line) in
        [(COMP1, "PA1", "PB1", PA1 | PB1, 17), (COMP2, "PB4", "PB3", PB4 | PB3, 18)]
    {
        for (offset, rising) in [(0x00, true), (0x04, false)] {
            let mut b = bench();
            b.volts(plus, 1.0).volts(minus, 2.0).put(base, select | EN).wait(100);
            b.put(EXTI + offset, 1 << line).or(EXTI + 0x80, 1 << line);
            let pr = |b: &mut Bench| b.get(EXTI + 0x0C);
            b.volts(plus, 3.0).wait(4);
            assert_eq!(pr(&mut b), u32::from(rising) << line);
            assert_eq!(b.requests(IRQ), rising);
            b.put(EXTI + 0x0C, 1 << line).volts(plus, 1.0).wait(4);
            assert_eq!(pr(&mut b), u32::from(!rising) << line);
        }
    }
}

// ---- registers ----

/// RM section 15.4: the bits read back, and COMP_OUT is read-only.
#[test]
fn registers_read_back_what_was_written() {
    let mut b = bench();
    let common = MEDIUM_SPEED | POLARITY | WINMODE | 0b01 << 8 | 8 << 4;
    for (base, bits) in [(COMP1, common | HYST | SCALER_EN), (COMP2, common)] {
        assert_eq!((b.get(base), b.get(base + reg::FR)), (0, 0));
        b.put(base, bits | COMP_OUT).put(base + reg::FR, 0x1234_0001);
        assert_eq!((b.get(base), b.get(base + reg::FR)), (bits | COMP_OUT, 0x1234_0001));
        b.put(base, 0);
        assert_eq!(b.get(base), 0);
    }
}

/// RM section 15.4.1, LOCK: "all 32 bits of the COMP1_CSR register are locked",
/// but of PWRMODE "This bit is not controlled by the LOCK function". Section
/// 15.3.4: "Write protection can only be reset by the chip's reset signal."
#[test]
fn a_locked_register_keeps_all_but_pwrmode_until_the_chip_is_reset() {
    for base in [COMP1, COMP2] {
        let mut b = bench();
        b.put(base, LOCK | 8 << 4);
        for value in [0, BOTH_HAVE & !PWRMODE] {
            b.put(base, value);
            assert_eq!(b.get(base), LOCK | 8 << 4);
        }
        b.put(base, MEDIUM_SPEED);
        assert_eq!(b.get(base), LOCK | 8 << 4 | MEDIUM_SPEED);
        b.system_reset();
        b.or(RCC_APBENR2, 0b11 << 21);
        assert_eq!(b.get(base), 0);
    }
}

/// A comparator that was on and comes out of a system reset is off, and can be
/// switched on again.
#[test]
fn a_system_reset_switches_a_comparator_off() {
    let mut b = bench();
    b.pair(0).volts("PA1", 3.0).wait(2);
    assert!(b.out(COMP1));
    b.system_reset();
    b.or(RCC_APBENR2, 0b11 << 21);
    assert!(!b.out(COMP1));
    b.put(COMP1, PA1 | PB1 | EN).wait(100);
    assert!(b.out(COMP1));
}

/// RM section 8.6.12: COMP1RST and COMP2RST. Whether they end a lock is not
/// said.
#[test]
fn a_reset_by_rcc_switches_a_comparator_off_but_not_if_locked() {
    let mut b = bench();
    b.volts("PA1", 3.0).volts("PB1", 2.0).put(COMP1, PA1 | PB1 | EN).wait(100);
    assert!(b.out(COMP1));
    b.put(RCC_APBRSTR2, 1 << 21).put(RCC_APBRSTR2, 0);
    assert_eq!(b.get(COMP1), 0);
    b.put(RCC_APBENR2, 0);

    let mut b = bench();
    b.put(COMP1, LOCK).put(RCC_APBRSTR2, 1 << 21);
    let later = b.mcu.now() + Time::from_us(1);
    let text = b.mcu.advance_to(later).unwrap_err().to_string();
    assert!(text.contains("a comparator that is locked"), "{text}");
}

/// What the documents rule out, or the model does not do, is refused by name.
#[test]
fn what_is_not_modelled_is_refused() {
    for (offset, value, what) in [
        (0x00, 1 << 2, "a reserved bit of COMPx_CSR"),
        (0x10, HYST, "a reserved bit of COMPx_CSR"),
        (0x10, SCALER_EN, "a reserved bit of COMPx_CSR"),
        (0x04, 1 << 1, "a reserved bit of COMPx_FR"),
    ] {
        let text = bench().refused(offset, value);
        assert!(text.contains(what), "{text}");
    }
    let mut b = bench();
    b.pair(0);
    let text = b.refused(reg::FR, FLTEN);
    assert!(text.contains("COMPx_FR while the comparator is on"), "{text}");
    let text = Chip::new(COMP1).refused(reg::CSR, EN);
    assert!(text.contains("a comparator with its clock disabled"), "{text}");
}

/// No document says what a register does without its clock. `HAL_COMP_Init` of
/// Puya's HAL 1.5.0 reads COMPx_CSR for LOCK before it enables the clock, and
/// clears WINMODE in both comparators.
#[test]
fn registers_that_are_0_read_as_0_without_the_clock() {
    let mut b = Chip::new(COMP1);
    for register in [reg::CSR, reg::FR] {
        assert_eq!(b.read(register), 0);
        b.set(register, 0);
    }
    let mut b = bench();
    b.put(COMP1, LOCK).put(RCC_APBENR2, 0);
    assert!(b.unreadable(reg::CSR).contains("clock disabled"));
}

/// The inputs matter once the comparator is on, so that firmware can set them
/// one by one.
#[test]
fn inputs_that_the_manual_rules_out_are_refused_once_the_comparator_is_on() {
    for (first, second, what) in [
        (0b11 << 8, 0, "INPSEL"),
        (7 << 4, 0, "INMSEL"),
        (5 << 4, 0, "the temperature sensor, which the ADC has off"),
        (0, 0, "without COMP1_CSR's SCALER_EN"),
        (WINMODE, WINMODE, "WINMODE set in both"),
    ] {
        let mut b = bench();
        b.put(COMP2, second).put(COMP1, first).wait(10);
        b.put(COMP1, first | EN);
        let later = b.mcu.now() + Time::from_us(1);
        let text = b.mcu.advance_to(later).unwrap_err().to_string();
        assert!(text.contains(what), "{what}: {text}");
    }
}

/// AN1065 V1.6 section 6: "using comparator 2 requires SCALER_EN of comparator
/// 1 to be enabled as well".
#[test]
fn comp2_on_vrefint_needs_comp1s_scaler() {
    let mut b = bench();
    b.volts("PB4", 1.0).put(COMP2, EN);
    let later = b.mcu.now() + Time::from_us(1);
    assert!(b.mcu.advance_to(later).is_err());

    let mut b = bench();
    b.volts("PB4", 1.0).put(COMP1, SCALER_EN).put(COMP2, EN).wait(SCALER_START_CYCLES + 2);
    assert!(b.out(COMP2));
}

// ---- the clock ----

/// RCC keeps a comparator's clocks as they are while it is on.
#[test]
fn rcc_refuses_to_stop_or_change_the_clock_of_a_comparator_that_is_on() {
    const RCC_BDCR: u32 = 0x4002_105C;
    let mut b = bench();
    b.or(RCC_APBENR1, 1 << 28);
    b.put(0x4000_7000, 0x0003_0100); // PWR_CR1: DBP
    b.put(RCC_CSR, 1).put(RCC_CCIPR, COMPSEL[0]);
    b.pair(0);
    for (address, value, what) in [
        (RCC_CSR, 0, "clearing LSION while the LSI clocks a comparator"),
        (RCC_CCIPR, 0, "a change of a comparator's clock"),
        (RCC_BDCR, 1 << 25, "a change of RCC_BDCR's LSCOSEL"),
        (RCC_APBENR2, 0, "a comparator that is on, on the LSI or the LSE"),
    ] {
        let text = b.mcu.write(address, Size::Word, value).unwrap_err().to_string();
        assert!(text.contains(what), "{text}");
    }
    b.put(RCC_CCIPR, COMPSEL[0] | COMPSEL[1]);
    b.put(COMP1, 0).put(RCC_CSR, 0).put(RCC_CCIPR, 0).put(RCC_BDCR, 1 << 25);
    assert_eq!(b.get(RCC_BDCR), 1 << 25);
    b.put(RCC_CCIPR, COMPSEL[0]);
    let text = b.refused(reg::CSR, EN);
    assert!(text.contains("the oscillator that clocks it is off"), "{text}");
}
