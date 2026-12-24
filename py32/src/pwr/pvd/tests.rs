//! Voltage detector tests against the PY32F030 Reference Manual V1.6 ("RM") and
//! the PY32F030 Datasheet V1.8 ("DS"), on [`crate::testing`]'s bench.
//!
//! The parameters are typical, so the thresholds are those that RM section
//! 6.6.2 gives as "around", and VREFINT is 1.2 V. PCLK runs at 8 MHz.

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;

use super::super::reg::{CR2, SR};
use super::super::{CR2_RESET, PVDO};
use super::*;
use crate::testing::{Bench, RCC_APBENR1, RCC_CCIPR, RCC_CFGR, RCC_CSR, lsi_edge};

const PWR: u32 = 0x4000_7000;
const RCC_APBRSTR1: u32 = 0x4002_102C;
const EXTI: u32 = 0x4002_1800;
const EXTI_FTSR: u32 = EXTI + 0x04;
const EXTI_PR: u32 = EXTI + 0x0C;
const EXTI_IMR: u32 = EXTI + 0x80;
/// The interrupt of EXTI's line 16. RM section 12.1.3.
const IRQ: u32 = 1;

/// The bench at 3.3 V, at cycle 100.
fn bench() -> Bench {
    let mut b = Bench::new(PWR).enable(RCC_APBENR1, 1 << 28);
    b.mcu.set_volts(3.3);
    b.at(100);
    b
}

fn wait(b: &mut Bench, cycles: u64) {
    let cycle = b.mcu.cycles() + cycles;
    b.at(cycle);
}

/// PVDO with VCC at `volts`, a few cycles later. VCC may go below what the chip
/// is specified for, which is a finding, and so is NRST then, whose thresholds
/// are given from 1.7 V.
fn below(b: &mut Bench, volts: f64) -> bool {
    b.mcu.set_volts(volts);
    let deadline = b.mcu.now() + Time::from_us(1);
    while b.mcu.advance_to(deadline) != Ok(Stop::Deadline) {}
    let nrst = b.mcu.pad("PF2").unwrap();
    assert!(b.mcu.sim.findings().iter().all(|found| match found.kind {
        FindingKind::SupplyRange => true,
        FindingKind::UnknownInput => found.net == Some(nrst),
        _ => false,
    }));
    b.read(SR) == PVDO
}

/// How many cycles from now PVDO takes to change, at most `limit`.
fn cycles_to_change(b: &mut Bench, limit: u64) -> u64 {
    let before = b.read(SR);
    for cycles in 0..limit {
        if b.read(SR) != before {
            return cycles;
        }
        wait(b, 1);
    }
    panic!("no change within {limit} cycles");
}

/// RM section 6.6.2, PVDT: "000: VPVD0 (around 1.8 V)" to "111: VPVD7 (around
/// 3.2 V)", with the "falling edge detection threshold correspondingly reduced
/// by 0.1 V". Section 6.6.3, PVDO: 1 is "below the PVD selected compare
/// threshold".
#[test]
fn pvdo_is_set_below_the_threshold_that_pvdt_selects() {
    for (pvdt, rising) in (0..).zip([1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0, 3.2]) {
        let mut b = bench();
        b.set(CR2, pvdt << 4 | PVDE);
        assert!(!below(&mut b, 3.3), "{pvdt}");
        assert!(!below(&mut b, rising - 0.09), "{pvdt}, falling");
        assert!(below(&mut b, rising - 0.11), "{pvdt}, falling");
        assert!(below(&mut b, rising - 0.01), "{pvdt}, rising");
        assert!(!below(&mut b, rising + 0.01), "{pvdt}, rising");
    }
}

/// DS table 5-6: a chip's thresholds lie within 0.1 V of the typical ones.
#[test]
fn the_thresholds_are_parameters_of_the_chip() {
    let chip = crate::py32f030::device();
    for (n, typical) in (0..).zip([1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0, 3.2]) {
        let name = format!("VPVD{n}");
        let parameter = chip.parameters.iter().find(|parameter| parameter.symbol == name);
        let limits = parameter.unwrap().voltage().unwrap();
        let volts = [limits.minimum, limits.typical, limits.maximum]
            .map(|limit| (limit.unwrap().as_volts() * 10.0).round() / 10.0);
        let near = [typical - 0.1, typical, typical + 0.1].map(|v: f64| (v * 10.0).round() / 10.0);
        assert_eq!(volts, near, "{name}");
    }
}

/// RM section 6.6.2, SRCSEL: "the voltage on PB7 is internally compared to
/// VREFINT", and "the setting of the PVDT register is invalid".
#[test]
fn srcsel_compares_pb7_with_vrefint() {
    let mut b = bench();
    let (pb7, gnd) = (b.mcu.pad("PB7").unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.sim.add_source(pb7, gnd, 1.21);
    b.set(CR2, 0b111 << 4 | SRCSEL | PVDE);
    for (volts, pvdo) in [(1.21, 0), (1.19, PVDO), (1.21, 0)] {
        b.mcu.sim.set_source(source, volts);
        wait(&mut b, 3);
        assert_eq!(b.read(SR), pvdo, "{volts} V");
    }
}

/// A floating PB7 has no voltage to compare.
#[test]
fn a_floating_pb7_is_a_finding() {
    let mut b = bench();
    assert!(b.refused(CR2, SRCSEL | PVDE).contains("the voltage detector's input"));
    let findings = b.mcu.sim.findings();
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!((findings[0].kind, findings[0].by), (FindingKind::FloatingInput, BY));
    // Only once.
    wait(&mut b, 10);
}

/// RM section 6.6.2, PVDE: 0 is "Voltage detection disable".
#[test]
fn a_detector_that_is_off_reads_as_above() {
    let mut b = bench();
    b.set(CR2, 0b111 << 4 | PVDE);
    assert!(below(&mut b, 3.0));
    b.set(CR2, 0);
    wait(&mut b, 1);
    assert_eq!(b.read(SR), 0);
}

/// Firmware finds VCC by trying one threshold after another.
#[test]
fn pvdt_can_change_while_the_detector_is_on() {
    let mut b = bench();
    b.mcu.set_volts(2.7);
    let below = [0, 1, 2, 3, 4, 5, 6, 7].map(|pvdt| {
        b.set(CR2, pvdt << 4 | PVDE);
        wait(&mut b, 2);
        b.read(SR) == PVDO
    });
    // VCC is above VPVD4, so VPVD5 is that of a falling VCC, 2.7 V.
    assert_eq!(below, [false, false, false, false, false, false, true, true]);
}

/// RM section 6.6.2, FLT_TIME: 1, 2, 4, 16, 64, 128 and 1024 clocks. Section
/// 8.6.17, PVDSEL: 0 is PCLK.
#[test]
fn the_filter_waits_for_as_many_clocks_as_flt_time_selects() {
    for (flt_time, clocks) in (0..).zip([1, 2, 4, 16, 64, 128, 1024]) {
        let mut b = bench();
        b.set(CR2, flt_time << 9 | FLTEN | 0b111 << 4 | PVDE);
        wait(&mut b, 5);
        b.mcu.set_volts(3.0);
        let took = cycles_to_change(&mut b, 1100);
        assert!((clocks..=clocks + 2).contains(&took), "{clocks} clocks: {took}");
    }
}

/// RM section 8.6.3, PPRE: 101 has PCLK at a quarter of HCLK. The model has it
/// stay while the filter counts it.
#[test]
fn the_filter_counts_pclk_as_rcc_divides_it() {
    let mut b = bench();
    b.or(RCC_CFGR, 0b101 << 12).set(CR2, 0b100 << 9 | FLTEN | 0b111 << 4 | PVDE);
    wait(&mut b, 5);
    b.mcu.set_volts(3.0);
    wait(&mut b, 10);
    let text = b.mcu.write(RCC_CFGR, Size::Word, 0).unwrap_err().to_string();
    assert!(text.contains("changing the APB prescaler"), "{text}");
    let took = cycles_to_change(&mut b, 300);
    assert!((64 * 4 - 10..=64 * 4).contains(&took), "{took}");
    b.mcu.write(RCC_CFGR, Size::Word, 0).unwrap();
}

/// RM section 8.6.17, PVDSEL: 1 is the LSC, here the LSI.
#[test]
fn pvdsel_has_the_filter_count_the_lsi() {
    let mut b = bench();
    b.or(RCC_CSR, 1).or(RCC_CCIPR, PVDSEL);
    let edge = |k| lsi_edge(100, k);
    b.at(edge(4)).set(CR2, CR2_RESET | 0b111 << 4 | PVDE);
    b.at(edge(10) + 50);
    b.mcu.set_volts(3.0);
    // Seen at edge 11, and 4 clocks from there.
    b.at(edge(15) - 2);
    assert_eq!(b.read(SR), 0);
    b.at(edge(15) + 2);
    assert_eq!(b.read(SR), PVDO);
}

/// RM section 6.6.2: the "digital filter" takes away what is shorter.
#[test]
fn the_filter_drops_a_dip_that_is_too_short() {
    let mut b = bench();
    b.set(CR2, 0b011 << 9 | FLTEN | 0b111 << 4 | PVDE);
    wait(&mut b, 5);
    b.mcu.set_volts(3.0);
    wait(&mut b, 12);
    b.mcu.set_volts(3.3);
    for _ in 0..40 {
        wait(&mut b, 1);
        assert_eq!(b.read(SR), 0);
    }
}

/// RM figure 5-3: the "PVD output" is high while VCC is below. Section 5.4.2:
/// it is EXTI's line 16, whose edges are those that EXTI_RTSR and EXTI_FTSR
/// select.
#[test]
fn a_falling_vcc_is_a_rising_edge_on_exti_line_16() {
    for (trigger, falls) in [(EXTI, true), (EXTI_FTSR, false)] {
        let mut b = bench();
        b.set(CR2, 0b111 << 4 | PVDE).or(trigger, 1 << 16).or(EXTI_IMR, 1 << 16);
        wait(&mut b, 5);
        for (volts, edge) in [(3.0, falls), (3.3, !falls)] {
            b.mcu.set_volts(volts);
            wait(&mut b, 5);
            assert_eq!(b.requests(IRQ), edge, "{volts} V");
            b.mcu.write(EXTI_PR, Size::Word, 1 << 16).unwrap();
        }
    }
}

/// RM section 6.6.2: PWR_CR2 is "reset by POR", so the detector outlives a
/// system reset.
#[test]
fn a_system_reset_leaves_the_detector_on() {
    let mut b = bench();
    b.set(CR2, CR2_RESET | 0b111 << 4 | PVDE);
    b.mcu.set_volts(3.0);
    b.system_reset();
    let mut b = b.enable(RCC_APBENR1, 1 << 28);
    assert_eq!((b.read(CR2), b.read(SR)), (CR2_RESET | 0b111 << 4 | PVDE, PVDO));
    b.mcu.set_volts(3.3);
    wait(&mut b, 10);
    assert_eq!(b.read(SR), 0);
}

/// RM section 8.6.11: PWRRST resets PWR.
#[test]
fn rcc_resets_the_detector() {
    let mut b = bench();
    b.set(CR2, 0b111 << 4 | PVDE);
    b.mcu.set_volts(3.0);
    wait(&mut b, 3);
    b.mcu.write(RCC_APBRSTR1, Size::Word, 1 << 28).unwrap();
    b.mcu.write(RCC_APBRSTR1, Size::Word, 0).unwrap();
    wait(&mut b, 3);
    assert_eq!((b.read(CR2), b.read(SR)), (CR2_RESET, 0));
}

/// RM section 8.6.17 asks for the clock before FLTEN, so changing it under the
/// filter is refused, and so is a filter without one.
#[test]
fn the_filters_clock_has_to_run_and_stay() {
    let mut b = bench();
    b.or(RCC_CCIPR, PVDSEL);
    let text = b.refused(CR2, CR2_RESET | PVDE);
    assert!(text.contains("the oscillator that clocks it is off"), "{text}");
    b.set(CR2, PVDE).set(CR2, 0);
    b.or(RCC_CSR, 1).set(CR2, CR2_RESET | PVDE);
    for (register, value, what) in [(RCC_CCIPR, 0, "PVDSEL"), (RCC_CSR, 0, "clearing LSION")] {
        let text = b.mcu.write(register, Size::Word, value).unwrap_err().to_string();
        assert!(text.contains(what), "{text}");
    }
    let text = b.refused(CR2, PVDE);
    assert!(text.contains("a change of the voltage detector's filter"), "{text}");
    b.set(CR2, CR2_RESET);
    b.mcu.write(RCC_CSR, Size::Word, 0).unwrap();
}
