//! LPTIM tests against the PY32F030 Reference Manual V1.6 ("RM").
//!
//! With PCLK, a kernel cycle is an HCLK cycle. ENABLE set at cycle 100 with
//! PRESC at 0 enables the LPTIM at 102, and an LPTIM_ARR and a start written
//! with it arrive at 105, in the model.

use microsim_core::FindingKind;

use super::*;
use crate::py32f030::{Config, part};
use crate::testing::{
    Bench, HSE_PADS, LSE_PADS, RCC_APBENR1, RCC_CCIPR, RCC_CFGR, RCC_CSR, crystal_add, lsi_edge,
};

mod gate;

const LPTIM: u32 = 0x4000_7C00;
/// RCC_APBENR1's LPTIMEN: RM section 8.6.15.
const LPTIMEN: u32 = 1 << 31;
/// The LPTIM's interrupt: RM section 12.1.3.
const IRQ: u32 = 17;

/// The errata are allowed, as PCLK without the prescaler is one.
fn bench() -> Bench {
    let mut b = Bench::new(LPTIM).enable(RCC_APBENR1, LPTIMEN);
    b.mcu.sim.allow(FindingKind::Erratum);
    b
}

/// What the findings so far say.
fn found(b: &Bench) -> Vec<&'static str> {
    b.mcu.sim.findings().iter().map(|finding| finding.by).collect()
}

/// What Puya's HAL_LPTIM_SetOnce_Start_IT does, at the cycle the chip is at.
fn start(b: &mut Bench, arr: u32) {
    b.set(reg::IER, ARRM).set(reg::CR, ENABLE).set(reg::ARR, arr).set(reg::CR, ENABLE | SNGSTRT);
}

/// RM section 21.3.5: "The timer starts from a trigger event and stops when the
/// ARR value is reached." Section 21.5: the match sets ARRM, and requests the
/// interrupt.
#[test]
fn the_counter_counts_once_to_arr_and_requests_the_interrupt() {
    let mut b = bench();
    start(b.at(100), 5);
    assert_eq!(b.at(104).read(reg::CR), ENABLE | SNGSTRT);
    assert_eq!(b.at(105).read(reg::CR), ENABLE, "the start has arrived");
    for (cycle, count) in [(105, 0), (106, 1), (109, 4), (110, 5), (111, 5), (200, 5)] {
        assert_eq!(b.at(cycle).read(reg::CNT), count, "at {cycle}");
        assert_eq!(b.read(reg::ISR), if cycle < 110 { 0 } else { ARRM }, "at {cycle}");
        assert_eq!(b.requests(IRQ), cycle > 110, "at {cycle}");
    }
    assert_eq!(b.set(reg::ICR, ARRM).read(reg::ISR), 0);
    assert!(!b.at(201).requests(IRQ));
}

/// RM section 21.3.4: PRESC divides the clock by 1 to 128. Section 21.3.7: "a
/// delay of two counter clocks is required to enable LPTIM".
#[test]
fn the_prescaler_divides_the_kernel_clock() {
    for presc in 0..8 {
        let mut b = bench();
        b.at(100).set(reg::CFGR, presc << 9);
        start(&mut b, 3);
        let started = 100 + (2 << presc) + DELAY;
        let matched = started + (3 << presc);
        assert_eq!(b.at(matched - 1).read(reg::CNT), 2, "PRESC {presc}");
        assert_eq!(b.at(matched).read(reg::ISR), ARRM, "PRESC {presc}");
    }
}

/// RM section 8.6.17: LPTIMSEL 01 is the LSI. The LSI is ready 1200 cycles
/// after LSION, at its edge 0, and the LPTIM is enabled at the second edge.
#[test]
fn the_lsi_can_clock_the_counter() {
    let mut b = bench();
    b.or(RCC_CCIPR, LPTIM_LSI).at(100).or(RCC_CSR, 1);
    start(&mut b, 100);
    let matched = lsi_edge(100, 1 + DELAY + 100);
    assert_eq!(b.at(matched - 1).read(reg::CNT), 99);
    assert!(!b.requests(IRQ));
    assert_eq!(b.at(matched).read(reg::ISR), ARRM);
    assert!(b.at(matched + 1).requests(IRQ));
}

/// The LSI keeps its pace when HCLK changes: RM section 8.6.3, HPRE 1000 halves
/// it.
#[test]
fn the_lsis_edges_stay_where_they_are_when_hclk_changes() {
    let mut b = bench();
    b.or(RCC_CCIPR, LPTIM_LSI).at(100).or(RCC_CSR, 1);
    start(&mut b, 100);
    let matched = b.mcu.time_of_cycle(lsi_edge(100, 1 + DELAY + 100));
    b.at(5000).or(RCC_CFGR, 0b1000 << 8);
    let cycle = b.mcu.chip.clock().edge_at_or_after(matched);
    assert_eq!(b.at(cycle - 1).read(reg::ISR), 0);
    assert_eq!(b.at(cycle).read(reg::ISR), ARRM);
}

/// RM section 8.6.17: LPTIMSEL 10 is "No clock". The LSI is off after reset
/// (section 8.6.19).
#[test]
fn enabling_the_lptim_without_a_running_clock_is_refused() {
    let mut b = bench();
    b.or(RCC_CCIPR, 0b10 << 18);
    assert!(b.refused(reg::CR, ENABLE).contains("no clock"));
    let mut b = bench();
    b.or(RCC_CCIPR, LPTIM_LSI);
    assert!(b.refused(reg::CR, ENABLE).contains("is off"));
}

/// RCC keeps the clocks of an enabled LPTIM as they are, and lets go of them
/// when ENABLE is cleared.
#[test]
fn rcc_refuses_to_change_or_stop_the_clock_of_an_enabled_lptim() {
    let mut b = bench();
    b.or(RCC_CCIPR, LPTIM_LSI).at(100).or(RCC_CSR, 1).set(reg::CR, ENABLE);
    let write = |b: &mut Bench, address: u32, value: u32| {
        b.mcu.write(address, Size::Word, value).map_err(|fault| fault.to_string())
    };
    assert!(write(&mut b, RCC_CCIPR, 0).unwrap_err().contains("LPTIMSEL"));
    assert!(write(&mut b, RCC_CSR, 0).unwrap_err().contains("clocks the LPTIM"));
    assert!(write(&mut b, RCC_APBENR1, 0).is_err());
    b.set(reg::CR, 0);
    for address in [RCC_CSR, RCC_CCIPR, RCC_APBENR1] {
        assert_eq!(write(&mut b, address, 0), Ok(()));
    }
    // With PCLK, the APB prescaler.
    let mut b = bench();
    b.set(reg::CR, ENABLE);
    assert!(write(&mut b, RCC_CFGR, 0b100 << 12).is_err());
    b.set(reg::CR, 0);
    assert_eq!(write(&mut b, RCC_CFGR, 0b100 << 12), Ok(()));
}

/// RM section 21.3.5: "A new trigger event will restart the timer. Any trigger
/// events after the counter has started and before the ARR is reached will be
/// ignored."
#[test]
fn a_start_restarts_a_stopped_counter_and_not_a_running_one() {
    let mut b = bench();
    start(b.at(100), 20);
    b.at(110).set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!(b.at(124).read(reg::CNT), 19);
    assert_eq!(b.at(125).read(reg::ISR), ARRM);
    b.set(reg::ICR, ARRM).at(200).set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!(b.at(203).read(reg::CNT), 0);
    assert_eq!(b.at(222).read(reg::ISR), 0);
    assert_eq!(b.at(223).read(reg::ISR), ARRM);
}

/// RM section 21.3.6: without PRELOAD, LPTIM_ARR is updated "immediately after
/// any write access", and with it, if the timer has started, "at the end of the
/// current period". The register reads what was written.
#[test]
fn preload_keeps_the_old_arr_to_the_end_of_the_period() {
    for (cfgr, matched) in [(0, 135), (PRELOAD, 125)] {
        let mut b = bench();
        b.at(100).set(reg::CFGR, cfgr);
        start(&mut b, 20);
        assert_eq!(b.at(110).set(reg::ARR, 30).read(reg::ARR), 30);
        assert_eq!(b.at(matched - 1).read(reg::ISR), 0, "CFGR {cfgr:#x}");
        assert_eq!(b.at(matched).read(reg::ISR), ARRM, "CFGR {cfgr:#x}");
        // The next period has the new value.
        b.set(reg::ICR, ARRM).at(200).set(reg::CR, ENABLE | SNGSTRT);
        assert_eq!(b.at(232).read(reg::ISR), 0, "CFGR {cfgr:#x}");
        assert_eq!(b.at(233).read(reg::ISR), ARRM, "CFGR {cfgr:#x}");
    }
}

/// A value that the counter has passed would never match. The manual does not
/// say what happens then, so the run stops when it arrives.
#[test]
fn an_arr_that_the_counter_has_passed_stops_the_run() {
    let mut b = bench();
    start(b.at(100), 20);
    b.at(110).set(reg::ARR, 8);
    assert_eq!(b.at(112).read(reg::CNT), 7);
    let time = b.mcu.time_of_cycle(114);
    let fault = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(fault.contains("LPTIM_CNT has passed"), "{fault}");
}

/// RM section 21.3.8: with RSTARE, "the first read will reset the LPTIM_CNT,
/// the second read can read the count result".
#[test]
fn a_read_of_cnt_resets_it_with_rstare() {
    let mut b = bench();
    b.at(100).set(reg::CR, ENABLE | RSTARE).set(reg::ARR, 20);
    b.set(reg::CR, ENABLE | RSTARE | SNGSTRT);
    assert_eq!(b.at(115).read(reg::CNT), 10);
    assert_eq!(b.read(reg::CNT), 0);
    assert_eq!(b.at(134).read(reg::ISR), 0);
    assert_eq!(b.at(135).read(reg::ISR), ARRM);
    assert_eq!((b.read(reg::CNT), b.read(reg::CNT)), (20, 0));
}

/// AN1065 V1.6 section 16: with RSTARE, "the interval between two reads of the
/// CNT register has to be 4 LSI clocks", 976.6 cycles here.
#[test]
fn reads_of_cnt_with_rstare_too_close_together_are_a_finding() {
    for (cycles, early) in [(2, true), (976, true), (977, false)] {
        for rstare in [0, RSTARE] {
            let mut b = bench();
            b.at(100).set(reg::CFGR, 1 << 9).set(reg::CR, ENABLE | rstare);
            b.at(200).read(reg::CNT);
            b.at(200 + cycles).read(reg::CNT);
            let by = found(&b);
            let expected = usize::from(early && rstare != 0);
            assert_eq!(by.len(), expected, "{cycles} cycles, {by:?}");
            assert!(by.iter().all(|by| by.contains("RSTARE")));
        }
    }
}

/// AN1065 V1.6 section 16: with PCLK, "the prescaler cannot be set to 1, or the
/// LPTIM may run abnormally". The LSI has no such limit.
#[test]
fn pclk_without_the_prescaler_is_a_finding() {
    for (presc, clock, expected) in [(0, 0, 1), (1, 0, 0), (0, LPTIM_LSI, 0)] {
        let mut b = bench();
        b.or(RCC_CCIPR, clock).or(RCC_CSR, 1).set(reg::CFGR, presc << 9).set(reg::CR, ENABLE);
        assert_eq!(found(&b).len(), expected, "PRESC {presc}, LPTIMSEL {clock:#x}");
    }
}

/// AN1065 V1.6 section 16: "When the LPTIM's clock source is the LSE, the HSE
/// has to be enabled before the LSE", but not on the parts marked "-E". A
/// system reset keeps the LSE (RM section 8.6.18), and so how it was started.
#[test]
fn the_lse_started_without_the_hse_is_a_finding_for_the_lptim() {
    const PWR_CR1: u32 = 0x4000_7000;
    const DBP: u32 = 1 << 8;
    const RCC_CR: u32 = 0x4002_1000;
    const RCC_ECSCR: u32 = 0x4002_1010;
    const RCC_BDCR: u32 = 0x4002_105C;
    const HSEON: u32 = 1 << 16;
    for (name, hse, expected) in
        [("PY32F030K28T6", false, 1), ("PY32F030K28T6", true, 0), ("PY32F030K46U6-E", false, 0)]
    {
        let chip = Box::leak(Box::new(part(name).unwrap()));
        let mut b = Bench::with(Config::new(chip), LPTIM);
        for (pads, hz) in [(HSE_PADS, 24_000_000), (LSE_PADS, 32_768)] {
            let ends = pads.map(|pad| b.mcu.pad(pad).unwrap());
            crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, hz, Some(Time::from_ms(1)));
        }
        b.mcu.sim.allow(FindingKind::Erratum);
        b.or(RCC_APBENR1, 1 << 28).or(PWR_CR1, DBP).or(RCC_ECSCR, 0b11 << 2);
        b.or(RCC_CR, if hse { HSEON } else { 0 }).or(RCC_BDCR, 1);
        assert_eq!(found(&b), [""; 0], "the LPTIM is off");
        b.system_reset();
        b.or(RCC_APBENR1, LPTIMEN).or(RCC_CCIPR, LPTIM_LSE).set(reg::CR, ENABLE);
        assert_eq!(found(&b).len(), expected, "{name}, HSE {hse}");
        assert!(found(&b).iter().all(|by| by.contains("LSE")));
    }
}

/// RM section 21.5: if the enable is set "after the corresponding flag in the
/// LPTIM_ISR register (status register) is set to 1, no interrupt will be
/// generated". The next match requests it.
#[test]
fn an_enable_set_after_the_flag_requests_no_interrupt() {
    let mut b = bench();
    b.at(100).set(reg::CR, ENABLE).set(reg::ARR, 5).set(reg::CR, ENABLE | SNGSTRT);
    b.at(120).set(reg::CR, 0).set(reg::IER, ARRM);
    assert_eq!(b.at(125).read(reg::ISR), ARRM);
    assert!(!b.requests(IRQ));
    b.set(reg::CR, ENABLE).set(reg::CR, ENABLE | SNGSTRT);
    assert!(!b.at(135).requests(IRQ));
    assert!(b.at(136).requests(IRQ));
}

/// Clearing ENABLE stops the counter, and a start under way.
#[test]
fn clearing_enable_stops_the_counter() {
    let mut b = bench();
    start(b.at(100), 20);
    b.at(110).set(reg::CR, 0);
    assert_eq!(b.read(reg::CNT), 0);
    assert_eq!(b.at(200).read(reg::ISR), 0);
    b.set(reg::CR, ENABLE).set(reg::CR, ENABLE | SNGSTRT).set(reg::CR, 0);
    assert_eq!(b.at(300).read(reg::ISR), 0);
}

/// RM section 21.3.7: LPTIM_CFGR and LPTIM_IER "can only be modified when LPTIM
/// is disabled". Section 21.6.6: LPTIM_ARR "can only be updated when LPTIM is
/// enabled", and section 21.6.5 has the same of SNGSTRT. Section 21.3.6: "any
/// additional writes to these registers must be avoided" during the delay.
#[test]
fn writes_at_the_wrong_time_are_refused() {
    let mut b = bench();
    assert!(b.refused(reg::ARR, 5).contains("ENABLE is clear"));
    assert!(b.refused(reg::CR, ENABLE | SNGSTRT).contains("ENABLE is clear"));
    b.at(100).set(reg::CR, ENABLE);
    assert!(b.refused(reg::CFGR, PRELOAD).contains("ENABLE is set"));
    assert!(b.refused(reg::IER, ARRM).contains("ENABLE is set"));
    b.set(reg::ARR, 5);
    assert!(b.refused(reg::ARR, 6).contains("has arrived"));
    assert!(b.refused(reg::CR, 0).contains("has arrived"));
    b.at(105).set(reg::ARR, 6);
}

/// RM section 21.6: the other bits are reserved, among them those that the
/// STM32G0's LPTIM has. Section 8.6.15: LPTIMEN clocks the registers.
#[test]
fn reserved_bits_and_narrow_accesses_are_refused() {
    let mut b = bench();
    for (offset, bits) in [
        (reg::ICR, ARRM),
        (reg::IER, ARRM),
        (reg::CFGR, PRESC | PRELOAD),
        (reg::CR, ENABLE | SNGSTRT | RSTARE),
    ] {
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            assert!(b.refused(offset, 1 << bit).contains("reserved"), "{offset:#x} bit {bit}");
        }
    }
    assert!(b.set(reg::CR, ENABLE).refused(reg::ARR, 0x1_0000).contains("reserved"));
    // LPTIM_CMP on the STM32G0.
    assert!(b.unreadable(0x14).contains("LPTIM"));
    assert!(b.mcu.read(LPTIM + reg::CNT, Size::Half).is_err());
    assert!(Bench::new(LPTIM).unreadable(reg::ISR).contains("RCC_APBENR1"));
}

// ---- the PY32F002B ----

/// The PY32F002B, whose HCLK and PCLK have 24 MHz.
fn f002b() -> Bench {
    let config = Config::new(crate::py32f002b::device());
    Bench::with(config, LPTIM).enable(RCC_APBENR1, LPTIMEN)
}

/// PY32F002B Reference Manual V1.0 section 17.6.1: "ARROK is set by the
/// hardware to notify the application that the APB bus has successfully
/// completed a write to the LPTIM_ARR." Section 17.6.2: ARROKCF clears it, and
/// section 17.6.3: ARROKIE has it request the interrupt.
#[test]
fn arrok_shows_that_a_write_of_arr_has_arrived() {
    for enable in [0, ARROK] {
        let mut b = f002b();
        b.at(100).set(reg::IER, enable).set(reg::CR, ENABLE).set(reg::ARR, 5);
        assert_eq!(b.at(104).read(reg::ISR), 0);
        assert_eq!(b.at(105).read(reg::ISR), ARROK);
        assert!(!b.requests(IRQ));
        assert_eq!(b.at(106).requests(IRQ), enable != 0);
        assert_eq!(b.set(reg::ICR, ARRM).read(reg::ISR), ARROK);
        assert_eq!(b.set(reg::ICR, ARROK).read(reg::ISR), 0);
        assert!(!b.at(107).requests(IRQ));
        b.set(reg::ARR, 6);
        assert_eq!(b.at(110).read(reg::ISR), ARROK, "again");
    }
}

/// PY32F002B Reference Manual V1.0 section 17.6.1: ARRM and ARROK are flags of
/// their own. Section 17.5: only a flag that rises after its enable requests
/// the interrupt.
#[test]
fn arrm_and_arrok_request_the_interrupt_apart() {
    let mut b = f002b();
    b.at(100).set(reg::IER, ARRM).set(reg::CR, ENABLE).set(reg::ARR, 5);
    b.set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!(b.at(108).read(reg::ISR), ARROK);
    assert!(!b.requests(IRQ));
    assert_eq!(b.at(111).read(reg::ISR), ARROK | ARRM);
    assert!(b.requests(IRQ));
    b.set(reg::CR, 0).set(reg::ICR, ARRM).set(reg::IER, ARROK);
    assert!(!b.at(120).requests(IRQ), "ARROKIE was set after ARROK");
}

/// PY32F002B Reference Manual V1.0 sections 17.6.1 to 17.6.5. The PY32F030 has
/// no ARROK, CNTSTRT and COUNTRST: RM sections 21.6.2 to 21.6.5.
#[test]
fn the_py32f030_has_no_arrok_and_no_continuous_mode() {
    for offset in [reg::ICR, reg::IER] {
        f002b().set(offset, ARRM | ARROK);
        assert!(bench().refused(offset, ARROK).contains("reserved"), "{offset:#x}");
        assert!(f002b().refused(offset, 1).contains("reserved"), "{offset:#x}");
    }
    for bit in [CNTSTRT, COUNTRST] {
        assert!(bench().refused(reg::CR, ENABLE | bit).contains("reserved"), "{bit:#x}");
    }
}

/// Puya's header for the PY32F002B, `py32f002bx5.h`, has CNTSTRT and COUNTRST
/// at bits 2 and 3 of LPTIM_CR. PY32F002B Reference Manual V1.0 section 17.6.5
/// has those bits as reserved, but that of the PY32F002B-C has what they do.
// TODO: check on hardware.
#[test]
fn the_py32f002b_has_the_continuous_mode_that_its_manual_lacks() {
    let mut b = f002b();
    b.at(100).set(reg::CR, ENABLE).set(reg::ARR, 3).at(105).set(reg::CR, ENABLE | CNTSTRT);
    assert_eq!(counts(&mut b, [108, 109, 111, 112, 115, 116]), [0, 1, 3, 0, 3, 0]);
    b.at(117).set(reg::CR, ENABLE | COUNTRST);
    assert_eq!(b.at(119).read(reg::CR), ENABLE | COUNTRST);
    assert_eq!((b.at(120).read(reg::CR), b.read(reg::CNT)), (ENABLE, 0));
}

/// AN1065 V1.6 is about the PY32F030, PY32F003 and PY32F002A, so nothing that
/// it warns of is a finding here.
#[test]
fn the_py32f002b_has_none_of_the_errata_of_the_others() {
    let mut b = f002b();
    b.at(100).set(reg::CR, ENABLE | RSTARE);
    b.read(reg::CNT);
    b.read(reg::CNT);
    assert_eq!(found(&b), Vec::<&str>::new());
}

// ---- the PY32F002B-C ----

/// Its LPTIM on PCLK with a prescaler of 2, and LPTIM_ARR at `arr`. What is
/// written at cycle 100 arrives at 107: the LPTIM is enabled two counter clocks
/// later, and the kernel takes three cycles more.
fn f002b_c(cfgr: u32, arr: u32) -> Bench {
    let config = Config::new(crate::py32f002b_c::device());
    let mut b = Bench::with(config, LPTIM).enable(RCC_APBENR1, LPTIMEN);
    b.at(100).set(reg::IER, ARRM).set(reg::CFGR, 1 << 9 | cfgr).set(reg::CR, ENABLE);
    b.set(reg::ARR, arr);
    b
}

/// The counter at each of `cycles`.
fn counts<const N: usize>(b: &mut Bench, cycles: [u64; N]) -> [u32; N] {
    cycles.map(|cycle| b.at(cycle).read(reg::CNT))
}

/// PY32F002B-C Reference Manual V1.0 section 17.3.4: in continuous mode "the
/// timer is free running, the timer is started from a trigger event and never
/// stops until the timer is disabled". Section 17.6.5: CNTSTRT "will be
/// automatically reset by hardware".
#[test]
fn cntstrt_has_the_counter_run_until_it_is_disabled() {
    let mut b = f002b_c(0, 3);
    b.set(reg::CR, ENABLE | CNTSTRT);
    assert_eq!(b.at(106).read(reg::CR), ENABLE | CNTSTRT);
    assert_eq!(b.at(107).read(reg::CR), ENABLE);
    assert_eq!(counts(&mut b, [108, 109, 112, 113, 114, 115, 117]), [0, 1, 2, 3, 3, 0, 1]);
    for round in 0..3 {
        let matched = 121 + 8 * round;
        b.at(matched - 1).set(reg::ICR, ARRM);
        assert_eq!(b.read(reg::ISR) & ARRM, 0);
        assert_eq!(b.at(matched).read(reg::ISR) & ARRM, ARRM, "round {round}");
        assert!(b.at(matched + 1).requests(IRQ));
    }
    b.set(reg::CR, 0).set(reg::ICR, ARRM);
    assert_eq!((b.at(200).read(reg::CNT), b.read(reg::ISR) & ARRM), (0, 0));
}

/// PY32F002B-C Reference Manual V1.0 section 17.3.4: "If the Continuous mode
/// was previously selected, setting SNGSTRT will switch the LPTIM to the
/// One-shot mode. The counter (if active) will stop as soon as it reaches ARR."
#[test]
fn sngstrt_ends_the_continuous_mode_at_arr() {
    let mut b = f002b_c(0, 3);
    b.set(reg::CR, ENABLE | CNTSTRT).at(116).set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!(counts(&mut b, [119, 121, 123, 200]), [2, 3, 3, 3]);
    // The next start counts from 0 again: section 17.3.4, "A new trigger event
    // will re-start the timer".
    b.set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!(counts(&mut b, [203, 205, 209, 300]), [0, 1, 3, 3]);
}

/// PY32F002B-C Reference Manual V1.0 section 17.6.5, CNTSTRT: "If this bit is
/// set when a single pulse mode counting is ongoing, then the timer will not
/// stop at the next match".
#[test]
fn cntstrt_has_a_single_count_go_on() {
    let mut b = f002b_c(0, 3);
    b.set(reg::CR, ENABLE | SNGSTRT).at(108).set(reg::CR, ENABLE | CNTSTRT);
    assert_eq!(counts(&mut b, [113, 115, 117, 121, 123]), [3, 0, 1, 3, 0]);
}

/// PY32F002B-C Reference Manual V1.0 section 17.3.5: with PRELOAD, LPTIM_ARR is
/// updated "at the end of the current period, if the timer has been already
/// started", and "immediately" without.
#[test]
fn preload_holds_arr_until_the_period_ends() {
    let mut b = f002b_c(PRELOAD, 3);
    b.set(reg::CR, ENABLE | CNTSTRT).at(108).set(reg::ARR, 1);
    assert_eq!(b.at(111).read(reg::ISR), ARROK);
    assert_eq!(counts(&mut b, [113, 115, 117, 119, 121]), [3, 0, 1, 0, 1]);
    let mut b = f002b_c(0, 3);
    b.set(reg::CR, ENABLE | CNTSTRT).at(108).set(reg::ARR, 5);
    assert_eq!(counts(&mut b, [113, 115, 117, 119]), [3, 4, 5, 0]);
    // The model does not say what a new LPTIM_ARR does to the last count.
    let mut b = f002b_c(0, 3);
    b.set(reg::CR, ENABLE | CNTSTRT).at(111).set(reg::ARR, 5);
    let time = b.mcu.chip.clock().time_of_edge(120);
    let fault = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(fault.contains("LPTIM_CNT is at the last"), "{fault}");
}

/// PY32F002B-C Reference Manual V1.0 section 17.3.7: "a delay of 3 clock cycles
/// of the kernel clock is needed to synchronize the reset signal". Section
/// 17.6.5: COUNTRST is "set by software and cleared by hardware", and "must
/// never be set to '1' by software before it is already cleared to '0' by
/// hardware".
#[test]
fn countrst_sets_the_counter_to_0_after_3_kernel_cycles() {
    let mut b = f002b_c(0, 100);
    b.set(reg::CR, ENABLE | CNTSTRT).at(120).set(reg::CR, ENABLE | COUNTRST);
    assert_eq!(b.at(122).read(reg::CR), ENABLE | COUNTRST);
    assert_eq!(b.read(reg::CNT), 7);
    let text = b.refused(reg::CR, ENABLE | COUNTRST);
    assert!(text.contains("before the last reset has arrived"), "{text}");
    assert_eq!((b.at(123).read(reg::CR), b.read(reg::CNT)), (ENABLE, 0));
    assert_eq!(b.at(143).read(reg::CNT), 10);
    // One that has stopped stays so.
    let mut b = f002b_c(0, 3);
    b.set(reg::CR, ENABLE | SNGSTRT).at(120).set(reg::CR, ENABLE | COUNTRST);
    assert_eq!(counts(&mut b, [122, 123, 200]), [3, 0, 0]);
}

/// PY32F002B-C Reference Manual V1.0 section 17.3.3: "When LPTIM_KER_CK selects
/// PCLK (configured via RCC_CCIPR.LPTIMSEL), the prescaler must be set to a
/// division factor of 2 or higher."
#[test]
fn the_py32f002b_c_needs_a_prescaler_with_pclk() {
    let config = || Config::new(crate::py32f002b_c::device());
    let chip = || Bench::with(config(), LPTIM).enable(RCC_APBENR1, LPTIMEN);
    assert!(chip().refused(reg::CR, ENABLE).contains("prescaler of 1"));
    chip().set(reg::CFGR, 1 << 9).set(reg::CR, ENABLE);
    // The LSI needs none.
    chip().or(RCC_CCIPR, LPTIM_LSI).or(RCC_CSR, 1).set(reg::CR, ENABLE);
}

/// PY32F002B-C Reference Manual V1.0 section 17.6.5: CNTSTRT and SNGSTRT "can
/// be set only when the LPTIM is enabled". No section says what both do.
#[test]
fn a_start_needs_enable_and_one_mode() {
    let mut b = f002b_c(0, 3);
    assert!(b.refused(reg::CR, ENABLE | CNTSTRT | SNGSTRT).contains("at once"));
    b.at(110).set(reg::CR, 0);
    for bit in [CNTSTRT, SNGSTRT, COUNTRST] {
        assert!(b.refused(reg::CR, ENABLE | bit).contains("while ENABLE is clear"), "{bit:#x}");
    }
    assert!(b.refused(reg::CR, 1 << 5).contains("reserved"));
}

// ---- the PY32F040 ----

/// The PY32F040, whose PCLK has 8 MHz, with a prescaler of 2.
fn f040() -> Bench {
    let config = Config::new(crate::py32f040::device());
    let mut b = Bench::with(config, LPTIM).enable(RCC_APBENR1, LPTIMEN);
    b.at(100).set(reg::CFGR, 1 << 9);
    b
}

/// PY32F040 Reference Manual V0.2 sections 24.6.1 to 24.6.3: ARROK, which
/// ARROKIE has request the interrupt. Table 12-1: it is at position 17.
#[test]
fn the_py32f040s_arrok_requests_the_interrupt() {
    let mut b = f040();
    b.set(reg::IER, ARROK).set(reg::CR, ENABLE).set(reg::ARR, 5);
    assert_eq!(b.at(106).read(reg::ISR), 0);
    assert_eq!(b.at(107).read(reg::ISR), ARROK);
    assert!(b.at(108).requests(IRQ));
    assert_eq!(b.set(reg::ICR, ARROK).read(reg::ISR), 0);
    assert!(!b.at(109).requests(IRQ));
}

/// PY32F040 Reference Manual V0.2 section 24.3.4: "The timer runs freely,
/// starting from the trigger event and not stopping until the timer is
/// disable", and SNGSTRT has it "stop as soon as it reaches ARR". Section
/// 24.6.7: LPTIM_CNT goes from 0.
#[test]
fn the_py32f040_counts_in_continuous_mode_until_sngstrt() {
    let mut b = f040();
    b.set(reg::CR, ENABLE).set(reg::ARR, 3).set(reg::CR, ENABLE | CNTSTRT);
    assert_eq!(counts(&mut b, [107, 109, 111, 113, 115, 117]), [0, 1, 2, 3, 0, 1]);
    assert_eq!(b.read(reg::ISR), ARROK | ARRM);
    b.set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!(counts(&mut b, [119, 121, 123, 200]), [2, 3, 3, 3]);
}

/// PY32F040 Reference Manual V0.2 section 24.3.7: "a delay of 3 clock cycles of
/// the Kernel clock is required to synchronise the reset signal".
#[test]
fn the_py32f040s_countrst_sets_the_counter_to_0() {
    let mut b = f040();
    b.set(reg::CR, ENABLE).set(reg::ARR, 100).set(reg::CR, ENABLE | CNTSTRT);
    b.at(120).set(reg::CR, ENABLE | COUNTRST);
    assert_eq!((b.at(122).read(reg::CR), b.read(reg::CNT)), (ENABLE | COUNTRST, 7));
    assert_eq!((b.at(123).read(reg::CR), b.read(reg::CNT)), (ENABLE, 0));
}

/// PY32F040-E Reference Manual V0.2 section 25.3.7: "the delay is 3 counter
/// clocks" until the LPTIM is enabled, one more than the PY32F040's. With a
/// prescaler of 2, a start before that waits for two cycles more.
#[test]
fn the_py32f040_e_is_enabled_after_three_counter_clocks() {
    let counting = |chip: &'static Description| {
        let mut b = Bench::with(Config::new(chip), LPTIM).enable(RCC_APBENR1, LPTIMEN);
        b.at(100).set(reg::CFGR, 1 << 9).set(reg::CR, ENABLE).set(reg::ARR, 100);
        b.set(reg::CR, ENABLE | CNTSTRT);
        (100..200).find(|&cycle| b.at(cycle).read(reg::CNT) == 1).unwrap()
    };
    let (plain, e) = (crate::py32f040::device(), crate::py32f040_e::device());
    assert_eq!(counting(e), counting(plain) + 2);
}

/// AN1034E is about the PY32F040 alone, so a prescaler of 1 on PCLK is no
/// finding on the PY32F040-E. No hardware test has settled it.
#[test]
fn the_py32f040_e_has_no_erratum() {
    let config = Config::new(crate::py32f040_e::device());
    let mut b = Bench::with(config, LPTIM).enable(RCC_APBENR1, LPTIMEN);
    b.at(100).set(reg::CR, ENABLE);
    assert_eq!(found(&b), Vec::<&str>::new());
}

/// AN1034E V1.7 section 10: with PCLK "the prescaler cannot be set to 1", and
/// with RSTARE "the interval between two reads of the CNT registers should
/// satisfy 4 LSI clocks".
#[test]
fn the_py32f040_has_the_errata_of_its_application_note() {
    let mut b = f040();
    b.mcu.sim.allow(FindingKind::Erratum);
    b.set(reg::CR, ENABLE | RSTARE);
    b.read(reg::CNT);
    // Four cycles at 32.768 kHz are 977 of the HSI's.
    b.at(1_100).read(reg::CNT);
    assert_eq!(found(&b), Vec::<&str>::new());
    b.at(2_000).read(reg::CNT);
    assert_eq!(found(&b), ["reads of LPTIM_CNT with RSTARE less than 4 LSI cycles apart"]);
    let mut b = f040();
    b.mcu.sim.allow(FindingKind::Erratum);
    b.set(reg::CFGR, 0).set(reg::CR, ENABLE);
    assert_eq!(found(&b), ["enabling the LPTIM on PCLK with a prescaler of 1"]);
}

// ---- the PY32F031 ----

/// The PY32F031, whose PCLK has 8 MHz.
fn f031() -> Bench {
    let config = Config::new(crate::py32f031::device());
    let mut b = Bench::with(config, LPTIM).enable(RCC_APBENR1, LPTIMEN);
    b.mcu.sim.allow(FindingKind::Erratum);
    b
}

/// PY32F031 Reference Manual V0.6 sections 23.3.5, 23.3.7 and 23.6: enabled two
/// counter clocks after ENABLE, the LPTIM counts on in continuous mode until
/// SNGSTRT, ARROK follows a write of LPTIM_ARR, and COUNTRST sets the counter
/// to 0 three kernel cycles later.
#[test]
fn the_py32f031_counts_as_the_py32f040_does() {
    let mut b = f031();
    b.at(100).set(reg::CFGR, 1 << 9).set(reg::CR, ENABLE).set(reg::ARR, 3);
    b.set(reg::CR, ENABLE | CNTSTRT);
    assert_eq!(counts(&mut b, [107, 109, 111, 113, 115, 117]), [0, 1, 2, 3, 0, 1]);
    assert_eq!(b.read(reg::ISR), ARROK | ARRM);
    b.set(reg::CR, ENABLE | COUNTRST);
    assert_eq!((b.at(120).read(reg::CR), b.read(reg::CNT)), (ENABLE, 0));
    b.set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!(counts(&mut b, [122, 124, 126, 200]), [1, 2, 3, 3]);
    assert_eq!(found(&b), Vec::<&str>::new());
}

/// AN1038 V1.6 section 13: with PCLK the prescaler must not be 1, and two reads
/// of LPTIM_CNT with RSTARE need 4 LSI clocks between them.
#[test]
fn the_py32f031_has_the_errata_of_its_application_note() {
    let mut b = f031();
    b.at(100).set(reg::CR, ENABLE);
    assert_eq!(found(&b), ["enabling the LPTIM on PCLK with a prescaler of 1"]);
    let mut b = f031();
    b.at(100).set(reg::CFGR, 1 << 9).set(reg::CR, ENABLE | RSTARE);
    b.read(reg::CNT);
    // Four cycles at 32.768 kHz are 977 of the HSI's.
    b.at(1_100).read(reg::CNT);
    assert_eq!(found(&b), Vec::<&str>::new());
    b.at(2_000).read(reg::CNT);
    assert_eq!(found(&b), ["reads of LPTIM_CNT with RSTARE less than 4 LSI cycles apart"]);
}

// ---- the PY32F032 ----

/// PY32F032 Reference Manual (Chinese) V0.3 section 22.3.3.4: hardware enables
/// the LPTIM "3 counter clocks" after ENABLE. No application note warns of a
/// prescaler of 1. Sections 22.4.1 and 22.4.5: ARROK follows a write of
/// LPTIM_ARR, CNTSTRT has the counter go on after LPTIM_ARR, and COUNTRST sets
/// it to 0.
#[test]
fn the_py32f032_counts_as_the_py32f040_e_does() {
    let mut firsts = [crate::py32f032::device(), crate::py32f040_e::device()].map(|chip| {
        let mut b = Bench::with(Config::new(chip), LPTIM).enable(RCC_APBENR1, LPTIMEN);
        b.at(100).set(reg::CR, ENABLE).set(reg::ARR, 3).set(reg::CR, ENABLE | CNTSTRT);
        let first = (100..200).find(|&cycle| b.at(cycle).read(reg::CNT) == 1).unwrap();
        assert_eq!(counts(&mut b, [first + 1, first + 2, first + 3, first + 4]), [2, 3, 0, 1]);
        assert_eq!(b.read(reg::ISR), ARROK | ARRM);
        b.set(reg::CR, ENABLE | COUNTRST);
        assert_eq!((b.at(first + 7).read(reg::CR), b.read(reg::CNT)), (ENABLE, 0));
        assert_eq!(found(&b), Vec::<&str>::new());
        first
    });
    firsts.sort_unstable();
    assert_eq!(firsts[0], firsts[1]);
}

/// When ARRM is set after a start at cycle 10000 and `wait` more, with LPTIMSEL
/// at `clock` and LPTIMEN set at cycle 10000, for the first time or not.
fn matched_after_opening(clock: u32, reopens: bool, wait: u64) -> u64 {
    let mut b = Bench::new(LPTIM);
    b.mcu.sim.allow(FindingKind::Erratum);
    let ends = LSE_PADS.map(|pad| b.mcu.pad(pad).unwrap());
    crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 32_768, Some(Time::from_us(500)));
    // PWREN, PWR_CR1's DBP and RCC_BDCR's LSEON.
    b.or(RCC_APBENR1, 1 << 28).or(0x4000_7000, 1 << 8).or(0x4002_105C, 1);
    b.or(RCC_CSR, 1).or(RCC_CCIPR, clock);
    if reopens {
        let old = b.mcu.read(RCC_APBENR1, Size::Word).unwrap();
        assert_eq!(b.clocks(RCC_APBENR1, old | LPTIMEN, 100), Ok(()));
        assert_eq!(b.clocks(RCC_APBENR1, old, 200), Ok(()));
    }
    b.at(10_000).or(RCC_APBENR1, LPTIMEN);
    start(b.at(10_000 + wait), 10);
    (10_000 + wait..20_000).find(|&cycle| b.at(cycle).read(reg::ISR) != 0).unwrap()
}

/// The oscillators run on while RCC has the LPTIM's clock off, so what a test
/// bench writes in the cycle that switches it on counts from their edges then,
/// as a cycle later. RM section 21.3.7: "a delay of two counter clocks is
/// required to enable LPTIM".
#[test]
fn the_lptim_can_start_in_the_cycle_its_clock_is_switched_on() {
    for reopens in [false, true] {
        for clock in [LPTIM_LSI, LPTIM_LSE] {
            let matched = matched_after_opening(clock, reopens, 1);
            assert!((13_400..13_800).contains(&matched), "15 cycles of 244: {matched}");
            assert_eq!(matched_after_opening(clock, reopens, 0), matched);
        }
        // PCLK's cycles count from the start.
        assert_eq!(matched_after_opening(0, reopens, 1), 10_001 + 2 + DELAY + 10);
        assert_eq!(matched_after_opening(0, reopens, 0), 10_000 + 2 + DELAY + 10);
    }
}
