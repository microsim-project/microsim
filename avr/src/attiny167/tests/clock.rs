//! The dynamic clock switch to and from the sources on XTAL1, sections 4.2, 4.3
//! and 4.5, and the errata sheet DS80000850A.

use super::*;

/// CLKSELR for the external clock, a crystal of 8 to 16 MHz with 16K CK to
/// start, and a watch crystal with 1K CK: tables 4-1 and 4-6 to 4-9.
const BY_CLOCK: u8 = 0b0000;
const BY_CRYSTAL: u8 = 0b01 << 4 | 0b1111;
const BY_WATCH_CRYSTAL: u8 = 0b0100;

const CRYSTAL_HZ: u64 = 12_000_000;

const AS0_RUNS: &str =
    "starting a clock source on XTAL1 while Timer/Counter0 runs from the pin (ASSR AS0)";

/// Enable the source of `clkselr`, and return after how many ns CLKRDY is set.
fn enable(mcu: &mut Standalone, clkselr: u8) -> u64 {
    set(mcu, CLKSELR, clkselr);
    let start = mcu.now();
    command(mcu, ENABLE).unwrap();
    while get(mcu, CLKCSR) & CLKRDY == 0 {
        assert!(mcu.now() < start + Time::from_ms(50), "it never is");
        mcu.step().unwrap();
    }
    (mcu.now() - start).as_ps() / 1_000
}

/// Change to the source of `clkselr`, as section 4.3.7 has it.
fn change_to(mcu: &mut Standalone, clkselr: u8) {
    enable(mcu, clkselr);
    command(mcu, SWITCH).unwrap();
    clkcsr_after(mcu, Time::from_us(5));
}

/// A chip that changed to its crystal. The gain that CLKSELR sets for each
/// other source is no reason to stop.
fn on_the_crystal() -> Standalone {
    let mut mcu = idle(board().crystal(CRYSTAL_HZ));
    mcu.sim.allow(FindingKind::Erratum);
    change_to(&mut mcu, BY_CRYSTAL);
    mcu
}

fn errata(mcu: &Standalone) -> usize {
    mcu.sim.findings().iter().filter(|finding| finding.kind == FindingKind::Erratum).count()
}

/// Section 4.3.7: the clock changes to each source on XTAL1, and back.
#[test]
fn the_clock_switch_changes_to_the_sources_on_xtal1_and_back() {
    for (board, clkselr, hz) in [
        (board().crystal(CRYSTAL_HZ), BY_CRYSTAL, CRYSTAL_HZ),
        (board().crystal(32_768), BY_WATCH_CRYSTAL, 32_768),
        (board().external_clock(3_000_000), BY_CLOCK, 3_000_000),
    ] {
        let mut mcu = idle(board);
        mcu.sim.allow(FindingKind::Erratum);
        change_to(&mut mcu, clkselr);
        clkcsr_after(&mut mcu, Time::from_us(100));
        assert_eq!(mcu.chip.clock().hz(), hz);
        change_to(&mut mcu, BY_RC);
        clkcsr_after(&mut mcu, Time::from_us(100));
        assert_eq!(mcu.chip.clock().hz(), 8_000_000);
        set(&mut mcu, CLKSELR, clkselr);
        command(&mut mcu, DISABLE).unwrap();
    }
}

/// Tables 4-7 to 4-9: CLKRDY is set after the cycles that CSEL0 and CSUT
/// select.
#[test]
fn clkrdy_is_set_after_the_cycles_of_tables_4_7_to_4_9() {
    let took = |board: Board, clkselr: u8| enable(&mut idle(board), clkselr);
    // (CSEL0, CSUT, CK)
    for (csel0, csut, ck) in [
        (0, 0b00, 258),
        (0, 0b01, 258),
        (0, 0b10, 1024),
        (0, 0b11, 1024),
        (1, 0b00, 1024),
        (1, 0b01, 16 * 1024),
        (1, 0b10, 16 * 1024),
        (1, 0b11, 16 * 1024),
    ] {
        let ns = took(board().crystal(CRYSTAL_HZ), csut << 4 | 0b1110 | csel0);
        let expected = ck * 1_000 / 12;
        assert!((expected..expected + 1_000).contains(&ns), "{csel0} {csut:#b}: {ns}");
    }
    let ns = took(board().crystal(32_768), BY_WATCH_CRYSTAL);
    assert!((31_250_000..31_251_000).contains(&ns), "1K CK: {ns}");
    let ns = took(board().external_clock(1_000_000), BY_CLOCK);
    assert!((6_000..7_000).contains(&ns), "6 CK: {ns}");
}

/// Tables 9-6 and 9-7: the port loses PB4 and PB5 to a crystal, whose bits read
/// 0, and has them again once the source is disabled.
#[test]
fn the_port_loses_the_pins_until_the_source_is_disabled() {
    const PINS: u8 = 0b11 << 4;
    let mut mcu = on_the_crystal();
    set(&mut mcu, PORTB, PINS);
    assert_eq!(get(&mut mcu, PORTB), 0);
    change_to(&mut mcu, BY_RC);
    assert_eq!(get(&mut mcu, PORTB), 0, "the crystal is still on");
    set(&mut mcu, PORTB, 0);
    set(&mut mcu, CLKSELR, BY_CRYSTAL);
    command(&mut mcu, DISABLE).unwrap();
    clkcsr_after(&mut mcu, Time::from_us(1));
    set(&mut mcu, PORTB, PINS);
    assert_eq!(get(&mut mcu, PORTB), PINS);
}

/// Section 4.5.3 has CLKRDY stay clear for a source without a clock. The model
/// faults, as firmware that waits for it hangs.
#[test]
fn a_source_that_is_not_on_the_board_faults() {
    let result = |board: Board, clkselr: u8| {
        let mut mcu = idle(board);
        set(&mut mcu, CLKSELR, clkselr);
        command(&mut mcu, ENABLE)
    };
    let what = "starting the external clock without one on XTAL1";
    assert_eq!(result(board(), BY_CLOCK), Err(undefined(what)));
    assert!(result(board(), BY_CRYSTAL).is_err());
    assert!(result(board(), BY_WATCH_CRYSTAL).is_err());
    assert!(result(board().crystal(4_000_000), BY_CRYSTAL).is_err(), "table 4-6");
    assert_eq!(result(board().crystal(CRYSTAL_HZ), BY_CRYSTAL), Ok(()));
}

/// DS80000850A section 2.2.1: CLKSELR sets the gain of the crystal oscillator
/// also while the chip runs from it. The gain for the same crystal does no
/// harm.
#[test]
fn clkselr_changes_the_gain_of_the_crystal_oscillator_that_runs() {
    let mut mcu = on_the_crystal();
    set(&mut mcu, CLKSELR, BY_CRYSTAL & !1);
    set(&mut mcu, CLKSELR, BY_CRYSTAL);
    mcu.step().unwrap();
    assert_eq!(errata(&mcu), 0, "the same range");
    set(&mut mcu, CLKSELR, BY_RC);
    mcu.step().unwrap();
    assert_eq!(errata(&mcu), 1, "CSEL2:0 of 010 are for 0.9 to 3 MHz");
    // Not once the chip runs from another source.
    let mut mcu = on_the_crystal();
    change_to(&mut mcu, BY_RC);
    let before = errata(&mcu);
    set(&mut mcu, CLKSELR, BY_WATCHDOG);
    mcu.step().unwrap();
    assert_eq!(errata(&mcu), before);
}

/// DS80000850A section 2.2.1: the command to recover the source returns only
/// CSEL3 for the crystal oscillator.
#[test]
fn the_source_that_is_recovered_is_csel3_alone_for_a_crystal() {
    let mut mcu = on_the_crystal();
    set(&mut mcu, CLKSELR, 0b0010);
    command(&mut mcu, RECOVER).unwrap();
    assert_eq!(get(&mut mcu, CLKSELR), 0b1010);
}

/// Section 10.11.8: AS0 is forced to 0 while a source of the system clock has
/// XTAL1. The other way round the sections do not say what happens.
#[test]
fn timer_0_and_the_clock_do_not_share_xtal1() {
    let mut mcu = idle(board().external_clock(16_000));
    set(&mut mcu, CLKSELR, BY_CLOCK);
    command(&mut mcu, ENABLE).unwrap();
    mcu.step().unwrap();
    set(&mut mcu, ASSR, EXCLK);
    set(&mut mcu, ASSR, EXCLK | AS0);
    assert_eq!(get(&mut mcu, ASSR), EXCLK);
    command(&mut mcu, DISABLE).unwrap();
    mcu.step().unwrap();
    set(&mut mcu, ASSR, EXCLK | AS0);
    assert_eq!(get(&mut mcu, ASSR), EXCLK | AS0);
    mcu.step().unwrap();
    set(&mut mcu, CLKCSR, CLKCCE);
    set(&mut mcu, CLKCSR, 0);
    assert_eq!(command(&mut mcu, ENABLE), Err(undefined(AS0_RUNS)));
}

/// Section 4.3.3: "the selected configuration is latched at clock source
/// level", so CSUT as the crystal was enabled is its start-up time from
/// power-down, table 4-7, whatever CLKSELR has then.
#[test]
fn a_crystal_wakes_in_the_time_that_csut_had_as_it_was_enabled() {
    for (csut, ck) in [(0b00, 1024), (0b01, 16 * 1024)] {
        let clkselr = csut << 4 | 0b1111;
        let mut mcu = interrupted(board().crystal(CRYSTAL_HZ), |a| {
            store(a, CLKSELR, clkselr);
            store(a, CLKCSR, CLKCCE);
            store(a, CLKCSR, ENABLE);
            let wait = a.here();
            a.lds(18, CLKCSR).cpi(18, CLKRDY | ENABLE).brne(wait);
            store(a, CLKCSR, CLKCCE);
            store(a, CLKCSR, SWITCH);
            nops(a, 8);
            store(a, CLKSELR, clkselr ^ 0b01 << 4);
            store(a, PCMSK0, 1 << 7);
            store(a, PCICR, 1);
            store(a, SMCR, SE | POWER_DOWN);
            a.sei().sleep().halt();
        });
        let pin = driver(&mut mcu, "PA7", Drive::High);
        mcu.advance_to(Time::from_ms(5)).unwrap();
        assert!(mcu.cpu.sleeping);
        let at = mcu.now();
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, 6);
        let cycles = (mcu.now() - at).as_ps() * 12 / 1_000_000;
        assert!((ck..ck + 24).contains(&cycles), "{csut:#b}: {cycles}");
    }
}

/// Section 4.3.2.1: a reset copies the fuses into CLKSELR, and the chip is back
/// on their source, also on a clock's own edges.
#[test]
fn a_reset_takes_the_clock_back_to_xtal1() {
    let mut mcu = idle(board().external_clock(3_000_000).fuse("CKSEL", EXTERNAL));
    let reset = driver(&mut mcu, "PB7", Drive::High);
    change_to(&mut mcu, BY_RC);
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
    mcu.drive(reset, Drive::Low);
    clkcsr_after(&mut mcu, Time::from_us(100));
    mcu.drive(reset, Drive::High);
    clkcsr_after(&mut mcu, Time::from_ms(100));
    assert_eq!(mcu.chip.clock().hz(), 3_000_000);
    // The clock's edges are at multiples of a third of a microsecond.
    let next = mcu.time_of_cycle(mcu.cycles() + 1).as_ps() * 3 % 1_000_000;
    assert!(next.min(1_000_000 - next) < 1_000, "{next}");
}
