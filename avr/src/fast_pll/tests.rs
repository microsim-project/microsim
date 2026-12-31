//! The ATtiny85's PLL, doc2586Q sections 6.1.5 and 12.3.9.

use super::*;

const LSM: u8 = PLLCSR_LSM;
const PCKE: u8 = PLLCSR_PCKE;
const PLLE: u8 = PLLCSR_PLLE;
const PLOCK: u8 = PLLCSR_PLOCK;
const RC_HZ: u64 = 8_000_000;

fn at_us(us: u64) -> Time {
    Time::from_us(us)
}

/// A PLL after a reset, with the CPU on `source`, undivided.
fn pll(source: CpuSource) -> FastPll {
    FastPll::new(RC_HZ.into(), source, 0)
}

/// Write PLLCSR at `us` µs, with the CPU at 8 MHz and 5 V.
fn write(pll: &mut FastPll, value: u8, us: u64) -> Result<(), PeripheralFault> {
    pll.write(value, us * 8, &Clock::new(RC_HZ), Some(5.0))
}

fn is_undefined(result: Result<(), PeripheralFault>, about: &str) {
    match result {
        Err(PeripheralFault::Undefined { what }) => assert!(what.contains(about), "{what}"),
        other => panic!("{other:?}"),
    }
}

/// A PLL on which Timer/Counter1 runs, with the CPU on `source`.
fn running(source: CpuSource, setup: u8) -> FastPll {
    let mut pll = pll(source);
    write(&mut pll, PLLE | setup, 0).unwrap();
    write(&mut pll, PLLE | PCKE | setup, 100).unwrap();
    pll
}

/// Section 12.3.9: PLLCSR's initial value is 0, but for PLLE, which is 1 with
/// the PLL as the system clock. That one has locked as the chip starts.
#[test]
fn after_a_reset_plle_is_set_only_for_the_system_clock() {
    assert_eq!(pll(CpuSource::Rc).read(Time::ZERO), (0, false));
    assert_eq!(pll(CpuSource::Other).read(Time::ZERO), (0, false));
    assert_eq!(pll(CpuSource::Pll).read(Time::ZERO), (PLLE | PLOCK, false));
}

/// Section 12.3.9: "The steady state is obtained within 100 µs."
#[test]
fn plock_is_set_100_us_after_plle() {
    let mut pll = pll(CpuSource::Rc);
    write(&mut pll, PLLE, 10).unwrap();
    assert_eq!(pll.read(at_us(110) - Time::from_ps(1)).0, PLLE);
    assert_eq!(pll.read(at_us(110)), (PLLE | PLOCK, false));
}

/// Section 12.3.9: "The PLOCK bit should be ignored during initial PLL lock-in
/// sequence". It is a finding once each time the PLL is started.
#[test]
fn reading_plock_while_the_pll_locks_is_noted_once() {
    let mut pll = pll(CpuSource::Rc);
    write(&mut pll, PLLE, 0).unwrap();
    assert_eq!(pll.read(at_us(5)), (PLLE, true));
    assert_eq!(pll.read(at_us(6)), (PLLE, false));
    write(&mut pll, 0, 10).unwrap();
    write(&mut pll, PLLE, 11).unwrap();
    assert_eq!(pll.read(at_us(12)), (PLLE, true));
}

/// Section 12.3.9: bits 6 to 3 and PLOCK are read-only.
#[test]
fn the_reserved_bits_and_plock_cannot_be_written() {
    let mut pll = pll(CpuSource::Rc);
    write(&mut pll, !(LSM | PCKE | PLLE), 0).unwrap();
    assert_eq!(pll.read(at_us(1)).0, 0);
}

/// Section 12.3.9: "If PLL is selected as a system clock source the value for
/// this bit is always 1", and "LSM can not be set if PLLCLK is used as system
/// clock".
#[test]
fn a_pll_that_is_the_system_clock_stays_on_at_64_mhz() {
    let mut pll = pll(CpuSource::Pll);
    write(&mut pll, 0, 1).unwrap();
    assert_eq!(pll.read(at_us(1)).0, PLLE | PLOCK);
    is_undefined(write(&mut pll, LSM, 2), "LSM");
}

/// Section 12.3.9: "The bit PCKE can only be set, if the PLL has been enabled
/// earlier", and "It is safe to set this bit only when the PLL is locked".
#[test]
fn pcke_is_undefined_before_the_pll_has_locked() {
    is_undefined(write(&mut pll(CpuSource::Rc), PCKE, 0), "PCKE");
    is_undefined(write(&mut pll(CpuSource::Rc), PCKE | PLLE, 0), "PCKE");
    let mut pll = pll(CpuSource::Rc);
    write(&mut pll, PLLE, 0).unwrap();
    is_undefined(write(&mut pll, PCKE | PLLE, 99), "PCKE");
    write(&mut pll, PCKE | PLLE, 100).unwrap();
    is_undefined(write(&mut pll, PCKE, 101), "PCKE");
}

/// Section 12.3.9: "The low speed mode must be set, if the supply voltage is
/// below 2.7 volts".
#[test]
fn below_2_7_v_the_pll_needs_lsm() {
    let clock = Clock::new(RC_HZ);
    let write = |value, volts| pll(CpuSource::Rc).write(value, 0, &clock, Some(volts));
    is_undefined(write(PLLE, 2.6), "2.7 V");
    assert_eq!(write(PLLE | LSM, 2.6), Ok(()));
    assert_eq!(write(PLLE, 2.7), Ok(()));
}

/// Section 6.1.5: PCK is 64 MHz, 8 times the RC oscillator, and 32 MHz with
/// LSM.
#[test]
fn pck_has_eight_edges_in_a_cycle_of_the_rc_oscillator() {
    let clock = Clock::new(RC_HZ);
    let edges = |setup, cycles: u64| {
        let timer = running(CpuSource::Rc, setup).timer_clock();
        timer.edges_by(1000 + cycles, &clock) - timer.edges_by(1000, &clock)
    };
    assert_eq!(edges(0, 10), 80);
    assert_eq!(edges(LSM, 10), 40);
}

/// Section 6.2.2: the system clock from the PLL is PCK divided by 4.
#[test]
fn pck_has_four_edges_in_a_cycle_of_a_cpu_on_the_pll() {
    let mut pll = pll(CpuSource::Pll);
    write(&mut pll, PCKE, 0).unwrap();
    let clock = Clock::new(SYSTEM_HZ);
    let timer = pll.timer_clock();
    assert_eq!(timer.edges_by(10, &clock), 40);
    assert_eq!([37, 40, 41].map(|edge| timer.cycle_of(edge, &clock)), [10, 10, 11]);
}

/// Section 6.4: the system clock's prescaler divides the CPU's clock and not
/// PCK.
#[test]
fn the_prescaler_leaves_pck_as_it_is() {
    let mut pll = running(CpuSource::Rc, 0);
    let clock = Clock::new(RC_HZ);
    let before = pll.timer_clock();
    pll.prescale(1, 1000, &clock);
    let after = pll.timer_clock();
    assert!(after.continues(&before));
    for cycle in [990, 1000] {
        assert_eq!(after.edges_by(cycle, &clock), before.edges_by(cycle, &clock));
    }
    let edge = before.edges_by(1000, &clock);
    assert_eq!(after.edges_by(1003, &clock), edge + 3 * 16);
    let edges = [edge - 9, edge - 8, edge, edge + 1, edge + 16, edge + 17];
    let cycles = edges.map(|edge| after.cycle_of(edge, &clock));
    assert_eq!(cycles, [999, 999, 1000, 1001, 1001, 1002]);
}

/// On another clock PCK runs from the RC oscillator, as far off as that is.
#[test]
fn pck_is_free_of_a_cpu_on_a_crystal() {
    let rc = Rate { hz: 8_080_000, nominal_hz: RC_HZ };
    let mut pll = FastPll::new(rc, CpuSource::Other, 0);
    let clock = Clock::new(10_000_000);
    pll.write(PLLE, 0, &clock, None).unwrap();
    pll.write(PLLE | PCKE, 1000, &clock, None).unwrap();
    // 1 ms after the lock.
    assert_eq!(pll.timer_clock().edges_by(11_000, &clock), 64_640);
}

/// Section 6.1.5: the PLL is off in power-down mode. The datasheet does not
/// say when it is steady again: the model has it lock anew, but for a PLL that
/// the start-up time of table 6-5 was for.
#[test]
fn after_power_down_the_pll_locks_anew() {
    let mut other = running(CpuSource::Rc, 0);
    other.halt();
    assert_eq!(other.timer_clock(), FastClock::Stopped);
    other.resume(8000, &Clock::new(RC_HZ));
    assert_eq!(other.read(at_us(1099)).0, PLLE | PCKE);
    assert_eq!(other.read(at_us(1100)).0, PLLE | PCKE | PLOCK);

    let mut system = pll(CpuSource::Pll);
    system.halt();
    system.resume(8000, &Clock::new(RC_HZ));
    assert_eq!(system.read(at_us(1000)), (PLLE | PLOCK, false));
}

/// Section 12.2: "the system clock frequency must be lower than one third of
/// the PCK frequency."
#[test]
fn a_system_clock_of_a_third_of_pck_is_too_fast() {
    let unusable = |hz, setup| {
        let timer = running(CpuSource::Other, setup).timer_clock();
        timer.unusable(3, 1_000_000, &Clock::new(hz))
    };
    assert_eq!(unusable(20_000_000, 0), None);
    assert_eq!(unusable(10_000_000, LSM), None);
    assert!(unusable(11_000_000, LSM).is_some());
    assert_eq!(
        running(CpuSource::Rc, LSM).timer_clock().unusable(3, 1000, &Clock::new(RC_HZ)),
        None
    );
}

/// A timer that counts before the PLL has locked is a fault.
#[test]
fn counting_before_the_lock_is_undefined() {
    let mut pll = running(CpuSource::Rc, 0);
    pll.halt();
    let clock = Clock::new(RC_HZ);
    assert!(pll.timer_clock().unusable(3, 8000, &clock).unwrap().contains("off"));
    pll.resume(8000, &clock);
    assert!(pll.timer_clock().unusable(3, 8000, &clock).unwrap().contains("locks"));
    assert_eq!(pll.timer_clock().unusable(3, 8800, &clock), None);
}
