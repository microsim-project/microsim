//! CLKSR changes the clock to and from the sources on XTAL1, section 6.5.1.

use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::sim::net::{Crystal, Square};
use microsim_core::units::{Capacitance, Frequency};

use super::*;

/// CKSEL of the external clock, and of a crystal and a resonator of over 8 MHz,
/// table 6-3.
const EXTERNAL: u8 = 0b0000;
const CRYSTAL: u8 = 0b1111;
const RESONATOR: u8 = 0b1110;

/// The frequency of the tests' crystal, and the cycles of 16K CK of it in ns.
const CRYSTAL_HZ: u64 = 12_000_000;
const CRYSTAL_NS: u64 = 16 * 1024 * 1_000 / 12;

const MISSING_CLOCK: &str = "starting the external clock without one on XTAL1";

/// A chip that runs from its RC oscillator, with a crystal on the board.
fn with_crystal() -> Standalone {
    idle(board().crystal(CRYSTAL_HZ))
}

fn after(mcu: &mut Standalone, time: Time) {
    let end = mcu.now() + time;
    mcu.advance_to(end).unwrap();
}

/// Start the source of `cksel`, and return in ns when OSCRDY is set, to the
/// microsecond below.
fn ready_after(mcu: &mut Standalone, cksel: u8) -> u64 {
    let start = mcu.now();
    unlock_set(mcu, CLKSR, cksel).unwrap();
    while get(mcu, CLKSR) & OSCRDY == 0 {
        assert!(mcu.now() < start + Time::from_ms(10), "it never is");
        mcu.step().unwrap();
    }
    (mcu.now() - start).as_ps() / 1_000
}

/// Change to the source of `cksel`, as the section has it.
fn change_to(mcu: &mut Standalone, cksel: u8) {
    ready_after(mcu, cksel);
    unlock_set(mcu, CLKSR, CSTR | cksel).unwrap();
    // More than an instruction of either clock.
    after(mcu, Time::from_us(2));
}

/// A clock of `hz` that started with the simulation.
fn clock_of(hz: u64) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO))
}

/// Whether the CPU's cycles are on the edges of a clock of `hz` that started
/// with the simulation, to a rounding error.
fn is_on_edges_of(mcu: &Standalone, hz: u64) -> bool {
    let next = mcu.time_of_cycle(mcu.cycles() + 1).as_ps();
    let cycles = u128::from(next) * u128::from(hz) / 1_000;
    let part = cycles % 1_000_000_000;
    part.min(1_000_000_000 - part) < 100_000
}

/// Section 6.5.1: the clock changes to the crystal with CSTR, and back.
#[test]
fn clksr_changes_to_a_crystal_and_back() {
    let mut mcu = with_crystal();
    ready_after(&mut mcu, CRYSTAL);
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
    unlock_set(&mut mcu, CLKSR, CSTR | CRYSTAL).unwrap();
    after(&mut mcu, Time::from_us(1));
    assert_eq!((get(&mut mcu, CLKSR), mcu.chip.clock().hz()), (OSCRDY | CRYSTAL, CRYSTAL_HZ));
    change_to(&mut mcu, RC);
    assert_eq!((get(&mut mcu, CLKSR), mcu.chip.clock().hz()), (OSCRDY | RC, 8_000_000));
}

/// Table 6-2: a crystal is ready after 16K CK, a resonator after 258 CK, and
/// the external clock after 6 CK.
#[test]
fn oscrdy_is_set_after_the_cycles_of_table_6_2() {
    // An instruction of the RC oscillator's is at most 250 ns.
    let is_within = |took: u64, ns: u64| assert!((ns..ns + 500).contains(&took), "{took} {ns}");
    is_within(ready_after(&mut with_crystal(), CRYSTAL), CRYSTAL_NS);
    is_within(ready_after(&mut with_crystal(), RESONATOR), 258 * 1_000 / 12);
    let mut clocked = idle(board().external_clock(1_000_000));
    is_within(ready_after(&mut clocked, EXTERNAL), 6_000);
}

/// The counted cycles are those of a crystal that oscillates, which takes the
/// time that the crystal has for it.
#[test]
fn the_cycles_are_counted_once_the_crystal_oscillates() {
    let mut mcu = idle(board());
    let (input, output) = (mcu.pad("PC5").unwrap(), mcu.pad("PC4").unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let start_up = Some(Time::from_ms(2));
    let crystal = Crystal { start_up, ..Crystal::new(Frequency::from_hz(CRYSTAL_HZ)) };
    crystal_add(&mut mcu.sim.component_build("Y1", None), pins, crystal, Capacitance::from_pf(22));
    let took = ready_after(&mut mcu, CRYSTAL);
    assert!((2_000_000 + CRYSTAL_NS..2_000_500 + CRYSTAL_NS).contains(&took), "{took}");
}

/// Section 6.2.1: the chip runs from the clock on XTAL1, so its cycles are at
/// that clock's edges.
#[test]
fn clksr_changes_to_the_external_clock_at_its_edges() {
    let mut mcu = idle(board().external_clock(3_000_000));
    change_to(&mut mcu, EXTERNAL);
    assert_eq!(mcu.chip.clock().hz(), 3_000_000);
    assert!(is_on_edges_of(&mcu, 3_000_000));
    change_to(&mut mcu, RC);
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
}

/// Table 10-11: with a crystal PC5 and PC4 "can not be used as an I/O pin", and
/// with the external clock PC5 alone. "DDCx, PORTCx and PINCx will all read 0".
/// The port has them again with the RC oscillator.
#[test]
fn the_port_loses_and_regains_the_pins_of_the_clock() {
    const PINS: u8 = 0b11_0000;
    for (chip, cksel, lost) in [
        (with_crystal(), CRYSTAL, PINS),
        (idle(board().external_clock(1_000_000)), EXTERNAL, 0b10_0000),
    ] {
        let mut mcu = chip;
        change_to(&mut mcu, cksel);
        set(&mut mcu, PORTC, PINS & lost);
        set(&mut mcu, DDRC, PINS & lost);
        after(&mut mcu, Time::from_us(10));
        assert_eq!((get(&mut mcu, DDRC), get(&mut mcu, PORTC)), (0, 0), "{cksel:#b}");
        set(&mut mcu, DDRC, 0);
        change_to(&mut mcu, RC);
        assert_eq!(get(&mut mcu, PORTC), PINS & lost, "{cksel:#b}");
    }
    // An output drives the pin again.
    let mut mcu = idle(board());
    let x1 = driver(&mut mcu, "PC5", clock_of(1_000_000));
    change_to(&mut mcu, EXTERNAL);
    change_to(&mut mcu, RC);
    mcu.drive(x1, Drive::HighZ);
    set(&mut mcu, PORTC, 1 << 5);
    set(&mut mcu, DDRC, 1 << 5);
    after(&mut mcu, Time::from_us(1));
    assert_eq!((level(&mcu, "PC5"), get(&mut mcu, DDRC)), (Level::High, 1 << 5));
}

/// With the external clock the port keeps PC4, XTAL2.
#[test]
fn the_external_clock_leaves_xtal2_to_the_port() {
    let mut mcu = idle(board().external_clock(1_000_000));
    set(&mut mcu, PORTC, 1 << 4);
    set(&mut mcu, DDRC, 1 << 4);
    change_to(&mut mcu, EXTERNAL);
    assert_eq!((level(&mcu, "PC4"), get(&mut mcu, DDRC)), (Level::High, 1 << 4));
}

/// The board has to have the clock that CKSEL starts, for the oscillator to get
/// ready, and the port has to let its pins go.
#[test]
fn a_source_that_cannot_start_faults() {
    let start = |board: Board, ddrc: u8, cksel: u8| {
        let mut mcu = idle(board);
        set(&mut mcu, DDRC, ddrc);
        mcu.step().unwrap();
        unlock_set(&mut mcu, CLKSR, cksel)
    };
    assert_eq!(start(board(), 0, EXTERNAL), Err(undefined("SYSTEM", MISSING_CLOCK)));
    let what = "running from the crystal oscillator (CKSEL) without a crystal on XTAL1 and XTAL2";
    assert_eq!(start(board(), 0, CRYSTAL), Err(undefined("SYSTEM", what)));
    let of = |hz| board().crystal(hz);
    assert_eq!(start(of(CRYSTAL_HZ), 0, CRYSTAL), Ok(()));
    assert!(start(of(CRYSTAL_HZ), 1 << 4, CRYSTAL).is_err(), "XTAL2 is an output");
    assert!(start(of(CRYSTAL_HZ), 1 << 5, CRYSTAL).is_err(), "XTAL1 is an output");
    assert!(start(of(4_000_000), 0, CRYSTAL).is_err(), "table 6-3: over 8 MHz");
}

/// The section does not say what a change between two sources on the same pins
/// does.
#[test]
fn a_change_between_two_sources_on_xtal1_faults() {
    let mut mcu = with_crystal();
    change_to(&mut mcu, CRYSTAL);
    let what = "a change from one clock source on XTAL1 to another (CLKCR or CLKSR, CKSEL)";
    assert_eq!(unlock_set(&mut mcu, CLKSR, EXTERNAL), Err(unmodelled("SYSTEM", what)));
}

/// The oscillator that CKSEL no longer has stops, so that the port has its
/// pins.
#[test]
fn a_crystal_that_was_started_in_vain_lets_the_pins_go() {
    let mut mcu = with_crystal();
    unlock_set(&mut mcu, CLKSR, CRYSTAL).unwrap();
    set(&mut mcu, PORTC, 1 << 4);
    assert_eq!(get(&mut mcu, PORTC), 0);
    unlock_set(&mut mcu, CLKSR, RC).unwrap();
    after(&mut mcu, Time::from_us(1));
    assert_eq!(get(&mut mcu, PORTC), 1 << 4);
}

/// The clock on XTAL1 has to run on while the chip uses it, and only then.
#[test]
fn the_external_clock_may_stop_while_it_is_not_used() {
    let stopped = |is_used: bool| {
        let mut mcu = idle(board());
        let x1 = driver(&mut mcu, "PC5", clock_of(1_000_000));
        change_to(&mut mcu, EXTERNAL);
        if !is_used {
            change_to(&mut mcu, RC);
        }
        mcu.drive(x1, Drive::Low);
        let end = mcu.now() + Time::from_us(20);
        mcu.advance_to(end).is_ok()
    };
    assert_eq!([true, false].map(stopped), [false, true]);
}

/// A pin change interrupt on XTAL1 has no clock but the pin itself once the
/// chip runs from it, and one on XTAL2 of a crystal has no level.
#[test]
fn a_pin_change_interrupt_on_the_clock_is_not_silent() {
    let mut mcu = idle(board().external_clock(1_000_000));
    // PCINT17 is PC5.
    set(&mut mcu, PCMSK2, 1 << 5);
    set(&mut mcu, GIMSK, PCIE2);
    unlock_set(&mut mcu, CLKSR, EXTERNAL).unwrap();
    let what = "a pin change interrupt on the clock that the chip runs from (PCMSK)";
    let end = mcu.now() + Time::from_us(1);
    assert_eq!(mcu.advance_to(end), Err(undefined("EXINT", what)));
    // It is the port's before.
    let mut mcu = idle(board());
    set(&mut mcu, PUEC, 1 << 5);
    set(&mut mcu, PCMSK2, 1 << 5);
    set(&mut mcu, GIMSK, PCIE2);
    after(&mut mcu, Time::from_us(1));
}

/// Section 6.5.1: "CKSEL fuses determine the initial value of the CKSEL bits
/// when the device is powered up or reset", so a reset goes back to their
/// clock.
#[test]
fn a_reset_takes_the_clock_back_to_xtal1_and_off_it() {
    let reset_from = |board: Board, to: u8| {
        let mut mcu = idle(board);
        let reset = driver(&mut mcu, "PC3", Drive::High);
        change_to(&mut mcu, to);
        let changed = mcu.chip.clock().hz();
        mcu.drive(reset, Drive::Low);
        after(&mut mcu, Time::from_us(50));
        mcu.drive(reset, Drive::High);
        after(&mut mcu, Time::from_ms(30));
        set(&mut mcu, PORTC, 1 << 5);
        let is_taken = get(&mut mcu, PORTC) == 0;
        (changed, mcu.chip.clock().hz(), is_taken, is_on_edges_of(&mcu, 3_000_000))
    };
    let clocked = board().external_clock(3_000_000).fuse("CKSEL", EXTERNAL);
    assert_eq!(reset_from(clocked, RC), (8_000_000, 3_000_000, true, true));
    let (from, to, is_taken, _) = reset_from(crystal(), RC);
    assert_eq!((from, to, is_taken), (8_000_000, 8_000_000, true));
    let (from, to, is_taken, _) = reset_from(board().crystal(CRYSTAL_HZ), CRYSTAL);
    assert_eq!((from, to, is_taken), (CRYSTAL_HZ, 8_000_000, false));
}

/// Table 6-2: the start-up time from power-down is that of the clock in use,
/// 16K CK of the crystal. Section 7.1.4 has standby mode keep it running, and
/// "the device wakes up in six clock cycles".
#[test]
fn a_crystal_that_clksr_selected_wakes_as_one_of_the_fuses() {
    let took = |mode: u8| {
        let mut mcu = interrupted(board().crystal(CRYSTAL_HZ), |a| {
            protected(a, CLKSR, CRYSTAL);
            let wait = a.here();
            a.lds(18, CLKSR).cpi(18, OSCRDY | CRYSTAL).brne(wait);
            protected(a, CLKSR, CSTR | CRYSTAL);
            store(a, PCMSK0, 1 << 7);
            store(a, GIMSK, PCIE0);
            store(a, MCUCR, SE | mode);
            a.sei().sleep().halt();
        });
        let pin = driver(&mut mcu, "PA7", Drive::High);
        mcu.advance_to(Time::from_ms(5)).unwrap();
        assert!(mcu.cpu.sleeping);
        let at = mcu.now();
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, 4);
        (mcu.now() - at).as_ps() * 12 / 1_000_000
    };
    let cycles = took(POWER_DOWN);
    assert!((16 * 1024..16 * 1024 + 24).contains(&cycles), "{cycles}");
    let cycles = took(STANDBY);
    assert!((6..24).contains(&cycles), "{cycles}");
}
