//! Tests of PWR against the CH32V003 Reference Manual V1.9 ("RM") and the
//! CH32V003 Datasheet V1.8 ("DS"). The LSI has 128 kHz.

use microsim_core::sim::Time;

use super::*;
use crate::ch32v003::{Config, Standalone, device};
use crate::testing::{EXTI, bare, read, refused as refuses, set, wait};

const BASE: u32 = 0x4000_7000;
const RCC_APB1PRSTR: u32 = 0x4002_1010;
const RCC_APB1PCENR: u32 = 0x4002_101C;
const RCC_RSTSCKR: u32 = 0x4002_1024;
const PWREN: u32 = 1 << 28;
const CTLR: u32 = BASE + reg::CTLR;
const CSR: u32 = BASE + reg::CSR;
const AWUCSR: u32 = BASE + reg::AWUCSR;
const AWUWR: u32 = BASE + reg::AWUWR;
const AWUPSC: u32 = BASE + reg::AWUPSC;
// EXTI's registers, RM section 6.5.1.
const INTENR: u32 = EXTI;
const RTENR: u32 = EXTI + 0x08;
const FTENR: u32 = EXTI + 0x0C;
const INTFR: u32 = EXTI + 0x14;

/// The chip at 3.3 V with PWR's clock on.
fn chip() -> Standalone {
    let mut mcu = bare(Config::new(device()));
    mcu.volts_set(3.3);
    set(&mut mcu, RCC_APB1PCENR, PWREN);
    mcu
}

/// The chip with EXTI's line `line` on the edge that `register` selects.
fn chip_with_line(line: u32, register: u32) -> Standalone {
    let mut mcu = chip();
    set(&mut mcu, INTENR, 1 << line);
    set(&mut mcu, register, 1 << line);
    mcu
}

/// Start the LSI and wait until it is ready: DS table 3-12, 80 us.
fn lsi_start(mcu: &mut Standalone) {
    set(mcu, RCC_RSTSCKR, 1);
    wait(mcu, Time::from_us(81));
}

/// The time until EXTI has a flag, to 1 us, which this then clears.
#[track_caller]
fn flag_wait(mcu: &mut Standalone, at_most: u64) -> u64 {
    let start = mcu.now();
    while mcu.now() < start + Time::from_us(at_most) {
        let flags = read(mcu, INTFR);
        if flags != 0 {
            set(mcu, INTFR, flags);
            return (mcu.now() - start).as_ps() / 1_000_000;
        }
        wait(mcu, Time::from_ns(500));
    }
    panic!("no flag in {at_most} us");
}

/// RM table 2-2.
#[test]
fn registers_read_their_reset_values() {
    let mut mcu = chip();
    for register in REGISTERS {
        assert_eq!(Some(read(&mut mcu, BASE + register.offset)), register.reset);
    }
}

/// RM section 2.4: what is writable reads back, and PVD0 is read-only.
#[test]
fn registers_keep_what_is_written() {
    let mut mcu = chip();
    for (register, value) in [(CTLR, 0xE2), (AWUWR, 0x15), (AWUPSC, 0xF)] {
        set(&mut mcu, register, value);
        assert_eq!(read(&mut mcu, register), value);
        refuses(&mut mcu, register, 1 << 9, "reserved bit");
    }
    set(&mut mcu, CSR, PVD0);
    assert_eq!(read(&mut mcu, CSR), 0);
}

/// DS table 3-4 and RM section 2.4.1: the thresholds of each PLS, in
/// hundredths of a volt. The least VDD is 2.7 V (DS section 1.4.3), so that PLS
/// 0 never sees it fall below its own.
#[test]
fn pvd0_is_set_while_vdd_is_below_the_threshold_of_pls() {
    for (pls, rising, falling) in [
        (1, 305, 290),
        (2, 330, 315),
        (3, 350, 330),
        (4, 370, 350),
        (5, 390, 370),
        (6, 410, 390),
        (7, 440, 420),
    ] {
        let mut mcu = chip();
        mcu.volts_set(5.0);
        set(&mut mcu, CTLR, pls << 5 | PVDE);
        for (volts, below) in [
            (falling + 1, false),
            (falling - 1, true),
            (rising - 1, true),
            (rising + 1, false),
            (falling + 1, false),
        ] {
            mcu.volts_set(f64::from(volts) / 100.0);
            wait(&mut mcu, Time::from_us(1));
            assert_eq!(read(&mut mcu, CSR) == PVD0, below, "PLS {pls} at {volts}");
        }
    }
}

/// DS table 3-4: PLS 0 has 2.85 V as VDD rises and 2.7 V as it falls.
#[test]
fn the_lowest_level_keeps_vdd_above_down_to_2_7_v() {
    let mut mcu = chip();
    for volts in [2.86, 2.71] {
        mcu.volts_set(volts);
        set(&mut mcu, CTLR, PVDE);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(read(&mut mcu, CSR), 0);
    }
}

/// RM section 2.4.2: PVD0 "is valid when PVDE=1".
#[test]
fn pvd0_is_clear_while_the_detector_is_off() {
    let mut mcu = chip();
    set(&mut mcu, CTLR, 7 << 5 | PVDE);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, CSR), PVD0);
    set(&mut mcu, CTLR, 7 << 5);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, CSR), 0);
}

/// RM section 2.2.2: the PVD is line 8 of EXTI, whose rising and falling edges
/// are those of PVD0 (figure 2-3).
#[test]
fn vdd_crossing_the_threshold_is_an_edge_of_exti_line_8() {
    for (register, before, after) in [(RTENR, 3.4, 3.1), (FTENR, 3.1, 3.4)] {
        let mut mcu = chip();
        mcu.volts_set(before);
        set(&mut mcu, CTLR, 2 << 5 | PVDE);
        set(&mut mcu, INTENR, 1 << 8);
        set(&mut mcu, register, 1 << 8);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(read(&mut mcu, INTFR), 0);
        mcu.volts_set(after);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(read(&mut mcu, INTFR), 1 << 8, "to {after} V");
    }
}

/// RM tables 6-1 and 6-2: line 8 has the vector 17 and line 9 the vector 21.
#[test]
fn lines_8_and_9_have_vectors_of_their_own() {
    for (line, vector) in [(8, 17), (9, 21)] {
        let mut mcu = chip();
        set(&mut mcu, INTENR, 1 << line);
        // A software trigger, RM section 6.5.1.5.
        set(&mut mcu, EXTI + 0x10, 1 << line);
        // The core reads PFIC_IPR1, RM section 6.5.2: lui a0, 0xe000e; lw a2,
        // 0x20(a0), and a loop.
        for (address, code) in (0x2000_0000..).step_by(4).zip([0xE000_E537, 0x0205_2603, 0x6F]) {
            set(&mut mcu, address, code);
        }
        mcu.cpu.pc = 0x2000_0000;
        wait(&mut mcu, Time::from_us(5));
        assert_eq!(mcu.cpu.x(12), 1 << vector, "line {line}");
    }
}

/// No document says what PVD0 is then.
#[test]
fn the_detector_switched_on_between_its_thresholds_is_a_fault() {
    let mut mcu = chip();
    mcu.volts_set(2.8);
    let written = mcu.write(CTLR, Size::Word, PVDE).map_err(|fault| fault.to_string());
    let until = mcu.now() + Time::from_us(1);
    let result =
        written.and_then(|()| mcu.advance_to(until).map(|_| ()).map_err(|fault| fault.to_string()));
    assert!(result.unwrap_err().contains("between its two thresholds"));
}

/// RM sections 2.4.4 and 2.4.5: the window is AWUWR + 1 counts of the LSI
/// divided by AWUPSC.
#[test]
fn the_automatic_wake_up_comes_after_awuwr_and_1_counts() {
    // 1/128 kHz is 7.8125 us.
    for (prescaler, window, us) in [
        (0, 63, 500),
        (1, 31, 250),
        (2, 63, 1_000),
        (8, 1, 2_000),
        (13, 0, 32_000),
        (14, 0, 80_000),
    ] {
        let mut mcu = chip_with_line(9, RTENR);
        lsi_start(&mut mcu);
        set(&mut mcu, AWUPSC, prescaler);
        set(&mut mcu, AWUWR, window);
        set(&mut mcu, AWUCSR, AWUEN);
        // It starts with the next cycle of the LSI.
        let first = flag_wait(&mut mcu, us + 20);
        assert!((us..us + 10).contains(&first), "{us} us: {first}");
        let again = flag_wait(&mut mcu, us + 20);
        assert!(again.abs_diff(us) <= 1, "{us} us again: {again}");
    }
}

/// ch32fun's standby_autowake wakes with the falling edge of line 9.
#[test]
fn each_edge_of_line_9_comes_once_per_wake_up() {
    for register in [RTENR, FTENR] {
        let mut mcu = chip_with_line(9, register);
        lsi_start(&mut mcu);
        set(&mut mcu, AWUCSR, AWUEN);
        flag_wait(&mut mcu, 520);
        let again = flag_wait(&mut mcu, 520);
        assert!(again.abs_diff(500) <= 1, "{again}");
        set(&mut mcu, AWUCSR, 0);
        wait(&mut mcu, Time::from_ms(2));
        assert_eq!(read(&mut mcu, INTFR), 0, "switched off");
    }
}

/// RM section 2.3.4: the LSI "is used as the automatic wake-up counting time
/// base". No document says that AWUEN starts it.
#[test]
fn the_automatic_wake_up_without_the_lsi_is_a_fault() {
    let fails = |mcu: &mut Standalone, address, value| {
        let written = mcu.write(address, Size::Word, value).map_err(|fault| fault.to_string());
        let until = mcu.now() + Time::from_ms(1);
        let result = written
            .and_then(|()| mcu.advance_to(until).map(|_| ()).map_err(|fault| fault.to_string()));
        assert!(result.unwrap_err().contains("the LSI"));
    };
    fails(&mut chip(), AWUCSR, AWUEN);
    let mut mcu = chip();
    lsi_start(&mut mcu);
    set(&mut mcu, AWUCSR, AWUEN);
    fails(&mut mcu, RCC_RSTSCKR, 0);
}

/// The manual does not say what the counter does then.
#[test]
fn a_new_window_while_awuen_is_set_is_refused() {
    let mut mcu = chip();
    lsi_start(&mut mcu);
    set(&mut mcu, AWUCSR, AWUEN);
    refuses(&mut mcu, AWUWR, 1, "while AWUEN is set");
    let mut mcu = chip();
    lsi_start(&mut mcu);
    set(&mut mcu, AWUCSR, AWUEN);
    refuses(&mut mcu, AWUPSC, 1, "while AWUEN is set");
}

/// RM sections 3.4.6 and 3.4.8: PWREN and PWRRST.
#[test]
fn rcc_gates_and_resets_pwr() {
    let mut mcu = bare(Config::new(device()));
    refuses(&mut mcu, CTLR, 0, "clock disabled");
    set(&mut mcu, RCC_APB1PCENR, PWREN);
    set(&mut mcu, CTLR, 7 << 5 | PVDE | PDDS);
    set(&mut mcu, AWUWR, 1);
    set(&mut mcu, RCC_APB1PRSTR, PWREN);
    set(&mut mcu, RCC_APB1PRSTR, 0);
    assert_eq!([CTLR, CSR, AWUWR].map(|register| read(&mut mcu, register)), [0, 0, 0x3F]);
}
