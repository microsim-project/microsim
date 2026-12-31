//! What the event system of an ATtiny1614 passes on, seen at its event outputs
//! on PA2 and PB2, and by TCA0. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High, HighZ, Low};

use super::USERS;
use crate::xt::testing::{Bench, assert_fault};

const ASYNCSTROBE: u32 = 0x180;
const SYNCSTROBE: u32 = 0x181;
const ASYNCCH0: u32 = 0x182;
const ASYNCCH1: u32 = 0x183;
const ASYNCCH2: u32 = 0x184;
const ASYNCCH3: u32 = 0x185;
const SYNCCH0: u32 = 0x18A;
const SYNCCH1: u32 = 0x18B;
const ASYNCUSER0: u32 = 0x192;
/// EVOUT0, on PA2.
const EVOUT0: u32 = 0x19A;
const EVOUT1: u32 = 0x19B;
const SYNCUSER0: u32 = 0x1A2;
const SYNCUSER1: u32 = 0x1A3;

const PORTMUX_CTRLA: u32 = 0x200;
const PORTA_DIR: u32 = 0x400;
const PORTB_DIR: u32 = 0x420;
const PA1CTRL: u32 = 0x411;

const TCA_CTRLA: u32 = 0xA00;
const TCA_EVCTRL: u32 = 0xA09;
const TCA_CNT: u32 = 0xA20;

/// The generator PA1 of ASYNCCH0 and of SYNCCH0.
const ASYNC_PA1: u8 = 0x0B;
const SYNC_PA1: u8 = 0x0E;

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

/// An idle chip with PA1 low and its two event outputs on.
fn bench() -> Bench {
    let mut mcu = Bench::new(IDLE);
    mcu.pin("PA1", Low);
    mcu.run_for(10);
    for port in [PORTA_DIR, PORTB_DIR] {
        mcu.put(port, 1 << 2).unwrap();
    }
    mcu.put(PORTMUX_CTRLA, 0b011).unwrap();
    mcu
}

/// When the pin `name` changed since the cycle `start`, in cycles from there.
fn edges(mcu: &Bench, name: &str, start: u64) -> Vec<u64> {
    let edges = mcu.edges(name).into_iter();
    edges.filter_map(|edge| edge.checked_sub(start)).filter(|&edge| edge > 0).collect()
}

/// Section 14.2.3.1: an asynchronous channel passes a pin on without a clock.
#[test]
fn an_asynchronous_channel_passes_a_pin_on_at_once() {
    let mut mcu = bench();
    mcu.put(ASYNCCH0, ASYNC_PA1).unwrap();
    for user in [EVOUT0, EVOUT1] {
        mcu.put(user, 3).unwrap();
    }
    let start = mcu.time_of_cycle(mcu.cycles() + 10);
    let changes = [(70, High), (110, Low), (1000, High)];
    let changes = changes.map(|(ns, drive)| (start + Time::from_ns(ns), drive));
    for (time, drive) in changes {
        mcu.pin_from("PA1", drive, time);
    }
    mcu.run_for(40);
    for output in ["PA2", "PB2"] {
        let history = mcu.nets().history(mcu.pad(output).unwrap());
        let last = history[history.len() - 3..].iter();
        let last = last.map(|&(time, level)| (time, level.bit().unwrap()));
        assert!(last.eq(changes.map(|(time, drive)| (time, drive == High))), "{output}");
    }
}

/// Section 14.2.3.2: a synchronous channel has a pin from the synchroniser, two
/// to three cycles later.
#[test]
fn a_synchronous_channel_samples_a_pin() {
    let mut mcu = bench();
    mcu.put(SYNCCH0, SYNC_PA1).unwrap();
    mcu.put(EVOUT0, 1).unwrap();
    mcu.run_for(10);
    let start = mcu.cycles();
    mcu.pin_at("PA1", High, start + 10);
    mcu.pin_at("PA1", Low, start + 20);
    mcu.run_to(start + 40);
    assert_eq!(edges(&mcu, "PA2", start), [12, 22]);
}

/// Sections 14.5.1 and 14.5.2: a strobe inverts its channels for a cycle.
#[test]
fn a_strobe_inverts_its_channels_for_a_cycle() {
    for (strobe, bit, user, level) in [
        (ASYNCSTROBE, 0, 3, Low),
        (ASYNCSTROBE, 3, 6, Low),
        (SYNCSTROBE, 0, 1, Low),
        (SYNCSTROBE, 1, 2, Low),
        (ASYNCSTROBE, 0, 3, High),
    ] {
        let mut mcu = bench();
        if level == High {
            mcu.put(ASYNCCH0, ASYNC_PA1).unwrap();
            mcu.pin("PA1", High);
        }
        mcu.put(EVOUT0, user).unwrap();
        mcu.run_for(10);
        let start = mcu.cycles();
        // The channels that the user does not have do nothing.
        mcu.put(strobe, !(1 << bit)).unwrap();
        mcu.run_to(start + 10);
        assert_eq!(edges(&mcu, "PA2", start), []);
        mcu.put(strobe, 1 << bit).unwrap();
        assert_eq!(mcu.get(strobe), 0);
        mcu.run_to(start + 20);
        let edges = edges(&mcu, "PA2", start);
        assert_eq!(edges.len(), 2, "{strobe:#x} {bit}");
        assert_eq!(edges[1] - edges[0], 1);
        assert_eq!(mcu.level("PA2").bit(), Some(level == High));
    }
}

/// Table 16-4: the event of a pin is after INVEN, and there is none with
/// ISC at INPUT_DISABLE.
#[test]
fn the_port_inverts_or_disables_the_event_of_a_pin() {
    let mut mcu = bench();
    mcu.put(ASYNCCH0, ASYNC_PA1).unwrap();
    mcu.put(EVOUT0, 3).unwrap();
    for (pinctrl, drive, level) in [
        (0x00, High, true),
        (0x80, High, false),
        (0x80, Low, true),
        (0x04, High, false),
        (0x00, High, true),
    ] {
        mcu.put(PA1CTRL, pinctrl).unwrap();
        mcu.pin("PA1", drive);
        mcu.run_for(4);
        assert_eq!(mcu.level("PA2").bit(), Some(level), "{pinctrl:#x} {drive:?}");
    }
}

#[test]
fn a_floating_pin_of_a_channel_is_a_finding() {
    let mut mcu = bench();
    mcu.put(ASYNCCH0, ASYNC_PA1).unwrap();
    mcu.put(EVOUT0, 3).unwrap();
    mcu.pin("PA1", HighZ);
    assert!(matches!(mcu.fault(), ComponentFault::Finding { .. }));
}

/// Section 15.3.1: PORTMUX enables each event output. No document says that
/// this makes the pin an output.
#[test]
fn an_event_output_needs_portmux_and_dir() {
    let mut mcu = bench();
    mcu.put(ASYNCCH0, ASYNC_PA1).unwrap();
    mcu.put(EVOUT0, 3).unwrap();
    mcu.put(PORTMUX_CTRLA, 0b010).unwrap();
    mcu.pin("PA1", High);
    mcu.run_for(4);
    assert_eq!(mcu.level("PA2").bit(), Some(false));

    let mut mcu = bench();
    mcu.put(PORTA_DIR, 0).unwrap();
    mcu.pin("PA2", Low);
    mcu.put(ASYNCCH0, ASYNC_PA1).unwrap();
    mcu.put(EVOUT0, 3).unwrap();
    mcu.run_for(4);
    mcu.pin("PA1", High);
    assert_fault(&mcu.fault(), "PORTA", "event output");
}

/// Section 14.5.4: SYNCCH0 has OVF of TCA0 and SYNCCH1 has CMP0 here. Each is
/// high for a cycle.
#[test]
fn a_timer_generates_events() {
    let mut mcu = bench();
    mcu.put(0xA26, 9).unwrap();
    mcu.put(0xA27, 0).unwrap();
    mcu.put(0xA28, 4).unwrap();
    mcu.put(0xA29, 0).unwrap();
    mcu.put(SYNCCH0, 2).unwrap();
    mcu.put(SYNCCH1, 4).unwrap();
    mcu.put(EVOUT0, 1).unwrap();
    mcu.put(EVOUT1, 2).unwrap();
    mcu.run_for(4);
    mcu.put(TCA_CTRLA, 1).unwrap();
    let start = mcu.cycles();
    mcu.run_for(24);
    assert_eq!(edges(&mcu, "PA2", start), [10, 11, 20, 21]);
    assert_eq!(edges(&mcu, "PB2", start), [5, 6, 15, 16]);
}

/// Table 11-1: the event system runs in every sleep mode, and an asynchronous
/// channel needs no clock.
#[test]
fn an_asynchronous_channel_works_in_power_down_mode() {
    let mut mcu =
        Bench::new(avr_asm!(mcu = "attiny1614", "ldi r16, 5\n sts 0x50, r16\n sleep\n rjmp .-2"));
    mcu.pin("PA1", Low);
    mcu.put(PORTA_DIR, 1 << 2).unwrap();
    mcu.put(PORTMUX_CTRLA, 1).unwrap();
    mcu.put(ASYNCCH0, ASYNC_PA1).unwrap();
    mcu.put(EVOUT0, 3).unwrap();
    mcu.run_for(500);
    assert!(mcu.sleeps());
    mcu.pin("PA1", High);
    mcu.run_for(1);
    assert_eq!(mcu.level("PA2").bit(), Some(true));
}

/// Sections 14.5.3 to 14.5.6.
#[test]
fn a_reserved_setting_faults() {
    for (register, last) in [(ASYNCCH0, 0x14), (ASYNCCH1, 0x13), (ASYNCCH2, 0x12), (ASYNCCH3, 0x13)]
    {
        let mut mcu = bench();
        assert_fault(&mcu.put(register, last + 1).unwrap_err(), "EVSYS", "reserved event gen");
        // TCD0_CMPBSET.
        assert_fault(&mcu.put(register, 0x06).unwrap_err(), "EVSYS", "without a model");
    }
    let mut mcu = bench();
    for (register, value) in [(SYNCCH0, 0x16), (SYNCCH1, 7), (SYNCCH1, 0x11)] {
        assert_fault(&mcu.put(register, value).unwrap_err(), "EVSYS", "reserved event gen");
    }
    for (register, value) in [(ASYNCUSER0, 7), (SYNCUSER0, 3), (SYNCUSER1, 3)] {
        assert_fault(&mcu.put(register, value).unwrap_err(), "EVSYS", "reserved event channel");
    }
}

/// Table 5-1: the ATtiny1614 has no PB4 and no PORTC.
#[test]
fn a_pin_that_the_package_lacks_faults() {
    for (register, value) in [(ASYNCCH1, 0x0E), (ASYNCCH2, 0x0A), (SYNCCH0, 7)] {
        assert_fault(&bench().put(register, value).unwrap_err(), "EVSYS", "package");
    }
}

/// The users whose peripherals take no events yet.
#[test]
fn a_user_without_a_model_faults() {
    for (at, user) in USERS.iter().enumerate() {
        let register = if at < 13 { ASYNCUSER0 + at as u32 } else { SYNCUSER0 + at as u32 - 13 };
        let result = bench().put(register, 1);
        if ["ADC0", "ADC1", "TCA0", "TCB0", "TCB1", "EVOUT0", "EVOUT1", "EVOUT2"].contains(user) {
            assert_eq!(result, Ok(()), "{user}");
        } else {
            assert_fault(&result.unwrap_err(), "EVSYS", "does not take them");
        }
    }
}

/// Section 14.5: the registers hold what is written.
#[test]
fn the_registers_hold_their_settings() {
    let mut mcu = bench();
    mcu.pin("PB0", Low);
    for (register, value) in [
        (ASYNCCH0, 0x0B),
        (ASYNCCH1, 0x0A),
        (ASYNCCH3, 0x0A),
        (SYNCCH0, 0x0E),
        (SYNCCH1, 0x08),
        (ASYNCUSER0, 6),
        (EVOUT0, 5),
        (SYNCUSER0, 2),
    ] {
        mcu.put(register, value).unwrap();
        assert_eq!(mcu.get(register), value);
    }
}

/// A pin on a synchronous channel, counted by TCA0.
#[test]
fn tca0_counts_the_edges_of_a_pin() {
    let mut mcu = bench();
    mcu.put(SYNCCH0, SYNC_PA1).unwrap();
    mcu.put(SYNCUSER0, 1).unwrap();
    mcu.put(TCA_EVCTRL, 1).unwrap();
    mcu.put(TCA_CTRLA, 1).unwrap();
    let start = mcu.cycles();
    for pulse in 0..5 {
        mcu.pin_at("PA1", High, start + 10 + 8 * pulse);
        mcu.pin_at("PA1", Low, start + 14 + 8 * pulse);
    }
    mcu.run_for(80);
    assert_eq!(mcu.get(TCA_CNT), 5);
}
