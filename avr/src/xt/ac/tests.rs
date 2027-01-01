//! What the comparators of an ATtiny1614 make of their inputs. The test bench
//! writes their registers, as the program would, and drives the pins. The
//! supply is 5 V. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::finding::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{self, HighZ, Unknown};
use microsim_core::sim::net::Level;
use microsim_core::units::Voltage;

use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, assert_fault, of_u1};

const CTRLA: u32 = 0x680;
const MUXCTRLA: u32 = 0x682;
const INTCTRL: u32 = 0x686;
const STATUS: u32 = 0x687;
/// From a register of a comparator to that of the next.
const NEXT: u32 = 8;

const VREF_CTRLA: u32 = 0xA0;
const VREF_CTRLB: u32 = 0xA1;
const DAC0_CTRLA: u32 = 0x6A0;
const DAC0_DATA: u32 = 0x6A1;
const PORTA_DIR: u32 = 0x400;
const PORTB_DIR: u32 = 0x420;
const ASYNCCH0: u32 = 0x182;
const EVOUT0: u32 = 0x19A;
const PORTMUX_CTRLA: u32 = 0x200;
const TCB0_CTRLA: u32 = 0xA40;

const RUNSTDBY: u8 = 1 << 7;
const OUTEN: u8 = 1 << 6;
const NEGEDGE: u8 = 2 << 4;
const POSEDGE: u8 = 3 << 4;
const LPMODE: u8 = 1 << 3;
const ENABLE: u8 = 1 << 0;
const INVERT: u8 = 1 << 7;
const VREF: u8 = 2;
const DAC: u8 = 3;
const STATE: u8 = 1 << 4;
const CMP: u8 = 1 << 0;

/// The inputs P0 and N0 of AC0, and its output.
const POSITIVE: &str = "PA7";
const NEGATIVE: &str = "PA6";
const OUT: &str = "PA5";

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

fn volts(volts: f64) -> Drive {
    Drive::Voltage(Voltage::from_uv((volts * 1e6).round() as i64))
}

fn set(mcu: &mut Bench, writes: &[(u32, u8)]) {
    for &(addr, value) in writes {
        mcu.put(addr, value).unwrap();
    }
}

/// An idle chip whose AC0 is on with `ctrla` and has started. It has 2 V at P0
/// and 2.5 V at N0, and its output's pin is an output.
fn bench(ctrla: u8) -> Bench {
    started(Bench::new(IDLE), ctrla)
}

fn started(mut mcu: Bench, ctrla: u8) -> Bench {
    mcu.volts_set(5.0);
    mcu.pin(POSITIVE, volts(2.0));
    mcu.pin(NEGATIVE, volts(2.5));
    mcu.run_for(10);
    set(&mut mcu, &[(PORTA_DIR, 1 << 5), (CTRLA, ctrla | ENABLE)]);
    mcu.run_for(20);
    mcu
}

/// Put `input` on P0, and let the comparator see it.
fn input(mcu: &mut Bench, input: f64) {
    mcu.pin(POSITIVE, volts(input));
    mcu.run_for(6);
}

/// Section 29.2: the output is high while the positive input is above the
/// negative one.
#[test]
fn the_output_is_high_while_the_positive_input_is_higher() {
    let mut mcu = bench(OUTEN);
    for (positive, level) in [(2.6, Level::High), (2.4, Level::Low), (5.0, Level::High)] {
        input(&mut mcu, positive);
        assert_eq!(mcu.level(OUT), level, "{positive} V");
        assert_eq!(mcu.get(STATUS) & STATE != 0, level == Level::High);
    }
    mcu.pin(NEGATIVE, volts(5.1));
    mcu.run_for(6);
    assert_eq!((mcu.level(OUT), mcu.get(STATUS)), (Level::Low, 0));
}

/// Section 29.5.2: INVERT inverts the output, and STATE with it.
#[test]
fn invert_inverts_the_output() {
    let mut mcu = bench(OUTEN);
    mcu.put(MUXCTRLA, INVERT).unwrap();
    mcu.run_for(6);
    assert_eq!((mcu.level(OUT), mcu.get(STATUS)), (Level::High, STATE));
    input(&mut mcu, 3.0);
    assert_eq!((mcu.level(OUT), mcu.get(STATUS)), (Level::Low, 0));
}

/// Section 29.5.1: OUTEN has the output on its pin, and that has OUT's value
/// without it.
#[test]
fn the_pin_is_the_ports_without_outen() {
    let mut mcu = bench(0);
    input(&mut mcu, 3.0);
    assert_eq!((mcu.level(OUT), mcu.get(STATUS)), (Level::Low, STATE));
    mcu.put(CTRLA, OUTEN | ENABLE).unwrap();
    mcu.run_for(1);
    assert_eq!(mcu.level(OUT), Level::High);
    mcu.put(CTRLA, OUTEN).unwrap();
    mcu.run_for(1);
    assert_eq!((mcu.level(OUT), mcu.get(STATUS)), (Level::Low, 0));
}

/// Section 29.3.3: the output is "asynchronous to any clocks".
#[test]
fn the_output_does_not_wait_for_the_clock() {
    let mut mcu = bench(OUTEN);
    let time = mcu.time_of_cycle(mcu.cycles() + 5) + Time::from_ns(70);
    mcu.pin_from(POSITIVE, volts(3.0), time);
    mcu.run_for(10);
    assert_eq!(mcu.changed(OUT), time);
}

/// Section 29.5.4: STATE follows after three cycles. In Microchip's simulator
/// CMP is set one after it.
#[test]
fn the_state_follows_after_three_cycles_and_the_flag_after_four() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        ".rept 200
        nop
        .endr
        rjmp .-2"
    ));
    mcu.pin(POSITIVE, volts(2.0));
    mcu.pin(NEGATIVE, volts(2.5));
    set(&mut mcu, &[(CTRLA, ENABLE), (INTCTRL, CMP)]);
    mcu.run_for(20);
    let start = mcu.cycles() + 1;
    // Well before the edge, by more than the propagation delay of 50 ns.
    let time = mcu.time_of_cycle(start) - Time::from_ns(100);
    mcu.pin_from(POSITIVE, volts(3.0), time);
    let mut read = Vec::new();
    for cycle in 0..5 {
        mcu.run_to(start + cycle);
        read.push(mcu.get(STATUS));
    }
    assert_eq!(read, [0, 0, STATE, STATE | CMP, STATE | CMP]);
}

/// Tables 36-32 and 36-33: the propagation delay is 50 ns, or 150 ns in the
/// low-power mode, which an edge 100 ns after the change tells apart.
#[test]
fn the_propagation_delay_is_longer_in_the_low_power_mode() {
    for (lpmode, expected) in [(0, STATE), (LPMODE, 0)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            ".rept 100
            nop
            .endr
            rjmp .-2"
        ));
        mcu.pin(POSITIVE, volts(2.0));
        mcu.pin(NEGATIVE, volts(2.5));
        mcu.put(CTRLA, lpmode | ENABLE).unwrap();
        mcu.run_for(20);
        let start = mcu.cycles() + 1;
        let time = mcu.time_of_cycle(start) - Time::from_ns(100);
        mcu.pin_from(POSITIVE, volts(3.0), time);
        mcu.run_to(start + 2);
        assert_eq!(mcu.get(STATUS), expected);
        mcu.run_to(start + 3);
        assert_eq!(mcu.get(STATUS), STATE);
    }
}

/// Tables 36-32 and 36-33: VHYS is typically 0, 10, 30 and 55 mV by HYSMODE.
/// It is taken to lie on either side of the negative input, as section 29.5.1
/// has the settings as ±10 mV and so on.
#[test]
fn the_hysteresis_is_on_either_side_of_the_negative_input() {
    for lpmode in [0, LPMODE] {
        for (hysmode, millivolts) in [(0, 0.0), (1, 10.0), (2, 30.0), (3, 55.0)] {
            let hysteresis = millivolts / 1000.0;
            let mut mcu = bench(lpmode | hysmode << 1);
            let steps = [
                (2.5 + hysteresis - 0.001, 0),
                (2.5 + hysteresis + 0.001, STATE),
                (2.5 - hysteresis + 0.001, STATE),
                (2.5 - hysteresis - 0.001, 0),
            ];
            for (volts, state) in steps {
                input(&mut mcu, volts);
                assert_eq!(mcu.get(STATUS), state, "HYSMODE {hysmode}, {volts} V");
            }
        }
    }
}

/// Section 29.5.1: INTMODE selects the edges that set CMP.
#[test]
fn the_flag_is_set_by_the_edges_that_intmode_selects() {
    for (intmode, rise, fall) in [(0, CMP, CMP), (POSEDGE, CMP, 0), (NEGEDGE, 0, CMP)] {
        let mut mcu = bench(intmode);
        mcu.put(INTCTRL, CMP).unwrap();
        input(&mut mcu, 3.0);
        assert_eq!(mcu.get(STATUS), STATE | rise);
        mcu.put(STATUS, CMP).unwrap();
        assert_eq!(mcu.get(STATUS), STATE);
        input(&mut mcu, 2.0);
        assert_eq!(mcu.get(STATUS), fall);
    }
    let mut mcu = bench(0);
    let fault = mcu.put(CTRLA, 1 << 4).unwrap_err();
    assert_fault(&fault, "AC0", "a reserved interrupt mode");
}

/// DS80000886C section 2.3.1: without INTCTRL.CMP there is no flag.
#[test]
fn the_flag_is_only_set_with_its_interrupt_enabled() {
    let mut mcu = bench(0);
    input(&mut mcu, 3.0);
    assert_eq!(mcu.get(STATUS), STATE);
    mcu.put(INTCTRL, CMP).unwrap();
    mcu.run_for(6);
    assert_eq!(mcu.get(STATUS), STATE);
}

/// DS40002205A section 29.5.4: CMP is "the interrupt flag for AC". DS80000887C
/// has no erratum of it, so that INTCTRL has no say.
#[test]
fn without_the_erratum_the_flag_needs_no_interrupt() {
    let mut mcu = started(Bench::without(Erratum::AcFlag, IDLE), 0);
    input(&mut mcu, 3.0);
    assert_eq!(mcu.get(STATUS), STATE | CMP);
}

/// Table 8-2: the vectors of AC0 to AC2 are 17 to 19.
#[test]
fn a_change_requests_the_interrupt() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "jmp main
        .org 4 * 17
        ldi r20, 1
        rjmp first
        .org 4 * 18
        ldi r21, 1
        rjmp second
        .org 4 * 19
        ldi r22, 1
        rjmp third
        .org 4 * 30
        first: ldi r16, 1
        sts 0x687, r16
        reti
        second: ldi r16, 1
        sts 0x68F, r16
        reti
        third: ldi r16, 1
        sts 0x697, r16
        reti
        main: sei
        rjmp .-2"
    ));
    mcu.pin("PA7", volts(2.0));
    mcu.pin("PA6", volts(1.0));
    mcu.pin("PA5", volts(3.0));
    // AC0 has PA7 against PA6, AC1 PA7 against PA5, and AC2 PA6 against PA7.
    for ac in 0..3 {
        set(&mut mcu, &[(CTRLA + ac * NEXT, ENABLE), (INTCTRL + ac * NEXT, CMP)]);
    }
    // The first is high as it starts.
    mcu.run_for(60);
    assert_eq!((mcu.r(20), mcu.r(21), mcu.r(22)), (1, 0, 0));
    mcu.pin("PA5", volts(1.5));
    mcu.run_for(60);
    assert_eq!((mcu.r(21), mcu.r(22)), (1, 0));
    mcu.pin("PA6", volts(2.5));
    mcu.run_for(60);
    assert_eq!(mcu.r(22), 1);
}

/// Table 5-1 and section 29.5.2: the pins that each comparator has.
#[test]
fn the_inputs_are_those_of_each_comparator() {
    // The positive inputs P0 to P2 of each, and its negative one.
    let inputs = [
        ([Some("PA7"), None, Some("PB1")], "PA6"),
        ([Some("PA7"), Some("PA6"), Some("PB0")], "PA5"),
        ([Some("PA6"), Some("PB0"), None], "PA7"),
    ];
    for (ac, (positive, negative)) in (0..).zip(inputs) {
        for (muxpos, pin) in (0..).zip(positive) {
            let mut mcu = Bench::new(IDLE);
            mcu.pin(negative, volts(2.0));
            set(&mut mcu, &[(MUXCTRLA + ac * NEXT, muxpos << 3), (CTRLA + ac * NEXT, ENABLE)]);
            let Some(pin) = pin else {
                assert_fault(&mcu.fault(), &format!("AC{ac}"), "no pin for");
                continue;
            };
            for (input, state) in [(1.0, 0), (3.0, STATE)] {
                mcu.pin(pin, volts(input));
                mcu.run_for(20);
                assert_eq!(mcu.get(STATUS + ac * NEXT), state, "AC{ac} with {pin}");
            }
        }
    }
    // N1 and P3 are on pins of larger packages.
    for mux in [1, 3 << 3] {
        let mut mcu = bench(0);
        mcu.put(MUXCTRLA, mux).unwrap();
        assert_fault(&mcu.fault(), "AC0", "no pin for");
    }
}

/// Section 15.2: the outputs of the comparators are on PA5, PB3 and PB2.
#[test]
fn the_outputs_are_on_their_pins() {
    for (ac, pin) in [(0, "PA5"), (1, "PB3"), (2, "PB2")] {
        let mut mcu = Bench::new(IDLE);
        set(&mut mcu, &[(PORTA_DIR, if ac == 0 { 1 << 5 } else { 0 }), (PORTB_DIR, 0b1100)]);
        for input in ["PA6", "PA7"] {
            mcu.pin(input, volts(2.0));
        }
        if ac == 1 {
            mcu.pin("PA5", volts(3.0));
        }
        set(
            &mut mcu,
            &[(MUXCTRLA + ac * NEXT, INVERT | VREF), (CTRLA + ac * NEXT, OUTEN | ENABLE)],
        );
        mcu.run_for(5);
        // Before the reference has started there is no difference.
        assert_eq!(mcu.level(pin), Level::High);
        mcu.run_for(100);
        assert_eq!(mcu.level(pin), Level::Low);
    }
}

/// Section 29.5.2: the reference of VREF is a negative input.
#[test]
fn the_reference_is_a_negative_input() {
    let mut mcu = bench(0);
    set(&mut mcu, &[(VREF_CTRLA, 2), (MUXCTRLA, VREF)]);
    mcu.run_for(100);
    for (volts, state) in [(2.49, 0), (2.51, STATE), (2.49, 0)] {
        input(&mut mcu, volts);
        assert_eq!(mcu.get(STATUS), state);
    }
    // Another level of the reference is another threshold.
    mcu.put(VREF_CTRLA, 1).unwrap();
    mcu.run_for(100);
    assert_eq!(mcu.get(STATUS), STATE);
}

/// Table 36-22: the reference takes 25 us to start, unless it is on already.
#[test]
fn the_reference_has_to_start() {
    for (forced, state) in [(0, 0), (1, STATE)] {
        let mut mcu = bench(0);
        set(&mut mcu, &[(VREF_CTRLA, 1), (VREF_CTRLB, forced)]);
        mcu.run_for(100);
        mcu.put(MUXCTRLA, VREF).unwrap();
        mcu.run_for(10);
        mcu.sim.allow(FindingKind::SetupTime);
        assert_eq!(mcu.get(STATUS), state);
        assert_eq!(mcu.sim.findings().len(), usize::from(forced == 0));
        mcu.run_for(100);
        assert_eq!(mcu.get(STATUS), STATE);
    }
}

/// Section 29.5.2: the DAC of the same number is a negative input, whose pin
/// need not be on.
#[test]
fn the_dac_is_a_negative_input() {
    let mut mcu = bench(0);
    set(&mut mcu, &[(VREF_CTRLA, 3), (DAC0_DATA, 128), (DAC0_CTRLA, ENABLE)]);
    mcu.run_for(100);
    // 2.15 V.
    mcu.put(MUXCTRLA, DAC).unwrap();
    for (volts, state) in [(2.14, 0), (2.16, STATE)] {
        input(&mut mcu, volts);
        assert_eq!(mcu.get(STATUS), state);
    }
    mcu.put(DAC0_DATA, 200).unwrap();
    mcu.run_for(6);
    assert_eq!(mcu.get(STATUS), 0);
}

/// Section 29.3.1 and table 36-32: the comparator takes 1.3 us to start, here
/// four cycles, in which its output may be invalid.
#[test]
fn the_state_during_the_start_up_is_a_finding() {
    let mut mcu = bench(0);
    mcu.put(CTRLA, 0).unwrap();
    mcu.run_for(10);
    mcu.put(CTRLA, ENABLE).unwrap();
    mcu.run_for(2);
    let fault = of_u1(mcu.read(STATUS, Size::Byte).unwrap_err());
    let ComponentFault::Finding { kind, .. } = fault else { panic!("not a finding: {fault}") };
    assert_eq!(kind, FindingKind::SetupTime);
    mcu.run_for(10);
    assert_eq!(mcu.get(STATUS), 0);
}

/// An input whose voltage nobody knows is a finding.
#[test]
fn an_unknown_input_is_a_finding() {
    for (drive, expected) in
        [(HighZ, FindingKind::FloatingInput), (Unknown, FindingKind::UnknownInput)]
    {
        for pin in [POSITIVE, NEGATIVE] {
            let mut mcu = bench(0);
            mcu.pin(pin, drive);
            let fault = mcu.fault();
            let ComponentFault::Finding { kind, .. } = fault else { panic!("{fault}") };
            assert_eq!(kind, expected);
        }
    }
}

/// Section 29.3.3: the output is an event, here on EVOUT0 at PA2.
#[test]
fn the_output_is_an_event() {
    let mut mcu = bench(0);
    // AC0_OUT on channel 0, section 14.5.3.
    set(&mut mcu, &[(ASYNCCH0, 0x03), (EVOUT0, 3), (PORTMUX_CTRLA, 1), (PORTA_DIR, 1 << 2)]);
    mcu.run_for(2);
    assert_eq!(mcu.level("PA2"), Level::Low);
    let time = mcu.time_of_cycle(mcu.cycles() + 5) + Time::from_ns(70);
    mcu.pin_from(POSITIVE, volts(3.0), time);
    mcu.run_for(10);
    assert_eq!((mcu.level("PA2"), mcu.changed("PA2")), (Level::High, time));
}

/// A reset takes the event away, also from what the channel had.
#[test]
fn a_reset_ends_the_event() {
    let route = [(ASYNCCH0, 0x03), (EVOUT0, 3), (PORTMUX_CTRLA, 1), (PORTA_DIR, 1 << 2)];
    let mut mcu = bench(0);
    set(&mut mcu, &route);
    input(&mut mcu, 3.0);
    assert_eq!(mcu.level("PA2"), Level::High);
    mcu.put(0x41, 1).unwrap();
    mcu.run_for(2_000);
    assert_eq!((mcu.get(CTRLA), mcu.get(STATUS)), (0, 0));
    set(&mut mcu, &route);
    mcu.run_for(5);
    assert_eq!(mcu.level("PA2"), Level::Low);
}

/// A chip that sleeps in the mode in GPIOR0 with AC0 on, whose handler counts
/// in r20 and clears the flag.
const SLEEPS: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "jmp main
    .org 4 * 17
    inc r20
    ldi r16, 1
    sts 0x687, r16
    reti
    .org 4 * 30
    main: lds r16, 0x1C
    sts 0x50, r16
    sei
    sleep
    rjmp .-2"
);

/// The chip of [`SLEEPS`] in the mode `mode`.
fn sleeper(mode: u8, ctrla: u8) -> Bench {
    let mut mcu = Bench::new(SLEEPS);
    mcu.pin(POSITIVE, volts(2.0));
    mcu.pin(NEGATIVE, volts(2.5));
    set(&mut mcu, &[(PORTA_DIR, 1 << 5), (0x1C, mode << 1 | 1), (INTCTRL, CMP)]);
    mcu.put(CTRLA, ctrla | OUTEN | ENABLE).unwrap();
    mcu.run_for(50);
    assert!(mcu.sleeps());
    mcu
}

/// Section 29.3.5: in idle mode the comparator "will continue to operate as
/// normal".
#[test]
fn a_change_wakes_the_chip_from_idle_mode() {
    let mut mcu = sleeper(0, 0);
    mcu.pin(POSITIVE, volts(3.0));
    mcu.run_for(50);
    assert!(!mcu.sleeps());
    assert_eq!(mcu.r(20), 1);
}

/// Section 29.3.5: in standby mode it needs RUNSTDBY, and its status is not
/// updated if nothing requests the clock. In power-down mode it is off.
#[test]
fn the_output_alone_works_in_standby_mode() {
    for (mode, ctrla, level) in
        [(1, RUNSTDBY, Level::High), (1, 0, Level::Low), (2, RUNSTDBY, Level::Low)]
    {
        let mut mcu = sleeper(mode, ctrla);
        mcu.pin(POSITIVE, volts(3.0));
        mcu.run_for(50);
        assert!(mcu.sleeps());
        assert_eq!(mcu.level(OUT), level);
        mcu.sim.allow(FindingKind::SetupTime);
        assert_eq!(mcu.get(STATUS), 0);
    }
}

/// Section 29.3.5: a TCB with RUNSTDBY keeps the clock on, and with it the
/// status.
#[test]
fn the_interrupt_wakes_the_chip_while_another_peripheral_keeps_the_clock() {
    let mut mcu = Bench::new(SLEEPS);
    mcu.pin(POSITIVE, volts(2.0));
    mcu.pin(NEGATIVE, volts(2.5));
    set(&mut mcu, &[(0x1C, 3), (INTCTRL, CMP), (CTRLA, RUNSTDBY | ENABLE)]);
    mcu.put(TCB0_CTRLA, 1 << 6 | 1).unwrap();
    mcu.run_for(50);
    assert!(mcu.sleeps());
    mcu.pin(POSITIVE, volts(3.0));
    mcu.run_for(50);
    assert!(!mcu.sleeps());
    assert_eq!(mcu.r(20), 1);
}
