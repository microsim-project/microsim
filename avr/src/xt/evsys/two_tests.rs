//! What the event system of an ATtiny1627 passes on, seen at its event outputs
//! and by TCA0. Section numbers are DS40002234B's.

use microsim_asm::avr_asm;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High, Low};
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, PeripheralFault};

use crate::attiny1624;
use crate::xt::chip::Config;
use crate::xt::testing::{Bench, SLEEPER, assert_fault, volts};

const SWEVENTA: u32 = 0x180;
const CHANNEL0: u32 = 0x190;
/// The registers of the users, by the numbers of section 15.5.3 that
/// DS80000902F section 3.1.1 corrects.
const USERS: u32 = 0x1A0;
const ADC0_START: u32 = USERS + 0x08;
const EVOUTA: u32 = USERS + 0x09;
const EVOUTB: u32 = USERS + 0x0A;
const EVOUTC: u32 = USERS + 0x0B;
const USART0_IRDA: u32 = USERS + 0x0C;
const USART1_IRDA: u32 = USERS + 0x0D;
const TCA0_CNTA: u32 = USERS + 0x0E;

const EVSYSROUTEA: u32 = 0x5E0;
const PORTA_DIR: u32 = 0x400;
const PORTB_DIR: u32 = 0x420;
const PORTC_DIR: u32 = 0x440;
/// From DIR to OUT.
const OUT: u32 = 4;

const CCL: u32 = 0x1C0;
const AC0: u32 = 0x680;
const RTC_CTRLA: u32 = 0x140;
const RTC_PER: u32 = 0x14A;
const RTC_CMP: u32 = 0x14C;
const PITCTRLA: u32 = 0x150;
const USART0: u32 = 0x800;
const USART1: u32 = 0x820;
const SPI0: u32 = 0x8C0;
const TCA0: u32 = 0xA00;
const TCA_CNT: u32 = 0xA20;
const TCB0: u32 = 0xA80;
const TCB1: u32 = 0xA90;

const PA1: u8 = 0x41;

const IDLE: &[u8] = avr_asm!(mcu = "attiny1627", "rjmp .-2");

/// An idle chip with the event outputs A to C as outputs.
fn bench() -> Bench {
    let mut mcu = Bench::two(IDLE);
    mcu.pin("PA1", Low);
    mcu.run_for(10);
    mcu.set(&[(PORTA_DIR, 1 << 2), (PORTB_DIR, 1 << 2), (PORTC_DIR, 1 << 2)]);
    mcu
}

/// `time` in cycles of CLK_RTC at 32.768 kHz.
fn clocks(time: Time) -> u64 {
    (time.as_ps() as f64 * 32_768.0 / 1e12).round() as u64
}

/// Section 15.5.2: each channel has the pins of two ports.
#[test]
fn each_channel_has_the_pins_of_two_ports() {
    for channel in 0..6 {
        let ports = [['A', 'B'], ['C', 'A'], ['B', 'C']][channel as usize / 2];
        for (first, port) in [0x40, 0x48].into_iter().zip(ports) {
            let last = if port == 'C' { 5 } else { 7 };
            // PA0 is the UPDI pin, and PA2 and PC2 have the outputs.
            for bit in (0..=last).filter(|bit| !(port != 'B' && bit % 2 == 0)) {
                let pin = format!("P{port}{bit}");
                let mut mcu = Bench::two(IDLE);
                mcu.pin(&pin, Low);
                mcu.set(&[(PORTA_DIR, 1 << 2), (CHANNEL0 + channel, first + bit)]);
                mcu.put(EVOUTA, channel as u8 + 1).unwrap();
                mcu.run_for(2);
                assert_eq!(mcu.level("PA2"), Level::Low, "{channel} {pin}");
                mcu.pin(&pin, High);
                mcu.run_for(1);
                assert_eq!(mcu.level("PA2"), Level::High, "{channel} {pin}");
            }
        }
    }
}

/// Section 15.3.2.5: an asynchronous user has the event as the generator gives
/// it, and table 15-2 has EVOUTx use it directly.
#[test]
fn an_event_output_has_a_pin_at_once() {
    let mut mcu = bench();
    mcu.set(&[(CHANNEL0, PA1), (EVOUTA, 1), (EVOUTB, 1), (EVOUTC, 1)]);
    let start = mcu.time_of_cycle(mcu.cycles() + 10);
    let changes = [(70, High), (110, Low), (1000, High)];
    let changes = changes.map(|(ns, drive)| (start + Time::from_ns(ns), drive));
    for (time, drive) in changes {
        mcu.pin_from("PA1", drive, time);
    }
    mcu.run_for(40);
    for output in ["PA2", "PB2", "PC2"] {
        let history = mcu.nets().history(mcu.pad(output).unwrap());
        let last = history[history.len() - 3..].iter();
        let last = last.map(|&(time, level)| (time, level.bit().unwrap()));
        assert!(last.eq(changes.map(|(time, drive)| (time, drive == High))), "{output}");
    }
}

/// Section 15.3.2.5: "synchronization will delay the event by two to three
/// clock cycles", depending on when it occurs, for a user that takes the
/// synchronous part of the channel, which is taken to be the time until TCA0
/// has counted it.
#[test]
fn a_synchronous_user_acts_two_to_three_cycles_after_a_pin() {
    // At an edge, which does not see it yet, and a little before one.
    for (before, cycles) in [(0, 3), (100, 2)] {
        let mut mcu = Bench::two(SLEEPER);
        mcu.pin("PA1", Low);
        mcu.set(&[(CHANNEL0, PA1), (TCA0_CNTA, 1), (TCA0 + 9, 1), (TCA0, 1)]);
        mcu.run_for(20);
        let start = mcu.cycles() + 10;
        let time = mcu.time_of_cycle(start) - Time::from_ns(before);
        mcu.pin_from("PA1", High, time);
        mcu.run_to(start + cycles - 1);
        assert_eq!(mcu.get(TCA_CNT), 0, "{before} ns before an edge");
        mcu.run_to(start + cycles);
        assert_eq!(mcu.get(TCA_CNT), 1, "{before} ns before an edge");
    }
}

/// Section 15.3.2.6: an event of software inverts its channel for a cycle.
/// Section 15.5.1: each of them has a bit.
#[test]
fn a_software_event_inverts_its_channel_for_a_cycle() {
    for channel in 0..6 {
        for level in [Level::Low, Level::High] {
            let mut mcu = bench();
            if level == Level::High {
                mcu.set(&[(CCL + 0x0B, 0xFF), (CCL + 8, 1), (CCL, 1)]);
                mcu.put(CHANNEL0 + channel, 0x10).unwrap();
            }
            mcu.put(EVOUTA, channel as u8 + 1).unwrap();
            mcu.run_for(10);
            let start = mcu.cycles();
            mcu.put(SWEVENTA, !(1 << channel)).unwrap();
            mcu.run_to(start + 10);
            assert_eq!(mcu.edges_after("PA2", start), []);
            mcu.put(SWEVENTA, 1 << channel).unwrap();
            assert_eq!(mcu.get(SWEVENTA), 0);
            mcu.run_to(start + 20);
            let edges = mcu.edges_after("PA2", start);
            assert_eq!(edges.len(), 2, "{channel}");
            assert_eq!((edges[1] - edges[0], mcu.level("PA2")), (1, level));
        }
    }
}

/// Section 15.5.2: the timers, whose events last a cycle each (table 15-1).
#[test]
fn the_timers_generate_events() {
    let period = |base: u32| [(base + 0xC, 9), (base + 0xD, 0), (base, 1)];
    // From just below MAX.
    let wrap = |base: u32| {
        [(base + 0xC, 0xFF), (base + 0xA, 0xF8), (base + 0xB, 0xFF), (base, 1)].to_vec()
    };
    let normal = |compare: u32| {
        vec![(TCA0 + 0x26, 9), (TCA0 + 0x27, 0), (compare, 4), (compare + 1, 0), (TCA0, 1)]
    };
    let split = vec![(TCA0 + 3, 1), (TCA0 + 0x26, 99), (TCA0 + 0x27, 9), (TCA0, 1)];
    for (value, setup, times) in [
        (0x80, normal(TCA0 + 0x28), [10, 11, 20, 21].as_slice()),
        (0x81, split, &[1, 2, 11, 12, 21, 22]),
        (0x84, normal(TCA0 + 0x28), &[5, 6, 15, 16]),
        (0x85, normal(TCA0 + 0x2A), &[5, 6, 15, 16]),
        (0x86, normal(TCA0 + 0x2C), &[5, 6, 15, 16]),
        (0xA0, period(TCB0).to_vec(), &[10, 11, 20, 21]),
        (0xA1, wrap(TCB0), &[8, 9]),
        (0xA2, period(TCB1).to_vec(), &[10, 11, 20, 21]),
        (0xA3, wrap(TCB1), &[8, 9]),
    ] {
        let mut mcu = bench();
        mcu.set(&[(CHANNEL0 + 3, value), (EVOUTA, 4)]);
        mcu.set(&setup);
        let start = mcu.cycles();
        mcu.run_for(24);
        assert_eq!(mcu.edges_after("PA2", start), times, "{value:#x}");
    }
}

/// Section 15.5.2: the output of each LUT, and of the comparator, which
/// compares 3 V with 2 V here.
#[test]
fn the_logic_and_the_comparator_generate_events() {
    for lut in 0..4 {
        let mut mcu = bench();
        mcu.set(&[(CHANNEL0 + 5, 0x10 + lut as u8), (EVOUTA, 6)]);
        mcu.set(&[(CCL + 0x0B + 4 * lut, 0xFF), (CCL + 8 + 4 * lut, 1)]);
        mcu.run_for(2);
        assert_eq!(mcu.level("PA2"), Level::Low, "LUT{lut}");
        mcu.put(CCL, 1).unwrap();
        mcu.run_for(2);
        assert_eq!(mcu.level("PA2"), Level::High, "LUT{lut}");
    }
    let mut mcu = bench();
    mcu.volts_set(5.0);
    mcu.pin("PA7", volts(3.0));
    mcu.pin("PA6", volts(2.0));
    mcu.set(&[(CHANNEL0, 0x20), (EVOUTA, 1), (AC0, 1)]);
    mcu.run_for(30);
    assert_eq!(mcu.level("PA2"), Level::High);
}

/// Section 15.5.2: the clocks that the USARTs and the SPI give as masters.
/// Table 15-1 has them as levels.
#[test]
fn the_clocks_of_the_serial_interfaces_are_events() {
    // XCK of USART0 is on PB1 and that of USART1 on PA3, like SCK.
    for (value, pin, dir, setup) in [
        (
            0x60,
            "PB1",
            PORTB_DIR,
            [
                (USART0 + 7, 0xC0),
                (USART0 + 8, 0x80),
                (USART0 + 9, 0),
                (USART0 + 6, 0x40),
                (USART0 + 2, 0x55),
            ],
        ),
        (
            0x61,
            "PA3",
            PORTA_DIR,
            [
                (USART1 + 7, 0xC0),
                (USART1 + 8, 0x80),
                (USART1 + 9, 0),
                (USART1 + 6, 0x40),
                (USART1 + 2, 0x55),
            ],
        ),
        (
            0x68,
            "PA3",
            PORTA_DIR,
            [(SPI0 + 1, 0x04), (SPI0, 0x21), (SPI0 + 4, 0x55), (SPI0 + 3, 0), (SPI0 + 3, 0)],
        ),
    ] {
        let mut mcu = Bench::two(IDLE);
        mcu.pin("PA2", Low);
        mcu.set(&[(PORTC_DIR, 1 << 2), (dir, 1 << 1 | 1 << 3)]);
        mcu.run_for(2);
        let start = mcu.cycles();
        mcu.set(&[(CHANNEL0, value), (EVOUTC, 1)]);
        mcu.set(&setup);
        mcu.run_for(400);
        let clock = mcu.edges_after(pin, start);
        assert!(clock.len() >= 16, "{value:#x}: {clock:?}");
        assert_eq!(mcu.edges_after("PC2", start), clock, "{value:#x}");
    }
}

/// Section 15.5.2: the channels with even numbers have the lower frequencies
/// of the PIT, and those with odd ones the higher.
#[test]
fn the_pit_has_four_frequencies_on_each_channel() {
    for (channel, value, cycles) in [
        (0, 0x08, 8192),
        (2, 0x09, 4096),
        (4, 0x0A, 2048),
        (0, 0x0B, 1024),
        (1, 0x08, 512),
        (3, 0x09, 256),
        (5, 0x0A, 128),
        (1, 0x0B, 64),
    ] {
        let mut mcu = bench();
        mcu.set(&[(CHANNEL0 + channel, value), (EVOUTA, channel as u8 + 1), (PITCTRLA, 1)]);
        let from = mcu.nets().history(mcu.pad("PA2").unwrap()).len();
        let time = Time::from_ns(3 * cycles * 1_000_000_000 / 32_768);
        let end = mcu.time_of_cycle(mcu.cycles()) + time;
        assert!(mcu.advance_to(end).is_ok());
        let history = mcu.nets().history(mcu.pad("PA2").unwrap());
        let rises: Vec<_> =
            history[from..].iter().filter(|(_, level)| *level == Level::High).collect();
        assert_eq!(clocks(rises[1].0 - rises[0].0), cycles, "{channel} {value:#x}");
    }
}

/// Section 15.5.2: OVF and CMP of the RTC. Table 15-1: they last a cycle of
/// CLK_RTC.
#[test]
fn the_rtc_generates_events() {
    for value in [0x06, 0x07] {
        let mut mcu = bench();
        mcu.put_word(RTC_PER, 7);
        mcu.put_word(RTC_CMP, 3);
        mcu.set(&[(CHANNEL0, value), (EVOUTA, 1), (RTC_CTRLA, 1)]);
        mcu.run_for(4_000);
        let history = mcu.nets().history(mcu.pad("PA2").unwrap());
        let changes: Vec<_> =
            history.iter().skip_while(|(_, level)| *level != Level::High).collect();
        let since = |at: usize| clocks(changes[at].0 - changes[0].0);
        assert_eq!((since(1), since(2)), (1, 8), "{value:#x}");
    }
}

/// An event output takes its pin from OUT with the channel alone, as no
/// register of PORTMUX enables it. Section 16.3.1: that moves two of them.
#[test]
fn an_event_output_is_on_one_of_two_pins() {
    for (user, bit, dir, pins) in
        [(EVOUTA, 0, PORTA_DIR, ["PA2", "PA7"]), (EVOUTB, 1, PORTB_DIR, ["PB2", "PB7"])]
    {
        let mut mcu = bench();
        let high = [1 << 2, 1 << 7];
        mcu.set(&[(dir, high[0] | high[1]), (dir + OUT, high[0] | high[1])]);
        mcu.run_for(2);
        let levels = |mcu: &Bench| pins.map(|pin| mcu.level(pin) == Level::High);
        assert_eq!(levels(&mcu), [true, true]);
        mcu.set(&[(CHANNEL0, PA1), (user, 1)]);
        mcu.run_for(2);
        assert_eq!(levels(&mcu), [false, true]);
        mcu.put(EVSYSROUTEA, 1 << bit).unwrap();
        mcu.run_for(2);
        assert_eq!(levels(&mcu), [true, false]);
        mcu.put(user, 0).unwrap();
        mcu.run_for(2);
        assert_eq!(levels(&mcu), [true, true]);
    }
}

/// Table 12-3 and section 15.3.3: an asynchronous user has an asynchronous
/// event without a clock.
#[test]
fn an_asynchronous_event_passes_in_power_down_mode() {
    let program = avr_asm!(mcu = "attiny1627", "ldi r16, 5\n sts 0x50, r16\n sleep\n rjmp .-2");
    let mut mcu = Bench::two(program);
    mcu.pin("PA1", Low);
    mcu.set(&[(PORTA_DIR, 1 << 2), (CHANNEL0, PA1), (EVOUTA, 1)]);
    mcu.run_for(500);
    assert!(mcu.sleeps());
    mcu.pin("PA1", High);
    mcu.run_for(1);
    assert_eq!(mcu.level("PA2"), Level::High);
}

/// Section 15.5.2: what the table does not have is reserved. The ATtiny1627 has
/// no PC6 and PC7 (table 3-1). The events of UPDI and of the ADC have no
/// model.
#[test]
fn other_generators_fault() {
    for channel in 0..6 {
        for value in 0..=0xFF {
            let text = match value {
                0x01 => Some("the event of UPDI"),
                0x24..=0x26 => Some("an event of the ADC"),
                0x46 | 0x47 if channel / 2 == 1 => Some("package"),
                0x4E | 0x4F if channel / 2 == 2 => Some("package"),
                0x00
                | 0x06..=0x0B
                | 0x10..=0x13
                | 0x20
                | 0x40..=0x4F
                | 0x60
                | 0x61
                | 0x68
                | 0x80
                | 0x81
                | 0x84..=0x86
                | 0xA0..=0xA3 => None,
                _ => Some("a reserved event generator"),
            };
            let mut mcu = Bench::two(IDLE);
            for (port, pins) in [('A', 1..8), ('B', 0..8), ('C', 0..6)] {
                pins.for_each(|bit| mcu.pin(&format!("P{port}{bit}"), Low));
            }
            match (mcu.put(CHANNEL0 + channel, value), text) {
                (Ok(()), None) => assert_eq!(mcu.get(CHANNEL0 + channel), value),
                (Err(fault), Some(text)) => assert_fault(&fault, "EVSYS", text),
                (result, _) => panic!("{channel} {value:#x}: {result:?}"),
            }
        }
    }
}

/// Table 3-1: the ATtiny1624 has PB0 to PB3 and no port C.
#[test]
fn a_smaller_package_has_fewer_pins_as_events() {
    let bench = || Bench::with(Config::new(attiny1624::device()).skip_start_up(), IDLE);
    for (channel, value) in [(0, 0x4C), (2, 0x40), (4, 0x48)] {
        assert_fault(&bench().put(CHANNEL0 + channel, value).unwrap_err(), "EVSYS", "package");
    }
}

/// Section 15.5.3: a user has one of the six channels. Those of the ADC and of
/// the IrDA mode of the USARTs do not take events yet.
#[test]
fn a_user_has_one_of_six_channels() {
    for user in USERS..USERS + 20 {
        for channel in 0..=7 {
            let mut mcu = Bench::two(IDLE);
            let result = mcu.put(user, channel);
            let is_unmodelled = [ADC0_START, USART0_IRDA, USART1_IRDA].contains(&user);
            if channel == 7 {
                assert_fault(&result.unwrap_err(), "EVSYS", "a reserved event channel of a user");
            } else if is_unmodelled && channel != 0 {
                assert_fault(&result.unwrap_err(), "EVSYS", "does not take them yet");
            } else {
                assert_eq!(result, Ok(()));
                assert_eq!(mcu.get(user), channel);
            }
        }
    }
}

/// Section 15.4: what is between the registers is reserved.
#[test]
fn the_other_addresses_fault() {
    for addr in [0x181, 0x18F, 0x196, 0x19F] {
        let result = Bench::two(IDLE).put(addr, 0);
        let Err(ComponentFault::Peripheral { fault, .. }) = result else { panic!("{addr:#x}") };
        assert_eq!(fault, PeripheralFault::BadDataAddress { addr });
    }
}

/// Section 15.5.2, note 2: the event of a pin is low while its input is
/// disabled, and section 17.5.16 has INVEN invert it.
#[test]
fn the_port_inverts_or_disables_the_event_of_a_pin() {
    let mut mcu = bench();
    mcu.set(&[(CHANNEL0, PA1), (EVOUTA, 1)]);
    for (pinctrl, drive, level) in [
        (0x00, High, Level::High),
        (0x80, High, Level::Low),
        (0x80, Low, Level::High),
        (0x04, High, Level::Low),
    ] {
        mcu.put(PORTA_DIR + 0x11, pinctrl).unwrap();
        mcu.pin("PA1", drive);
        mcu.run_for(4);
        assert_eq!(mcu.level("PA2"), level, "{pinctrl:#x} {drive:?}");
    }
}
