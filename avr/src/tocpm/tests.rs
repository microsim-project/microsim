//! The multiplexer on the ATtiny841, against doc8495H.

use microsim_core::Fault;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;

use super::*;
use crate::asm::Asm;
use crate::chip::{Standalone, Stop};
use crate::device::Device;
use crate::testing::{Board, build_for, in_peripheral, in_u1};
use crate::{attiny84a, attiny841};

const ACSR0A: u16 = 0x2A;
const DDRB: u16 = 0x37;
const DDRA: u16 = 0x3A;
const OCR1B: u16 = 0x48;
const OCR1A: u16 = 0x4A;
const TCCR1B: u16 = 0x4E;
const TCCR1A: u16 = 0x4F;
const TCCR0A: u16 = 0x50;
const TCCR0B: u16 = 0x53;
const OCR0A: u16 = 0x56;
const OCR0B: u16 = 0x5C;
const UCSR0C: u16 = 0x84;
const UCSR0B: u16 = 0x85;
const UCSR1C: u16 = 0x94;
const UCSR1B: u16 = 0x95;
const REMAP: u16 = 0x65;
const SPCR: u16 = 0xB2;
const OCR2B: u16 = 0xC2;
const OCR2A: u16 = 0xC4;
const TCCR2B: u16 = 0xC9;
const TCCR2A: u16 = 0xCA;

/// COMnA and COMnB of 01, with which OCnA and OCnB toggle on their compare
/// matches (tables 11-2, 11-5 and 12-2).
const TOGGLE: u8 = 1 << 6 | 1 << 4;
const TXEN: u8 = 1 << 3;
/// UMSEL of 01, a synchronous USART.
const SYNCHRONOUS: u8 = 1 << 6;
/// SPE and MSTR.
const MASTER: u8 = 1 << 6 | 1 << 4;

/// The pins of TOCC0 to TOCC7, tables 10-3 and 10-5.
const PINS: [&str; CHANNELS] = ["PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB2"];

fn board(device: &'static Device) -> Board {
    Board::new(device).unprogram("CKDIV8").skip_start_up()
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value)).unwrap();
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

/// A chip that runs NOPs, with every pin of the multiplexer an output that
/// PORTx has low.
fn idle() -> Standalone {
    let mut mcu = build_for(board(attiny841::device()), |a: &mut Asm| {
        a.nop().rjmp(0);
    });
    set(&mut mcu, DDRA, 0xFE);
    set(&mut mcu, DDRB, 1 << 2);
    mcu
}

/// One whose timers count to a TOP of their own in OCRnA, so that OCnA and OCnB
/// toggle every 10 cycles for Timer/Counter0, 20 for 1 and 30 for 2. OCnB does
/// so 5 cycles before OCnA.
fn toggling() -> Standalone {
    let mut mcu = idle();
    for (ocra, ocrb, top) in [(OCR0A, OCR0B, 9), (OCR1A, OCR1B, 19), (OCR2A, OCR2B, 29)] {
        set(&mut mcu, ocra, top);
        set(&mut mcu, ocrb, top - 5);
    }
    set(&mut mcu, TCCR0A, TOGGLE | 1 << 1);
    set(&mut mcu, TCCR0B, 1);
    for (tccra, tccrb) in [(TCCR1A, TCCR1B), (TCCR2A, TCCR2B)] {
        set(&mut mcu, tccra, TOGGLE);
        set(&mut mcu, tccrb, 1 << 3 | 1);
    }
    mcu
}

fn run_for(mcu: &mut Standalone, cycles: u64) -> Result<Stop, Fault> {
    mcu.advance_to(mcu.time_of_cycle(mcu.cycles() + cycles))
}

/// When the pin of `name` last changed, and the time between its last two
/// changes.
fn last_toggle(mcu: &Standalone, name: &str) -> (Time, Time) {
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    let [.., (before, a), (at, b)] = history[..] else { panic!("{name} does not toggle") };
    assert_ne!(a, b);
    (at, at - before)
}

fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

/// Sections 12.12.4 and 12.12.5: every bit is R/W and starts as 0.
#[test]
fn the_registers_keep_what_is_written() {
    let mut mcu = idle();
    for (register, value) in [(TOCPMCOE, 0xA5), (TOCPMSA0, 0x3C), (TOCPMSA1, 0x96)] {
        assert_eq!(get(&mut mcu, register), 0);
        // Without outputs, none of which has a compare output.
        set(&mut mcu, DDRA, 0);
        set(&mut mcu, DDRB, 0);
        set(&mut mcu, register, value);
        assert_eq!(get(&mut mcu, register), value);
    }
}

/// Table 12-7: TOCCnS of 00 selects Timer/Counter0, 01 Timer/Counter1, and 1X
/// Timer/Counter2: "the even numbered TOCCn pins" have OCnB, "the odd numbered"
/// ones OCnA.
#[test]
fn toccns_selects_the_timer_of_each_pin() {
    for (select0, select1) in [(0xE4, 0x1B), (0x1B, 0xE4), (0x4E, 0xB1), (0xB1, 0x4E)] {
        let mut mcu = toggling();
        set(&mut mcu, TOCPMSA0, select0);
        set(&mut mcu, TOCPMSA1, select1);
        set(&mut mcu, TOCPMCOE, 0xFF);
        assert_eq!(run_for(&mut mcu, 500), Ok(Stop::Deadline));
        let cycles = |n| mcu.time_of_cycle(n) - mcu.time_of_cycle(0);
        // When OCnA of each timer last toggled, by the pins that have it.
        let mut toggled = [None; 3];
        for channel in (0..CHANNELS).rev() {
            let select = u16::from_le_bytes([select0, select1]) >> (2 * channel) & 0b11;
            let (at, half) = last_toggle(&mcu, PINS[channel]);
            let timer = usize::from(select).min(2);
            assert_eq!(half, cycles([10, 20, 30][timer]), "TOCC{channel} with {select:02b}");
            // OCnB is ahead of OCnA by 5 cycles, on either side of the end.
            let phase = if channel % 2 == 0 { at + cycles(5) } else { at };
            let first = *toggled[timer].get_or_insert(phase);
            let apart = first.max(phase) - first.min(phase);
            assert!(apart == Time::ZERO || apart == half, "TOCC{channel} with {select:02b}");
        }
    }
}

/// Section 12.12.5: "These bits enable the selected output compare channel on
/// the corresponding TOCCn pin". The others are the port's.
#[test]
fn toccnoe_enables_each_pin_alone() {
    for (channel, name) in PINS.into_iter().enumerate() {
        let mut mcu = toggling();
        set(&mut mcu, TOCPMCOE, 1 << channel);
        run_for(&mut mcu, 100).unwrap();
        for (n, pin) in PINS.iter().enumerate() {
            let changes = mcu.nets().history(mcu.pad(pin).unwrap()).len();
            assert_eq!(changes > 5, n == channel, "{pin} with TOCC{channel}OE");
        }
        // And PORTx has the pin again once the bit is clear.
        set(&mut mcu, TOCPMCOE, 0);
        run_for(&mut mcu, 2).unwrap();
        assert_eq!(level(&mcu, name), Level::Low);
        let at = last_toggle(&mcu, name).0;
        run_for(&mut mcu, 100).unwrap();
        assert_eq!(last_toggle(&mcu, name).0, at);
    }
}

/// Table 10-4 has TOCCnOE override the port's value and not its direction.
#[test]
fn an_enabled_pin_is_an_output_only_with_ddrx_set() {
    let mut mcu = toggling();
    set(&mut mcu, DDRA, 0);
    run_for(&mut mcu, 2).unwrap();
    set(&mut mcu, TOCPMCOE, 0x7F);
    run_for(&mut mcu, 100).unwrap();
    for pin in &PINS[..7] {
        assert_eq!(level(&mcu, pin), Level::Floating, "{pin}");
    }
    set(&mut mcu, DDRA, 0xFE);
    run_for(&mut mcu, 100).unwrap();
    for pin in &PINS[..7] {
        last_toggle(&mcu, pin);
    }
}

/// Section 12.12.5 enables the channel "regardless if the output compare mode
/// is selected, or not", which is not modelled: table 11-2 has OC0A
/// disconnected then.
#[test]
fn an_enabled_pin_without_a_compare_output_faults() {
    let mut mcu = idle();
    set(&mut mcu, DDRA, 0);
    set(&mut mcu, TOCPMCOE, 1 << 1);
    assert_eq!(run_for(&mut mcu, 10), Ok(Stop::Deadline));
    set(&mut mcu, DDRA, 1 << 2);
    let what = "a pin with TOCCnOE set in TOCPMCOE while COMnx of its compare output is 0";
    let fault = in_peripheral("TOCPM", PeripheralFault::Undefined { what });
    assert_eq!(run_for(&mut mcu, 10), Err(in_u1(attiny841::PART, fault)));
}

/// Figure 12-14 has OCnx change on the clock after the compare match, and the
/// multiplexer has no clock of its own: PB2 of the ATtiny84A, which is OC0A
/// itself, changes in the same cycles.
#[test]
fn the_multiplexer_adds_no_delay() {
    let changes = |device: &'static Device, has_multiplexer: bool| {
        let mut mcu = build_for(board(device), |a| {
            let mut store = |addr: u16, value: u8| {
                a.ldi(16, value).sts(addr, 16);
            };
            store(DDRB, 1 << 2);
            store(OCR0A, 9);
            store(TCCR0A, TOGGLE | 1 << 1);
            store(TCCR0B, 1);
            if has_multiplexer {
                store(TOCPMCOE, 1 << 7);
            } else {
                a.nop().nop().nop();
            }
            a.nop();
            let done = a.here();
            a.nop().rjmp(done);
        });
        assert_eq!(run_for(&mut mcu, 200), Ok(Stop::Deadline));
        let changes = mcu.nets().history(mcu.pad("PB2").unwrap()).to_vec();
        // From the first compare match on.
        Vec::from_iter(changes.into_iter().filter(|&(at, _)| at > mcu.time_of_cycle(15)))
    };
    let direct = changes(attiny84a::device(), false);
    assert!(direct.len() > 15);
    assert_eq!(changes(attiny841::device(), true), direct);
}

/// Whether each of `channels` follows its compare output once it is enabled, on
/// a chip whose other peripherals `setup` has on their pins.
fn has_its_pins(channels: &[usize], setup: impl FnOnce(&mut Standalone)) -> bool {
    let mut mcu = toggling();
    setup(&mut mcu);
    run_for(&mut mcu, 100).unwrap();
    channels.iter().all(|&channel| {
        let changes = |mcu: &Standalone| mcu.nets().history(mcu.pad(PINS[channel]).unwrap()).len();
        let before = changes(&mcu);
        set(&mut mcu, TOCPMCOE, 1 << channel);
        run_for(&mut mcu, 100).unwrap();
        changes(&mcu) >= before + 9
    })
}

/// Table 10-4: PVOV of PA1, PA3, PA5, PA6 and PA7 has the compare output before
/// TXD and XCK, and that of PA4 and PA6 before the SPI's outputs.
#[test]
fn a_compare_output_comes_before_the_usarts_and_the_spi() {
    assert!(has_its_pins(&[0, 2, 4], |mcu| {
        set(mcu, UCSR0C, SYNCHRONOUS);
        set(mcu, UCSR0B, TXEN);
        set(mcu, UCSR1B, TXEN);
    }));
    assert!(has_its_pins(&[6], |mcu| {
        set(mcu, REMAP, 0b01);
        set(mcu, UCSR0B, TXEN);
    }));
    // An SS that is an output does not make the master a slave.
    assert!(has_its_pins(&[3, 5], |mcu| set(mcu, SPCR, MASTER)));
}

/// Table 10-4: TXEN0 makes PA1 an output whatever DDRA has, also while TOCC0
/// has its value.
#[test]
fn a_compare_output_on_txd_needs_no_ddrx() {
    let mut mcu = toggling();
    set(&mut mcu, DDRA, 0);
    set(&mut mcu, UCSR0B, TXEN);
    run_for(&mut mcu, 5).unwrap();
    assert_eq!(level(&mcu, "PA1"), Level::High);
    set(&mut mcu, TOCPMCOE, 1);
    run_for(&mut mcu, 100).unwrap();
    let toggle = last_toggle(&mcu, "PA1").1;
    assert_eq!(toggle, mcu.time_of_cycle(10) - mcu.time_of_cycle(0));
}

/// Table 10-4: PVOV of PA1 and PA6 has TXD0 and XCK1 before the SPI's MOSI, and
/// that of PA3 XCK0 before SCK.
#[test]
fn the_usarts_come_before_the_spi() {
    let mut mcu = idle();
    // MOSI has no known level before the first byte, which the comparator on
    // PA1 would read: ACD of ACSR0A.
    set(&mut mcu, ACSR0A, 1 << 7);
    set(&mut mcu, REMAP, 0b10);
    set(&mut mcu, SPCR, MASTER | 1 << 3);
    run_for(&mut mcu, 5).unwrap();
    // SCK on PA3 idles high.
    assert_eq!(level(&mcu, "PA3"), Level::High);
    set(&mut mcu, UCSR0B, TXEN);
    run_for(&mut mcu, 5).unwrap();
    assert_eq!(level(&mcu, "PA1"), Level::High);
    set(&mut mcu, UCSR0C, SYNCHRONOUS);
    // A byte takes 16 cycles with UBRR0 0, in which XCK toggles every cycle.
    run_for(&mut mcu, 40).unwrap();
    let (_, half) = last_toggle(&mcu, "PA3");
    assert_eq!(half, mcu.time_of_cycle(1) - mcu.time_of_cycle(0));

    let mut mcu = idle();
    set(&mut mcu, SPCR, MASTER);
    set(&mut mcu, UCSR1C, SYNCHRONOUS);
    set(&mut mcu, UCSR1B, TXEN);
    run_for(&mut mcu, 40).unwrap();
    let (_, half) = last_toggle(&mcu, "PA6");
    assert_eq!(half, mcu.time_of_cycle(1) - mcu.time_of_cycle(0));
}
