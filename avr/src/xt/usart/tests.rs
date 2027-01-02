//! What the USART of an ATtiny1614 sends and receives. The test bench writes
//! its registers, as the program would. Section numbers are DS40002204A's.

#![expect(
    clippy::unusual_byte_groupings,
    reason = "the bits of a frame are grouped by what they are"
)]

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::finding::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Drive::{self, High, HighZ, Low};
use microsim_core::sim::net::Level;

use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, assert_fault, config, of_u1};

const RXDATAL: u32 = 0x800;
const RXDATAH: u32 = 0x801;
const TXDATAL: u32 = 0x802;
const TXDATAH: u32 = 0x803;
const STATUS: u32 = 0x804;
const CTRLA: u32 = 0x805;
const CTRLB: u32 = 0x806;
const CTRLC: u32 = 0x807;
const BAUD: u32 = 0x808;

const PORTMUX_CTRLB: u32 = 0x201;
const PORTA_DIR: u32 = 0x400;
const PORTB_DIR: u32 = 0x420;
const PORTB_IN: u32 = 0x428;
/// PINnCTRL of PB0 to PB3.
const PORTB_PINCTRL: u32 = 0x430;
const INVEN: u8 = 1 << 7;
const PULLUPEN: u8 = 1 << 3;

const RXEN: u8 = 1 << 7;
const TXEN: u8 = 1 << 6;
const SFDEN: u8 = 1 << 4;
const ODME: u8 = 1 << 3;
const CLK2X: u8 = 1 << 1;
const MPCM: u8 = 1 << 0;

const SYNCHRONOUS: u8 = 1 << 6;
const MASTER_SPI: u8 = 3 << 6;

/// The pins by default: table 5-1.
const XDIR: &str = "PB0";
const XCK: &str = "PB1";
const TXD: &str = "PB2";
const RXD: &str = "PB3";

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

fn write(mcu: &mut Bench, writes: &[(u32, u8)]) {
    for &(addr, value) in writes {
        mcu.put(addr, value).unwrap();
    }
}

/// An idle chip with a USART at a baud rate setting of `baud` that CTRLB and
/// CTRLC say to have `ctrlb` and `ctrlc`, all of its outputs on, and RXD high.
fn bench(baud: u16, ctrlb: u8, ctrlc: u8) -> Bench {
    set_up(Bench::new(IDLE), baud, ctrlb, ctrlc)
}

fn set_up(mut mcu: Bench, baud: u16, ctrlb: u8, ctrlc: u8) -> Bench {
    mcu.run_for(10);
    mcu.pin(RXD, High);
    mcu.run_for(10);
    let [low, high] = baud.to_le_bytes();
    write(&mut mcu, &[(PORTB_DIR, 7), (0x424, 4), (BAUD, low), (BAUD + 1, high), (CTRLC, ctrlc)]);
    mcu.put(CTRLB, ctrlb).unwrap();
    mcu.run_for(10);
    mcu
}

/// The cycles between the changes of `pin` since the cycle `from`.
fn gaps(mcu: &Bench, pin: &str, from: u64) -> Vec<u64> {
    let edges: Vec<u64> = mcu.edges(pin).into_iter().filter(|&edge| edge >= from).collect();
    edges.windows(2).map(|pair| pair[1] - pair[0]).collect()
}

/// Whether `pin` was high in the middle of each of `count` bits of `bit` cycles
/// from the cycle `start` on, the first one lowest.
fn bits(mcu: &Bench, pin: &str, start: u64, bit: u64, count: u32) -> u32 {
    let net = mcu.pad(pin).unwrap();
    let is_high = |n: u32| {
        let time = mcu.time_of_cycle(start + bit * u64::from(n) + bit / 2);
        let history = mcu.nets().history(net);
        history.iter().rfind(|&&(at, _)| at <= time).unwrap().1 == Level::High
    };
    (0..count).fold(0, |bits, n| bits | u32::from(is_high(n)) << n)
}

/// Put the `count` lowest bits of `frame` on `pin`, the lowest first, each for
/// `bit` cycles from the cycle `start` on.
fn send(mcu: &mut Bench, pin: &str, start: u64, bit: u64, frame: u32, count: u32) {
    for n in 0..count {
        let drive = if frame >> n & 1 != 0 { High } else { Low };
        mcu.pin_at(pin, drive, start + bit * u64::from(n));
    }
}

/// A frame of 8 data bits and no parity, with its start bit and stop bit.
fn frame(data: u8) -> u32 {
    u32::from(data) << 1 | 1 << 9
}

/// The last cycle in which `pin` changed first since `from`.
fn starts(mcu: &Bench, pin: &str, from: u64) -> u64 {
    mcu.edges(pin).into_iter().find(|&edge| edge >= from).unwrap()
}

/// Table 24-1: a bit lasts 16 * BAUD / 64 cycles, or half of that with CLK2X.
/// Figure 24-2: a frame is a low start bit, the data from bit 0 on, and a high
/// stop bit.
#[test]
fn a_frame_has_the_baud_rate_that_is_set() {
    for (baud, ctrlb, bit) in
        [(64, TXEN, 16), (100, TXEN, 25), (640, TXEN, 160), (640, TXEN | CLK2X, 80)]
    {
        let mut mcu = bench(baud, ctrlb, 0x03);
        let from = mcu.cycles();
        mcu.put(TXDATAL, 0x55).unwrap();
        mcu.run_for(12 * bit + 20);
        assert_eq!(gaps(&mcu, TXD, from), [bit; 9], "BAUD {baud}, CTRLB {ctrlb:#x}");
        let start = starts(&mcu, TXD, from);
        mcu.put(TXDATAL, 0x2F).unwrap();
        mcu.run_for(12 * bit + 20);
        let start = starts(&mcu, TXD, start + 10 * bit + 1);
        assert_eq!(bits(&mcu, TXD, start, bit, 10), frame(0x2F));
    }
}

/// Section 24.3.2.2.1: the fractional part of BAUD adjusts the rate. The bits
/// are of 16.75 cycles, each edge at the cycle before it, as in Microchip's
/// simulator.
#[test]
fn the_fraction_of_the_baud_rate_spreads_over_the_bits() {
    let mut mcu = bench(67, TXEN, 0x03);
    let from = mcu.cycles();
    mcu.put(TXDATAL, 0x55).unwrap();
    mcu.run_for(200);
    let gaps = gaps(&mcu, TXD, from);
    assert!(gaps.iter().all(|gap| [16, 17].contains(gap)), "{gaps:?}");
    assert_eq!(gaps[..8].iter().sum::<u64>(), 134);
}

/// Microchip's simulator has the first start bit two cycles after the write of
/// TXDATAL, or at the next tick of the generator, of BAUD / 64 cycles.
#[test]
fn a_frame_starts_at_a_tick_of_the_generator() {
    for (baud, latest) in [(64, 2), (1024, 17)] {
        let mut delays = Vec::new();
        for wait in 0..16 {
            let mut mcu = bench(baud, TXEN, 0x03);
            mcu.run_for(wait);
            let from = mcu.cycles();
            mcu.put(TXDATAL, 0).unwrap();
            mcu.run_for(40);
            delays.push(starts(&mcu, TXD, from) - from);
        }
        delays.sort_unstable();
        assert_eq!((delays[0] / 2, delays[15]), (1, latest), "BAUD {baud}");
    }
}

/// Section 24.3.2.1: 5 to 9 data bits, a parity bit and a second stop bit.
/// Section 24.3.4.1: the parity bit makes the number of ones even, or odd.
#[test]
fn the_format_of_a_frame_can_be_chosen() {
    // CTRLC, the data, the frame, and its bits.
    for (ctrlc, data, expected, count) in [
        (0x00, 0xE3, 0b1_00011_0, 7),
        (0x01, 0xE3, 0b1_100011_0, 8),
        (0x02, 0xE3, 0b1_1100011_0, 9),
        (0x23, 0xE3, 0b1_1_11100011_0, 11),
        (0x33, 0xE3, 0b1_0_11100011_0, 11),
        (0x0B, 0xE3, 0b11_11100011_0, 11),
    ] {
        let mut mcu = bench(64, TXEN, ctrlc);
        let from = mcu.cycles();
        // Two, so that the second start bit ends the first frame.
        write(&mut mcu, &[(TXDATAL, data), (TXDATAL, data)]);
        mcu.run_for(400);
        let start = starts(&mcu, TXD, from);
        let found = bits(&mcu, TXD, start, 16, count + 1);
        assert_eq!(found, expected, "CTRLC {ctrlc:#x}: {found:#b}");
    }
}

/// Section 24.5.4: the ninth bit is written before the low byte, or after it
/// with 9BITL.
#[test]
fn the_ninth_data_bit_is_in_the_high_byte() {
    for (ctrlc, writes) in
        [(0x07, [(TXDATAH, 1), (TXDATAL, 0x0F)]), (0x06, [(TXDATAL, 0x0F), (TXDATAH, 1)])]
    {
        let mut mcu = bench(64, TXEN | RXEN, ctrlc);
        let from = mcu.cycles();
        write(&mut mcu, &writes);
        send(&mut mcu, RXD, from + 5, 16, 0b1_1_00001111_0, 11);
        mcu.run_for(250);
        let start = starts(&mcu, TXD, from);
        assert_eq!(bits(&mcu, TXD, start, 16, 11), 0b1_1_00001111_0);
        let order = if ctrlc == 0x07 { [RXDATAH, RXDATAL] } else { [RXDATAL, RXDATAH] };
        let read = order.map(|addr| mcu.get(addr));
        let expected = if ctrlc == 0x07 { [0x81, 0x0F] } else { [0x0F, 0x81] };
        assert_eq!((read, mcu.get(STATUS) & 0x80), (expected, 0), "CTRLC {ctrlc:#x}");
    }
}

/// DS80000886C section 3.3.1: "The transmitter consists of a two-level write
/// buffer". Section 24.5.3: what is written with DREIF clear is ignored.
/// Section 24.5.5: TXCIF is set once the shift register is empty and no new
/// data are there, and is cleared by a 1.
#[test]
fn the_transmitter_holds_two_characters_besides_the_one_it_sends() {
    let mut mcu = bench(64, TXEN, 0x03);
    let from = mcu.cycles();
    mcu.put(TXDATAL, 0x01).unwrap();
    assert_eq!(mcu.get(STATUS), 0x20);
    mcu.run_for(10);
    mcu.put(TXDATAL, 0x02).unwrap();
    assert_eq!(mcu.get(STATUS), 0x20);
    mcu.put(TXDATAL, 0x03).unwrap();
    assert_eq!(mcu.get(STATUS), 0x00);
    mcu.put(TXDATAL, 0x04).unwrap();
    let start = starts(&mcu, TXD, from);
    mcu.run_to(start + 157);
    assert_eq!(mcu.get(STATUS), 0x00);
    mcu.run_to(start + 162);
    assert_eq!(mcu.get(STATUS), 0x20);
    mcu.run_to(start + 477);
    assert_eq!(mcu.get(STATUS), 0x20);
    mcu.run_to(start + 600);
    let frames = [0, 1, 2, 3].map(|n| bits(&mcu, TXD, start + 160 * n, 16, 10));
    assert_eq!(frames[..3], [1, 2, 3].map(frame));
    assert_eq!(frames[3], 0x3FF);
    assert_eq!(mcu.get(STATUS), 0x60);
    mcu.put(STATUS, 0x40).unwrap();
    assert_eq!(mcu.get(STATUS), 0x20);
}

/// Section 24.5.7: the transmitter is disabled once "ongoing and pending
/// transmissions are completed". TXD is then an input, "even if it was
/// configured as output by the user".
#[test]
fn a_disabled_transmitter_finishes_and_lets_go_of_its_pin() {
    let mut mcu = bench(64, TXEN | RXEN, 0x03);
    let from = mcu.cycles();
    write(&mut mcu, &[(TXDATAL, 0x00), (TXDATAL, 0x81), (CTRLB, RXEN)]);
    let start = starts_after(&mut mcu, from);
    mcu.run_to(start + 317);
    assert_eq!((mcu.level(TXD), mcu.get(PORTB_DIR)), (Level::High, 7));
    mcu.run_to(start + 322);
    assert_eq!((mcu.level(TXD), mcu.get(PORTB_DIR)), (Level::Floating, 3));
    assert_eq!(bits(&mcu, TXD, start + 160, 16, 9), 0x81 << 1);
}

/// The first change of TXD since `from`, once it comes.
fn starts_after(mcu: &mut Bench, from: u64) -> u64 {
    mcu.run_for(5);
    starts(mcu, TXD, from)
}

/// DS80000886C section 2.11.1: with the receiver off, "writing to any register
/// in the USART after disabling the transmitter" releases the pin.
#[test]
fn a_transmitter_disabled_with_the_receiver_off_keeps_its_pin() {
    let mut mcu = bench(64, TXEN, 0x03);
    mcu.put(CTRLB, 0).unwrap();
    mcu.run_for(500);
    assert_eq!((mcu.level(TXD), mcu.get(PORTB_DIR)), (Level::High, 7));
    mcu.put(STATUS, 0).unwrap();
    mcu.run_for(2);
    assert_eq!((mcu.level(TXD), mcu.get(PORTB_DIR)), (Level::Floating, 3));
}

/// Section 24.3.2.4: RXCIF is set as the first stop bit is received, at the
/// last of the samples 8, 9 and 10 of it (figure 24-8), here with the two
/// cycles of the synchroniser before sample 1.
#[test]
fn a_frame_is_received_in_its_stop_bit() {
    for (baud, ctrlb, bit) in [(640, RXEN, 160), (640, RXEN | CLK2X, 80), (100, RXEN, 25)] {
        let mut mcu = bench(baud, ctrlb, 0x03);
        let start = mcu.cycles() + 5;
        send(&mut mcu, RXD, start, bit, frame(0xA7), 10);
        let after_first = if ctrlb & CLK2X != 0 { 5 } else { 9 };
        let decided = start + 3 + 9 * bit + after_first * u64::from(baud) / 64;
        mcu.run_to(decided - 2);
        assert_eq!(mcu.get(STATUS), 0x20, "BAUD {baud}");
        mcu.run_to(decided + u64::from(baud) / 64 + 2);
        assert_eq!(mcu.get(STATUS), 0xA0, "BAUD {baud}");
        assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x80, 0xA7));
        assert_eq!((mcu.get(STATUS), mcu.get(RXDATAH)), (0x20, 0));
    }
}

/// Sections 24.3.3.2.1 and 24.3.3.2.2: each bit is the majority of its three
/// samples, and a start bit that is high in two of them is none.
#[test]
fn a_bit_is_what_the_majority_of_its_samples_say() {
    let mut mcu = bench(640, RXEN, 0x03);
    let start = mcu.cycles() + 5;
    // A low that ends before the samples of a start bit.
    mcu.pin_at(RXD, Low, start);
    mcu.pin_at(RXD, High, start + 60);
    // One sample of each bit of this one is wrong.
    let start = start + 200;
    for n in 0..10 {
        let high = frame(0x35) >> n & 1 != 0;
        let level = |high| if high { High } else { Low };
        let bit = start + 160 * n;
        mcu.pin_at(RXD, level(high), bit);
        mcu.pin_at(RXD, level(!high), bit + 88);
        mcu.pin_at(RXD, level(high), bit + 95);
    }
    mcu.run_for(2000);
    assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x80, 0x35));
    assert_eq!(mcu.get(STATUS), 0x20);
}

/// Section 24.5.2: FERR is that the first stop bit was low, and PERR that the
/// parity bit does not match.
#[test]
fn a_frame_keeps_its_errors() {
    let mut mcu = bench(64, RXEN, 0x23);
    let start = mcu.cycles() + 5;
    send(&mut mcu, RXD, start, 16, 0b1_0_00000001_0, 11);
    send(&mut mcu, RXD, start + 200, 16, 0b0_1_00000001_0, 11);
    mcu.pin_at(RXD, High, start + 200 + 11 * 16);
    mcu.run_for(500);
    assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x82, 1));
    assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x84, 1));
}

/// Section 24.5.2: BUFOVF is set once two characters are in the buffer, a third
/// is in the shift register and a new start bit comes. The third is lost.
#[test]
fn a_fourth_character_overflows_the_receiver() {
    let mut mcu = bench(64, RXEN, 0x03);
    let start = mcu.cycles() + 5;
    for (n, data) in (0..3).zip(1..) {
        send(&mut mcu, RXD, start + 200 * n, 16, frame(data), 10);
    }
    mcu.run_to(start + 590);
    assert_eq!(mcu.get(RXDATAH), 0x80);
    send(&mut mcu, RXD, start + 600, 16, frame(4), 10);
    mcu.run_for(300);
    assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0xC0, 1));
    let rest = [0; 3].map(|_| (mcu.get(RXDATAH), mcu.get(RXDATAL)));
    assert_eq!(rest, [(0x80, 2), (0x80, 4), (0, 0)]);
}

/// Section 24.3.2.4.2: "The receiver buffer will be flushed, and data from
/// ongoing receptions will be lost."
#[test]
fn disabling_the_receiver_flushes_it() {
    let mut mcu = bench(64, RXEN, 0x03);
    let start = mcu.cycles() + 5;
    send(&mut mcu, RXD, start, 16, frame(1), 10);
    send(&mut mcu, RXD, start + 200, 16, frame(0xF0), 10);
    mcu.run_to(start + 230);
    assert_eq!(mcu.get(STATUS), 0xA0);
    write(&mut mcu, &[(CTRLB, 0), (CTRLB, RXEN)]);
    mcu.run_to(start + 260);
    assert_eq!(mcu.get(STATUS), 0x20);
}

/// DS80000886C section 2.11.3: "a false start bit detection will trigger if
/// receiving a frame with RXDATAH.FERR set and reading the RXDATAL before the
/// RxD line goes high".
#[test]
fn reading_a_frame_with_an_error_from_a_low_line_starts_another() {
    let without = || Bench::without(Erratum::UsartFalseStart, IDLE);
    for (mcu, rises, frames) in
        [(Bench::new(IDLE), 300, 2), (Bench::new(IDLE), 170, 1), (without(), 300, 1)]
    {
        let mut mcu = set_up(mcu, 64, RXEN, 0x03);
        let start = mcu.cycles() + 5;
        mcu.pin_at(RXD, Low, start);
        mcu.pin_at(RXD, High, start + rises);
        mcu.run_to(start + 200);
        assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x84, 0));
        mcu.run_for(400);
        assert_eq!(mcu.get(STATUS) & 0x80 != 0, frames == 2, "{rises}");
    }
}

/// Section 24.3.4.3: with MPCM set only frames with an address are kept, whose
/// ninth bit is high, or whose first stop bit.
#[test]
fn multiprocessor_mode_keeps_addresses_only() {
    let mut mcu = bench(64, RXEN | MPCM, 0x07);
    let start = mcu.cycles() + 5;
    send(&mut mcu, RXD, start, 16, 0b1_0_00000101_0, 11);
    send(&mut mcu, RXD, start + 200, 16, 0b1_1_00000110_0, 11);
    mcu.run_for(450);
    assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x81, 6));
    assert_eq!(mcu.get(STATUS), 0x20);
}

/// Section 24.3.6: RXC, DRE and TXC are requested for as long as their flags
/// and their enable bits are set. Table 8-1: their vectors are 27 to 29.
#[test]
fn the_interrupts_send_and_receive() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
        .org 0
            jmp main
        .org 108
            jmp received
            jmp empty
            jmp sent
        main:
            ldi r16, 4
            sts 0x420, r16
            ldi r16, 64
            sts 0x808, r16
            ldi r16, 0
            sts 0x809, r16
            ldi r16, 0xC0
            sts 0x806, r16
            ldi r16, 0xE8
            sts 0x805, r16
            ldi r20, 0x41
            clr r21
            clr r22
            sei
            rjmp .-2
        received:
            lds r21, 0x800
            add r22, r21
            reti
        empty:
            sts 0x802, r20
            inc r20
            cpi r20, 0x44
            brne 1f
            ldi r16, 0xC8
            sts 0x805, r16
        1:  reti
        sent:
            ldi r23, 0x40
            sts 0x804, r23
            reti
        "
    ));
    mcu.run_for(700);
    assert_eq!((mcu.r(21), mcu.r(22), mcu.r(23)), (0x43, 0x41 + 0x42 + 0x43, 0x40));
    assert_eq!(mcu.get(STATUS), 0x20);
}

/// Section 24.3.3.2.6: in loop-back mode the receiver has TXD, and RXD is free.
/// In open-drain mode TXD is only pulled low, so that the pull-up or another
/// device has it otherwise.
#[test]
fn one_wire_mode_shares_a_line() {
    let mut mcu = bench(64, 0, 0x03);
    mcu.pin(RXD, HighZ);
    write(
        &mut mcu,
        &[(PORTB_DIR, 0), (PORTB_PINCTRL + 2, PULLUPEN), (CTRLA, 1 << 3), (CTRLB, 0xC0 | ODME)],
    );
    mcu.run_for(5);
    assert_eq!((mcu.level(TXD), mcu.get(PORTB_DIR)), (Level::High, 0));
    let from = mcu.cycles();
    mcu.put(TXDATAL, 0x5A).unwrap();
    // The other device pulls bit 1 low, after which the line carries that.
    mcu.pin_at(TXD, Low, from + 40);
    mcu.pin_at(TXD, HighZ, from + 50);
    mcu.run_for(200);
    assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x80, 0x58));
    let from = mcu.cycles();
    send(&mut mcu, TXD, from + 5, 16, frame(0x33), 10);
    mcu.pin_at(TXD, HighZ, from + 170);
    mcu.run_for(200);
    assert_eq!(mcu.get(RXDATAL), 0x33);
}

/// DS80000886C section 2.11.4: with TXD as an output "it can drive the pin high
/// regardless of whether the Open-Drain mode is enabled".
#[test]
fn open_drain_mode_drives_an_output_high() {
    let mut mcu = bench(64, TXEN | ODME, 0x03);
    mcu.pin(TXD, Drive::PullDown);
    mcu.run_for(5);
    assert_eq!(mcu.level(TXD), Level::High);
    mcu.put(PORTB_DIR, 0).unwrap();
    mcu.run_for(5);
    assert_eq!(mcu.level(TXD), Level::Low);
}

/// Section 24.3.3.2.6 and figure 24-11: XDIR is high from a bit before the
/// start bit to the end of the stop bit. With RS485[1] the same makes TXD an
/// output.
#[test]
fn rs_485_mode_turns_the_line_around() {
    let mut mcu = bench(64, TXEN, 0x03);
    write(&mut mcu, &[(PORTB_DIR, 1), (CTRLA, 3)]);
    mcu.run_for(5);
    assert_eq!((mcu.level(XDIR), mcu.level(TXD)), (Level::Low, Level::Floating));
    let from = mcu.cycles();
    write(&mut mcu, &[(TXDATAL, 0x55), (TXDATAL, 0x55)]);
    mcu.run_for(500);
    assert_eq!(gaps(&mcu, XDIR, from), [336]);
    let first = starts(&mcu, XDIR, from);
    // High for the guard time, 20 bits, and let go at the end.
    let mut line: Vec<u64> = (0..=20).map(|n| first + 16 * n).collect();
    line.push(first + 336);
    let found: Vec<u64> = mcu.edges(TXD).into_iter().filter(|&edge| edge >= from).collect();
    assert_eq!(found, line);
    assert_eq!(mcu.get(PORTB_DIR), 1);
}

/// Section 15.3.2: PORTMUX moves the USART from port B to port A: table 5-1.
#[test]
fn the_port_multiplexer_moves_the_usart() {
    let mut mcu = bench(64, 0, 0x03);
    write(&mut mcu, &[(PORTMUX_CTRLB, 1), (PORTA_DIR, 2), (CTRLB, 0xC0)]);
    mcu.pin("PA2", High);
    mcu.run_for(5);
    let from = mcu.cycles();
    mcu.put(TXDATAL, 0x55).unwrap();
    send(&mut mcu, "PA2", from + 5, 16, frame(0x66), 10);
    mcu.run_for(200);
    assert_eq!(gaps(&mcu, "PA1", from), [16; 9]);
    assert_eq!(mcu.get(RXDATAL), 0x66);
    // PB2 has OUT's value.
    assert_eq!((mcu.level(TXD), gaps(&mcu, TXD, from).len()), (Level::High, 0));
}

/// Section 16.3.2.1: INVEN inverts the input and the output, of peripherals
/// too.
#[test]
fn inverted_pins_invert_the_usart() {
    let mut mcu = bench(64, 0, 0x03);
    mcu.pin(RXD, Low);
    write(&mut mcu, &[(PORTB_PINCTRL + 2, INVEN), (PORTB_PINCTRL + 3, INVEN), (CTRLB, 0xC0)]);
    mcu.run_for(10);
    assert_eq!(mcu.level(TXD), Level::Low);
    let from = mcu.cycles();
    mcu.put(TXDATAL, 0x0F).unwrap();
    send(&mut mcu, RXD, from + 5, 16, !frame(0x77), 10);
    mcu.run_for(200);
    let start = starts(&mcu, TXD, from);
    assert_eq!(bits(&mcu, TXD, start, 16, 10), !frame(0x0F) & 0x3FF);
    assert_eq!(mcu.get(RXDATAL), 0x77);
}

/// Section 24.3.3.1.1: as a master, XCK rises where a data bit starts, and RXD
/// is sampled as it falls. Table 24-1: a bit lasts two times BAUD[15:6] cycles.
#[test]
fn a_synchronous_master_clocks_its_frames() {
    let mut mcu = bench(5 << 6, 0xC0, SYNCHRONOUS | 0x03);
    let from = mcu.cycles();
    write(&mut mcu, &[(TXDATAL, 0xC4)]);
    mcu.run_for(40);
    let start = starts(&mcu, TXD, from);
    // The pin was low from when it became an output.
    let clock = mcu.edges(XCK).split_off(1);
    assert!(clock.windows(2).all(|pair| pair[1] - pair[0] == 5), "{clock:?}");
    // The first edge rises.
    assert!(clock.iter().step_by(2).any(|&edge| edge == start), "{start} {clock:?}");
    // A frame whose bits change as XCK rises.
    let next = start + 60;
    send(&mut mcu, RXD, next, 10, frame(0x9B), 10);
    mcu.run_for(200);
    assert_eq!(bits(&mcu, TXD, start, 10, 10), frame(0xC4));
    assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x80, 0x9B));
    assert_eq!(mcu.get(STATUS), 0x60);
}

/// Section 24.3.3.1.1: an XCK pin that is an input makes the USART a slave, and
/// BAUD has no effect on it.
#[test]
fn a_synchronous_slave_follows_the_clock() {
    let mut mcu = bench(64, 0, SYNCHRONOUS | 0x03);
    mcu.put(PORTB_DIR, 4).unwrap();
    mcu.pin(XCK, Low);
    mcu.run_for(5);
    write(&mut mcu, &[(CTRLB, 0xC0), (TXDATAL, 0x3A)]);
    mcu.run_for(5);
    let start = mcu.cycles() + 5;
    for n in 0..12 {
        mcu.pin_at(XCK, High, start + 20 * n);
        mcu.pin_at(XCK, Low, start + 20 * n + 10);
    }
    send(&mut mcu, RXD, start, 20, frame(0x81), 10);
    mcu.run_for(300);
    // TXD changes after the two cycles of the synchroniser.
    assert_eq!(bits(&mcu, TXD, start + 2, 20, 10), frame(0x3A));
    assert_eq!(mcu.get(RXDATAL), 0x81);
    assert_eq!(mcu.get(STATUS), 0x60);
}

/// Section 24.3.3.1.2: XCK has to be slower than a quarter of the clock.
#[test]
fn a_clock_too_fast_for_a_slave_is_a_finding() {
    let mut mcu = bench(64, 0, SYNCHRONOUS | 0x03);
    mcu.put(PORTB_DIR, 4).unwrap();
    mcu.pin(XCK, Low);
    mcu.run_for(5);
    mcu.put(CTRLB, RXEN).unwrap();
    let start = mcu.cycles() + 5;
    mcu.pin_at(XCK, High, start);
    mcu.pin_at(XCK, Low, start + 1);
    let ComponentFault::Finding { kind, .. } = mcu.fault() else { panic!("not a finding") };
    assert_eq!(kind, FindingKind::ClockFrequency);
}

/// Figure 24-5 and table 24-2: eight pulses of XCK for a byte, which with UCPHA
/// clear sample at the rising edges in the middle of the bits, and with it set
/// at the falling ones. Section 24.5.9: UDORD sends bit 0 first.
#[test]
fn master_spi_mode_clocks_bytes() {
    for (ctrlc, phase, sent) in [(0x00, 0, 0xB1), (0x02, 5, 0xB1), (0x04, 0, 0x8D)] {
        let mut mcu = bench(5 << 6, 0xC0, MASTER_SPI | ctrlc);
        assert_eq!(mcu.level(XCK), Level::Low);
        mcu.run_for(5);
        let from = mcu.cycles();
        // RXD has what TXD has, inverted.
        mcu.put(TXDATAL, 0xB1).unwrap();
        mcu.run_for(30);
        let clock = starts(&mcu, XCK, from);
        let start = clock - 5 + phase;
        send(&mut mcu, RXD, start + 1, 10, !0, 0);
        for n in 0..8 {
            let high = sent >> (7 - n) & 1 == 0;
            let at = start + 10 * n;
            if at > mcu.cycles() {
                mcu.pin_at(RXD, if high { High } else { Low }, at);
            }
        }
        mcu.run_for(120);
        assert_eq!(gaps(&mcu, XCK, from), [5; 15], "CTRLC {ctrlc:#x}");
        let byte = bits(&mcu, TXD, start, 10, 8).reverse_bits() >> 24;
        assert_eq!(byte, sent, "CTRLC {ctrlc:#x}: {byte:#x}");
        assert_eq!(mcu.get(STATUS), 0xE0);
        // The first bits were high before the bench could know when they come.
        let read = mcu.get(RXDATAL);
        let read = if ctrlc == 0x04 { read.reverse_bits() } else { read };
        assert_eq!(read & 0x1F, !(sent as u8) & 0x1F, "CTRLC {ctrlc:#x}: {read:#x}");
    }
}

/// Section 24.3.4.2 and table 24-6: a start bit wakes the chip from standby
/// mode with RXSIE set, or the frame with RXCIE.
#[test]
fn a_frame_wakes_the_chip_from_standby_mode() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "
        .org 0
            jmp main
        .org 108
            jmp received
        main:
            ldi r16, 0x20
            sts 0x808, r16
            ldi r16, 0x10
            sts 0x809, r16
            ldi r16, 0x90
            sts 0x806, r16
            in r16, 0x1D
            sts 0x805, r16
            ldi r16, 3
            sts 0x50, r16
            clr r20
            sei
        loop:
            sleep
            rjmp loop
        received:
            lds r21, 0x804
            inc r20
            ldi r16, 0x10
            sts 0x804, r16
            sbrc r21, 7
            lds r22, 0x800
            reti
        "
    );
    // 4128 / 64 * 16 cycles are a bit: 3.23 kbps.
    let bit = 1032;
    for (ctrla, wakes, first) in [(0x90, 2, 0x30), (0x80, 1, 0xB0)] {
        let mut mcu = Bench::new(program);
        mcu.put(0x1D, ctrla).unwrap();
        mcu.pin(RXD, High);
        mcu.run_for(500);
        assert!(mcu.sleeps());
        let start = mcu.cycles() + 5;
        send(&mut mcu, RXD, start, bit, frame(0x4D), 10);
        mcu.run_to(start + bit);
        assert_eq!(mcu.r(20) == 1, ctrla & 0x10 != 0, "CTRLA {ctrla:#x}");
        if mcu.r(20) == 1 {
            assert_eq!(mcu.r(21), first);
        }
        mcu.run_to(start + 10 * bit);
        assert_eq!((mcu.r(20), mcu.r(22)), (wakes, 0x4D), "CTRLA {ctrla:#x}");
        assert!(mcu.sleeps());
    }
}

/// Section 24.3.4.2: without the start-of-frame detection the receiver is off
/// in standby mode.
#[test]
fn a_frame_in_standby_mode_is_lost_without_its_detection() {
    let program = avr_asm!(mcu = "attiny1614", "ldi r16, 3\n sts 0x50, r16\n sleep\n rjmp .-2");
    let mut mcu = Bench::new(program);
    mcu.pin(RXD, High);
    write(&mut mcu, &[(BAUD, 64), (BAUD + 1, 0), (CTRLB, RXEN)]);
    mcu.run_for(50);
    assert!(mcu.sleeps());
    let start = mcu.cycles();
    send(&mut mcu, RXD, start + 5, 16, frame(1), 10);
    mcu.run_for(300);
    assert_eq!(mcu.get(STATUS), 0x20);
}

/// DS80000887C section 2.10.5: with SFDEN, "if the Receive Data (RXDATA)
/// registers are read while receiving new data", the next falling edge starts
/// the frame again.
#[test]
fn a_read_during_a_frame_with_sfden_faults_by_an_erratum() {
    let erratum = || Bench::with(config().with(Erratum::UsartStartOfFrame), IDLE);
    for (mcu, ctrlb, faults) in [
        (erratum(), RXEN | SFDEN, true),
        (erratum(), RXEN, false),
        (Bench::new(IDLE), RXEN | SFDEN, false),
    ] {
        let mut mcu = set_up(mcu, 64, ctrlb, 0x03);
        let start = mcu.cycles() + 5;
        send(&mut mcu, RXD, start, 16, frame(0x35), 10);
        send(&mut mcu, RXD, start + 160, 16, frame(0x53), 10);
        mcu.run_to(start + 200);
        mcu.get(RXDATAH);
        let read = mcu.read(RXDATAL, Size::Byte).map_err(of_u1);
        if faults {
            assert_fault(&read.unwrap_err(), "USART0", "SFDEN set while a frame comes in");
            continue;
        }
        assert_eq!(read, Ok(0x35));
        mcu.run_for(200);
        assert_eq!((mcu.get(RXDATAH), mcu.get(RXDATAL)), (0x80, 0x53));
    }
}

/// Table 36-20: the oscillator takes 12 us to start, typically 8 and more, so a
/// bit at 115200 baud has its samples before that.
#[test]
fn a_frame_too_fast_for_the_start_up_of_the_clock_faults() {
    let program = avr_asm!(mcu = "attiny1614", "ldi r16, 3\n sts 0x50, r16\n sleep\n rjmp .-2");
    let mut mcu = Bench::new(program);
    mcu.pin(RXD, High);
    write(&mut mcu, &[(BAUD, 116), (BAUD + 1, 0), (CTRLA, 0x80), (CTRLB, RXEN | SFDEN)]);
    mcu.run_for(50);
    mcu.pin(RXD, Low);
    assert_fault(&mcu.fault(), "USART0", "too fast for the start-up");
}

#[test]
fn a_floating_line_is_a_finding() {
    let mut mcu = bench(64, RXEN, 0x03);
    mcu.pin(RXD, HighZ);
    let ComponentFault::Finding { kind, .. } = mcu.fault() else { panic!("not a finding") };
    assert_eq!(kind, FindingKind::FloatingInput);
}

#[test]
fn what_is_not_modelled_or_undefined_faults() {
    for (addr, value, text) in [
        (CTRLC, 0x04, "a reserved character size"),
        (CTRLC, 0x13, "a reserved parity mode"),
        (STATUS, 1, "a wait for a break other than"),
        (TXDATAL, 1, "with the transmitter off"),
    ] {
        let mut mcu = bench(64, 0, 0x03);
        assert_fault(&mcu.put(addr, value).unwrap_err(), "USART0", text);
    }
    for (addr, value, text) in [
        (CTRLA, 1, "RS-485 mode other than"),
        (CTRLB, SFDEN, "start-of-frame detection other than"),
        (CTRLB, CLK2X, "double speed or an auto-baud mode other than"),
    ] {
        let mut mcu = bench(64, 0, SYNCHRONOUS | 0x03);
        assert_fault(&mcu.put(addr, value).unwrap_err(), "USART0", text);
    }
    for (addr, value, text) in [
        (CTRLB, TXEN | CLK2X, "a change of the receiver mode during a frame"),
        (CTRLC, 0x02, "a change of the mode or the frame format"),
        (BAUD + 1, 2, "a change of the baud rate"),
        (CTRLA, 8, "a change of the loop-back"),
    ] {
        let mut mcu = bench(64, TXEN, 0x03);
        mcu.put(TXDATAL, 1).unwrap();
        mcu.run_for(20);
        assert_fault(&mcu.put(addr, value).unwrap_err(), "USART0", text);
    }
    let mut slow = bench(63, TXEN, 0x03);
    slow.put(TXDATAL, 1).unwrap();
    assert_fault(&slow.fault(), "USART0", "a baud rate setting below 64");
    let mut disabled = bench(64, RXEN, 0x03);
    disabled.put(PORTB_PINCTRL + 3, 4).unwrap();
    disabled.pin(RXD, Low);
    assert_fault(&disabled.fault(), "USART0", "input buffer is disabled");
    let mut slave = bench(64, TXEN, MASTER_SPI);
    slave.put(PORTB_DIR, 4).unwrap();
    slave.put(TXDATAL, 1).unwrap();
    assert_fault(&slave.fault(), "USART0", "the XCK pin as an input");
}

/// A start bit that begins in the cycle of a write to a register is not missed.
#[test]
fn a_frame_can_start_together_with_a_write() {
    let mut mcu = bench(64, RXEN, 0x03);
    mcu.put(STATUS, 0x40).unwrap();
    let start = mcu.cycles();
    mcu.pin(RXD, Low);
    mcu.pin_at(RXD, High, start + 16);
    mcu.run_for(200);
    assert_eq!(mcu.get(RXDATAL), 0xFF);
    assert_eq!(mcu.get(RXDATAH), 0);
}

/// Section 24.3.2.4: RXD has to be an input. One that is an output reads what
/// the port drives.
#[test]
fn the_receiver_does_not_turn_its_pin_into_an_input() {
    let mut mcu = bench(64, RXEN, 0x03);
    mcu.pin(RXD, HighZ);
    write(&mut mcu, &[(PORTB_DIR, 0x08), (0x424, 0x08)]);
    mcu.run_for(10);
    assert_eq!((mcu.level(RXD), mcu.get(PORTB_IN)), (Level::High, 0x08));
}
