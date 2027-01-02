//! What the infrared mode of an ATtiny1614's USART does to the pins. Section
//! numbers are DS40002204A's. BAUD is 640, which is 160 cycles for a bit, but
//! where a test says otherwise.

use microsim_core::sim::net::Drive::{High, Low};
use microsim_core::sim::net::Level;

use crate::xt::testing::{Bench, SLEEPER, assert_fault, config_two};

const RXDATAL: u32 = 0x800;
const RXDATAH: u32 = 0x801;
const TXDATAL: u32 = 0x802;
const STATUS: u32 = 0x804;
const CTRLA: u32 = 0x805;
const CTRLB: u32 = 0x806;
const CTRLC: u32 = 0x807;
const BAUD: u32 = 0x808;
const EVCTRL: u32 = 0x80C;
const TXPLCTRL: u32 = 0x80D;
const RXPLCTRL: u32 = 0x80E;

const PORTB_DIR: u32 = 0x420;

const RXCIF: u8 = 1 << 7;
const FERR: u8 = 1 << 2;
const LBME: u8 = 1 << 3;
const RXEN: u8 = 1 << 7;
const TXEN: u8 = 1 << 6;
/// IRCOM with eight data bits.
const INFRARED: u8 = 0x83;

const TXD: &str = "PB2";
const RXD: &str = "PB3";

const BIT: u64 = 160;

/// A chip in infrared mode, with `writes` before the USART is enabled with
/// `ctrlb`, and the pin of RXD high.
fn bench(baud: u16, writes: &[(u32, u8)], ctrlb: u8) -> Bench {
    set_up(Bench::new(SLEEPER), baud, writes, ctrlb)
}

fn set_up(mut mcu: Bench, baud: u16, writes: &[(u32, u8)], ctrlb: u8) -> Bench {
    mcu.pin(RXD, High);
    mcu.run_for(10);
    mcu.put(PORTB_DIR, 4).unwrap();
    mcu.put_word(BAUD, baud);
    mcu.put(CTRLC, INFRARED).unwrap();
    mcu.set(writes);
    mcu.put(CTRLB, ctrlb).unwrap();
    mcu.run_for(100);
    mcu
}

/// The lengths of the low stretches of TXD while it sends `data`, and when they
/// began, from the first one on.
fn sent(baud: u16, txpl: u8, data: u8) -> Vec<(u64, u64)> {
    let mut mcu = bench(baud, &[(TXPLCTRL, txpl)], TXEN);
    let from = mcu.cycles();
    mcu.put(TXDATAL, data).unwrap();
    mcu.run_for(12 * u64::from(baud) / 4);
    assert_eq!(mcu.level(TXD), Level::High);
    let edges = mcu.edges_after(TXD, from);
    edges.chunks(2).map(|edge| (edge[0] - edges[0], edge[1] - edge[0])).collect()
}

/// Send the bits of a frame on `pin`, each 0 as a pulse of `pulse` cycles.
fn pulses(mcu: &mut Bench, pin: &str, data: u8, bit: u64, pulse: u64) {
    for n in 0..10 {
        let high = (u16::from(data) << 1 | 1 << 9) >> n & 1 != 0;
        mcu.pin(pin, if high { High } else { Low });
        mcu.run_for(pulse);
        mcu.pin(pin, High);
        mcu.run_for(bit - pulse);
    }
}

fn data(mcu: &mut Bench) -> (u8, u8) {
    (mcu.get(RXDATAH), mcu.get(RXDATAL))
}

/// Section 24.5.13: with TXPL at 0 a pulse lasts 3/16 of a bit. Section
/// 24.3.3.2.7: TXD has the inverted pulse, which is of a 0. It is at the start
/// of its bit, as in Microchip's simulator.
#[test]
fn a_zero_is_sent_as_a_pulse_of_three_sixteenths() {
    assert_eq!(sent(640, 0, 0x55), [0, 2, 4, 6, 8].map(|bit| (bit * BIT, 30)));
    // 9.375 cycles of 50.
    assert_eq!(sent(200, 0, 0xFE), [(0, 9), (50, 9)]);
}

/// Section 24.5.13: from 1 to 0xFE, TXPL is the length of a pulse in cycles.
/// One that is longer than a bit goes on into the next, as in Microchip's
/// simulator.
#[test]
fn the_pulse_can_have_a_fixed_length() {
    assert_eq!(sent(640, 1, 0xFE), [(0, 1), (BIT, 1)]);
    assert_eq!(sent(640, 10, 0xFE), [(0, 10), (BIT, 10)]);
    assert_eq!(sent(640, 200, 0xF4), [(0, 3 * BIT), (4 * BIT, BIT)]);
}

/// Section 24.5.13: with TXPL at 0xFF the "RX and TX signals pass through the
/// IRCOM module unaltered".
///
/// In Microchip's simulator the receiver decodes pulses all the same. No test
/// on hardware settles it.
#[test]
fn without_coding_the_frames_are_plain() {
    assert_eq!(sent(640, 0xFF, 0x55), [0, 2, 4, 6, 8].map(|bit| (bit * BIT, BIT)));
    let mut mcu = bench(640, &[(TXPLCTRL, 0xFF)], RXEN);
    pulses(&mut mcu, RXD, 0xA3, BIT, BIT);
    assert_eq!(data(&mut mcu), (RXCIF, 0xA3));
}

/// Section 24.3.3.2.7: a pulse is decoded as a 0, and with the filter off one
/// of any length is.
#[test]
fn a_pulse_is_received_as_a_zero() {
    for pulse in [1, 5, 30, 80] {
        let mut mcu = bench(640, &[], RXEN);
        pulses(&mut mcu, RXD, 0xA3, BIT, pulse);
        mcu.run_for(BIT);
        assert_eq!(data(&mut mcu), (RXCIF, 0xA3), "{pulse} cycles");
    }
}

/// Frames can follow each other without a pause, and have a parity bit too.
#[test]
fn frames_in_infrared_mode_follow_each_other() {
    let mut mcu = bench(200, &[], RXEN);
    for byte in [0x00, 0xA3] {
        pulses(&mut mcu, RXD, byte, 50, 9);
    }
    mcu.run_for(50);
    assert_eq!([data(&mut mcu), data(&mut mcu)], [(RXCIF, 0x00), (RXCIF, 0xA3)]);
}

/// Section 24.5.14: RXPL + 1 "represents the number of samples required for a
/// received pulse to be accepted". Section 24.3.3.2.7: shorter ones are
/// "discarded, and the bit will be decoded to logical '1'".
#[test]
fn a_pulse_shorter_than_the_filter_is_discarded() {
    for (pulse, status) in [(20, 0), (21, RXCIF)] {
        let mut mcu = bench(640, &[(RXPLCTRL, 20)], RXEN);
        pulses(&mut mcu, RXD, 0xA3, BIT, pulse);
        mcu.run_for(BIT);
        assert_eq!(mcu.get(STATUS) & RXCIF, status, "{pulse} cycles");
    }
    // One within a frame is a 1, and one before it does not start it.
    let mut mcu = bench(640, &[(RXPLCTRL, 20)], RXEN);
    for pulse in [20, 30, 20, 30] {
        mcu.pin(RXD, Low);
        mcu.run_for(pulse);
        mcu.pin(RXD, High);
        mcu.run_for(BIT - pulse);
    }
    mcu.run_for(9 * BIT);
    assert_eq!(data(&mut mcu), (RXCIF, 0b1111_1101));
}

/// A pulse is of the bit whose start is the nearest, and a level that stays low
/// is one pulse, as in Microchip's simulator. The datasheet does not say.
#[test]
fn a_pulse_is_of_the_bit_that_it_is_nearest_to() {
    for (at, data_bits) in [(410, 0xFB), (480, 0xFB), (550, 0xFB), (570, 0xF7), (390, 0xFD)] {
        let mut mcu = bench(640, &[], RXEN);
        let start = mcu.cycles();
        for (cycle, drive) in [(0, Low), (30, High), (at, Low), (at + 30, High)] {
            mcu.pin_at(RXD, drive, start + 1 + cycle);
        }
        mcu.run_for(11 * BIT);
        assert_eq!(data(&mut mcu), (RXCIF, data_bits), "{at}");
    }
    let mut mcu = bench(640, &[], RXEN);
    pulses(&mut mcu, RXD, 0xA3, BIT, BIT);
    mcu.run_for(BIT);
    assert_eq!(data(&mut mcu), (RXCIF, 0xBB));
}

/// Section 24.5.4: a 0 in the place of the stop bit is a frame error.
#[test]
fn a_pulse_in_the_stop_bit_is_a_frame_error() {
    let mut mcu = bench(640, &[], RXEN);
    for _ in 0..10 {
        mcu.pin(RXD, Low);
        mcu.run_for(30);
        mcu.pin(RXD, High);
        mcu.run_for(BIT - 30);
    }
    mcu.run_for(BIT);
    assert_eq!(data(&mut mcu), (RXCIF | FERR, 0));
}

/// Section 24.5.6: with LBME the receiver has TXD, which is how the pulses can
/// be tested on one chip.
#[test]
fn the_receiver_decodes_what_the_transmitter_encodes() {
    for txpl in [0, 5, 0xFF] {
        let writes = [(TXPLCTRL, txpl), (CTRLA, LBME)];
        let mut mcu = bench(640, &writes, TXEN | RXEN);
        mcu.put(TXDATAL, 0xA3).unwrap();
        mcu.run_for(11 * BIT);
        assert_eq!(data(&mut mcu), (RXCIF, 0xA3), "TXPL {txpl}");
    }
}

/// Section 24.5.12: with IREI the receiver has the event, and RXD is off.
/// Section 14.5.4: SYNCCH0 has PA1 at 0x0E, and section 14.5.6: SYNCUSER1 is
/// USART0. DS40002234B sections 15.5.2 and 15.5.3: CHANNEL0 has PA1 at 0x41,
/// and USERUSART0IRDA is at 0x1AC.
#[test]
fn an_event_can_be_the_input_in_infrared_mode() {
    let events: [(Bench, [(u32, u8); 2]); 2] = [
        (Bench::new(SLEEPER), [(0x18A, 0x0E), (0x1A3, 1)]),
        (Bench::with(config_two(), SLEEPER), [(0x190, 0x41), (0x1AC, 1)]),
    ];
    for (mut mcu, writes) in events {
        mcu.pin("PA1", High);
        let mut mcu = set_up(mcu, 640, &[writes[0], writes[1], (EVCTRL, 1)], RXEN);
        assert_eq!(mcu.get(EVCTRL), 1);
        pulses(&mut mcu, RXD, 0x55, BIT, 30);
        mcu.run_for(BIT);
        assert_eq!(mcu.get(STATUS) & RXCIF, 0);
        pulses(&mut mcu, "PA1", 0xA3, BIT, 30);
        mcu.run_for(BIT);
        assert_eq!(data(&mut mcu), (RXCIF, 0xA3));
    }
}

/// Section 24.3.3.2.7: "Double-Speed mode cannot be used". Sections 24.5.13 and
/// 24.5.14: the pulse lengths are configured before the transmitter and the
/// receiver are enabled.
#[test]
fn what_does_not_go_together_faults() {
    for (addr, value, text) in [
        (TXPLCTRL, 1, "a change of the pulse length"),
        (RXPLCTRL, 1, "a change of the pulse length"),
        (CTRLB, 1 << 1, "double speed or an auto-baud mode other than"),
        (CTRLB, 1 << 4, "start-of-frame detection other than"),
        (CTRLA, 1, "RS-485 mode other than"),
    ] {
        let mut mcu = bench(640, &[], TXEN | RXEN);
        assert_fault(&mcu.put(addr, value).unwrap_err(), "USART0", text);
    }
    let mut mcu = bench(640, &[(EVCTRL, 1), (CTRLA, LBME)], 0);
    mcu.put(CTRLB, RXEN).unwrap();
    assert_fault(&mcu.fault(), "USART0", "the loop-back mode together with the event input");
}
