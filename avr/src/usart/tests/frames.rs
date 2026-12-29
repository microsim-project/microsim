//! The frame formats, DS40002061B sections 20.4, 20.6 and 20.7, on USART0 of
//! the ATmega328P.

use super::*;
use crate::usart::{RXB8, TXB8, UBRR0L, UCSR0A, UCSZ02, UDR0, UPE};

/// The cycle at which a frame starts that the program of a [`Bench`] sends:
/// the first tick of the bit clock, which UBRR0L restarts at cycle 10, after
/// the write.
const START: u64 = 10 + BIT_CYCLES;

/// UCSR0C's parity modes, table 20-9.
const EVEN: u8 = 0b10 << 4;
const ODD: u8 = 0b11 << 4;

/// UCSR0B's and UCSR0C's bits for a format, tables 20-9 to 20-11.
fn format(data: u8, parity: u8, stop: u8) -> (u8, u8) {
    let (ucsz2, ucsz) = if data == 9 { (UCSZ02, 0b11) } else { (0, data - 5) };
    (ucsz2, parity | (stop - 1) << 3 | ucsz << 1)
}

/// The 30 formats of section 20.4, as data bits, parity mode and stop bits.
fn formats() -> impl Iterator<Item = (u8, u8, u8)> {
    (5..=9).flat_map(|data| {
        [0, EVEN, ODD].into_iter().flat_map(move |parity| [1, 2].map(|stop| (data, parity, stop)))
    })
}

/// The bits of a frame, figure 20-4. The parity bit is the exclusive-or of the
/// data bits, inverted if odd (section 20.4.1).
pub(super) fn bits((data, parity, stop): (u8, u8, u8), value: u16) -> Vec<bool> {
    let mut bits = vec![false];
    bits.extend((0..data).map(|bit| value >> bit & 1 != 0));
    let ones = bits.iter().filter(|&&bit| bit).count();
    match parity {
        EVEN => bits.push(ones % 2 == 1),
        ODD => bits.push(ones % 2 == 0),
        _ => {}
    }
    bits.extend((0..stop).map(|_| true));
    bits
}

/// A chip whose program does nothing, with the bench on its USART.
pub(super) struct Bench {
    pub(super) mcu: Standalone,
    /// Drives RXD, high at first.
    rxd: DriverId,
}

impl Bench {
    /// The USART on at 500 kBd with a frame format.
    pub(super) fn new((data, parity, stop): (u8, u8, u8)) -> Bench {
        let mut mcu = build(|a| {
            a.halt();
        });
        let rxd = sender_attach(&mut mcu);
        let mut bench = Bench { mcu, rxd };
        bench.run_to(10);
        let (ucsrb, ucsrc) = format(data, parity, stop);
        bench.write(UBRR0L, 1);
        bench.write(UCSR0C, ucsrc);
        bench.write(UCSR0B, TXEN | RXEN | ucsrb);
        bench
    }

    pub(super) fn write(&mut self, addr: u16, value: u8) {
        self.try_write(addr, value).unwrap();
    }

    /// Accesses are at the clock edge after the one that [`Bench::run_to`]
    /// went to.
    fn try_write(&mut self, addr: u16, value: u8) -> Result<(), Fault> {
        self.mcu.write(addr.into(), Size::Byte, value.into())
    }

    pub(super) fn read(&mut self, addr: u16) -> u8 {
        self.mcu.read(addr.into(), Size::Byte).unwrap() as u8
    }

    pub(super) fn run_to(&mut self, n: u64) {
        while !matches!(self.mcu.advance_to(cycle(n)), Ok(Stop::Deadline)) {
            assert!(self.mcu.sim.now() <= cycle(n));
        }
    }

    /// Have the sender put `bits` on RXD, from the cycle `start` on, and leave
    /// it high.
    pub(super) fn send(&mut self, start: u64, bits: &[bool]) {
        let ends = std::iter::once(&true);
        for (n, &high) in (0..).zip(bits.iter().chain(ends)) {
            let drive = if high { Drive::High } else { Drive::Low };
            self.mcu.driver_schedule(self.rxd, drive, cycle(start + n * BIT_CYCLES));
        }
    }
}

/// Section 20.4 and figure 20-4: a start bit, 5 to 9 data bits with the lowest
/// first, a parity bit if enabled, and 1 or 2 stop bits. Section 20.6.1: "the
/// most significant bits written to the UDRn are ignored" with fewer than 8
/// data bits. Section 20.6.3: TXCn is set when the "entire frame" is out.
#[test]
fn each_of_the_30_frame_formats_goes_out() {
    for format in formats() {
        // Data with an odd number of ones in some sizes and an even in others.
        for value in [0x1A5, 0x0D2] {
            let mut bench = Bench::new(format);
            let ucsrb = bench.read(UCSR0B);
            bench.write(UCSR0B, ucsrb | ((value >> 8) as u8 * TXB8));
            bench.write(UDR0, value as u8);
            let expected = bits(format, value);
            let end = START + expected.len() as u64 * BIT_CYCLES;
            bench.run_to(end - 2);
            assert_eq!(bench.read(UCSR0A) & TXC, 0, "{format:?}");
            bench.run_to(end - 1);
            assert_eq!(bench.read(UCSR0A) & TXC, TXC, "{format:?}");
            let txd = bench.mcu.pad("PD1").unwrap();
            let sent: Vec<bool> = (0..expected.len() as u64)
                .map(|n| START + n * BIT_CYCLES + BIT_CYCLES / 2)
                .map(|middle| bench.mcu.nets().level_at(txd, cycle(middle)) == Level::High)
                .collect();
            assert_eq!(sent, expected, "{format:?} {value:#x}");
        }
    }
}

/// Section 20.7.1: the receiver shifts bits in "until the first stop bit of a
/// frame is received", and unused bits of UDRn "will be masked to zero".
/// Section 20.7.2: the ninth is in RXB8n.
///
/// Sample 10 of the first stop bit is the last one that counts, 18 cycles into
/// it at 2 cycles per sample.
#[test]
fn each_of_the_30_frame_formats_is_received() {
    for format in formats() {
        for value in [0x1A5_u16, 0x0D2] {
            let mut bench = Bench::new(format);
            let frame = bits(format, value);
            let first_stop = (frame.len() - usize::from(format.2)) as u64;
            bench.send(42, &frame);
            let decided = 42 + first_stop * BIT_CYCLES + 18;
            bench.run_to(decided - 2);
            assert_eq!(bench.read(UCSR0A), UDRE, "{format:?}");
            bench.run_to(decided - 1);
            assert_eq!(bench.read(UCSR0A), RXC | UDRE, "{format:?} {value:#x}");
            let ninth = bench.read(UCSR0B) & RXB8 != 0;
            let received = u16::from(ninth) << 8 | u16::from(bench.read(UDR0));
            assert_eq!(received, value & ((1 << format.0) - 1), "{format:?}");
        }
    }
}

/// Section 20.4: "The Receiver ignores the second stop bit."
#[test]
fn the_receiver_takes_a_start_bit_in_place_of_a_second_stop_bit() {
    let mut bench = Bench::new((8, 0, 2));
    let mut both = bits((8, 0, 1), 0x35);
    both.extend(bits((8, 0, 1), 0xCA));
    bench.send(42, &both);
    bench.run_to(42 + 20 * BIT_CYCLES);
    for byte in [0x35, 0xCA] {
        assert_eq!(bench.read(UCSR0A), RXC | UDRE);
        assert_eq!(bench.read(UDR0), byte);
    }
}

/// Section 20.7.5: UPEn is set "if the next character that can be read from
/// the receive buffer had a Parity Error when received", and "is valid until
/// the receive buffer (UDRn) is read".
#[test]
fn a_wrong_parity_bit_sets_the_parity_error_flag_of_its_frame() {
    for parity in [EVEN, ODD] {
        let mut bench = Bench::new((8, parity, 1));
        let mut wrong = bits((8, parity, 1), 0x35);
        wrong[9] = !wrong[9];
        wrong.extend(bits((8, parity, 1), 0x35));
        bench.send(42, &wrong);
        bench.run_to(42 + 22 * BIT_CYCLES);
        assert_eq!(bench.read(UCSR0A), RXC | UDRE | UPE);
        assert_eq!(bench.read(UDR0), 0x35);
        assert_eq!(bench.read(UCSR0A), RXC | UDRE);
        assert_eq!(bench.read(UDR0), 0x35);
        assert_eq!(bench.read(UCSR0A), UDRE);
    }
}

/// Section 20.7.4: the FEn flag tells the state "of the first stop bit", which
/// comes after the parity bit.
#[test]
fn a_missing_stop_bit_after_the_parity_bit_is_a_frame_error() {
    let mut bench = Bench::new((7, EVEN, 1));
    let mut frame = bits((7, EVEN, 1), 0x35);
    *frame.last_mut().unwrap() = false;
    bench.send(42, &frame);
    bench.run_to(42 + 11 * BIT_CYCLES);
    assert_eq!(bench.read(UCSR0A), RXC | UDRE | FE);
}

/// Section 20.7.2: RXB8n is stored in the receive buffer, and a read of UDRn
/// changes it to that of the next frame. Section 20.11.3 has it read-only.
#[test]
fn the_ninth_bit_is_that_of_the_oldest_unread_frame() {
    let mut bench = Bench::new((9, 0, 1));
    let mut both = bits((9, 0, 1), 0x1AA);
    both.extend(bits((9, 0, 1), 0x055));
    bench.send(42, &both);
    bench.run_to(42 + 22 * BIT_CYCLES);
    let on = TXEN | RXEN | UCSZ02;
    assert_eq!(bench.read(UCSR0B), on | RXB8);
    bench.write(UCSR0B, on);
    assert_eq!(bench.read(UCSR0B), on | RXB8);
    assert_eq!(bench.read(UDR0), 0xAA);
    assert_eq!(bench.read(UCSR0B), on);
    bench.write(UCSR0B, on | RXB8);
    assert_eq!(bench.read(UCSR0B), on);
    assert_eq!(bench.read(UDR0), 0x55);
}

/// Section 20.6.2: "the ninth bit must be written to the TXB8 bit in UCSRnB
/// before the low byte of the character is written to UDRn", so a change after
/// that is for the next frame.
#[test]
fn the_ninth_bit_to_send_is_taken_as_udr0_is_written() {
    let mut bench = Bench::new((9, 0, 1));
    let on = TXEN | RXEN | UCSZ02;
    bench.write(UCSR0B, on | TXB8);
    bench.write(UDR0, 0);
    bench.write(UCSR0B, on);
    bench.run_to(START + 9 * BIT_CYCLES + 1);
    let txd = bench.mcu.pad("PD1").unwrap();
    assert_eq!(bench.mcu.nets().level(txd), Level::High);
    assert_eq!(bench.mcu.nets().level_at(txd, cycle(START + 9 * BIT_CYCLES - 1)), Level::Low);
}

/// Tables 20-9 and 20-11 have reserved settings. Section 20.11.4: UCPOLn is
/// "for synchronous mode only". Section 20.4 has the format be that of the
/// frames of the receiver and transmitter, so with both off it does nothing.
#[test]
fn a_reserved_frame_format_faults_once_the_receiver_or_transmitter_is_on() {
    let size = "a reserved USART character size (UCSZn2:0)";
    let parity = "a reserved USART parity mode (UPMn1:0)";
    let polarity = "a USART clock polarity in asynchronous mode (UCPOLn)";
    let reserved = [
        (UCSZ02, 0b00 << 1, size),
        (UCSZ02, 0b01 << 1, size),
        (UCSZ02, 0b10 << 1, size),
        (0, 0b01 << 4 | FRAME_8N1, parity),
        (0, FRAME_8N1 | 1, polarity),
    ];
    for (ucsrb, ucsrc, what) in reserved {
        let fault = in_atmega328p(in_peripheral("USART0", PeripheralFault::Undefined { what }));
        for enable in [TXEN, RXEN] {
            let run = |writes: [(u16, u8); 2]| {
                let mut mcu = build(|a| {
                    for (addr, value) in writes {
                        a.ldi(16, value).sts(addr, 16);
                    }
                    a.lds(17, UCSR0B).lds(18, UCSR0C).halt();
                });
                mcu.run(1000).map(|_| (mcu.cpu.r[17], mcu.cpu.r[18]))
            };
            assert_eq!(run([(UCSR0B, ucsrb), (UCSR0C, ucsrc)]), Ok((ucsrb, ucsrc)));
            assert_eq!(run([(UCSR0C, ucsrc), (UCSR0B, ucsrb | enable)]), Err(fault.clone()));
            assert_eq!(run([(UCSR0B, ucsrb | enable), (UCSR0C, ucsrc)]), Err(fault.clone()));
        }
    }
}

/// Section 20.4: "changing the setting of any of these bits will corrupt all
/// ongoing communication for both the Receiver and Transmitter." Section 20.5
/// sets the format with both on, before anything goes over the line.
#[test]
fn changing_the_frame_format_faults_in_the_middle_of_a_frame_only() {
    let run = |sends: bool, receives: bool, at: u64| {
        let mut bench = Bench::new((8, 0, 1));
        if sends {
            bench.write(UDR0, 0);
        }
        if receives {
            bench.send(42, &bits((8, 0, 1), 0));
        }
        bench.run_to(at);
        // The same format does nothing.
        bench.write(UCSR0C, FRAME_8N1);
        [(UCSR0C, FRAME_8N1 | EVEN), (UCSR0B, TXEN | RXEN | UCSZ02)]
            .map(|(addr, value)| bench.try_write(addr, value).is_ok())
    };
    let end = START + 10 * BIT_CYCLES;
    assert_eq!(run(false, false, 100), [true, true]);
    // Waiting for the bit clock, in the frame, and after it.
    for (at, works) in [(20, false), (100, false), (end - 2, false), (end - 1, true)] {
        assert_eq!(run(true, false, at), [works; 2], "sending at {at}");
    }
    for (at, works) in [(40, true), (50, false), (300, false), (end, true)] {
        assert_eq!(run(false, true, at), [works; 2], "receiving at {at}");
    }
}

/// Section 20.7.6: "disabling of the Receiver will be immediate. Data from
/// ongoing receptions will therefore be lost." Enabled again, the receiver
/// looks for the next start bit.
#[test]
fn disabling_the_receiver_loses_the_frame_that_is_coming_in() {
    let mut bench = Bench::new((8, 0, 1));
    bench.send(42, &bits((8, 0, 1), 0xFE));
    bench.run_to(200);
    bench.write(UCSR0B, 0);
    bench.write(UCSR0B, RXEN);
    // A frame that starts before the lost one would have ended.
    bench.send(300, &bits((8, 0, 1), 0x35));
    bench.run_to(300 + 10 * BIT_CYCLES);
    assert_eq!(bench.read(UCSR0A), RXC | UDRE);
    assert_eq!(bench.read(UDR0), 0x35);
    assert_eq!(bench.read(UCSR0A), UDRE);
}

/// Section 20.6.5: disabling the transmitter "will not become effective until
/// ongoing and pending transmissions are completed", and it "will no longer
/// override the TxDn pin" then.
#[test]
fn a_disabled_transmitter_sends_what_it_has_and_lets_go_of_txd() {
    let mut bench = Bench::new((8, 0, 1));
    let txd = bench.mcu.pad("PD1").unwrap();
    bench.write(UDR0, 0x35);
    bench.run_to(START + 10);
    bench.write(UDR0, 0xCA);
    bench.write(UCSR0B, 0);
    assert_eq!(bench.read(UCSR0B), 0);
    let end = START + 20 * BIT_CYCLES;
    bench.run_to(end - 1);
    assert_eq!(bench.mcu.nets().level(txd), Level::High);
    bench.run_to(end + 1);
    assert_eq!(bench.mcu.nets().level(txd), Level::Floating);
    assert_eq!(bench.read(UCSR0A), TXC | UDRE);
    let frames = decode(&bench.mcu, txd, BIT);
    assert_eq!(frames, [(cycle(START), 0x35), (cycle(START + 10 * BIT_CYCLES), 0xCA)]);
}

/// Section 20.6.5: a transmitter that is enabled again before it is done keeps
/// TXD. One that has nothing to send lets go at once.
#[test]
fn a_transmitter_enabled_again_while_it_sends_keeps_txd() {
    let mut bench = Bench::new((8, 0, 1));
    let txd = bench.mcu.pad("PD1").unwrap();
    bench.write(UDR0, 0x35);
    bench.run_to(100);
    bench.write(UCSR0B, 0);
    bench.run_to(200);
    bench.write(UCSR0B, TXEN);
    bench.run_to(START + 11 * BIT_CYCLES);
    assert_eq!(bench.mcu.nets().level(txd), Level::High);
    bench.write(UCSR0B, 0);
    bench.run_to(START + 12 * BIT_CYCLES);
    assert_eq!(bench.mcu.nets().level(txd), Level::Floating);
}

/// Table 20-8: synchronous and master SPI mode have no model, and 10 is
/// reserved.
#[test]
fn the_other_modes_fault_even_while_the_usart_is_off() {
    let synchronous =
        PeripheralFault::Unmodelled { what: "the USART's synchronous and SPI modes (UMSELn1:0)" };
    let reserved = PeripheralFault::Undefined { what: "a reserved USART mode (UMSELn1:0)" };
    for (mode, fault) in [(0b01, synchronous.clone()), (0b10, reserved), (0b11, synchronous)] {
        let mut mcu = build(|a| {
            a.ldi(16, mode << 6).sts(UCSR0C, 16).halt();
        });
        assert_eq!(mcu.run(1000), Err(in_atmega328p(in_peripheral("USART0", fault))));
    }
}
