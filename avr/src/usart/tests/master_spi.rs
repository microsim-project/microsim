//! Master SPI mode, DS40002061B chapter 21, on USART0 of the ATmega328P: XCK is
//! PD4, TXD PD1 and RXD PD0.

use super::*;
use crate::usart::{MPCM, TXB8, UBRR0L, UCPHA, UCPOL, UCSR0A, UCSZ02, UDORD, UDR0, USBS};

const DDRD: u16 = 0x2A;
const XCK: u8 = 1 << 4;
const MASTER_SPI: u8 = 0b11 << 6;

/// Half a period of XCK with UBRR0 = 3: section 21.3, a bit is 2 (UBRR + 1)
/// cycles.
const HALF: u64 = 4;
const BYTE: u64 = 16 * HALF;
/// The cycle at which the first byte starts: the first tick of the bit clock,
/// which UBRR0L restarts at cycle 10, after a write at the same cycle.
const START: u64 = 10 + 2 * HALF;

/// A chip whose program does nothing, with the bench on its USART.
struct Bench {
    mcu: Standalone,
    rxd: DriverId,
    xck: NetId,
    txd: NetId,
}

impl Bench {
    /// The USART on in master SPI mode with `ucsrc`'s bits, in the order of the
    /// example of section 21.5.1: XCK as an output, the mode, the enables, and
    /// then the baud rate.
    fn new(ucsrc: u8) -> Bench {
        let mut bench = Bench::off();
        bench.write(DDRD, XCK);
        bench.write(UCSR0C, MASTER_SPI | ucsrc);
        bench.write(UCSR0B, TXEN | RXEN);
        bench.write(UBRR0L, 3);
        bench
    }

    fn off() -> Bench {
        let mut mcu = build(|a| {
            a.halt();
        });
        let rxd = sender_attach(&mut mcu);
        let [xck, txd] = ["PD4", "PD1"].map(|pin| mcu.pad(pin).unwrap());
        let mut bench = Bench { mcu, rxd, xck, txd };
        bench.run_to(10);
        bench
    }

    fn write(&mut self, addr: u16, value: u8) {
        self.try_write(addr, value).unwrap();
    }

    /// Accesses are at the clock edge after the one that [`Bench::run_to`]
    /// went to.
    fn try_write(&mut self, addr: u16, value: u8) -> Result<(), Fault> {
        self.mcu.write(addr.into(), Size::Byte, value.into())
    }

    fn read(&mut self, addr: u16) -> u8 {
        self.mcu.read(addr.into(), Size::Byte).unwrap() as u8
    }

    fn run_to(&mut self, n: u64) {
        while !matches!(self.mcu.advance_to(cycle(n)), Ok(Stop::Deadline)) {
            assert!(self.mcu.sim.now() <= cycle(n));
        }
    }

    /// The cycles at which XCK changes from `from` on, and its new levels.
    fn edges(&self, from: u64) -> Vec<(u64, Level)> {
        let history = self.mcu.nets().history(self.xck).iter();
        history
            .map(|&(time, level)| (time.as_ps() / CYCLE_PS, level))
            .filter(|&(n, _)| n >= from)
            .collect()
    }

    /// The bits on TXD just before the cycles that sample, first to last.
    fn sent(&self, samples: &[u64]) -> Vec<bool> {
        let before = |&n: &u64| cycle(n) - Time::from_ps(1);
        samples
            .iter()
            .map(|n| self.mcu.nets().level_at(self.txd, before(n)) == Level::High)
            .collect()
    }
}

/// The bits of `byte` in the order that UDORD gives (section 21.8.4).
fn bits(byte: u8, ucsrc: u8) -> Vec<bool> {
    let order = |n: u8| if ucsrc & UDORD != 0 { n } else { 7 - n };
    (0..8).map(|n| byte >> order(n) & 1 != 0).collect()
}

/// The cycles of the sampling edges of a byte that starts at `start`: the
/// leading ones, or the trailing ones with UCPHA (table 21-2).
fn samples(start: u64, ucsrc: u8) -> Vec<u64> {
    let first = if ucsrc & UCPHA != 0 { 2 } else { 1 };
    (0..8).map(|bit| start + (first + 2 * bit) * HALF).collect()
}

/// UCSR0C's bits for the four data modes and both orders.
fn modes() -> impl Iterator<Item = u8> {
    (0..8).inspect(|bits| assert_eq!(bits & !(UDORD | UCPHA | UCPOL), 0))
}

/// Table 21-2 and figure 21-1: XCK idles at UCPOL's level, and a bit is set up
/// on the edge opposite to the one it is sampled at. Table 21-1 gives the rate,
/// and section 21.5 the order. The slave here changes RXD at the setup edges,
/// or before the first leading one.
#[test]
fn a_byte_is_exchanged_in_each_data_mode_and_order() {
    for ucsrc in modes() {
        let mut bench = Bench::new(ucsrc);
        let (idle, active) = match ucsrc & UCPOL {
            0 => (Level::Low, Level::High),
            _ => (Level::High, Level::Low),
        };
        bench.write(UDR0, 0x2D);
        let samples = samples(START, ucsrc);
        for (&sample, high) in samples.iter().zip(bits(0x4E, ucsrc)) {
            let drive = if high { Drive::High } else { Drive::Low };
            bench.mcu.driver_schedule(bench.rxd, drive, cycle(sample - HALF));
        }
        bench.run_to(START);
        assert_eq!(bench.mcu.nets().level(bench.xck), idle, "{ucsrc:#b}");
        bench.run_to(START + BYTE + 2 * HALF);
        let edges: Vec<_> =
            (1..=16).map(|n| (START + n * HALF, if n % 2 == 1 { active } else { idle })).collect();
        assert_eq!(bench.edges(START), edges, "{ucsrc:#b}");
        assert_eq!(bench.sent(&samples), bits(0x2D, ucsrc), "{ucsrc:#b}");
        assert_eq!(bench.read(UCSR0A), RXC | TXC | UDRE, "{ucsrc:#b}");
        assert_eq!(bench.read(UDR0), 0x4E, "{ucsrc:#b}");
        // Section 21.5: "the communication line can be set to an idle (high)
        // state".
        assert_eq!(bench.mcu.nets().level(bench.txd), Level::High, "{ucsrc:#b}");
    }
}

/// Section 21.5: "When a complete frame is transmitted, a new frame can
/// directly follow it", and TXCn then tells of the end of both.
#[test]
fn two_bytes_go_out_without_a_gap() {
    for ucsrc in modes() {
        let mut bench = Bench::new(ucsrc);
        bench.write(UDR0, 0xA5);
        bench.run_to(START + 1);
        assert_eq!(bench.read(UCSR0A), UDRE);
        bench.write(UDR0, 0x3C);
        let end = START + 2 * BYTE;
        bench.run_to(end - 2);
        assert_eq!(bench.read(UCSR0A) & TXC, 0);
        bench.run_to(end - 1);
        assert_eq!(bench.read(UCSR0A) & TXC, TXC);
        bench.run_to(end + 100);
        let edges: Vec<u64> = bench.edges(START).into_iter().map(|(n, _)| n).collect();
        let expected: Vec<u64> = (1..=32).map(|n| START + n * HALF).collect();
        assert_eq!(edges, expected, "{ucsrc:#b}");
        for (start, byte) in [(START, 0xA5), (START + BYTE, 0x3C)] {
            assert_eq!(bench.sent(&samples(start, ucsrc)), bits(byte, ucsrc), "{ucsrc:#b}");
        }
    }
}

/// Section 21.6: "if four bytes are transferred, byte 1 first, then byte 2, 3,
/// and 4, and the UDRn is not read before all transfers are completed, then
/// byte 3 to be received will be lost, and not byte 1." Section 21.6.1: DORn
/// "is always read as zero".
#[test]
fn of_four_unread_bytes_the_third_is_lost() {
    let mut bench = Bench::new(0);
    let bytes = [0x11, 0x22, 0x33, 0x44];
    for (n, byte) in (0..).zip(bytes) {
        for (sample, high) in samples(START + n * BYTE, 0).into_iter().zip(bits(byte, 0)) {
            let drive = if high { Drive::High } else { Drive::Low };
            bench.mcu.driver_schedule(bench.rxd, drive, cycle(sample - HALF));
        }
    }
    for n in 0..4 {
        bench.write(UDR0, 0);
        bench.run_to(START + n * BYTE + 1);
    }
    bench.run_to(START + 5 * BYTE);
    for byte in [0x11, 0x22, 0x44] {
        assert_eq!(bench.read(UCSR0A), RXC | TXC | UDRE);
        assert_eq!(bench.read(UDR0), byte);
    }
    assert_eq!(bench.read(UCSR0A), TXC | UDRE);
}

/// Section 21.6: "Enabling the receiver is optional". Section 21.8.3: "Only
/// enabling the receiver in MSPI mode has no meaning since it is the
/// transmitter that controls the transfer clock".
#[test]
fn the_transmitter_works_alone_and_the_receiver_does_not() {
    let mut bench = Bench::new(0);
    bench.write(UCSR0B, TXEN);
    bench.write(UDR0, 0xA5);
    bench.run_to(START + 2 * BYTE);
    assert_eq!(bench.edges(START).len(), 16);
    assert_eq!(bench.read(UCSR0A), TXC | UDRE);

    let mut bench = Bench::new(0);
    bench.write(UCSR0B, RXEN);
    send(&mut bench.mcu, bench.rxd, cycle(100), BIT, 0xA5, true);
    bench.run_to(1000);
    assert_eq!(bench.edges(START), []);
    assert_eq!(bench.read(UCSR0A), UDRE);
}

/// Table 14-10: UMSEL overrides the port value of XCK, and DDRD4 goes on
/// deciding the direction. The polarity is there before the first byte.
#[test]
fn xck_has_its_idle_level_from_when_the_mode_is_selected() {
    let mut bench = Bench::off();
    bench.write(UCSR0C, MASTER_SPI | UCPOL);
    bench.run_to(20);
    assert_eq!(bench.mcu.nets().level(bench.xck), Level::Floating);
    bench.write(DDRD, XCK);
    bench.run_to(30);
    assert_eq!(bench.mcu.nets().level(bench.xck), Level::High);
    bench.write(UCSR0C, FRAME_8N1);
    bench.run_to(40);
    assert_eq!(bench.mcu.nets().level(bench.xck), Level::Low);
}

/// Section 21.3: the direction of XCK "must be set to one (i.e. as output) for
/// the USART in MSPIM to operate correctly".
#[test]
fn a_byte_with_xck_as_an_input_faults() {
    let mut bench = Bench::new(0);
    bench.write(DDRD, 0);
    bench.write(UDR0, 0);
    let what = "a byte in the USART's master SPI mode with XCKn as an input (DDR_XCKn)";
    let fault = in_peripheral("USART0", PeripheralFault::Undefined { what });
    assert_eq!(bench.mcu.advance_to(cycle(100)), Err(in_atmega328p(fault)));
}

/// A slave that does not drive MISO leaves noise to sample on hardware.
#[test]
fn a_floating_rxd_is_a_finding_at_a_sampling_edge() {
    let mut bench = Bench::new(0);
    bench.mcu.drive(bench.rxd, Drive::HighZ);
    bench.write(UDR0, 0);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, time, .. }, .. }) =
        bench.mcu.advance_to(cycle(200))
    else {
        panic!("no finding")
    };
    assert_eq!((kind, time), (FindingKind::FloatingInput, cycle(START + HALF)));
}

/// Section 21.4 and 21.5: changing the mode or the order "will corrupt all
/// ongoing communication".
#[test]
fn changing_the_data_mode_faults_in_the_middle_of_a_byte_only() {
    let mut bench = Bench::new(0);
    bench.write(UCSR0C, MASTER_SPI | UCPHA);
    bench.write(UDR0, 0);
    bench.run_to(START + 10);
    bench.write(UCSR0C, MASTER_SPI | UCPHA);
    for ucsrc in [MASTER_SPI, MASTER_SPI | UCPHA | UDORD, FRAME_8N1] {
        assert!(bench.try_write(UCSR0C, ucsrc).is_err(), "{ucsrc:#b}");
    }
    bench.run_to(START + 2 * BYTE);
    bench.write(UCSR0C, MASTER_SPI);
}

/// Sections 21.8.2 to 21.8.4: the bits that the mode has no use for "must be
/// written to zero".
#[test]
fn the_reserved_bits_of_the_mode_fault() {
    let on = TXEN | RXEN;
    let reserved =
        [(UCSR0A, MPCM), (UCSR0B, on | UCSZ02), (UCSR0B, on | TXB8), (UCSR0C, MASTER_SPI | USBS)];
    for (addr, value) in reserved {
        assert!(Bench::new(0).try_write(addr, value).is_err(), "{addr:#x} {value:#b}");
    }
}
