//! Synchronous mode, DS40002061B sections 20.3.3 and 20.3.4, on USART0 of the
//! ATmega328P: XCK is PD4, TXD PD1 and RXD PD0.

use super::frames::{EVEN, bits, format, formats};
use super::*;
use crate::exint::{EICRA, EIMSK};
use crate::power::PRR0;
use crate::sleep::Mode;
use crate::system::SMCR;
use crate::usart::{MPCM, RXB8, UBRR0L, UCPOL, UCSR0A, UCSZ02, UDR0, UPE};

const DDRD: u16 = 0x2A;
const XCK: u8 = 1 << 4;
const SYNCHRONOUS: u8 = 0b01 << 6;
const ON: u8 = TXEN | RXEN;

/// Half a bit with UBRR0 = 3: table 20-1, a bit is 2 (UBRR + 1) cycles.
const HALF: u64 = 4;
const PERIOD: u64 = 2 * HALF;
/// The cycle at which a master's first frame starts: the second tick of the
/// baud-rate generator, which UBRR0L restarts at cycle 10.
const START: u64 = 10 + PERIOD;

type Frame = (u8, u8, u8);
const EIGHT: Frame = (8, 0, 1);

/// A chip whose program does nothing, with the bench on its USART.
struct Bench {
    mcu: Standalone,
    /// Drives RXD, high at first.
    rxd: DriverId,
    /// Drives XCK, at nothing at first.
    clock: DriverId,
    xck: NetId,
    txd: NetId,
}

impl Bench {
    fn on(mut mcu: Standalone) -> Bench {
        let rxd = sender_attach(&mut mcu);
        let [xck, txd] = ["PD4", "PD1"].map(|pin| mcu.pad(pin).unwrap());
        let master = mcu.sim.component_add("master", None);
        mcu.sim.rails_set(master, mcu.rails);
        let clock = mcu.nets_mut().driver_add(xck, master, Electrical::PLACEHOLDER);
        Bench { mcu, rxd, clock, xck, txd }
    }

    fn new() -> Bench {
        let mut bench = Bench::on(build(|a| {
            a.halt();
        }));
        bench.run_to(10);
        bench
    }

    /// A master with `cpol`, UCPOL or 0.
    fn master((data, parity, stop): Frame, cpol: u8) -> Bench {
        let mut bench = Bench::new();
        let (ucsrb, ucsrc) = format(data, parity, stop);
        bench.write(DDRD, XCK);
        bench.write(UBRR0L, 3);
        bench.write(UCSR0C, SYNCHRONOUS | ucsrc | cpol);
        bench.write(UCSR0B, ON | ucsrb);
        bench
    }

    /// A slave, whose XCK the bench has at the level before the first change
    /// of TXD.
    fn slave((data, parity, stop): Frame, cpol: u8) -> Bench {
        let mut bench = Bench::new();
        bench.mcu.drive(bench.clock, drive(cpol != 0));
        bench.run_to(12);
        let (ucsrb, ucsrc) = format(data, parity, stop);
        bench.write(UCSR0C, SYNCHRONOUS | ucsrc | cpol);
        bench.write(UCSR0B, ON | ucsrb);
        bench
    }

    /// Clock a slave with `n` bits of `period` cycles from `start` on: the
    /// first half after the edge that changes TXD.
    fn clock(&mut self, cpol: u8, start: u64, period: u64, n: u64) {
        for bit in 0..n {
            let changes = start + bit * period;
            self.mcu.driver_schedule(self.clock, drive(cpol == 0), cycle(changes));
            self.mcu.driver_schedule(self.clock, drive(cpol != 0), cycle(changes + period / 2));
        }
    }

    /// Have the bench put `bits` on RXD, from `start` on, and leave it high.
    fn send(&mut self, start: u64, period: u64, bits: &[bool]) {
        for (n, &high) in (0..).zip(bits.iter().chain([&true])) {
            self.mcu.driver_schedule(self.rxd, drive(high), cycle(start + n * period));
        }
    }

    /// TXD in the middle of `n` bits that start at `start`.
    fn sent(&self, start: u64, period: u64, n: usize) -> Vec<bool> {
        let middle = |bit| cycle(start + bit * period + period / 2);
        let level = |bit| self.mcu.nets().level_at(self.txd, middle(bit));
        (0..n as u64).map(|bit| level(bit) == Level::High).collect()
    }

    /// The changes of a net from the cycle `from` on, in cycles.
    fn changes(&self, net: NetId, from: u64) -> Vec<(u64, Level)> {
        let history = self.mcu.nets().history(net).iter();
        history
            .map(|&(time, level)| (time.as_ps() / CYCLE_PS, level))
            .filter(|&(n, _)| n >= from)
            .collect()
    }

    fn write(&mut self, addr: u16, value: u8) {
        self.mcu.write(addr.into(), Size::Byte, value.into()).unwrap();
    }

    fn read(&mut self, addr: u16) -> u8 {
        self.mcu.read(addr.into(), Size::Byte).unwrap() as u8
    }

    fn run_to(&mut self, n: u64) {
        while !matches!(self.mcu.advance_to(cycle(n)), Ok(Stop::Deadline)) {
            assert!(self.mcu.sim.now() <= cycle(n));
        }
    }

    /// The kind and the time of the finding, or the fault, that comes before
    /// the cycle `n`.
    fn finding(&mut self, n: u64) -> (FindingKind, Time) {
        match self.mcu.advance_to(cycle(n)) {
            Err(Fault::Component { fault: ComponentFault::Finding { kind, time, .. }, .. }) => {
                (kind, time)
            }
            other => panic!("no finding, but {other:?}"),
        }
    }
}

fn drive(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Table 20-1: a bit is 2 (UBRR + 1) cycles. Figure 20-3 and table 20-12: with
/// UCPOL clear TXD changes at the rising edges of XCK, with UCPOL set at the
/// falling ones. Section 20.4: the frames are those of the asynchronous mode.
#[test]
fn a_master_sends_each_frame_format_with_its_clock() {
    for cpol in [0, UCPOL] {
        for format in formats() {
            let mut bench = Bench::master(format, cpol);
            bench.write(UDR0, 0xD2);
            let frame = bits(format, 0xD2);
            let end = START + frame.len() as u64 * PERIOD;
            bench.run_to(end - 2);
            assert_eq!(bench.read(UCSR0A), UDRE, "{format:?}");
            bench.run_to(end - 1);
            assert_eq!(bench.read(UCSR0A), UDRE | TXC, "{format:?}");
            assert_eq!(bench.sent(START, PERIOD, frame.len()), frame, "{format:?}");
            let changing = if cpol == 0 { Level::High } else { Level::Low };
            for (n, _) in bench.changes(bench.txd, START) {
                assert!(bench.changes(bench.xck, START).contains(&(n, changing)), "{n}");
            }
            let edges: Vec<u64> =
                bench.changes(bench.xck, START).into_iter().map(|(n, _)| n).collect();
            let expected: Vec<u64> = (START..=end).step_by(HALF as usize).collect();
            assert_eq!(edges, expected, "{format:?}");
        }
    }
}

/// Section 20.3.4: RXD "is sampled at the opposite XCKn clock edge of the edge
/// the data output (TxDn) is changed", so in the middle of a bit that a slave
/// puts out as TXD changes. RXC is raised with the first stop bit.
#[test]
fn a_master_receives_each_frame_format() {
    for cpol in [0, UCPOL] {
        for format in formats() {
            let mut bench = Bench::master(format, cpol);
            let frame = bits(format, 0xD2);
            bench.send(START + PERIOD, PERIOD, &frame);
            let first_stop = (frame.len() - usize::from(format.2)) as u64;
            let sampled = START + PERIOD + first_stop * PERIOD + HALF;
            bench.run_to(sampled - 2);
            assert_eq!(bench.read(UCSR0A), UDRE, "{format:?}");
            bench.run_to(sampled - 1);
            assert_eq!(bench.read(UCSR0A), UDRE | RXC, "{format:?}");
            assert_eq!(bench.read(UDR0), 0xD2 & ((1u16 << format.0) - 1) as u8, "{format:?}");
        }
    }
}

/// Section 20.7: "the clock on the XCKn pin will be used as transfer clock" by
/// the receiver too, so a master makes it with the receiver alone. Turned off,
/// it leaves XCK at the level before a change of TXD.
#[test]
fn a_masters_clock_runs_while_the_receiver_or_the_transmitter_is_on() {
    for enable in [TXEN, RXEN] {
        let mut bench = Bench::master(EIGHT, 0);
        bench.run_to(100);
        bench.write(UCSR0B, enable);
        bench.run_to(200);
        assert_eq!(bench.changes(bench.xck, 120).len(), 20);
        bench.write(UCSR0B, 0);
        bench.run_to(210);
        assert_eq!(bench.mcu.nets().level(bench.xck), Level::Low);
        bench.run_to(300);
        assert_eq!(bench.changes(bench.xck, 210), []);
    }
}

/// Section 20.3.3: XCK goes through a synchroniser and an edge detector, with
/// "a two CPU clock period delay", and works up to fosc/4. TXD changes after
/// that and RXD is taken at the other edge.
#[test]
fn a_slave_sends_and_receives_each_frame_format_with_the_masters_clock() {
    for (cpol, period) in [(0, 4), (UCPOL, 4), (0, 10), (UCPOL, 32)] {
        for format in formats() {
            let mut bench = Bench::slave(format, cpol);
            bench.write(UDR0, 0x2D);
            let (out, back) = (bits(format, 0x2D), bits(format, 0xD2));
            let n = out.len();
            bench.send(50, period, &back);
            bench.clock(cpol, 50, period, n as u64 + 1);
            bench.run_to(50 + (n as u64 + 1) * period);
            assert_eq!(bench.changes(bench.txd, 20)[0], (52, Level::Low), "{format:?}");
            assert_eq!(bench.sent(52, period, n), out, "{format:?}");
            assert_eq!(bench.read(UCSR0A), UDRE | RXC | TXC, "{format:?}");
            assert_eq!(bench.read(UDR0), 0xD2 & ((1u16 << format.0) - 1) as u8, "{format:?}");
        }
    }
}

/// Section 20.6.3: TXC is raised once the frame "has been shifted out", which
/// takes a slave one more edge of the master's clock.
#[test]
fn a_slave_waits_for_the_masters_clock() {
    let mut bench = Bench::slave(EIGHT, 0);
    bench.write(UDR0, 0x2D);
    bench.run_to(1000);
    assert_eq!(bench.mcu.nets().level(bench.txd), Level::High);
    bench.clock(0, 1000, 8, 10);
    bench.run_to(2000);
    assert_eq!(bench.sent(1002, 8, 10), bits(EIGHT, 0x2D));
    assert_eq!(bench.read(UCSR0A), UDRE);
    bench.clock(0, 2000, 8, 1);
    bench.run_to(2010);
    assert_eq!(bench.read(UCSR0A), UDRE | TXC);
}

/// Section 20.4: "a complete frame [...] can be directly followed by a new
/// frame".
#[test]
fn frames_follow_each_other_without_a_gap() {
    let mut bench = Bench::master(EIGHT, 0);
    bench.write(UDR0, 0x2D);
    bench.send(START, PERIOD, &[bits(EIGHT, 0xA5), bits(EIGHT, 0x3C)].concat());
    bench.run_to(START + 1);
    bench.write(UDR0, 0xD2);
    bench.run_to(START + 21 * PERIOD);
    let sent = bench.sent(START, PERIOD, 20);
    assert_eq!(sent, [bits(EIGHT, 0x2D), bits(EIGHT, 0xD2)].concat());
    for byte in [0xA5, 0x3C] {
        assert_eq!(bench.read(UCSR0A), UDRE | RXC | TXC);
        assert_eq!(bench.read(UDR0), byte);
    }
}

/// Sections 20.7.4, 20.7.5 and 20.9 make no difference between the modes.
#[test]
fn errors_and_addresses_are_told_as_in_asynchronous_mode() {
    let mut bench = Bench::master((8, EVEN, 1), 0);
    let mut frame = bits((8, EVEN, 1), 0x2D);
    frame[9] = !frame[9];
    frame[10] = false;
    bench.send(START, PERIOD, &frame);
    bench.run_to(START + 12 * PERIOD);
    assert_eq!(bench.read(UCSR0A), UDRE | RXC | FE | UPE);

    let nine = (9, 0, 1);
    let mut bench = Bench::master(nine, 0);
    bench.write(UCSR0A, MPCM);
    bench.send(START, PERIOD, &[bits(nine, 0x011), bits(nine, 0x122)].concat());
    bench.run_to(START + 24 * PERIOD);
    assert_eq!(bench.read(UCSR0B), ON | UCSZ02 | RXB8);
    assert_eq!(bench.read(UDR0), 0x22);
    assert_eq!(bench.read(UCSR0A), UDRE | MPCM);
}

/// Section 20.6.5: a disabled transmitter sends what it has, for which a
/// master's clock goes on.
#[test]
fn a_disabled_master_finishes_its_frame() {
    let mut bench = Bench::master(EIGHT, 0);
    bench.write(UDR0, 0x2D);
    bench.run_to(START + 1);
    bench.write(UCSR0B, 0);
    bench.run_to(START + 12 * PERIOD);
    assert_eq!(bench.sent(START, PERIOD, 10), bits(EIGHT, 0x2D));
    assert_eq!(bench.mcu.nets().level(bench.txd), Level::Floating);
    assert_eq!(bench.changes(bench.xck, START + 10 * PERIOD + 2), []);
}

/// Section 20.3.3: "the maximum external XCKn clock frequency is limited" to
/// fosc/4.
#[test]
fn a_clock_faster_than_a_quarter_of_the_system_clock_is_a_finding() {
    let mut bench = Bench::slave(EIGHT, 0);
    bench.clock(0, 50, 2, 1);
    assert_eq!(bench.finding(100), (FindingKind::ClockFrequency, cycle(51)));
}

/// A slave without a master on XCK gets noise for a clock on hardware.
#[test]
fn a_floating_xck_is_a_finding() {
    let mut bench = Bench::new();
    bench.write(UCSR0C, SYNCHRONOUS | FRAME_8N1);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, .. }, .. }) =
        bench.mcu.write(UCSR0B.into(), Size::Byte, RXEN.into())
    else {
        panic!("no finding")
    };
    assert_eq!((kind, net.as_deref()), (FindingKind::FloatingInput, Some("PD4")));
}

/// Section 20.3: DDR_XCK decides whether the clock is internal or external. The
/// datasheet does not say what a frame under way does if it changes.
#[test]
fn changing_the_direction_of_xck_faults_during_a_frame_only() {
    let mut bench = Bench::master(EIGHT, 0);
    bench.mcu.drive(bench.clock, Drive::PullDown);
    bench.write(DDRD, 0);
    bench.run_to(100);
    bench.write(DDRD, XCK);
    bench.run_to(200);
    bench.write(UDR0, 0);
    bench.run_to(220);
    bench.write(DDRD, 0);
    let what = "changing XCKn's direction during a frame of the USART (DDR_XCKn)";
    let fault = in_peripheral("USART0", PeripheralFault::Undefined { what });
    assert_eq!(bench.mcu.advance_to(cycle(300)), Err(in_atmega328p(fault)));
}

/// Section 10.9: "The USART should be re initialized" after PRUSART0, and what
/// a slave makes of the clock meanwhile the datasheet does not say.
#[test]
fn stopping_the_clock_of_a_slave_faults() {
    let mut bench = Bench::slave(EIGHT, 0);
    let stopped = bench.mcu.write(PRR0.into(), Size::Byte, 1 << 1);
    assert!(stopped.is_err() || bench.mcu.advance_to(cycle(100)).is_err());
}

/// Section 9.1.2: clkI/O clocks the USART, and table 10-1 has power-down mode
/// stop it. A slave does not see the edges of XCK then, and receives again once
/// the chip is awake.
#[test]
fn a_slave_misses_the_clock_in_sleep_which_is_a_finding() {
    const HANDLER: u16 = 64;
    let chip = || {
        let mut bench = Bench::on(build(|a| {
            a.jmp(HANDLER + 8);
            while a.here() < HANDLER {
                a.jmp(HANDLER);
            }
            a.ldi(16, 0).sts(EIMSK, 16).reti();
            while a.here() < HANDLER + 8 {
                a.nop();
            }
            a.ldi(16, SYNCHRONOUS | FRAME_8N1).sts(UCSR0C, 16);
            a.ldi(16, RXEN).sts(UCSR0B, 16);
            a.ldi(16, 0).sts(EICRA, 16).ldi(16, 1).sts(EIMSK, 16);
            a.ldi(16, (Mode::PowerDown.code() as u8) << 1 | 1).sts(SMCR, 16).sei().sleep();
            let done = a.here();
            a.rjmp(done);
        }));
        bench.mcu.drive(bench.clock, Drive::Low);
        let int0 = bench.mcu.pad("PD2").unwrap();
        let button = bench.mcu.sim.component_add("button", None);
        bench.mcu.sim.rails_set(button, bench.mcu.rails);
        let button = bench.mcu.nets_mut().driver_add(int0, button, Electrical::PLACEHOLDER);
        bench.mcu.drive(button, Drive::High);
        bench.mcu.driver_schedule(button, Drive::Low, cycle(2000));
        bench
    };
    // Up to 16K CK of start-up time after INT0 (table 9-6).
    const AWAKE: u64 = 20_000;
    let mut bench = chip();
    bench.clock(0, 1000, 8, 1);
    assert_eq!(bench.finding(AWAKE), (FindingKind::ClockStopped, cycle(1000)));

    let mut bench = chip();
    bench.run_to(AWAKE);
    bench.send(AWAKE + 8, 8, &bits(EIGHT, 0x2D));
    bench.clock(0, AWAKE, 8, 12);
    bench.run_to(AWAKE + 200);
    assert_eq!(bench.read(UCSR0A), UDRE | RXC);
    assert_eq!(bench.read(UDR0), 0x2D);
}
