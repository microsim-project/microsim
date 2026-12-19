//! A serial port (8 data bits, no parity, one stop bit) on two nets, such
//! as a USB serial adapter wired to a chip's RXD and TXD pins.
//!
//! It keeps its own time, as a real one does: bits are spaced by the baud
//! rate it was given, whatever the other end does.

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Resistances};
use microsim_core::sim::{Builder, Signal, State, TaskCx, Time};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// One received frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    pub byte: u8,
    /// When the start bit began.
    pub start: Time,
    /// The line was not high in the middle of the stop bit.
    pub framing_error: bool,
}

/// A serial port. Its methods are for use inside tasks.
///
/// It listens all the time, also while it sends, and keeps what arrives
/// until it is asked for.
#[derive(Clone)]
pub struct SerialPort {
    cx: TaskCx,
    tx: DriverId,
    baud: u64,
    received: State<VecDeque<Frame>>,
    arrived: Signal,
}

/// The time from the start of a frame to the end of its `bits`-th bit.
/// Computed from the start each time, so that a bit time that is not a
/// whole number of picoseconds does not add up to an error.
fn span(baud: u64, bits: u64) -> Time {
    Time::from_ps(
        u64::try_from(u128::from(bits) * 1_000_000_000_000 / u128::from(baud))
            .expect("time overflowed"),
    )
}

impl SerialPort {
    /// Attach a port that drives `tx` and listens on `rx`. Seen from a
    /// chip, `tx` is the net of its RXD pin and `rx` that of its TXD pin.
    /// The line it drives is high, the idle level, from now on.
    pub fn new(sim: &mut Builder, tx: NetId, rx: NetId, baud: u64) -> SerialPort {
        assert!(baud > 0, "baud rate out of range");
        let tx = sim.add_driver(tx, RESISTANCES);
        sim.drive(tx, Drive::High);
        let received = sim.state(VecDeque::new());
        let arrived = sim.signal();
        sim.spawn({
            let received = received.clone();
            move |cx| listen(cx, rx, baud, received, arrived)
        });
        SerialPort { cx: sim.cx(), tx, baud, received, arrived }
    }

    /// Send one byte. Returns at the end of its stop bit.
    pub async fn send_byte(&self, byte: u8) {
        let start = self.cx.now();
        // Start bit, data bits with the lowest first, stop bit.
        let bits =
            [false].into_iter().chain((0..8).map(|index| byte >> index & 1 != 0)).chain([true]);
        for (index, high) in (1..).zip(bits) {
            self.cx.drive(self.tx, if high { Drive::High } else { Drive::Low });
            self.cx.until(start + span(self.baud, index)).await;
        }
    }

    /// Send bytes back to back.
    pub async fn send(&self, bytes: &[u8]) {
        for &byte in bytes {
            self.send_byte(byte).await;
        }
    }

    /// The next frame that has arrived or will arrive.
    pub async fn receive(&mut self) -> Frame {
        loop {
            if let Some(frame) = self.received.with(VecDeque::pop_front) {
                return frame;
            }
            self.arrived.wait().await;
        }
    }

    /// The next `count` bytes. Panics on a framing error.
    pub async fn receive_bytes(&mut self, count: usize) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(count);
        for _ in 0..count {
            let frame = self.receive().await;
            assert!(
                !frame.framing_error,
                "framing error in the frame that started at {}",
                frame.start
            );
            bytes.push(frame.byte);
        }
        bytes
    }
}

/// The receiver: find each falling edge and sample the middle of the ten
/// bits that follow.
async fn listen(
    cx: TaskCx,
    rx: NetId,
    baud: u64,
    mut received: State<VecDeque<Frame>>,
    arrived: Signal,
) {
    let half_bit = Time::from_ps(span(baud, 1).as_ps() / 2);
    loop {
        cx.changed(rx).await;
        if cx.level(rx) != Level::Low {
            continue;
        }
        let start = cx.now();
        let mut samples = [false; 10];
        for (index, sample) in (0..).zip(&mut samples) {
            cx.until(start + span(baud, index) + half_bit).await;
            let level = cx.level(rx);
            // A floating line reads as low, but on hardware it would be
            // noise. A line nobody knows the level of reads as low too.
            if let Some(finding) = Finding::unclear_input(level, rx, cx.now(), "a serial port") {
                cx.report(finding);
            }
            *sample = level == Level::High;
        }
        if samples[0] {
            // Not low in the middle of the start bit: a glitch.
            continue;
        }
        let byte = (0..8).fold(0, |byte, index| byte | u8::from(samples[index + 1]) << index);
        received.with(|queue| queue.push_back(Frame { byte, start, framing_error: !samples[9] }));
        arrived.raise();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use microsim_core::sim::{Sim, Stop};
    use microsim_core::{Component, ComponentFault, Fault, FindingKind};

    /// Two ports wired to each other, U1 and U2.
    fn pair(sim: &mut Sim, baud_a: u64, baud_b: u64) -> (SerialPort, SerialPort) {
        let (a_to_b, b_to_a) = (sim.add_net("A_TO_B"), sim.add_net("B_TO_A"));
        let (u1, u2) = (sim.add_component("U1", None), sim.add_component("U2", None));
        let rails = sim.add_rails("VCC", "GND");
        sim.set_rails(u1, rails);
        sim.set_rails(u2, rails);
        let a = SerialPort::new(&mut sim.build(u1), a_to_b, b_to_a, baud_a);
        (a, SerialPort::new(&mut sim.build(u2), b_to_a, a_to_b, baud_b))
    }

    /// A sender that lets go of the line in the middle of a frame leaves it
    /// floating: on hardware the port would sample noise.
    #[test]
    fn a_line_released_mid_frame_is_a_finding() {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (tx, line) = (sim.add_net("TX"), sim.add_net("LINE"));
        let u1 = sim.add_component("U1", None);
        sim.set_rails(u1, rails);
        let _port = SerialPort::new(&mut sim.build(u1), tx, line, 9600);
        let sender =
            sim.build_component("bench", None).on(rails).add_driver(line, Resistances::PLACEHOLDER);
        sim.drive(sender, Drive::High);
        sim.schedule_drive(sender, Drive::Low, Time::from_ms(1));
        sim.schedule_drive(sender, Drive::HighZ, Time::from_us(1300));
        let Err(Fault::Component {
            component,
            fault: ComponentFault::Finding { kind, net, by, .. },
        }) = sim.run_until(Time::from_ms(3))
        else {
            panic!("no finding")
        };
        assert_eq!(component, Component { reference: "U1".into(), value: None });
        assert_eq!(
            (kind, net.as_deref(), by),
            (FindingKind::FloatingInput, Some("LINE"), "a serial port")
        );
    }

    #[test]
    fn two_ports_talk_to_each_other() {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (a, mut b) = pair(&mut sim, 9600, 9600);
        let wire = sim.nets().find("A_TO_B").unwrap();
        let mut bench = sim.build_component("bench", None).on(rails);
        let cx = bench.cx();

        let sender = bench.spawn(|_| async move {
            a.send(b"Hi").await;
        });
        let receiver = bench.spawn(|_| async move {
            let frames = [b.receive().await, b.receive().await];
            (frames, cx.now())
        });
        assert_eq!(sim.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
        assert!(sim.is_finished(&sender));

        // 9600 Bd is 104.1666... us per bit; the second frame starts
        // exactly ten bit times after the first, with no rounding added up.
        let second = Time::from_ps(1_041_666_666);
        let frames = [
            Frame { byte: b'H', start: Time::ZERO, framing_error: false },
            Frame { byte: b'i', start: second, framing_error: false },
        ];
        // A frame is known in the middle of its stop bit.
        let known = second + Time::from_ps(989_583_333);
        assert_eq!(sim.take_result(&receiver), Some((frames, known)));
        // 'H' is 0x48: start, 0 0 0 1 0 0 1 0, stop. The stop bit of the
        // first frame runs into the start bit of the second.
        let bit = |n: u64| span(9600, n);
        assert_eq!(
            sim.nets().history(wire)[..6],
            [
                (Time::ZERO, Level::Low),
                (bit(4), Level::High),
                (bit(5), Level::Low),
                (bit(7), Level::High),
                (bit(8), Level::Low),
                (bit(9), Level::High),
            ]
        );
    }

    #[test]
    fn a_port_listens_while_it_sends() {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (mut a, mut b) = pair(&mut sim, 115_200, 115_200);
        let mut bench = sim.build_component("bench", None).on(rails);
        let from_a = bench.spawn(|_| async move {
            a.send(b"ping").await;
            a.receive_bytes(4).await
        });
        let from_b = bench.spawn(|_| async move {
            b.send(b"pong").await;
            b.receive_bytes(4).await
        });
        sim.run_until(Time::from_ms(10)).unwrap();
        assert_eq!(
            (sim.take_result(&from_a).unwrap(), sim.take_result(&from_b).unwrap()),
            (b"pong".to_vec(), b"ping".to_vec())
        );
    }

    #[test]
    fn a_port_at_the_wrong_baud_rate_reports_what_it_sees() {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (a, mut b) = pair(&mut sim, 9600, 19_200);
        let mut bench = sim.build_component("bench", None).on(rails);
        bench.spawn(|_| async move { a.send_byte(0x00).await });
        let seen = bench.spawn(|_| async move { b.receive().await });
        sim.run_until(Time::from_ms(10)).unwrap();
        // Nine low bits at 9600 Bd look like eighteen at 19200 Bd: all
        // zeroes, and no stop bit where one should be.
        assert_eq!(
            sim.take_result(&seen),
            Some(Frame { byte: 0, start: Time::ZERO, framing_error: true })
        );
    }
}
