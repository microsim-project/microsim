//! A node of a CAN bus, for a test bench to talk to a chip's CAN controller.
//!
//! The bus is one net, low while dominant, with a pull-up on it, as
//! [`microsim_proto::can`] has it. The controller of a chip is on it through
//! [`can::transceiver`](microsim_proto::can::transceiver).
//!
//! A node takes part in CAN FD if it is made with [`CanNode::flexible`] or
//! [`CanNode::with_flexible`]. Another signals errors in its frames.

use std::collections::VecDeque;

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Clock, Signal, State, TaskCx, Time};
use microsim_proto::can::{
    BitTiming, Connection, Counters, CrcField, ErrorKind, Event, Flexible, Frame, Host, Node,
};

/// The time quanta of a bit of [`CanNode::new`], and its bit timing, with the
/// sample point at 80%.
const QUANTA: u64 = 20;
const TIMING: BitTiming =
    BitTiming { prescaler: 1, before_sample: 15, after_sample: 4, jump_width: 4 };

/// The timing of a bit of `times` times as many quanta, with the sample point
/// at the same place.
fn timing_of(times: u32) -> BitTiming {
    let quanta = QUANTA as u32 * times;
    let after_sample = TIMING.after_sample * times;
    let before_sample = quanta - 1 - after_sample;
    BitTiming { prescaler: 1, before_sample, after_sample, jump_width: after_sample }
}

/// A node of a CAN bus. Its methods are for use inside tasks.
///
/// It acknowledges every frame, and keeps those that arrive until it is asked
/// for them.
#[derive(Clone)]
pub struct CanNode {
    is_flexible: bool,
    traffic: State<Traffic>,
    /// Raised when there is another frame to send.
    queued: Signal,
    /// Raised when something has happened on the bus.
    happened: Signal,
}

#[derive(Default)]
struct Traffic {
    /// Frames to send, the first of which has the number `sent`.
    queue: VecDeque<Frame>,
    sent: u64,
    received: VecDeque<Frame>,
    errors: Vec<(Time, ErrorKind)>,
    counters: Counters,
}

/// The node's side of the bus.
struct Side {
    cx: TaskCx,
    node: CanNode,
}

impl CanNode {
    /// Attach a node to `bus`, at `bit_rate` in bits per second. It takes part
    /// once the bus has been recessive for 11 bits.
    pub fn new(sim: &mut Builder, bus: NetId, bit_rate: u64) -> CanNode {
        CanNode::with_timing(sim, bus, bit_rate * QUANTA, TIMING)
    }

    /// Attach a node to `bus` that counts `timing` on a clock of `clock_hz`,
    /// such as one that is off, or that samples at another place in the bit.
    pub fn with_timing(sim: &mut Builder, bus: NetId, clock_hz: u64, timing: BitTiming) -> CanNode {
        CanNode::add(sim, bus, clock_hz, timing, None)
    }

    /// Attach a node of CAN FD to `bus`, at `bit_rate` in bits per second, and
    /// at `data_rate` in the data phase of the frames that switch the rate. The
    /// frames are those of ISO 11898-1:2015. Its sample points are at 80%.
    ///
    /// # Panics
    ///
    /// If `data_rate` is not a multiple of `bit_rate`:
    /// [`with_flexible`](CanNode::with_flexible) takes the timing for others.
    pub fn flexible(sim: &mut Builder, bus: NetId, bit_rate: u64, data_rate: u64) -> CanNode {
        let is_multiple = bit_rate > 0 && data_rate > 0 && data_rate.is_multiple_of(bit_rate);
        assert!(is_multiple, "a data rate that is a multiple of the bit rate");
        let timing = timing_of((data_rate / bit_rate) as u32);
        let flexible =
            Flexible { data: TIMING, crc: CrcField::Iso, has_exceptions: true, compensation: None };
        CanNode::with_flexible(sim, bus, data_rate * QUANTA, timing, flexible)
    }

    /// Attach a node of CAN FD to `bus` that counts `timing`, and that of
    /// `flexible` in the data phase, on a clock of `clock_hz`.
    pub fn with_flexible(
        sim: &mut Builder,
        bus: NetId,
        clock_hz: u64,
        timing: BitTiming,
        flexible: Flexible,
    ) -> CanNode {
        CanNode::add(sim, bus, clock_hz, timing, Some(flexible))
    }

    fn add(
        sim: &mut Builder,
        bus: NetId,
        clock_hz: u64,
        timing: BitTiming,
        flexible: Option<Flexible>,
    ) -> CanNode {
        let connection = Connection::on_bus(sim, bus, "a CAN node");
        let node = CanNode {
            is_flexible: flexible.is_some(),
            traffic: sim.state(Traffic::default()),
            queued: sim.signal(),
            happened: sim.signal(),
        };
        let side = node.clone();
        sim.spawn(move |cx| async move {
            let clock = Clock::starting(clock_hz, cx.now());
            let host = Side { cx, node: side };
            let node = Node::new(cx, connection, clock, timing, Counters::default(), host);
            match flexible {
                Some(flexible) => node.with_flexible(flexible).run().await,
                None => node.run().await,
            }
        });
        node
    }

    /// Send a frame, after those that wait. Returns once another node has
    /// acknowledged it. Until then the node tries again after each error.
    ///
    /// # Panics
    ///
    /// If the frame is of CAN FD, and the node is not.
    pub async fn send(&self, frame: Frame) {
        assert!(self.is_flexible || !frame.is_flexible(), "a frame of CAN FD from a node without");
        let mut traffic = self.traffic.clone();
        let number = traffic.with(|traffic| {
            traffic.queue.push_back(frame);
            traffic.sent + traffic.queue.len() as u64
        });
        self.queued.raise();
        while self.traffic.get(|traffic| traffic.sent) < number {
            self.happened.wait().await;
        }
    }

    /// The next frame from another node that has arrived or will arrive.
    pub async fn receive(&mut self) -> Frame {
        loop {
            if let Some(frame) = self.traffic.with(|traffic| traffic.received.pop_front()) {
                return frame;
            }
            self.happened.wait().await;
        }
    }

    /// The errors that the node has found on the bus so far, and when.
    pub fn errors(&self) -> Vec<(Time, ErrorKind)> {
        self.traffic.get(|traffic| traffic.errors.clone())
    }

    /// The node's error counters.
    pub fn counters(&self) -> Counters {
        self.traffic.get(|traffic| traffic.counters)
    }
}

impl Host for Side {
    fn frame(&mut self) -> Option<Frame> {
        self.node.traffic.get(|traffic| traffic.queue.front().copied())
    }

    async fn changed(&mut self) {
        self.node.queued.wait().await;
    }

    fn event(&mut self, event: Event) {
        let now = self.cx.now();
        self.node.traffic.with(|traffic| match event {
            Event::Transmitted => {
                traffic.queue.pop_front();
                traffic.sent += 1;
            }
            Event::Received(frame) => traffic.received.push_back(frame),
            Event::Error { kind, .. } => traffic.errors.push((now, kind)),
            Event::Started { .. } | Event::ArbitrationLost { .. } | Event::Recovered => {}
        });
        self.node.happened.raise();
    }

    fn counted(&mut self, counters: Counters) {
        self.node.traffic.with(|traffic| traffic.counters = counters);
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::Sim;
    use microsim_core::sim::net::{Drive, Electrical};
    use microsim_proto::can::Id;

    use super::*;

    /// Two nodes on a bus with a pull-up, at the bit rates `rates`.
    fn pair(sim: &mut Sim, rates: [u64; 2]) -> [CanNode; 2] {
        pair_of(sim, |sim, bus, n| CanNode::new(sim, bus, rates[n]))
    }

    /// Two nodes on a bus with a pull-up, each made by `add`.
    fn pair_of(sim: &mut Sim, add: impl Fn(&mut Builder, NetId, usize) -> CanNode) -> [CanNode; 2] {
        let rails = sim.rails_add("VCC", "GND");
        let bus = sim.net_add("CAN");
        let mut resistor = sim.component_build("R1", None).on(rails);
        let pull_up = resistor.driver_add(bus, Electrical::PLACEHOLDER);
        resistor.drive(pull_up, Drive::PullUp);
        [0, 1].map(|n| add(&mut sim.component_build(format!("U{}", n + 1), None).on(rails), bus, n))
    }

    /// Have `from` send `frame`, and return what `to` received and when it had
    /// it.
    fn sent(sim: &mut Sim, from: CanNode, mut to: CanNode, frame: Frame) -> Option<(Frame, Time)> {
        let mut bench = sim.component_build("bench", None);
        bench.spawn(move |_| async move { from.send(frame).await });
        let received = bench.spawn(move |cx| async move { (to.receive().await, cx.now()) });
        sim.run_until(sim.now() + Time::from_ms(2)).unwrap();
        sim.result_take(&received)
    }

    #[test]
    fn two_nodes_talk_to_each_other() {
        let mut sim = Sim::new();
        let [a, mut b] = pair(&mut sim, [1_000_000; 2]);
        let request = Frame::remote(Id::Standard(0x123), 2);
        let answer = Frame::data(Id::Standard(0x123), &[1, 2]);
        let mut bench = sim.component_build("bench", None);
        let asked = bench.spawn({
            let mut a = a.clone();
            move |_| async move {
                a.send(request).await;
                a.receive().await
            }
        });
        let answered = bench.spawn(move |_| async move {
            let request = b.receive().await;
            b.send(answer).await;
            request
        });
        sim.run_until(Time::from_ms(1)).unwrap();
        assert_eq!(sim.result_take(&asked), Some(answer));
        assert_eq!(sim.result_take(&answered), Some(request));
    }

    #[test]
    fn a_node_that_nobody_acknowledges_keeps_sending() {
        let mut sim = Sim::new();
        let [a, _] = pair(&mut sim, [500_000, 125_000]);
        let mut bench = sim.component_build("bench", None);
        let sender = bench.spawn({
            let a = a.clone();
            move |_| async move { a.send(Frame::data(Id::Standard(1), &[])).await }
        });
        let result = bench.spawn(move |cx| async move {
            cx.until(Time::from_ms(9)).await;
            (a.errors().len(), a.counters())
        });
        sim.run_until(Time::from_ms(10)).unwrap();
        assert!(!sim.is_finished(&sender));
        let (errors, counters) = sim.result_take(&result).unwrap();
        assert!(errors > 16 && counters.is_passive());
    }

    /// A frame of CAN FD with 64 bytes, at one rate and with its data phase at
    /// four times the rate, which takes 1 to 1.2 ms and 330 to 400 µs.
    #[test]
    fn two_nodes_of_can_fd_talk_to_each_other() {
        let data: Vec<u8> = (0..64_u8).map(|n| n.wrapping_mul(11)).collect();
        let frame = Frame::flexible(Id::Extended(0x1234_5678), &data);
        for (frame, micros) in [(frame, 1_000..1_300), (frame.with_rate_switch(), 300..450)] {
            let mut sim = Sim::new();
            let [a, b] =
                pair_of(&mut sim, |sim, bus, _| CanNode::flexible(sim, bus, 500_000, 2_000_000));
            let (received, at) = sent(&mut sim, a.clone(), b, frame).unwrap();
            assert_eq!(received, frame);
            assert!(micros.contains(&(at.as_ps() / 1_000_000)), "{at}");
            let mut bench = sim.component_build("check", None);
            let errors = bench.spawn(move |_| async move { a.errors().len() });
            sim.run_until(sim.now() + Time::from_us(1)).unwrap();
            assert_eq!(sim.result_take(&errors), Some(0));
        }
    }

    /// The nodes have to agree on the CRC field, as on hardware.
    #[test]
    fn a_node_with_another_crc_field_does_not_understand_the_frame() {
        let mut sim = Sim::new();
        let [a, b] = pair_of(&mut sim, |sim, bus, n| {
            let crc = [CrcField::Iso, CrcField::Bosch][n];
            let flexible = Flexible { data: TIMING, crc, has_exceptions: true, compensation: None };
            CanNode::with_flexible(sim, bus, 1_000_000 * QUANTA, TIMING, flexible)
        });
        assert_eq!(sent(&mut sim, a, b, Frame::flexible(Id::Standard(1), &[1, 2])), None);
    }

    /// A node without CAN FD signals an error in each of its frames.
    #[test]
    fn a_classic_node_refuses_a_frame_of_can_fd() {
        let mut sim = Sim::new();
        let [a, b] = pair_of(&mut sim, |sim, bus, n| match n {
            0 => CanNode::flexible(sim, bus, 500_000, 500_000),
            _ => CanNode::new(sim, bus, 500_000),
        });
        assert_eq!(sent(&mut sim, a, b, Frame::flexible(Id::Standard(1), &[1])), None);
    }

    #[test]
    #[should_panic(expected = "a frame of CAN FD from a node without")]
    fn a_classic_node_sends_no_frame_of_can_fd() {
        let mut sim = Sim::new();
        let [a, b] = pair(&mut sim, [500_000; 2]);
        sent(&mut sim, a, b, Frame::flexible(Id::Standard(1), &[1]));
    }

    #[test]
    #[should_panic(expected = "a multiple of the bit rate")]
    fn a_data_rate_that_is_no_multiple_is_refused() {
        pair_of(&mut Sim::new(), |sim, bus, _| CanNode::flexible(sim, bus, 500_000, 800_000));
    }
}
