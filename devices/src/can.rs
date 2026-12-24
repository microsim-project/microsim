//! A node of a CAN bus, for a test bench to talk to a chip's CAN controller.
//!
//! The bus is one net, low while dominant, with a pull-up on it, as
//! [`microsim_proto::can`] has it. The controller of a chip is on it through
//! [`can::transceiver`](microsim_proto::can::transceiver).

use std::collections::VecDeque;

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Clock, Signal, State, TaskCx, Time};
use microsim_proto::can::{BitTiming, Connection, Counters, ErrorKind, Event, Frame, Host, Node};

/// The time quanta of a bit of [`CanNode::new`], and its bit timing, with the
/// sample point at 80%.
const QUANTA: u64 = 20;
const TIMING: BitTiming =
    BitTiming { prescaler: 1, before_sample: 15, after_sample: 4, jump_width: 4 };

/// A node of a CAN bus. Its methods are for use inside tasks.
///
/// It acknowledges every frame, and keeps those that arrive until it is asked
/// for them.
#[derive(Clone)]
pub struct CanNode {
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
        let connection = Connection::on_bus(sim, bus, "a CAN node");
        let node = CanNode {
            traffic: sim.state(Traffic::default()),
            queued: sim.signal(),
            happened: sim.signal(),
        };
        let side = node.clone();
        sim.spawn(move |cx| async move {
            let clock = Clock::starting(clock_hz, cx.now());
            let host = Side { cx, node: side };
            Node::new(cx, connection, clock, timing, Counters::default(), host).run().await;
        });
        node
    }

    /// Send a frame, after those that wait. Returns once another node has
    /// acknowledged it. Until then the node tries again after each error.
    pub async fn send(&self, frame: Frame) {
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
        let rails = sim.add_rails("VCC", "GND");
        let bus = sim.add_net("CAN");
        let mut resistor = sim.build_component("R1", None).on(rails);
        let pull_up = resistor.add_driver(bus, Electrical::PLACEHOLDER);
        resistor.drive(pull_up, Drive::PullUp);
        let mut n = 0;
        rates.map(|rate| {
            n += 1;
            CanNode::new(&mut sim.build_component(format!("U{n}"), None).on(rails), bus, rate)
        })
    }

    #[test]
    fn two_nodes_talk_to_each_other() {
        let mut sim = Sim::new();
        let [a, mut b] = pair(&mut sim, [1_000_000; 2]);
        let request = Frame::remote(Id::Standard(0x123), 2);
        let answer = Frame::data(Id::Standard(0x123), &[1, 2]);
        let mut bench = sim.build_component("bench", None);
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
        assert_eq!(sim.take_result(&asked), Some(answer));
        assert_eq!(sim.take_result(&answered), Some(request));
    }

    #[test]
    fn a_node_that_nobody_acknowledges_keeps_sending() {
        let mut sim = Sim::new();
        let [a, _] = pair(&mut sim, [500_000, 125_000]);
        let mut bench = sim.build_component("bench", None);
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
        let (errors, counters) = sim.take_result(&result).unwrap();
        assert!(errors > 16 && counters.is_passive());
    }
}
