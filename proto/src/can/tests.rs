//! Tests of nodes on a bus. They cite the CAN Specification 2.0 of September
//! 1991, part B.
//!
//! The bus runs at 500 kbit/s, so a bit takes 2 µs. The nodes sample it at
//! 1.6 µs.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use microsim_core::FindingKind;
use microsim_core::sim::net::Rails;
use microsim_core::sim::{Signal, Sim, TaskCx};

use super::*;

mod flexible;

const CLOCK_HZ: u64 = 10_000_000;
const TIMING: BitTiming =
    BitTiming { prescaler: 1, before_sample: 15, after_sample: 4, jump_width: 4 };

/// When a bench starts to send. The nodes take part from the end of the 11th
/// recessive bit, at 22 µs.
const START: Time = Time::from_us(100);

#[derive(Default)]
struct Station {
    queue: VecDeque<Frame>,
    mode: Mode,
    events: Vec<(Time, Event)>,
    counters: Counters,
    /// It does not signal errors.
    quiet: bool,
    /// It sends no overload frames.
    no_overload: bool,
    /// Its answer to [`Host::recoveries`], if not the default.
    recoveries: Option<u8>,
    pause: u32,
    fragments: Vec<Fragment>,
    /// What the node has for CAN FD, as the bench starts.
    flexible: Option<Flexible>,
    /// How often it heard of a data phase and of an exception, and the
    /// secondary sample points.
    data_phases: u32,
    exceptions: u32,
    compensated: Vec<u32>,
}

/// A host that keeps what it hears, and sends a queue of frames until each is
/// transmitted.
struct Recorder {
    cx: TaskCx,
    station: Arc<Mutex<Station>>,
    queued: Signal,
}

impl Host for Recorder {
    fn frame(&mut self) -> Option<Frame> {
        self.station.lock().unwrap().queue.front().copied()
    }

    async fn changed(&mut self) {
        self.queued.wait().await;
    }

    fn mode(&self) -> Mode {
        self.station.lock().unwrap().mode
    }

    fn event(&mut self, event: Event) {
        let now = self.cx.now();
        let mut station = self.station.lock().unwrap();
        if event == Event::Transmitted {
            station.queue.pop_front();
        }
        station.events.push((now, event));
    }

    fn signals_errors(&self) -> bool {
        !self.station.lock().unwrap().quiet
    }

    fn signals_overload(&self) -> bool {
        !self.station.lock().unwrap().no_overload
    }

    fn recoveries(&self) -> u8 {
        self.station.lock().unwrap().recoveries.unwrap_or(128)
    }

    fn pause(&self) -> u32 {
        self.station.lock().unwrap().pause
    }

    fn damaged(&mut self, fragment: Fragment) {
        self.station.lock().unwrap().fragments.push(fragment);
    }

    fn data_phase(&mut self) {
        self.station.lock().unwrap().data_phases += 1;
    }

    fn exception(&mut self) {
        self.station.lock().unwrap().exceptions += 1;
    }

    fn compensated(&mut self, position: u32) {
        self.station.lock().unwrap().compensated.push(position);
    }

    fn counted(&mut self, counters: Counters) {
        self.station.lock().unwrap().counters = counters;
    }
}

struct Bench {
    sim: Sim,
    rails: Rails,
    bus: NetId,
}

/// A node of a [`Bench`].
struct Handle {
    station: Arc<Mutex<Station>>,
    queued: Signal,
}

impl Handle {
    fn events(&self) -> Vec<Event> {
        self.timed().into_iter().map(|(_, event)| event).collect()
    }

    fn timed(&self) -> Vec<(Time, Event)> {
        self.station.lock().unwrap().events.clone()
    }

    fn counters(&self) -> Counters {
        self.station.lock().unwrap().counters
    }

    fn received(&self) -> Vec<Frame> {
        let frame = |event| if let Event::Received(frame) = event { Some(frame) } else { None };
        self.events().into_iter().filter_map(frame).collect()
    }

    fn errors(&self) -> Vec<ErrorKind> {
        let kind = |event| if let Event::Error { kind, .. } = event { Some(kind) } else { None };
        self.events().into_iter().filter_map(kind).collect()
    }

    fn queue(&mut self, bench: &mut Bench, frame: Frame) {
        self.station.lock().unwrap().queue.push_back(frame);
        bench.sim.raise(self.queued);
    }
}

impl Bench {
    fn new() -> Bench {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let bus = sim.net_add("CAN");
        let mut builder = sim.component_build("R1", None).on(rails);
        let pull_up = builder.driver_add(bus, Electrical::PLACEHOLDER);
        builder.drive(pull_up, Drive::PullUp);
        Bench { sim, rails, bus }
    }

    fn node(&mut self, reference: &str) -> Handle {
        self.node_with(reference, CLOCK_HZ, Mode::default(), Counters::default())
    }

    fn node_with(&mut self, reference: &str, hz: u64, mode: Mode, counters: Counters) -> Handle {
        let bus = self.bus;
        self.node_on(reference, hz, mode, counters, |sim| Connection::on_bus(sim, bus, "a node"))
    }

    fn node_on(
        &mut self,
        reference: &str,
        hz: u64,
        mode: Mode,
        counters: Counters,
        connect: impl FnOnce(&mut Builder) -> Connection,
    ) -> Handle {
        let mut builder = self.sim.component_build(reference, None).on(self.rails);
        let connection = connect(&mut builder);
        let station = Arc::new(Mutex::new(Station { mode, counters, ..Station::default() }));
        let queued = builder.signal();
        let host = station.clone();
        builder.spawn(move |cx| async move {
            let host = Recorder { cx, station: host, queued };
            let clock = Clock::starting(hz, cx.now());
            let flexible = host.station.lock().unwrap().flexible;
            let node = Node::new(cx, connection, clock, TIMING, counters, host);
            match flexible {
                Some(flexible) => node.with_flexible(flexible).run().await,
                None => node.run().await,
            }
        });
        Handle { station, queued }
    }

    /// Have the bench drive the bus dominant for each 0 of `bits`, of 2 µs each
    /// from `start` on.
    fn drive(&mut self, start: Time, bits: &str) {
        let mut builder = self.sim.component_build("bench", None).on(self.rails);
        let driver = builder.driver_add(self.bus, Electrical::PLACEHOLDER);
        for (n, bit) in (0..).zip(bits.chars().filter(|bit| !bit.is_whitespace()).chain(['1'])) {
            let drive = if bit == '0' { Drive::Low } else { Drive::HighZ };
            self.sim.driver_schedule(driver, drive, start + Time::from_us(2 * n));
        }
    }

    fn run(&mut self, until: Time) {
        self.sim.run_until(until).unwrap();
    }

    /// The bus in the middle of each of `count` bits from `start` on.
    fn bits(&self, start: Time, count: u64) -> String {
        let middle = |n| start + Time::from_us(2 * n + 1);
        let level = |n| self.sim.nets().level_at(self.bus, middle(n));
        (0..count).map(|n| if level(n) == Level::High { '1' } else { '0' }).collect()
    }
}

/// The time of bit `n` after [`START`].
fn at(n: u64) -> Time {
    START + Time::from_us(2 * n)
}

fn std(id: u16, data: &[u8]) -> Frame {
    Frame::data(Id::Standard(id), data)
}

/// The bits of `frame` as section 6 codes them, from SOF to the end of the CRC
/// sequence.
fn coded(frame: Frame) -> String {
    stuffed(&frame.bits())
}

fn stuffed(bits: &[bool]) -> String {
    let mut text = String::new();
    for &bit in bits {
        text.push(if bit { '1' } else { '0' });
        for run in ["00000", "11111"] {
            let unstuffed = text.trim_end_matches(&run[..1]).len();
            if text.len() - unstuffed == 5 {
                text.push(if run == "00000" { '1' } else { '0' });
            }
        }
    }
    text
}

/// Sections 3.2.1 and 6: the stuffed bits, the CRC delimiter, the ACK slot that
/// the receiver makes dominant, the ACK delimiter and END OF FRAME.
#[test]
fn a_frame_is_on_the_bus_as_the_specification_has_it() {
    let mut b = Bench::new();
    let (mut a, c) = (b.node("U1"), b.node("U2"));
    b.run(at(0));
    let frame = std(0x000, &[0xFF, 0x00, 0x5A]);
    a.queue(&mut b, frame);
    b.run(at(200));
    // The first bit after the request, on the node's own bits.
    let coded = coded(frame);
    let expected = format!("1{coded}1 0 1 1111111 111").replace(' ', "");
    assert_eq!(b.bits(START, expected.len() as u64), expected);
    assert!(coded.starts_with("000001000001"));

    // Section 5: valid for the receiver after the last but one bit of END OF
    // FRAME, and for the transmitter after the last. The nodes sample at 1.6
    // µs.
    let end = 1 + coded.len() as u64 + 3 + 7;
    let sampled = |n: u64| at(n) + Time::from_ns(1600);
    assert_eq!(
        a.timed(),
        [(sampled(1), Event::Started { transmits: true }), (sampled(end - 1), Event::Transmitted)]
    );
    assert_eq!(
        c.timed(),
        [
            (sampled(1), Event::Started { transmits: false }),
            (sampled(end - 2), Event::Received(frame))
        ]
    );
}

#[test]
fn every_kind_of_frame_arrives() {
    let mut b = Bench::new();
    let (mut a, c) = (b.node("U1"), b.node("U2"));
    let frames = [
        std(0x7FF, &[]),
        Frame::data(Id::Extended(0x1FFF_FFFF), &[0; 8]),
        Frame::data(Id::Extended(0), &[0xFF; 8]),
        Frame::remote(Id::Standard(0x123), 8),
        Frame::remote(Id::Extended(0x1234_5678), 0),
        Frame::with_code(Id::Standard(5), 15, &[1, 2, 3, 4, 5, 6, 7, 8]),
    ];
    for frame in frames {
        a.queue(&mut b, frame);
    }
    b.run(Time::from_ms(3));
    assert_eq!(c.received(), frames);
    assert_eq!((a.errors(), c.errors()), (vec![], vec![]));
}

/// Section 3.2.5: a frame that waits starts in the first bit after the
/// intermission. Section 3.2.1: the lowest identifier wins, and a standard
/// frame against an extended one with the same base identifier.
#[test]
fn the_frame_with_the_highest_priority_goes_first() {
    let mut b = Bench::new();
    let mut nodes = [b.node("U1"), b.node("U2"), b.node("U3")];
    let base = 0x2A5;
    let frames = [
        Frame::data(Id::Extended(base << 18), &[1]),
        std(base as u16, &[2]),
        std(base as u16 + 1, &[3]),
    ];
    for (node, frame) in nodes.iter_mut().zip(frames) {
        node.queue(&mut b, frame);
    }
    b.run(Time::from_ms(2));
    let listener = nodes[0].received();
    assert_eq!(listener, [frames[1], frames[2]].map(|frame| frame));
    assert_eq!(nodes[2].received(), [frames[1], frames[0]]);

    let lost = |node: &Handle| {
        let position = |event| match event {
            Event::ArbitrationLost { position } => Some(position),
            _ => None,
        };
        node.events().into_iter().filter_map(position).collect::<Vec<_>>()
    };
    // At SRR, which is recessive where a standard data frame has RTR, and 0x2A5
    // and 0x2A6 differ in ID-19, the tenth bit.
    assert_eq!(lost(&nodes[0]), [11]);
    assert_eq!(lost(&nodes[1]), []);
    assert_eq!(lost(&nodes[2]), [9, 9]);
    assert!(nodes.iter().all(|node| node.counters() == Counters::default()));

    // No bit is lost between the frames: each ends 3 bits after its coded part,
    // with 7 of END OF FRAME and 3 of intermission.
    let ends: Vec<Time> = nodes[1]
        .timed()
        .into_iter()
        .filter(|(_, event)| matches!(event, Event::Started { .. }))
        .map(|(time, _)| time)
        .collect();
    let length = |frame| Time::from_us(2 * (coded(frame).len() as u64 + 13));
    assert_eq!(ends[1] - ends[0], length(frames[1]));
    assert_eq!(ends[2] - ends[1], length(frames[0]));
}

/// A standard remote frame loses at the IDE bit against nothing, but an
/// extended frame does against it: RTR and SRR are both recessive.
#[test]
fn an_extended_frame_loses_against_a_standard_remote_frame_at_the_ide_bit() {
    let mut b = Bench::new();
    let (mut a, mut c) = (b.node("U1"), b.node("U2"));
    a.queue(&mut b, Frame::data(Id::Extended(0x155 << 18), &[]));
    c.queue(&mut b, Frame::remote(Id::Standard(0x155), 0));
    b.run(Time::from_ms(1));
    assert_eq!(a.events()[1], Event::ArbitrationLost { position: 12 });
    assert_eq!(a.received(), [Frame::remote(Id::Standard(0x155), 0)]);
}

/// Section 8, rule 3 with its exception 1, and the note on start-up: without
/// another node, the error counter goes up by 8 to 128, and no further.
#[test]
fn a_node_alone_becomes_error_passive_but_not_bus_off() {
    let mut b = Bench::new();
    let mut a = b.node("U1");
    a.queue(&mut b, std(0x123, &[]));
    b.run(Time::from_ms(10));
    assert_eq!(a.counters(), Counters { transmit: 128, receive: 0 });
    let errors = a.errors();
    assert!(errors.len() > 40);
    assert!(errors.iter().all(|&kind| kind == ErrorKind::Acknowledgement));

    // Another node acknowledges it, which takes one off (rule 7).
    let c = b.node("U2");
    b.run(Time::from_ms(12));
    assert_eq!(c.received(), [std(0x123, &[])]);
    assert_eq!(a.counters().transmit, 127);
}

/// Sections 3.2.3 and 3.2.5: the sixth bit after an error is the last of an
/// active error flag, then come 8 recessive bits and 3 of intermission. An
/// error passive node sends 6 recessive bits instead, and waits 8 bits more.
#[test]
fn an_error_frame_has_a_flag_and_a_delimiter() {
    for (transmit, after) in [(0, "000000 11111111 111 0"), (128, "111111 11111111 111 11111111 0")]
    {
        let mut b = Bench::new();
        let counters = Counters { transmit, receive: 0 };
        let mut a = b.node_with("U1", CLOCK_HZ, Mode::default(), counters);
        b.run(at(0));
        let frame = std(0x123, &[0x55]);
        a.queue(&mut b, frame);
        b.run(at(200));
        // The CRC delimiter and the ACK slot, which nobody makes dominant.
        let expected = format!("1{}1 1 {after}", coded(frame)).replace(' ', "");
        assert_eq!(b.bits(START, expected.len() as u64), expected);
    }
}

/// The receiver of what a bench drives onto the bus, from [`START`] on, after
/// the bus has been idle again for a while.
fn receiver_of(bits: &str) -> (Bench, Handle) {
    let mut b = Bench::new();
    let node = b.node("U1");
    b.drive(START, bits);
    b.run(at(bits.len() as u64 + 40));
    (b, node)
}

/// Section 7.1: a sixth equal bit is a stuff error. Section 7.2: the flag
/// starts at the next bit. Section 8, rules 1 and 2: the receiver counts it
/// once, and 8 more if it sees a dominant bit after its flag.
#[test]
fn a_receiver_signals_a_stuff_error() {
    let (b, node) = receiver_of("000000");
    assert_eq!(b.bits(START, 24), "000000 000000 111111111111".replace(' ', ""));
    assert_eq!(node.errors(), [ErrorKind::Stuff]);
    assert_eq!(node.counters().receive, 1);

    let (_, node) = receiver_of("000000 111111 0");
    assert_eq!(node.errors(), [ErrorKind::Stuff]);
    assert_eq!(node.counters().receive, 9);
}

/// Section 7.2: "transmission of an ERROR FLAG starts at the bit following the
/// ACK DELIMITER", and the receiver does not acknowledge the frame.
#[test]
fn a_receiver_signals_a_crc_error_after_the_ack_delimiter() {
    let mut bits = std(0x2AA, &[0xA5]).bits();
    let end = bits.len() - 1;
    bits[end] ^= true;
    let coded = stuffed(&bits);
    let (b, node) = receiver_of(&coded);
    let expected = format!("{coded}1 1 1 000000 11111111").replace(' ', "");
    assert_eq!(b.bits(START, expected.len() as u64), expected);
    assert_eq!(node.errors(), [ErrorKind::Crc]);
    assert_eq!(node.received(), []);
}

/// Section 7.1: a dominant bit in a field of fixed form is a form error, but
/// for a receiver not in the last bit of END OF FRAME, which it answers with
/// an overload frame (section 3.2.4), whose errors are not counted.
#[test]
fn a_receiver_checks_the_form_of_a_frame() {
    let frame = std(0x2AA, &[0xA5]);
    let start = coded(frame);
    let form = [(0, "0"), (2, "110"), (3, "1110"), (8, "111111110")];
    for (place, end) in form {
        let (_, node) = receiver_of(&format!("{start}{end}"));
        assert_eq!(node.errors(), [ErrorKind::Form], "{place} bits after the CRC sequence");
        assert_eq!(node.received(), []);
    }
    let (b, node) = receiver_of(&format!("{start}1111111110"));
    assert_eq!(node.errors(), []);
    assert_eq!(node.received(), [frame]);
    assert_eq!(node.counters(), Counters::default());
    let after = b.bits(at(start.len() as u64), 25);
    assert_eq!(after, "101 1111110 000000 11111111 1".replace(' ', ""));
}

/// Section 3.2.4: a dominant bit in the first two bits of an intermission is
/// overload. One in the third is a SOF.
#[test]
fn a_dominant_bit_in_an_intermission_is_overload_or_a_start_of_frame() {
    let frame = std(0x2AA, &[0xA5]);
    let start = coded(frame);
    for bits in ["0", "10"] {
        let (b, node) = receiver_of(&format!("{start}1111111111{bits}"));
        assert_eq!(node.errors(), []);
        let after = b.bits(at((start.len() + 10 + bits.len()) as u64), 15);
        assert_eq!(after, "000000111111111");
    }
    let (_, node) = receiver_of(&format!("{start}1111111111 11{start}").replace(' ', ""));
    assert_eq!(node.received(), [frame, frame]);
    assert_eq!(node.errors(), []);
}

/// Section 3.2.5: a node with a frame to send takes a SOF in the third bit of
/// the intermission as its own, and goes on with its identifier.
#[test]
fn a_node_joins_a_start_of_frame_in_the_intermission() {
    let mut b = Bench::new();
    let (mut a, c) = (b.node("U1"), b.node("U2"));
    let first = std(0x2AA, &[0xA5]);
    let start = coded(first);
    b.drive(START, &format!("{start}1111111111110"));
    b.run(at(10));
    let own = std(0x7F0, &[7]);
    a.queue(&mut b, own);
    b.run(at(300));
    assert_eq!(c.received(), [first, own]);
    let place = start.len() as u64 + 12;
    let expected = coded(own);
    assert_eq!(b.bits(at(place), expected.len() as u64), expected);
}

/// Section 8, rules 3 and 7: a disturbed frame costs its transmitter 8, and
/// one that gets through takes 1 off. It goes again by itself (section 5).
#[test]
fn a_disturbed_frame_is_sent_again() {
    let mut b = Bench::new();
    let (mut a, c) = (b.node("U1"), b.node("U2"));
    let frame = std(0x7FF, &[0xFF]);
    // A dominant bit in the data, which is recessive.
    b.drive(at(24), "0");
    b.run(at(0));
    a.queue(&mut b, frame);
    b.run(at(300));
    assert_eq!(a.errors(), [ErrorKind::Bit { recessive: true }]);
    assert_eq!(a.counters(), Counters { transmit: 7, receive: 0 });
    assert_eq!(c.received(), [frame]);
    assert_eq!(c.counters(), Counters::default());
}

/// Section 8, exception 2 of rule 3: a recessive stuff bit in the identifier
/// that is dominant on the bus is an error, but does not count.
#[test]
fn a_dominant_stuff_bit_within_the_arbitration_field_does_not_count() {
    let mut b = Bench::new();
    let mut a = b.node("U1");
    // SOF and four bits of the identifier are dominant, then the stuff bit.
    b.drive(at(6), "0");
    b.run(at(0));
    a.queue(&mut b, std(0x07F, &[]));
    b.run(at(8));
    assert_eq!(a.errors(), [ErrorKind::Stuff]);
    assert_eq!(a.counters(), Counters::default());
}

/// Section 8, rules 3, 6, 10 and 12: a bus that stays dominant takes the
/// transmitter to 256 errors, where it lets go of it. It takes part again after
/// 128 times 11 recessive bits, with its counters at 0.
#[test]
fn a_node_goes_bus_off_and_recovers() {
    let mut b = Bench::new();
    let mut a = b.node("U1");
    let frame = std(0x7FF, &[0xFF]);
    // The first recessive bit of the data, which comes after 19 bits, a stuff
    // bit among them.
    let first = 1 + 20 + coded(frame)[20..].find('1').unwrap() as u64;
    b.drive(at(first), &"0".repeat(300));
    b.run(at(0));
    a.queue(&mut b, frame);
    // The error at that bit, then the flag, and 8 more dominant bits for each
    // further 8 errors.
    let of_errors = |n: u64| at(first + 6 + 8 * n) + Time::from_ns(1700);
    b.run(of_errors(30));
    assert_eq!(a.counters().transmit, 8 * 31);
    b.run(of_errors(31));
    assert_eq!(a.counters().transmit, 256);
    assert!(a.counters().is_bus_off());

    // The bus is recessive again after 300 bits.
    let c = b.node("U2");
    let end = first + 300;
    let recovered = end + 128 * 11;
    b.run(at(end + 64 * 11));
    assert_eq!(a.counters(), Counters { transmit: 256, receive: 64 });
    b.run(at(recovered));
    assert_eq!(a.events().last(), Some(&Event::Recovered));
    assert_eq!(a.counters(), Counters::default());
    assert_eq!(b.bits(at(end), 128 * 11), "1".repeat(128 * 11));
    b.run(at(recovered + 100));
    assert_eq!(c.received(), [frame]);
}

/// Section 8, rule 8: from above 127, a frame received takes the counter to
/// between 119 and 127, and rule 11: the node is error active again.
#[test]
fn a_frame_received_ends_being_error_passive() {
    let mut b = Bench::new();
    let counters = Counters { transmit: 0, receive: 200 };
    let c = b.node_with("U1", CLOCK_HZ, Mode::default(), counters);
    let mut a = b.node("U2");
    a.queue(&mut b, std(1, &[]));
    b.run(Time::from_ms(1));
    assert!((119..=127).contains(&c.counters().receive));
    assert!(!c.counters().is_passive());
}

/// Section 9: nodes whose oscillators are up to 1.58% apart, here by 1.5% in
/// all, understand each other, as they resynchronise. A node at another bit
/// rate does not.
#[test]
fn nodes_with_clocks_apart_understand_each_other() {
    let frames = [
        std(0x000, &[0x00; 8]),
        std(0x7FF, &[0xFF; 8]),
        Frame::data(Id::Extended(0x1555_5555), &[0x0F; 8]),
    ];
    for hz in [CLOCK_HZ * 985 / 1000, CLOCK_HZ * 1015 / 1000] {
        let mut b = Bench::new();
        let mut a = b.node("U1");
        let mut c = b.node_with("U2", hz, Mode::default(), Counters::default());
        for frame in frames {
            a.queue(&mut b, frame);
        }
        b.run(Time::from_ms(2));
        assert_eq!(c.received(), frames);
        for frame in frames {
            c.queue(&mut b, frame);
        }
        b.run(Time::from_ms(4));
        assert_eq!(a.received(), frames);
        assert_eq!((a.errors(), c.errors()), (vec![], vec![]));
    }
    let mut b = Bench::new();
    let mut a = b.node("U1");
    let c = b.node_with("U2", CLOCK_HZ / 2, Mode::default(), Counters::default());
    b.run(START);
    a.queue(&mut b, frames[0]);
    b.run(Time::from_ms(1));
    assert_eq!(c.received(), []);
    assert!(!a.errors().is_empty() && !c.errors().is_empty());
}

/// Section 10: an edge moves the sample points by as much as it is early or
/// late, but by no more than the jump width, here four quanta of 100 ns.
#[test]
fn a_node_resynchronises_by_the_jump_width_at_most() {
    // SOF, a recessive bit, and then dominant bits until the sixth is a stuff
    // error, which tells when it was sampled.
    let nominal = at(7) + Time::from_ns(1600);
    for (edge, moved) in [(1700, -300), (2000, 0), (2300, 300), (2400, 400), (2700, 400)] {
        let mut b = Bench::new();
        let node = b.node("U1");
        let mut builder = b.sim.component_build("bench", None).on(b.rails);
        let driver = builder.driver_add(b.bus, Electrical::PLACEHOLDER);
        let edges = [(0, Drive::Low), (2000, Drive::HighZ), (2000 + edge, Drive::Low)];
        for (time, drive) in edges.into_iter().chain([(20_000, Drive::HighZ)]) {
            b.sim.driver_schedule(driver, drive, START + Time::from_ns(time));
        }
        b.run(at(20));
        let (sampled, event) = node.timed()[1];
        assert_eq!(event, Event::Error { kind: ErrorKind::Stuff, transmits: false });
        let moved_by = sampled.as_ps() as i64 - nominal.as_ps() as i64;
        assert_eq!(moved_by, moved * 1000, "an edge at {edge} ns");
    }
}

/// A node takes part after 11 recessive bits, not within a frame that is under
/// way.
#[test]
fn a_node_waits_for_the_bus_to_be_idle_before_it_takes_part() {
    let mut b = Bench::new();
    let mut a = b.node("U1");
    let listener = b.node("U2");
    a.queue(&mut b, std(0x155, &[0x55; 8]));
    b.run(Time::from_us(80));
    let late = b.node("U3");
    a.queue(&mut b, std(0x156, &[]));
    b.run(Time::from_ms(1));
    assert_eq!(listener.received().len(), 2);
    assert_eq!(late.received(), [std(0x156, &[])]);
    assert_eq!(late.errors(), []);
}

/// A silent node hears frames without a trace on the bus.
#[test]
fn a_silent_node_neither_acknowledges_nor_signals_errors() {
    let mut b = Bench::new();
    let silent = Mode { silent: true, ..Mode::default() };
    let c = b.node_with("U1", CLOCK_HZ, silent, Counters::default());
    let frame = std(0x2AA, &[0xA5]);
    let bits = coded(frame);
    b.drive(START, &format!("{bits}1111111111111000000"));
    b.run(at(300));
    assert_eq!(c.received(), [frame]);
    assert_eq!(c.errors(), [ErrorKind::Stuff]);
    let expected = format!("{bits}1111111111111000000111111111");
    assert_eq!(b.bits(START, expected.len() as u64), expected);
}

#[test]
fn a_node_that_hears_itself_alone_sends_nothing() {
    let mut b = Bench::new();
    let internal = Mode { internal: true, ..Mode::default() };
    let mut a = b.node_with("U1", CLOCK_HZ, internal, Counters::default());
    // Whatever the bus does.
    b.drive(at(3), "0000000000");
    b.run(START);
    a.queue(&mut b, std(0x2AA, &[0xA5]));
    b.run(at(100));
    assert_eq!(a.events(), [Event::Started { transmits: true }, Event::Transmitted]);
    assert_eq!(b.bits(at(13), 80), "1".repeat(80));
}

/// Section 7.1: a bit error, with the bit that the node sent.
#[test]
fn a_bit_error_tells_which_bit_was_sent() {
    let mut b = Bench::new();
    let (mut a, _c) = (b.node("U1"), b.node("U2"));
    b.run(START);
    let frame = std(0x2AA, &[0xA5]);
    a.queue(&mut b, frame);
    // The third bit of END OF FRAME.
    b.drive(at(1 + coded(frame).len() as u64 + 3 + 2), "0");
    b.run(at(100));
    assert_eq!(a.errors()[0], ErrorKind::Bit { recessive: true });

    // The bus stays recessive as the node sends SOF.
    let mut b = Bench::new();
    let (rx, tx) = (b.bus, b.sim.net_add("TX"));
    let connect = |sim: &mut Builder| Connection::new(sim, Pins { tx, rx }, "a node");
    let mut a = b.node_on("U1", CLOCK_HZ, Mode::default(), Counters::default(), connect);
    b.run(START);
    a.queue(&mut b, frame);
    b.run(at(5));
    assert_eq!(a.errors()[0], ErrorKind::Bit { recessive: false });
}

/// It ignores the bus, and a recessive ACK slot.
#[test]
fn a_deaf_node_sends_whatever_the_bus_does() {
    let mut b = Bench::new();
    let deaf = Mode { deaf: true, ..Mode::default() };
    let mut a = b.node_with("U1", CLOCK_HZ, deaf, Counters::default());
    b.drive(at(3), "0000000000");
    b.drive(at(40), "00000");
    b.run(START);
    let frame = std(0x2AA, &[0xA5]);
    a.queue(&mut b, frame);
    b.run(at(200));
    assert_eq!(a.events(), [Event::Started { transmits: true }, Event::Transmitted]);
    let mut expected = format!("1{}{}", coded(frame), "1".repeat(20));
    expected.replace_range(3..13, "0000000000");
    expected.replace_range(40..45, "00000");
    assert_eq!(b.bits(START, expected.len() as u64), expected);
}

/// The host's level is on the bus whatever the node sends, and the node's own
/// bits are again once it is gone.
#[test]
fn a_node_drives_what_its_host_forces() {
    for (forced, bus) in [(false, "0"), (true, "1")] {
        let mut b = Bench::new();
        // Deaf, so that it goes on whatever it hears.
        let deaf = Mode { deaf: true, ..Mode::default() };
        let mut a = b.node_with("U1", CLOCK_HZ, deaf, Counters::default());
        b.run(START);
        let frame = std(0x2AA, &[0xA5]);
        a.queue(&mut b, frame);
        b.run(at(10));
        a.station.lock().unwrap().mode.forced = Some(forced);
        b.run(at(20));
        a.station.lock().unwrap().mode.forced = None;
        b.run(at(200));
        assert_eq!(a.events(), [Event::Started { transmits: true }, Event::Transmitted]);
        let mut expected = format!("1{}{}", coded(frame), "1".repeat(20));
        expected.replace_range(11..21, &bus.repeat(10));
        assert_eq!(b.bits(START, expected.len() as u64), expected);
    }
}

/// On the idle bus too, the node's own bit begins with the next one.
#[test]
fn an_idle_node_lets_go_at_the_end_of_a_bit() {
    let mut b = Bench::new();
    let forced = Mode { deaf: true, forced: Some(false), ..Mode::default() };
    let a = b.node_with("U1", CLOCK_HZ, forced, Counters::default());
    b.run(at(3) + Time::from_ns(500));
    assert_eq!(b.bits(START, 3), "000");
    a.station.lock().unwrap().mode.forced = None;
    b.sim.raise(a.queued);
    b.run(at(10));
    assert_eq!(b.bits(START, 8), "00001111");
}

/// The host decides how often a node that is bus off waits, and how long one
/// leaves the bus idle after its own frame.
#[test]
fn a_host_may_have_its_node_wait_for_longer() {
    let mut b = Bench::new();
    let off = Counters { transmit: 256, receive: 0 };
    let a = b.node_with("U1", CLOCK_HZ, Mode::default(), off);
    a.station.lock().unwrap().recoveries = Some(129);
    b.run(Time::from_us(2 * 128 * 11));
    assert_eq!(a.counters(), Counters { transmit: 256, receive: 128 });
    b.run(Time::from_us(2 * 129 * 11));
    assert_eq!(a.events(), [Event::Recovered]);

    // Another node takes its turn meanwhile, whatever its priority.
    let mut b = Bench::new();
    let (mut a, mut c) = (b.node("U1"), b.node("U2"));
    a.station.lock().unwrap().pause = 2;
    b.run(START);
    let frames = [std(1, &[]), std(2, &[]), std(3, &[])];
    a.queue(&mut b, frames[0]);
    a.queue(&mut b, frames[1]);
    b.run(at(10));
    c.queue(&mut b, frames[2]);
    b.run(at(400));
    let started = |node: &Handle| {
        let starts = node.timed().into_iter();
        let starts = starts.filter(|(_, event)| *event == Event::Started { transmits: true });
        starts.map(|(at, _)| at).collect::<Vec<_>>()
    };
    let (a_starts, c_starts) = (started(&a), started(&c));
    assert!(a_starts[0] < c_starts[0] && c_starts[0] < a_starts[1]);
    // It does not pause after that: the last bit of END OF FRAME, the
    // intermission and SOF follow.
    let received = a.timed().into_iter().find(|(_, event)| *event == Event::Received(frames[2]));
    assert_eq!(a_starts[1] - received.unwrap().0, Time::from_us(2 * 5));

    // Two bits more than without, or none for an error passive node, which
    // waits for longer anyway.
    let gap = |pause, transmit| {
        let mut b = Bench::new();
        let counters = Counters { transmit, receive: 0 };
        let mut a = b.node_with("U1", CLOCK_HZ, Mode::default(), counters);
        let _receiver = b.node("U2");
        a.station.lock().unwrap().pause = pause;
        b.run(START);
        a.queue(&mut b, frames[0]);
        a.queue(&mut b, frames[1]);
        b.run(at(400));
        let starts = started(&a);
        starts[1] - starts[0]
    };
    assert_eq!(gap(2, 0) - gap(0, 0), Time::from_us(4));
    assert_eq!(gap(2, 200), gap(0, 200));
}

/// A node that sends no overload frame waits for the bus to be idle instead.
#[test]
fn a_node_may_leave_out_overload_frames() {
    for (no_overload, expected) in [(false, "100000001"), (true, "101111111")] {
        let mut b = Bench::new();
        let a = b.node("U1");
        a.station.lock().unwrap().no_overload = no_overload;
        let bits = coded(std(0x2AA, &[0xA5]));
        // A dominant bit is the second of the intermission.
        b.drive(START, &format!("{bits}1011111111 10"));
        b.run(at(300));
        assert_eq!(a.received().len(), 1);
        let after = bits.len() as u64 + 10;
        assert_eq!(b.bits(at(after), 9), expected);
    }
}

#[test]
fn a_node_may_acknowledge_itself() {
    let mut b = Bench::new();
    let mode = Mode { acknowledges_itself: true, ..Mode::default() };
    let mut a = b.node_with("U1", CLOCK_HZ, mode, Counters::default());
    a.queue(&mut b, std(0x2AA, &[0xA5]));
    b.run(at(100));
    assert_eq!(a.events(), [Event::Started { transmits: true }, Event::Transmitted]);
}

/// Controllers with a push-pull TX, on the bus through transceivers of 250 ns
/// from TX to RX, whose own edges come late.
#[test]
fn controllers_are_on_the_bus_through_transceivers() {
    let mut b = Bench::new();
    let bus = b.bus;
    let mut controller = |reference: &str| {
        let pins = Pins { tx: b.sim.net_add("TX"), rx: b.sim.net_add("RX") };
        let mut builder = b.sim.component_build("transceiver", None).on(b.rails);
        transceiver(&mut builder, pins, bus, Time::from_ns(250));
        let mode = Mode::default();
        let node = b.node_on(reference, CLOCK_HZ, mode, Counters::default(), |sim| {
            Connection::new(sim, pins, "a controller")
        });
        (node, pins)
    };
    let ((mut a, pins), (mut c, _)) = (controller("U1"), controller("U2"));
    let frames = [std(0x000, &[0x00; 8]), std(0x001, &[0xFF; 8])];
    a.queue(&mut b, frames[0]);
    c.queue(&mut b, frames[1]);
    b.run(Time::from_ms(2));
    assert_eq!(a.received(), [frames[1]]);
    assert_eq!(c.received(), [frames[0]]);
    assert_eq!((a.errors(), c.errors()), (vec![], vec![]));
    let falls = |net| {
        let history = b.sim.nets().history(net);
        history.iter().find(|(_, level)| *level == Level::Low).unwrap().0
    };
    assert_eq!(falls(bus) - falls(pins.tx), Time::from_ns(125));
    assert_eq!(falls(pins.rx) - falls(pins.tx), Time::from_ns(250));
}

#[test]
fn a_bus_without_a_pull_up_is_a_finding() {
    let mut b = Bench::new();
    let bus = b.sim.net_add("FLOATING");
    let connect = |sim: &mut Builder| Connection::on_bus(sim, bus, "a node");
    b.node_on("U1", CLOCK_HZ, Mode::default(), Counters::default(), connect);
    b.sim.allow(FindingKind::FloatingInput);
    b.run(Time::from_us(20));
    assert_eq!(b.sim.findings()[0].kind, FindingKind::FloatingInput);
}

/// The host hears what arrived of a frame before its error, whether that is in
/// its data or in its CRC sequence.
#[test]
fn a_receiver_tells_what_it_has_of_a_damaged_frame() {
    let frame = std(0x2AA, &[0xA5, 0x5A]);
    let mut wrong = frame.bits();
    let end = wrong.len() - 1;
    wrong[end] ^= true;
    let (_, node) = receiver_of(&stuffed(&wrong));
    assert_eq!(node.station.lock().unwrap().fragments, [Fragment::from(frame)]);

    // The identifier, RTR, IDE, r0, the code and one byte, then a stuff error.
    let bits = frame.bits()[..19 + 8].to_vec();
    let (_, node) = receiver_of(&format!("{}000000", stuffed(&bits)));
    let fragments = node.station.lock().unwrap().fragments.clone();
    let [fragment] = &fragments[..] else { panic!("one frame was damaged") };
    assert_eq!(fragment.id(), Some(frame.id()));
    assert_eq!(fragment.control(), Some((false, 2)));
    assert_eq!(fragment.bytes(), [0xA5]);
}

/// PY32F07X Reference Manual V0.7 section 33.4.1, of a controller that does not
/// signal errors: an error "leads to a protocol exception event", and the error
/// counters do not change. The node then waits for the bus to be idle.
#[test]
fn a_node_that_does_not_signal_errors_waits_for_the_bus_to_be_idle() {
    let mut b = Bench::new();
    let a = b.node("U1");
    a.station.lock().unwrap().quiet = true;
    let next = coded(std(0x2AA, &[0xA5]));
    // The first frame comes too early after the stuff error, the second not.
    b.drive(START, &format!("000000 1111111111 {next} 1 0 1 1111111 11111111111 {next}"));
    b.run(at(300));
    assert_eq!(a.errors(), [ErrorKind::Stuff]);
    assert_eq!(a.received().len(), 1);
    assert_eq!(a.counters(), Counters::default());
    // Its first dominant bit after the error is an acknowledgement.
    assert_eq!(b.bits(START, 16), "0000001111111111");
}

/// The same for a transmitter, which sends its frame again after 11 bits.
#[test]
fn a_transmitter_that_does_not_signal_errors_starts_anew() {
    let mut b = Bench::new();
    let mut a = b.node("U1");
    a.station.lock().unwrap().quiet = true;
    let frame = std(0x2AA, &[]);
    b.run(START);
    a.queue(&mut b, frame);
    let sent = coded(frame);
    b.run(at(50 + sent.len() as u64 + 40));
    // Without an acknowledgement, the error is at the bit after the delimiter.
    let expected = format!("{sent}11{}{sent}", "1".repeat(11));
    let shown = b.bits(at(0), 200);
    assert!(shown.contains(&expected), "{shown}");
    assert_eq!(a.errors()[0], ErrorKind::Acknowledgement);
    assert_eq!(a.counters(), Counters::default());
}
