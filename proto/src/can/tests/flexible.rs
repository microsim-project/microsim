//! Tests of CAN FD. They cite Bosch's CAN with Flexible Data-Rate, version 1.0,
//! as CAN FD.
//!
//! The data phase runs at 2 Mbit/s, sampled 400 ns into its bits of 500 ns.

use super::super::flexible::crc_field;
use super::*;

const NOMINAL: Time = Time::from_us(2);
const FAST: Time = Time::from_ns(500);

const FLEXIBLE: Flexible = Flexible {
    data: BitTiming { prescaler: 1, before_sample: 3, after_sample: 1, jump_width: 1 },
    crc: CrcField::Iso,
    has_exceptions: true,
    compensation: None,
};

impl Handle {
    /// Have the node take part in CAN FD.
    fn flexible(self, flexible: Flexible) -> Handle {
        self.station.lock().unwrap().flexible = Some(flexible);
        self
    }

    fn exceptions(&self) -> u32 {
        self.station.lock().unwrap().exceptions
    }
}

fn fd(id: u16, data: &[u8]) -> Frame {
    Frame::flexible(Id::Standard(id), data)
}

/// 64 bytes that need stuff bits, and others.
fn long() -> [u8; 64] {
    std::array::from_fn(|n| [0x00, 0xFF, 0x5A, 0x0F, 0x83][n % 5])
}

/// A bit on the bus, and how long it is.
type Wave = Vec<(bool, Time)>;

/// The bits of a standard frame of CAN FD from SOF to the end of the CRC
/// delimiter, by CAN FD sections 3.2.1, 5 and 8.
fn wave(frame: Frame, format: CrcField) -> Wave {
    wave_of(&frame.bits(), frame, format)
}

/// The same with `bits` for those before the CRC field.
fn wave_of(bits: &[bool], frame: Frame, format: CrcField) -> Wave {
    let fast = if frame.switches_rate() { FAST } else { NOMINAL };
    let mut wave: Wave = Vec::new();
    let mut run = 0;
    let mut stuff_bits = 0;
    for (index, &bit) in bits.iter().enumerate() {
        let is_equal = wave.last().is_some_and(|&(last, _)| last == bit);
        run = if is_equal { run + 1 } else { 1 };
        // BRS is at 16, and as long up to its sample point as others are, and
        // after it as those of the data phase.
        let brs = if frame.switches_rate() { Time::from_ns(1600 + 100) } else { NOMINAL };
        let time = match index {
            0..16 => NOMINAL,
            16 => brs,
            _ => fast,
        };
        wave.push((bit, time));
        if run == 5 && index < bits.len() - 1 {
            wave.push((!bit, if index < 16 { NOMINAL } else { fast }));
            (run, stuff_bits) = (1, stuff_bits + 1);
        }
    }
    let stuffed: Vec<bool> = wave.iter().map(|&(bit, _)| bit).collect();
    let field = crc_field(format, frame.bytes().len(), &stuffed, stuff_bits);
    wave.extend(field.into_iter().map(|bit| (bit, fast)));
    // The CRC delimiter ends as a bit of the arbitration phase.
    let end = if frame.switches_rate() { Time::from_ns(400 + 400) } else { NOMINAL };
    wave.push((true, end));
    wave
}

impl Bench {
    /// Hold `net` low from `start` on for `time`.
    fn pulse(&mut self, net: NetId, start: Time, time: Time) {
        let mut builder = self.sim.component_build("bench", None).on(self.rails);
        let driver = builder.driver_add(net, Electrical::PLACEHOLDER);
        self.sim.driver_schedule(driver, Drive::Low, start);
        self.sim.driver_schedule(driver, Drive::HighZ, start + time);
    }

    /// Have the bench drive `wave` from `start` on. Returns its end.
    fn drive_wave(&mut self, start: Time, wave: &[(bool, Time)]) -> Time {
        let mut builder = self.sim.component_build("bench", None).on(self.rails);
        let driver = builder.driver_add(self.bus, Electrical::PLACEHOLDER);
        let mut at = start;
        for &(bit, time) in wave {
            let drive = if bit { Drive::HighZ } else { Drive::Low };
            self.sim.driver_schedule(driver, drive, at);
            at += time;
        }
        self.sim.driver_schedule(driver, Drive::HighZ, at);
        at
    }
}

/// Both ends of a bus with `FLEXIBLE`.
fn pair() -> (Bench, Handle, Handle) {
    let mut b = Bench::new();
    let [a, c] = ["U1", "U2"].map(|name| b.node(name).flexible(FLEXIBLE));
    (b, a, c)
}

/// CAN FD section 3.2.1: the data length codes, BRS and ESI, in base and
/// extended format, with a constant and a dual bit rate.
#[test]
fn every_kind_of_flexible_frame_arrives() {
    let data = long();
    for format in [CrcField::Iso, CrcField::Bosch] {
        let mut b = Bench::new();
        let flexible = Flexible { crc: format, ..FLEXIBLE };
        let [mut a, c] = ["U1", "U2"].map(|name| b.node(name).flexible(flexible));
        let mut frames = vec![std(0x7FF, &data[..8]), Frame::remote(Id::Extended(5), 3)];
        for id in [Id::Standard(0x000), Id::Standard(0x7FF), Id::Extended(0x1555_0000)] {
            let lengths = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];
            for (code, length) in lengths.into_iter().enumerate() {
                let frame = Frame::flexible(id, &data[..length]);
                assert_eq!((usize::from(frame.code()), frame.bytes()), (code, &data[..length]));
                frames.extend([frame, frame.with_rate_switch()]);
            }
        }
        for &frame in &frames {
            a.queue(&mut b, frame);
        }
        b.run(Time::from_ms(100));
        assert_eq!(c.received(), frames);
        assert_eq!((a.errors(), c.errors()), (vec![], vec![]));
        assert_eq!(c.station.lock().unwrap().data_phases, 48);
    }
    assert!(!std(1, &[]).is_flexible());
    assert!(fd(1, &[]).is_flexible() && !fd(1, &[]).switches_rate());
}

/// CAN FD section 8: the rate is "switched immediately after the SAMPLE POINT"
/// of BRS and of the CRC delimiter, whose lengths are "intermediate". Section
/// 5: the fixed stuff bits of the CRC field.
#[test]
fn a_flexible_frame_is_on_the_bus_as_the_specification_has_it() {
    for (frame, format) in [
        (fd(0x123, &[0x00, 0xFF, 0x5A]).with_rate_switch(), CrcField::Iso),
        (fd(0x123, &[0x00, 0xFF, 0x5A]).with_rate_switch(), CrcField::Bosch),
        (fd(0x000, &long()).with_rate_switch(), CrcField::Iso),
        (fd(0x7FF, &long()[..20]), CrcField::Iso),
    ] {
        let mut b = Bench::new();
        let flexible = Flexible { crc: format, ..FLEXIBLE };
        let [mut a, c] = ["U1", "U2"].map(|name| b.node(name).flexible(flexible));
        b.run(at(0));
        a.queue(&mut b, frame);
        b.run(Time::from_ms(3));
        assert_eq!(c.received(), [frame]);
        let mut time = at(1);
        // ACK slot, ACK delimiter and END OF FRAME.
        let end = [(false, NOMINAL)].into_iter().chain([(true, NOMINAL); 8]);
        for (index, (bit, length)) in wave(frame, format).into_iter().chain(end).enumerate() {
            for within in [Time::from_ns(1), length - Time::from_ns(1)] {
                let level = b.sim.nets().level_at(b.bus, time + within);
                assert_eq!(level == Level::High, bit, "{format:?} bit {index}");
            }
            time += length;
        }
    }
}

/// The fields of the control field by hand: IDE, FDF, res, BRS, ESI and the
/// data length code (CAN FD section 3.2.1), with r1 for RTR.
#[test]
fn the_control_field_has_the_bits_of_can_fd() {
    let text = |frame: Frame| -> String {
        frame.bits().iter().map(|&bit| if bit { '1' } else { '0' }).collect()
    };
    let data = [0x81; 12];
    let base = "0 10100100011 0 0 1 0".replace(' ', "");
    let frame = fd(0x523, &data);
    assert_eq!(text(frame)[..22], format!("{base}001001"));
    assert_eq!(text(frame.with_rate_switch())[..22], format!("{base}101001"));
    assert_eq!(text(frame.with_passive_sender())[..22], format!("{base}011001"));
    let frame = Frame::flexible(Id::Extended(0x523 << 18 | 1), &data).with_rate_switch();
    let extended = "0 10100100011 1 1 000000000000000001 0 1 0 1 0 1001";
    assert_eq!(text(frame)[..41], extended.replace(' ', ""));
}

/// CAN FD section 3.2.1: ESI is "recessive by error passive nodes".
#[test]
fn an_error_passive_node_says_so() {
    let mut b = Bench::new();
    let counters = Counters { transmit: 128, receive: 0 };
    let mut a = b.node_with("U1", CLOCK_HZ, Mode::default(), counters).flexible(FLEXIBLE);
    let c = b.node("U2").flexible(FLEXIBLE);
    let frame = fd(1, &[]);
    a.queue(&mut b, frame);
    a.queue(&mut b, frame);
    b.run(Time::from_ms(1));
    // The first frame makes the node error active.
    assert_eq!(c.received(), [frame.with_passive_sender(), frame]);
    assert!(c.received()[0].is_sender_passive());
}

/// A node without CAN FD, and one that has the other CRC field, signal an error
/// in the frame.
#[test]
fn nodes_of_other_formats_do_not_take_the_frame() {
    let frame = fd(0x123, &[1, 2, 3]).with_rate_switch();
    let (mut b, mut a, c) = {
        let mut b = Bench::new();
        let a = b.node("U1").flexible(FLEXIBLE);
        let c = b.node("U2");
        (b, a, c)
    };
    a.queue(&mut b, frame);
    b.run(Time::from_us(200));
    assert_eq!(c.received(), []);
    assert!(!c.errors().is_empty() && !a.errors().is_empty());

    // The frame of 0x55 has no stuff bits after its header, and a field that a
    // Bosch node takes to be shorter.
    let mut b = Bench::new();
    let mut a = b.node("U1").flexible(FLEXIBLE);
    let c = b.node("U2").flexible(Flexible { crc: CrcField::Bosch, ..FLEXIBLE });
    a.queue(&mut b, frame);
    b.run(Time::from_us(200));
    assert_eq!(c.received(), []);
    assert!(!c.errors().is_empty());
}

/// Have the node U2 receive `wave`, and say whether it took a frame and which
/// error it met first.
fn heard(wave: &[(bool, Time)], flexible: Flexible) -> (Bench, Handle, Time) {
    let mut b = Bench::new();
    let c = b.node("U2").flexible(flexible);
    let end = b.drive_wave(START, wave);
    b.run(end + Time::from_us(40));
    (b, c, end)
}

/// CAN FD section 6.1: "When the value of a fixed STUFF-BIT in the CAN FD
/// format CRC SEQUENCE is equal to its preceding bit, this shall also be
/// detected as a FORM-ERROR", and another CRC sequence is a CRC error, after
/// the ACK delimiter.
#[test]
fn a_receiver_checks_the_crc_field() {
    let frame = fd(0x123, &[0x35]).with_rate_switch();
    let good = wave(frame, CrcField::Iso);
    let (_, c, _) = heard(&good, FLEXIBLE);
    assert_eq!((c.received(), c.errors()), (vec![frame], vec![]));
    // 27 bits before the delimiter, with fixed stuff bits at 0, 5 and so on.
    let field = good.len() - 1 - 27;
    for index in 0..27 {
        let mut wrong = good.clone();
        wrong[field + index].0 ^= true;
        let (_, c, end) = heard(&wrong, FLEXIBLE);
        assert_eq!(c.received(), []);
        // A bit before a fixed stuff bit makes that equal to it.
        let is_form = index % 5 == 0 || index % 5 == 4;
        let expected = if is_form { ErrorKind::Form } else { ErrorKind::Crc };
        assert_eq!(c.errors()[0], expected, "{index}");
        if !is_form {
            // After the ACK slot and the ACK delimiter, sampled at 1.6 µs.
            let at = c.timed()[1].0;
            assert!(at.as_ps().abs_diff((end + Time::from_ns(3600)).as_ps()) <= 200_000);
        }
    }
}

/// CAN FD section 6.2: the node "shall switch back to the ARBITRATION-PHASE
/// when starting an ERROR FLAG", whose six bits take 12 µs.
#[test]
fn an_error_in_the_data_phase_ends_it() {
    let (mut b, mut a, c) = pair();
    let frame = fd(0x123, &[0x55; 32]).with_rate_switch();
    b.run(at(0));
    a.queue(&mut b, frame);
    // A dominant pulse over a recessive bit, 20 µs into the data phase.
    let disturbed = at(1) + Time::from_us(16 * 2 + 20);
    b.drive_wave(disturbed, &[(false, FAST * 3)]);
    b.run(Time::from_us(1000));
    assert_eq!(a.errors(), [ErrorKind::Bit { recessive: true }]);
    assert_eq!(c.errors().len(), 1);
    assert_eq!(c.received(), [frame]);
    let history = b.sim.nets().history(b.bus);
    let longest = history.windows(2).filter(|edges| edges[0].1 == Level::Low);
    let longest = longest.map(|edges| edges[1].0 - edges[0].0).max().unwrap();
    // The flags of both, of which one starts up to three short bits later.
    let flag = Time::from_us(12);
    assert!(longest >= flag && longest <= flag + Time::from_us(3), "{longest:?}");
    assert_eq!((a.counters().transmit, c.counters().receive), (7, 0));
}

/// A recessive bit res: a protocol exception, after which the node waits for 11
/// recessive bits, or a form error (RM0456 rev 7 section 70.3.4).
#[test]
fn a_recessive_reserved_bit_is_an_exception_or_an_error() {
    // SOF, 0x123, r1, IDE, FDF, res and then 11 dominant and recessive bits in
    // turn.
    let bits = "0 00100100011 0 0 1 1 0 1 0 1 0 1 0 1 0 1 0".replace(' ', "");
    let wave: Wave = bits.chars().map(|bit| (bit == '1', NOMINAL)).collect();
    let mut b = Bench::new();
    let mut c = b.node("U2").flexible(FLEXIBLE);
    let end = b.drive_wave(START, &wave);
    b.run(START + Time::from_us(40));
    c.queue(&mut b, std(1, &[]));
    b.run(end + Time::from_us(19));
    assert_eq!((c.exceptions(), c.errors(), c.counters()), (1, vec![], Counters::default()));
    assert_eq!(b.sim.nets().level(b.bus), Level::High);
    b.run(end + Time::from_us(25));
    assert_eq!(c.events()[1], Event::Started { transmits: true });
    // It has the identifier, but no more.
    let fragment = c.station.lock().unwrap().fragments[0].clone();
    assert_eq!((fragment.id(), fragment.control()), (Some(Id::Standard(0x123)), None));

    let (_, c, _) = heard(&wave, Flexible { has_exceptions: false, ..FLEXIBLE });
    assert_eq!((c.exceptions(), c.errors()[0]), (0, ErrorKind::Form));
}

/// The host hears what arrived of a frame of CAN FD too.
#[test]
fn a_flexible_fragment_has_the_control_bits() {
    let frame = fd(0x123, &[0xA5; 12]).with_rate_switch().with_passive_sender();
    let mut wave = wave(frame, CrcField::Iso);
    wave.truncate(17 + 5 + 8 * 5 + 1);
    wave.push((false, FAST * 7));
    let (_, c, _) = heard(&wave, FLEXIBLE);
    let fragment = c.station.lock().unwrap().fragments[0].clone();
    assert!(fragment.is_flexible() && fragment.switches_rate() && fragment.is_sender_passive());
    assert_eq!((fragment.id(), fragment.control()), (Some(frame.id()), Some((false, 9))));
    assert_eq!(fragment.bytes(), [0xA5; 5]);
}

/// CAN FD section 3.2.1: the transmitter "shall accept two recessive bits
/// before the edge from recessive to dominant that starts the ACKNOWLEDGE
/// SLOT", and "all nodes shall accept a two bit long dominant phase of
/// overlapping ACK bits". In CAN format a second is a form error.
#[test]
fn the_acknowledgement_may_be_late_and_long() {
    let frame = fd(0x123, &[0x35]).with_rate_switch();
    let classic = std(0x123, &[0x35]);
    let ack = |frame: Frame, delimiter: u64, slots: u64| {
        let (mut b, mut a, c) = pair();
        c.station.lock().unwrap().mode.silent = true;
        b.run(at(0));
        a.queue(&mut b, frame);
        let end = if frame.is_flexible() {
            let bits = wave(frame, CrcField::Iso);
            bits.iter().fold(at(1), |time, bit| time + bit.1)
        } else {
            at(1 + coded(frame).len() as u64 + 1)
        };
        b.drive_wave(end + NOMINAL * delimiter, &[(false, NOMINAL * slots)]);
        b.run(end + Time::from_us(30));
        (a.events()[1], c.events()[1])
    };
    let sent = |frame| (Event::Transmitted, Event::Received(frame));
    for (delimiter, slots) in [(0, 1), (0, 2), (1, 1), (1, 2)] {
        assert_eq!(ack(frame, delimiter, slots), sent(frame), "{delimiter} {slots}");
    }
    let error = |kind| Event::Error { kind, transmits: true };
    assert_eq!(ack(frame, 0, 3).0, error(ErrorKind::Bit { recessive: true }));
    assert_eq!(ack(frame, 2, 1).0, error(ErrorKind::Acknowledgement));
    assert_eq!(ack(classic, 0, 1), sent(classic));
    assert_eq!(ack(classic, 0, 2).0, error(ErrorKind::Bit { recessive: true }));
    assert_eq!(ack(classic, 1, 1).0, error(ErrorKind::Acknowledgement));
}

/// Two controllers on transceivers with a delay of `delay` from TX to RX. The
/// net returned holds the RX of the first low while it is low.
fn far(delay: Time, compensation: Option<Compensation>) -> (Bench, Handle, Handle, NetId) {
    let mut b = Bench::new();
    let bus = b.bus;
    let mut controller = |reference: &str| {
        let [tx, rx, output, glitch] =
            ["TX", "RX", "RXD", "GLITCH"].map(|name| b.sim.net_add(name));
        let mut builder = b.sim.component_build("transceiver", None).on(b.rails);
        transceiver(&mut builder, Pins { tx, rx: output }, bus, delay);
        let mut builder = b.sim.component_build("gate", None).on(b.rails);
        let pull = builder.driver_add(glitch, Electrical::PLACEHOLDER);
        builder.drive(pull, Drive::PullUp);
        let gate = builder.driver_add(rx, Electrical::PLACEHOLDER);
        builder.spawn(move |cx| async move {
            loop {
                let is_low = [output, glitch].map(|net| cx.level(net) == Level::Low);
                cx.drive(gate, if is_low.contains(&true) { Drive::Low } else { Drive::High });
                first([cx.changed(output), cx.changed(glitch)]).await;
            }
        });
        let mode = Mode::default();
        let node = b.node_on(reference, CLOCK_HZ, mode, Counters::default(), |sim| {
            Connection::new(sim, Pins { tx, rx }, "a controller")
        });
        (node.flexible(Flexible { compensation, ..FLEXIBLE }), glitch)
    };
    let ((a, glitch), (c, _)) = (controller("U1"), controller("U2"));
    (b, a, c, glitch)
}

/// CAN FD section 8.1: "the Transmitter detects a BIT-ERROR if it cannot
/// receive its own transmitted bit latest at the SAMPLE POINT of that bit",
/// unless it compensates. The secondary sample point is at the measured delay
/// and the offset.
#[test]
fn a_long_delay_needs_compensation() {
    let half = Compensation { quantum: 1, offset: 2, least: 0, most: 127 };
    let frame = fd(0x123, &long()).with_rate_switch();
    // The sample point is at 400 ns.
    for (delay, works) in [(300, true), (450, false), (700, false)] {
        let (mut b, mut a, c, _) = far(Time::from_ns(delay), None);
        a.queue(&mut b, frame);
        b.run(Time::from_us(500));
        assert_eq!(a.errors().is_empty(), works, "{delay}");
        assert_eq!(c.received().is_empty(), !works);
    }
    // In quanta of 100 ns, of which the measured delay has the whole ones.
    for (delay, position) in [(0, 2), (300, 5), (450, 6), (700, 9)] {
        let (mut b, mut a, c, _) = far(Time::from_ns(delay), Some(half));
        a.queue(&mut b, frame);
        a.queue(&mut b, frame);
        b.run(Time::from_us(900));
        assert_eq!((a.errors(), c.errors()), (vec![], vec![]), "{delay}");
        assert_eq!(c.received(), [frame, frame]);
        // It is measured in each frame of CAN FD.
        assert_eq!(a.station.lock().unwrap().compensated, [position, position], "{delay}");
        assert_eq!(c.station.lock().unwrap().compensated, []);
    }
    // The last bits of the CRC sequence come back after the data phase, and are
    // not compared (RM0456 rev 7 section 70.3.4), not in the next one either.
    let late = Compensation { offset: 4, ..half };
    let frames = (0..=0xFF).map(|byte| fd(0x123, &[byte]).with_rate_switch());
    let is_dominant = |frame: &Frame| {
        let wave = wave(*frame, CrcField::Iso);
        wave[wave.len() - 2].0 == DOMINANT
    };
    let last = frames.into_iter().find(is_dominant).unwrap();
    let (mut b, mut a, c, _) = far(Time::from_ns(700), Some(late));
    a.queue(&mut b, last);
    a.queue(&mut b, last);
    b.run(Time::from_us(500));
    assert_eq!((a.errors(), c.received()), (vec![], vec![last, last]));
    // The offset is the whole of it, up to the most.
    for (quantum, offset, most, position) in [(2, 1, 127, 1 + 3), (1, 5, 10, 10)] {
        let compensation = Compensation { quantum, offset, least: 0, most };
        let (mut b, mut a, c, _) = far(Time::from_ns(700), Some(compensation));
        a.queue(&mut b, frame);
        b.run(Time::from_us(500));
        assert_eq!((a.errors(), c.received()), (vec![], vec![frame]));
        assert_eq!(a.station.lock().unwrap().compensated, [position]);
    }
}

/// CAN FD section 8.1: "If a BIT-ERROR is detected at the SECONDARY SAMPLE
/// POINT, the Transmitter will react to this BIT-ERROR at the next following
/// SAMPLE POINT." With a delay of 7 quanta and an offset of 2, that of each bit
/// is the sample point of the next, 900 ns after its start.
#[test]
fn a_bit_error_shows_at_the_secondary_sample_point() {
    let half = Compensation { quantum: 1, offset: 2, least: 0, most: 127 };
    // Its CRC sequence ends in a recessive bit, before the delimiter.
    let frame = |byte| fd(0x123, &[byte]).with_rate_switch();
    let frame = (0..=0xFF).map(frame).find(|&frame| {
        let wave = wave(frame, CrcField::Iso);
        wave[wave.len() - 2].0 == RECESSIVE
    });
    let frame = frame.unwrap();
    let wave = wave(frame, CrcField::Iso);
    let mut start = at(1);
    for (index, &(bit, time)) in wave[..wave.len() - 1].iter().enumerate() {
        if index > 16 && bit == RECESSIVE {
            let (mut b, mut a, _, glitch) = far(Time::from_ns(700), Some(half));
            b.run(at(0));
            a.queue(&mut b, frame);
            // The node hears a bit wrong that nobody else does.
            let found = start + Time::from_ns(900);
            b.pulse(glitch, found - Time::from_ns(50), Time::from_ns(100));
            b.run(found + Time::from_us(3));
            let error = ErrorKind::Bit { recessive: true };
            let event = Event::Error { kind: error, transmits: true };
            assert_eq!(a.timed()[1..], [(found, event)], "{index}");
        }
        start += time;
    }
}

/// CAN FD section 8: "A Transmitter shall not resynchronize while it transmits
/// in the CAN FD DATA-PHASE."
#[test]
fn a_transmitter_does_not_resynchronise_in_the_data_phase() {
    let frame = fd(0x123, &[0xF7; 8]).with_rate_switch();
    let sent = |has_glitches: bool| {
        let (mut b, mut a, _, glitch) = far(Time::ZERO, None);
        b.run(at(0));
        a.queue(&mut b, frame);
        if has_glitches {
            // After the sample points of bits in the data.
            let data = at(1) + Time::from_ns(16 * 2000 + 1700 + 10 * 500);
            for n in 0..20 {
                b.pulse(glitch, data + FAST * n + Time::from_ns(420), Time::from_ns(50));
            }
        }
        b.run(Time::from_us(500));
        a.timed()
    };
    assert_eq!(sent(true), sent(false));
    assert_eq!(sent(true)[1].1, Event::Transmitted);
}

/// CAN FD section 8: a hard synchronisation at the edge from EDL to r0, however
/// late it is.
#[test]
fn a_receiver_starts_its_bits_anew_at_the_reserved_bit() {
    let frame = fd(0x123, &[0x35]).with_rate_switch();
    let mut late = wave(frame, CrcField::Iso);
    late[14].1 += Time::from_ns(1500);
    let (_, c, _) = heard(&late, FLEXIBLE);
    assert_eq!((c.received(), c.errors()), (vec![frame], vec![]));
}

/// CAN FD section 3.2.1: "The reserved bits r1 and r0 have to be sent dominant.
/// Receivers accept dominant and recessive bits in all combinations." r1 is in
/// the place of RTR.
#[test]
fn a_recessive_r1_does_not_make_a_remote_frame() {
    let frame = fd(0x123, &[0x35]).with_rate_switch();
    let mut bits = frame.bits();
    bits[12] = RECESSIVE;
    let (_, c, _) = heard(&wave_of(&bits, frame, CrcField::Iso), FLEXIBLE);
    assert_eq!((c.received(), c.errors()), (vec![frame], vec![]));
}

/// A receiver whose acknowledgement does not reach the bus has a bit error at
/// once, and does not wait for a late one.
#[test]
fn a_receiver_hears_its_own_acknowledgement() {
    let mut b = Bench::new();
    let bus = b.bus;
    let tx = b.sim.net_add("TX");
    let c = b.node_on("U2", CLOCK_HZ, Mode::default(), Counters::default(), |sim| {
        Connection::new(sim, Pins { tx, rx: bus }, "a controller")
    });
    let c = c.flexible(FLEXIBLE);
    let end = b.drive_wave(START, &wave(fd(0x123, &[0x35]).with_rate_switch(), CrcField::Iso));
    b.run(end + Time::from_us(5));
    let (found, event) = c.timed()[1];
    let kind = ErrorKind::Bit { recessive: false };
    assert_eq!(event, Event::Error { kind, transmits: false });
    // The node has the edges of the bus within a quantum.
    assert!(found.as_ps().abs_diff((end + Time::from_ns(1600)).as_ps()) <= 100_000);
}

/// RM0456 rev 7 section 70.3.4: an edge that would have the point before the
/// filter's window is a glitch in FDF, and does not end the measurement.
#[test]
fn a_glitch_does_not_end_the_measurement() {
    for (least, position) in [(0, 3), (8, 9)] {
        let compensation = Compensation { quantum: 1, offset: 2, least, most: 127 };
        let (mut b, mut a, c, glitch) = far(Time::from_ns(700), Some(compensation));
        b.run(at(0));
        let frame = fd(0x123, &[0x55; 8]);
        a.queue(&mut b, frame);
        // Within the FDF that comes back, 100 ns after the edge of TX to res.
        let start = at(1) + Time::from_ns(15 * 2000 + 150);
        b.pulse(glitch, start, Time::from_ns(200));
        b.run(Time::from_us(500));
        assert_eq!(c.received(), [frame]);
        assert_eq!(a.station.lock().unwrap().compensated, [position], "{least}");
    }
    // While RX stays low, the window's end does.
    let compensation = Compensation { quantum: 1, offset: 2, least: 12, most: 127 };
    let (mut b, mut a, _, _) = far(Time::from_ns(700), Some(compensation));
    a.queue(&mut b, fd(1, &[]));
    b.run(Time::from_us(300));
    assert_eq!(a.station.lock().unwrap().compensated, [12]);
    // It does not go on beyond the sample point, 16 quanta after the edge, or
    // the bits after it would be late.
    let sent = |least, position| {
        let compensation = Compensation { least, ..compensation };
        let (mut b, mut a, c, _) = far(Time::from_ns(700), Some(compensation));
        a.queue(&mut b, fd(1, &[]).with_passive_sender());
        b.run(Time::from_us(300));
        assert_eq!(a.station.lock().unwrap().compensated, [position]);
        assert_eq!((a.errors(), c.received().len()), (vec![], 1));
        b.sim.nets().history(b.bus).to_vec()
    };
    assert_eq!(sent(60, 60), sent(0, 9));
}

/// A node that hears itself alone needs no compensation.
#[test]
fn a_deaf_node_sends_flexible_frames_without_a_bus() {
    let compensation = Some(Compensation { quantum: 1, offset: 2, least: 4, most: 127 });
    for (mode, compensation) in [
        (Mode { deaf: true, ..Mode::default() }, None),
        (Mode { deaf: true, ..Mode::default() }, compensation),
        (Mode { internal: true, ..Mode::default() }, compensation),
    ] {
        let mut b = Bench::new();
        let mut a = b.node_with("U1", CLOCK_HZ, mode, Counters::default());
        a = a.flexible(Flexible { compensation, ..FLEXIBLE });
        a.queue(&mut b, fd(1, &long()).with_rate_switch());
        if mode.deaf {
            // Another has the bus dominant in the data phase.
            b.pulse(b.bus, Time::from_us(80), Time::from_us(50));
        }
        b.run(Time::from_us(500));
        let is_quiet = b.sim.nets().history(b.bus).iter().all(|edge| edge.1 != Level::Low);
        assert_eq!(is_quiet, mode.internal);
        assert_eq!(a.events(), [Event::Started { transmits: true }, Event::Transmitted]);
        let positions = a.station.lock().unwrap().compensated.clone();
        assert_eq!(positions, if compensation.is_some() { vec![4] } else { vec![] });
    }
}

/// CAN FD section 8: receivers synchronise in the data phase too, by its jump
/// width.
#[test]
fn receivers_with_clocks_apart_take_the_data_phase() {
    for (hz, works) in [(10_030_000, true), (9_970_000, true), (10_800_000, false)] {
        let mut b = Bench::new();
        let mut a = b.node("U1").flexible(FLEXIBLE);
        let c = b.node_with("U2", hz, Mode::default(), Counters::default()).flexible(FLEXIBLE);
        let frame = fd(0x123, &long()).with_rate_switch();
        a.queue(&mut b, frame);
        b.run(Time::from_us(400));
        assert_eq!(c.received().len(), usize::from(works), "{hz}");
        assert_eq!(c.errors().is_empty(), works, "{hz}");
    }
}

#[test]
#[should_panic(expected = "a CAN FD frame has a length that it has a code for")]
fn a_length_without_a_code_is_refused() {
    let _ = fd(1, &[0; 9]);
}
