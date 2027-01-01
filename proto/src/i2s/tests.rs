//! Tests of the I²S receiver and transmitter, with a part made up for them,
//! whose timing is made up too.

use microsim_core::sim::net::{Drive, Electrical, Level, Rails};
use microsim_core::sim::{Sim, State, Stop, Task, Time};
use microsim_core::{ComponentId, FindingKind};

use super::testing::Controller;
use super::{Edge, Format, Labels, Pins, Receiver, Requirements, Slot, Sync, Transmitter};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

const REQUIREMENTS: Requirements =
    Requirements { high: ns(50), low: ns(60), setup: ns(10), hold: ns(15) };

const OUTPUT_VALID: Time = ns(20);

static LABELS: Labels = Labels {
    sck: "part SCK",
    ws: "part WS",
    sd: "part SD",
    high: "part SCK high",
    low: "part SCK low",
    ws_setup: "part WS before SCK",
    ws_hold: "part WS after SCK",
    sd_setup: "part SD before SCK",
    sd_hold: "part SD after SCK",
};

/// The bus with its bench, and a component for the part.
struct Bus {
    sim: Sim,
    pins: Pins,
    controller: Controller,
    bench: ComponentId,
    part: ComponentId,
}

impl Bus {
    fn new(format: Format) -> Bus {
        let mut sim = Sim::new();
        let rails: Rails = sim.rails_add("VCC", "GND");
        let pins = Pins { sck: sim.net_add("SCK"), ws: sim.net_add("WS"), sd: sim.net_add("SD") };
        let part = sim.component_add("U1", None);
        sim.rails_set(part, rails);
        let bench = sim.component_add("bench", None);
        sim.rails_set(bench, rails);
        // The tests look at what was found.
        let kinds = [
            FindingKind::FloatingInput,
            FindingKind::PulseDuration,
            FindingKind::SetupTime,
            FindingKind::HoldTime,
        ];
        kinds.into_iter().for_each(|kind| sim.allow(kind));
        let controller = Controller::on(&mut sim.build(bench), pins, format);
        Bus { sim, pins, controller, bench, part }
    }

    /// A part that keeps what it receives, reading the slots in `slots`.
    fn receiver(&mut self, format: Format, slots: u32) -> State<Vec<Slot>> {
        let mut part = self.sim.build(self.part);
        let mut receiver =
            Receiver::new(&part, self.pins, format, REQUIREMENTS, &LABELS).with_slots(slots);
        let taken = part.state(Vec::new());
        let mut kept = taken.clone();
        part.spawn(move |_| async move {
            loop {
                let slot = receiver.slot().await;
                kept.with(|taken| taken.push(slot));
            }
        });
        taken
    }

    /// A part that sends `frames`, one after the other, and the number of those
    /// it is done with.
    fn transmitter(
        &mut self,
        format: Format,
        zeros: bool,
        frames: Vec<Vec<Option<u32>>>,
    ) -> State<usize> {
        let mut part = self.sim.build(self.part);
        let mut transmitter = Transmitter::new(
            &mut part,
            self.pins,
            format,
            OUTPUT_VALID,
            REQUIREMENTS,
            &LABELS,
            Electrical::PLACEHOLDER,
        );
        if zeros {
            transmitter = transmitter.with_zeros();
        }
        let done = part.state(0);
        let mut count = done.clone();
        part.spawn(move |_| async move {
            for frame in frames {
                transmitter.frame(&frame).await;
                count.with(|count| *count += 1);
            }
        });
        done
    }

    /// Run to the end of the bench's task and return its result.
    fn finish<T: 'static>(&mut self, task: &Task<T>) -> T {
        assert_eq!(self.sim.run_until(Time::from_ms(2)), Ok(Stop::Deadline));
        self.sim.result_take(task).expect("the controller is done")
    }

    fn slots(&mut self, taken: &State<Vec<Slot>>) -> Vec<Slot> {
        self.sim.with_state(taken, |taken| taken.clone())
    }

    /// What the part found, by kind and name.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect()
    }
}

/// A whole sample in a slot.
fn whole(format: Format, index: u32, value: u32) -> Slot {
    Slot { index, value, bits: format.data_bits }
}

/// What a receiver of `format` makes of frames that the bench sends in it.
fn received(format: Format, frames: &[&[u32]]) -> Vec<Slot> {
    let mut bus = Bus::new(format);
    let taken = bus.receiver(format, u32::MAX);
    let controller = bus.controller;
    let frames: Vec<Vec<u32>> = frames.iter().map(|frame| frame.to_vec()).collect();
    let task = bus.sim.build(bus.bench).spawn(move |_| async move {
        controller.lead_in().await;
        for frame in frames {
            controller.send(&frame).await;
        }
    });
    bus.finish(&task);
    assert_eq!(bus.findings(), []);
    bus.slots(&taken)
}

/// What the bench gets of a transmitter of `format` that sends `frames`.
fn sent(format: Format, zeros: bool, frames: &[&[Option<u32>]]) -> Vec<Vec<Option<u32>>> {
    let mut bus = Bus::new(format);
    let count = frames.len();
    bus.transmitter(format, zeros, frames.iter().map(|frame| frame.to_vec()).collect());
    let controller = bus.controller;
    let task = bus.sim.build(bus.bench).spawn(move |_| async move {
        controller.lead_in().await;
        let mut frames = Vec::new();
        for _ in 0..count {
            frames.push(controller.receive().await);
        }
        frames
    });
    let frames = bus.finish(&task);
    assert_eq!(bus.findings(), []);
    frames
}

/// Every format, with slots as long as the sample and longer.
const FORMATS: [Format; 9] = [
    // Two slots on each side.
    Format {
        bits: 64,
        slots: 4,
        sync: Sync { length: 32, ..Format::i2s(16, 16).sync },
        ..Format::i2s(16, 16)
    },
    Format::i2s(16, 16),
    Format::i2s(32, 24),
    Format::left(16, 16),
    Format::left(32, 20),
    Format::right(16, 16),
    Format::right(32, 24),
    Format::tdm(4, 16, 16),
    Format::tdm(8, 32, 24),
];

/// The levels on the bus, by hand: `ws` and `sd` have a character for each
/// cycle of SCK.
fn received_of(format: Format, ws: &'static str, sd: &'static str) -> Vec<Slot> {
    let mut bus = Bus::new(format);
    let taken = bus.receiver(format, u32::MAX);
    let controller = bus.controller;
    let task = bus.sim.build(bus.bench).spawn(move |_| async move {
        for (ws, sd) in ws.bytes().zip(sd.bytes()) {
            let sd = if sd == b'1' { Drive::High } else { Drive::Low };
            controller.clock((ws == b'1') == format.sync.active_high, sd).await;
        }
    });
    bus.finish(&task);
    assert_eq!(bus.findings(), []);
    bus.slots(&taken)
}

/// WS is low for the left channel, the most significant bit comes first and one
/// clock period after WS changes.
///
/// UM11732 rev 3.0 section 3.2: "WS = 0; channel 1 (left)", "The WS line
/// changes one clock period before the MSB is transmitted."
#[test]
fn i2s_has_the_first_bit_one_clock_after_ws_changes() {
    let slots = received_of(Format::i2s(4, 4), "1000011110", "0010011101");
    let format = Format::i2s(4, 4);
    assert_eq!(slots, [whole(format, 0, 0b1001), whole(format, 1, 0b1101)]);
}

/// Left-justified, WS is high for the left and the first bit comes with its
/// change.
///
/// RM0456 rev 7 section 69.4.6 has the two: the frame sync asserted "when
/// transmitting the last bit or the first bit of the audio frame (this is the
/// case in I2S standard protocol and in MSB-justified protocol, respectively)".
#[test]
fn left_justified_has_the_first_bit_as_ws_changes() {
    let slots = received_of(Format::left(4, 3), "011110000", "010111110");
    let format = Format::left(4, 3);
    assert_eq!(slots, [whole(format, 0, 0b101), whole(format, 1, 0b111)]);
}

/// Right-justified, a sample ends with its slot.
///
/// RM0456 rev 7 section 69.4.7: the offset of the first bit "targets the LSB
/// justified protocol (if the offset is equal to the slot size minus the data
/// size)".
#[test]
fn right_justified_has_the_last_bit_at_the_end_of_the_slot() {
    let slots = received_of(Format::right(4, 3), "011110000", "011010011");
    let format = Format::right(4, 3);
    assert_eq!(slots, [whole(format, 0, 0b101), whole(format, 1, 0b011)]);
}

/// With TDM the slots follow one another after a pulse of WS, whose end means
/// nothing.
///
/// RM0456 rev 7 section 69.4.6: the active length is "one-bit wide for PCM/DSP
/// or TDM", and with FSDEF at 0 WS is the "start of frame" alone.
#[test]
fn tdm_has_its_slots_after_one_pulse() {
    let slots = received_of(Format::tdm(3, 2, 2), "01000001000", "00100111110");
    let format = Format::tdm(3, 2, 2);
    let first = [whole(format, 0, 0b10), whole(format, 1, 0b01), whole(format, 2, 0b11)];
    assert_eq!(slots, [&first[..], &[whole(format, 0, 0b11)]].concat());
}

/// What the bench sends arrives in every format, frame after frame.
#[test]
fn frames_arrive_in_every_format() {
    for format in FORMATS {
        let mask = u32::MAX >> (32 - format.data_bits);
        let samples: Vec<u32> =
            (0..format.slots).map(|slot| 0x9A5C_36E1_u32.rotate_left(slot * 5) & mask).collect();
        let complements: Vec<u32> = samples.iter().map(|sample| !sample & mask).collect();
        let expected: Vec<Slot> = samples
            .iter()
            .zip(0..)
            .chain(complements.iter().zip(0..))
            .map(|(&value, index)| whole(format, index, value))
            .collect();
        assert_eq!(received(format, &[&samples, &complements]), expected, "{format:?}");
    }
}

/// What a part sends arrives at the bench in every format, whether WS changes
/// with the first bit or one before it.
#[test]
fn frames_are_sent_in_every_format() {
    for format in FORMATS {
        let mask = u32::MAX >> (32 - format.data_bits);
        let samples: Vec<Option<u32>> = (0..format.slots)
            .map(|slot| Some(0x9A5C_36E1_u32.rotate_left(slot * 5) & mask))
            .collect();
        let complements: Vec<Option<u32>> =
            samples.iter().map(|sample| sample.map(|sample| !sample & mask)).collect();
        let frames = sent(format, false, &[&samples, &complements]);
        assert_eq!(frames, [samples, complements], "{format:?}");
    }
}

/// The least significant bit can come first, and the lines can be read at the
/// falling edge.
///
/// RM0456 rev 7 section 69.4.5: "either the MSB or the LSB of the data is sent
/// first", and section 69.4.8: "The bit clock strobing edge of SCK_x can be
/// configured".
#[test]
fn the_order_of_the_bits_and_the_edge_can_be_chosen() {
    let format = Format { lsb_first: true, sampling: Edge::Falling, ..Format::i2s(16, 12) };
    assert_eq!(
        received(format, &[&[0x123, 0xA5F]]),
        [whole(format, 0, 0x123), whole(format, 1, 0xA5F)]
    );
    let frame = [Some(0x123), Some(0xA5F)];
    assert_eq!(sent(format, false, &[&frame]), [frame]);
}

/// UM11732 rev 3.0 section 3.1: "If the receiver is sent more bits than its
/// word length, the bits after the LSB are ignored."
#[test]
fn bits_after_the_sample_are_ignored() {
    let (bus, part) = (Format::i2s(24, 24), Format::i2s(16, 16));
    let mut bench = Bus::new(bus);
    let taken = bench.receiver(part, u32::MAX);
    let controller = bench.controller;
    let task = bench.sim.build(bench.bench).spawn(move |_| async move {
        controller.lead_in().await;
        controller.send(&[0x0012_34FF, 0x00AB_CDFF]).await;
    });
    bench.finish(&task);
    assert_eq!(bench.slots(&taken), [whole(part, 0, 0x1234), whole(part, 1, 0xABCD)]);
}

/// UM11732 rev 3.0 section 3.1: "if the receiver is sent fewer bits than its
/// word length, the missing bits are set to zero internally. And so, the MSB
/// has a fixed position".
#[test]
fn bits_that_do_not_arrive_are_zero() {
    let (bus, part) = (Format::i2s(16, 16), Format::i2s(32, 24));
    let mut bench = Bus::new(bus);
    let taken = bench.receiver(part, u32::MAX);
    let controller = bench.controller;
    let task = bench.sim.build(bench.bench).spawn(move |_| async move {
        controller.lead_in().await;
        controller.send(&[0x1234, 0xFFFF]).await;
        controller.clock(false, Drive::Low).await;
    });
    bench.finish(&task);
    let cut = |index, value| Slot { index, value, bits: 16 };
    assert_eq!(bench.slots(&taken), [cut(0, 0x0012_3400), cut(1, 0x00FF_FF00)]);
}

/// UM11732 rev 3.0 section 3.1: with a system word longer than the
/// transmitter's, the "least significant data bits are set to '0'". Other parts
/// release the line then.
#[test]
fn the_rest_of_a_slot_is_released_or_zero() {
    let (bus, part) = (Format::i2s(24, 24), Format::i2s(24, 16));
    for (zeros, expected) in [(false, None), (true, Some(0x00BE_EF00))] {
        let mut bench = Bus::new(bus);
        bench.transmitter(part, zeros, vec![vec![Some(0xBEEF), Some(0xBEEF)]]);
        let controller = bench.controller;
        let task = bench.sim.build(bench.bench).spawn(move |_| async move {
            controller.lead_in().await;
            controller.receive().await
        });
        assert_eq!(bench.finish(&task)[0], expected);
    }
}

/// A slot without a sample is released, so that another part can send in it.
#[test]
fn a_slot_without_a_sample_is_released() {
    let format = Format::tdm(4, 16, 16);
    let frame = [None, Some(0x8001), None, Some(0x7FFE)];
    assert_eq!(sent(format, false, &[&frame]), [frame]);
}

/// SD may float in a slot that the part does not read, and not in one it does.
#[test]
fn only_the_slots_that_are_read_need_a_level() {
    let format = Format::tdm(2, 8, 8);
    for (slots, expected) in [(0b01, vec![]), (0b11, vec![FindingKind::FloatingInput; 8])] {
        let mut bus = Bus::new(format);
        let taken = bus.receiver(format, slots);
        let controller = bus.controller;
        let task = bus.sim.build(bus.bench).spawn(move |_| async move {
            controller.lead_in().await;
            for bit in 0..16 {
                let sd = if bit < 8 { Drive::High } else { Drive::HighZ };
                controller.clock(false, sd).await;
            }
        });
        bus.finish(&task);
        assert_eq!(bus.slots(&taken)[0], whole(format, 0, 0xFF));
        assert_eq!(bus.slots(&taken).len() as u32, slots.count_ones());
        let kinds: Vec<FindingKind> = bus.findings().iter().map(|&(kind, _)| kind).collect();
        assert_eq!(kinds, expected);
    }
}

/// Nothing arrives before the first change of WS, as no one can tell where in a
/// frame the bus is.
#[test]
fn nothing_arrives_before_the_first_change_of_ws() {
    assert_eq!(received_of(Format::i2s(4, 4), "1111111111", "1111111111"), []);
    assert_eq!(received_of(Format::tdm(1, 4, 4), "1111100000", "1111111111"), []);
}

/// A transmitter drives nothing until a frame starts.
#[test]
fn a_transmitter_is_silent_until_a_frame_starts() {
    let format = Format::i2s(16, 16);
    let mut bus = Bus::new(format);
    bus.transmitter(format, true, vec![vec![Some(0xFFFF); 2]]);
    let (controller, sd) = (bus.controller, bus.pins.sd);
    let task = bus.sim.build(bus.bench).spawn(move |cx| async move {
        controller.lead_in().await;
        let before = cx.level(sd);
        controller.clock(false, Drive::HighZ).await;
        (before, cx.level(sd))
    });
    assert_eq!(bus.finish(&task), (Level::Floating, Level::High));
}

/// A frame that starts before the last one is over cuts it short, and the next
/// samples go out in it.
#[test]
fn a_frame_that_starts_early_gets_the_next_samples() {
    let (short, format) = (Format::tdm(1, 16, 16), Format::tdm(2, 16, 16));
    let mut bus = Bus::new(short);
    let frames = vec![vec![Some(0x1111), Some(0x2222)], vec![Some(0x3333), Some(0x4444)]];
    let done = bus.transmitter(format, false, frames);
    let controller = bus.controller;
    let task = bus.sim.build(bus.bench).spawn(move |_| async move {
        controller.lead_in().await;
        [controller.receive().await, controller.receive().await]
    });
    assert_eq!(bus.finish(&task), [[Some(0x1111)], [Some(0x3333)]]);
    assert_eq!(bus.sim.with_state(&done, |done| *done), 1);
}

/// A frame that starts in the middle of the first sample of the last one cuts
/// it short too.
#[test]
fn a_frame_that_starts_in_the_first_sample_cuts_it_short() {
    let format = Format::tdm(1, 4, 4);
    let slots = received_of(format, "0100100010", "0011101010");
    assert_eq!(slots, [Slot { index: 0, value: 0b1110, bits: 3 }, whole(format, 0, 0b0101)]);
}

/// A transmitter is done with a frame at the edge that samples the last bit of
/// its last sample, whatever comes after it.
#[test]
fn a_frame_is_done_with_the_last_bit_of_its_last_sample() {
    let (format, frame) = (Format::tdm(3, 8, 4), vec![Some(0xF), Some(0xF), None]);
    let mut bus = Bus::new(format);
    let done = bus.transmitter(format, false, vec![frame]);
    let controller = bus.controller;
    let task = bus.sim.build(bus.bench).spawn(move |_| async move {
        controller.lead_in().await;
        let mut counts = Vec::new();
        for _ in 0..13 {
            controller.clock(false, Drive::HighZ).await;
            counts.push(done.get(|done| *done));
        }
        counts
    });
    let counts = bus.finish(&task);
    assert_eq!(counts.iter().position(|&done| done == 1), Some(11));
}

/// WS that changes some time after SCK still gets the first bit of a
/// left-justified frame out before the edge that samples it.
#[test]
fn a_first_bit_follows_a_late_ws() {
    let format = Format::left(16, 16);
    let mut bus = Bus::new(format);
    bus.transmitter(format, true, vec![vec![Some(0x8000), Some(0)]]);
    let (controller, sd) = (bus.controller, bus.pins.sd);
    let task = bus.sim.build(bus.bench).spawn(move |cx| async move {
        controller.clock(false, Drive::HighZ).await;
        cx.drive(controller.sck, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controller.ws, Drive::High);
        cx.delay(OUTPUT_VALID + ns(1)).await;
        cx.level(sd)
    });
    assert_eq!(bus.finish(&task), Level::High);
}

/// SD follows the edge of SCK by the part's output delay.
#[test]
fn sd_follows_sck_by_the_output_delay() {
    let format = Format::i2s(16, 16);
    let mut bus = Bus::new(format);
    bus.transmitter(format, true, vec![vec![Some(0xFFFF); 2]]);
    let (controller, sd) = (bus.controller, bus.pins.sd);
    let task = bus.sim.build(bus.bench).spawn(move |cx| async move {
        controller.lead_in().await;
        cx.drive(controller.sck, Drive::Low);
        cx.delay(OUTPUT_VALID - ns(1)).await;
        let before = cx.level(sd);
        cx.delay(ns(2)).await;
        (before, cx.level(sd))
    });
    assert_eq!(bus.finish(&task), (Level::Floating, Level::High));
}

/// A line of the bus, for [`findings_of`].
#[derive(Clone, Copy)]
enum Line {
    Sck,
    Ws,
    Sd,
}

/// What a left-justified receiver finds in the second bit of a frame, in which
/// the lines change as `steps` say: the wait before each change in nanoseconds,
/// the line and whether it goes high. SCK is high before it, and has been for a
/// while, and SD is low.
fn findings_of(steps: &'static [(u64, Line, bool)]) -> Vec<(FindingKind, &'static str)> {
    let format = Format::left(4, 4);
    let mut bus = Bus::new(format);
    bus.receiver(format, u32::MAX);
    let controller = bus.controller;
    let task = bus.sim.build(bus.bench).spawn(move |cx| async move {
        controller.clock(false, Drive::Low).await;
        controller.clock(true, Drive::Low).await;
        for &(wait, line, high) in steps {
            cx.delay(ns(wait)).await;
            let driver = match line {
                Line::Sck => controller.sck,
                Line::Ws => controller.ws,
                Line::Sd => controller.sd,
            };
            cx.drive(driver, if high { Drive::High } else { Drive::Low });
        }
    });
    bus.finish(&task);
    bus.findings()
}

/// SCK that is high or low for too short is a finding, and one at the minimum
/// is not.
///
/// UM11732 rev 3.0 table 3, note 3: the parts "need a clock signal with minimum
/// HIGH and LOW periods so that they can detect the signal".
#[test]
fn a_short_pulse_of_sck_is_a_finding() {
    use Line::Sck;
    assert_eq!(findings_of(&[(0, Sck, false), (60, Sck, true), (50, Sck, false)]), []);
    assert_eq!(
        findings_of(&[(0, Sck, false), (59, Sck, true), (49, Sck, false)]),
        [
            (FindingKind::PulseDuration, "part SCK low"),
            (FindingKind::PulseDuration, "part SCK high")
        ]
    );
}

/// WS and SD have to settle before the edge that samples them: tsr of UM11732
/// rev 3.0 figure 3.
#[test]
fn a_late_change_before_the_edge_is_a_finding() {
    use Line::{Sck, Sd, Ws};
    assert_eq!(findings_of(&[(0, Sck, false), (90, Sd, true), (10, Sck, true)]), []);
    assert_eq!(
        findings_of(&[(0, Sck, false), (91, Sd, true), (9, Sck, true)]),
        [(FindingKind::SetupTime, "part SD before SCK")]
    );
    assert_eq!(findings_of(&[(0, Sck, false), (90, Ws, false), (10, Sck, true)]), []);
    assert_eq!(
        findings_of(&[(0, Sck, false), (91, Ws, false), (9, Sck, true)]),
        [(FindingKind::SetupTime, "part WS before SCK")]
    );
}

/// WS and SD have to stay after the edge that samples them: thr of UM11732 rev
/// 3.0 figure 3.
#[test]
fn an_early_change_after_the_edge_is_a_finding() {
    use Line::{Sck, Sd, Ws};
    assert_eq!(findings_of(&[(0, Sck, false), (100, Sck, true), (15, Sd, true)]), []);
    assert_eq!(
        findings_of(&[(0, Sck, false), (100, Sck, true), (14, Sd, true)]),
        [(FindingKind::HoldTime, "part SD after SCK")]
    );
    assert_eq!(findings_of(&[(0, Sck, false), (100, Sck, true), (15, Ws, false)]), []);
    assert_eq!(
        findings_of(&[(0, Sck, false), (100, Sck, true), (14, Ws, false)]),
        [(FindingKind::HoldTime, "part WS after SCK")]
    );
}

/// A format whose sample does not fit its slot is a mistake of the part.
#[test]
#[should_panic(expected = "a sample fits its slot")]
fn a_sample_longer_than_its_slot_is_refused() {
    let format = Format { first_bit: 1, ..Format::i2s(16, 16) };
    Bus::new(format).receiver(format, u32::MAX);
}
