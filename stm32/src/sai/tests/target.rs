//! Tests of a block as a slave, by its pins and by the other block.

use super::*;

pub(super) const SLAVE_SENDS: u32 = BITS_16 | CKSTR | SLAVE;
pub(super) const SLAVE_RECEIVES: u32 = SLAVE_SENDS | RECEIVE;

/// The frame of a slave for `format`, which FS may end early in PCM.
pub(super) fn frcr(format: &i2s::Format) -> u32 {
    let Sync { active_high, length, early, sides } = format.sync;
    let bit = |is: bool, bit: u32| if is { bit } else { 0 };
    bit(early, FSOFF)
        | bit(active_high, FSPOL)
        | bit(sides, FSDEF)
        | (length - 1) << 8
        | (format.bits - 1)
}

pub(super) const FORMATS: [i2s::Format; 4] = [
    i2s::Format::i2s(16, 16),
    i2s::Format::left(16, 16),
    i2s::Format::tdm(2, 16, 16),
    // PCM with the frame at FS itself.
    i2s::Format {
        sync: Sync { active_high: true, length: 1, early: false, sides: false },
        ..i2s::Format::tdm(2, 16, 16)
    },
];

/// RM0456 rev 7 section 69.4.3: "the audio frame starts when the audio block is
/// enabled and when a start of frame is detected".
#[test]
fn a_slave_receives_from_a_controller() {
    for format in FORMATS {
        for (strobe, sampling) in [(CKSTR, Edge::Rising), (0, Edge::Falling)] {
            let format = i2s::Format { sampling, ..format };
            let mut b = bench();
            b.setup(A, BITS_16 | SLAVE | RECEIVE | strobe, frcr(&format), STEREO);
            b.controller(A, format, |controller| async move {
                controller.lead_in().await;
                for frame in 0..4 {
                    controller.send(&[0x8001 + frame, 0x4002 + frame]).await;
                }
            });
            b.enable(A).pass(140);
            let expected: Vec<_> = (0..4).flat_map(|n| [0x8001 + n, 0x4002 + n]).collect();
            assert_eq!(b.take(A, 8), expected, "{format:?}");
            assert_eq!(b.flags(A), 0);
        }
    }
}

/// The same for a slave that sends.
#[test]
fn a_slave_sends_to_a_controller() {
    for format in FORMATS {
        for (strobe, sampling) in [(CKSTR, Edge::Rising), (0, Edge::Falling)] {
            let format = i2s::Format { sampling, ..format };
            let mut b = bench();
            b.setup(A, BITS_16 | SLAVE | strobe, frcr(&format), STEREO);
            b.fill(A, &[0x8001, 0x4002, 0x8003, 0x4004, 0x8005, 0x4006]).enable(A);
            let heard: State<Vec<Option<u32>>> = b.part().state(Vec::new());
            let mut kept = heard.clone();
            b.controller(A, format, |controller| async move {
                controller.lead_in().await;
                for _ in 0..3 {
                    let samples = controller.receive().await;
                    kept.with(|heard| heard.extend(samples));
                }
            });
            b.pass(110);
            let expected = [0x8001, 0x4002, 0x8003, 0x4004, 0x8005, 0x4006].map(Some);
            let heard = b.mcu.sim.with_state(&heard, |heard| heard.clone());
            assert_eq!(heard, expected, "{format:?}");
            assert_eq!(b.flags(A) & !FREQ, 0);
        }
    }
}

/// DS14216 rev 5 table 137: the SD of a slave is held for 8 ns after its edge
/// of SCK, and valid after 18 ns, or 27.5 ns below 2.7 V. In DS13086 rev 10
/// table 151 it is valid after 16.5 and 24 ns, and DS13633 rev 3 table 150 has
/// the times of DS14216.
#[test]
fn the_sd_of_a_slave_changes_after_its_edge_of_sck() {
    for (line, volts, valid) in [
        (Line::U545, 3.3, 18_000),
        (Line::U545, 2.6, 27_500),
        (Line::U585, 3.3, 16_500),
        (Line::U585, 2.6, 24_000),
        (Line::U595, 3.3, 18_000),
        (Line::U595, 2.6, 27_500),
    ] {
        let mut b = bench_on(line);
        b.mcu.volts_set(volts);
        b.setup(A, SLAVE_SENDS, I2S, STEREO).fill(A, &[0x5555, 0x5555]).enable(A);
        b.controller(A, i2s::Format::i2s(16, 16), |controller| async move {
            controller.lead_in().await;
            controller.receive().await;
        });
        b.pass(40);
        let clocks = b.edges("PA8", Time::ZERO);
        let mut seen = 0;
        for (time, level) in b.edges("PA10", clocks[4].0) {
            let fall = clocks.iter().rev().find(|edge| edge.0 <= time && edge.1 == Level::Low);
            let expected = if level == Level::Unknown { 8_000 } else { valid };
            assert_eq!((time - fall.unwrap().0).as_ps(), expected, "{line:?} {volts}");
            seen += 1;
        }
        assert!(seen > 20);
    }
}

/// RM0456 rev 7 section 69.4.3: a block that is enabled during a frame waits
/// for the next one.
#[test]
fn a_slave_waits_for_the_start_of_a_frame() {
    for format in FORMATS {
        let mut b = bench();
        b.setup(A, SLAVE_RECEIVES, frcr(&format), STEREO);
        b.controller(A, format, |controller| async move {
            controller.lead_in().await;
            for frame in 1..4 {
                controller.send(&[frame, frame + 10]).await;
            }
        });
        // In the left or the right half of the first frame.
        b.pass(if format.sync.sides { 25 } else { 8 }).enable(A).pass(90);
        assert_eq!(b.take(A, 4), [2, 12, 3, 13], "{format:?}");
    }
}

/// RM0456 rev 7 section 69.4.14: an early FS sets AFSDET, and "This detection
/// has no effect on the current audio frame".
#[test]
fn an_anticipated_fs_sets_afsdet() {
    for format in FORMATS {
        let mut b = bench();
        b.setup(A, SLAVE_RECEIVES, frcr(&format), STEREO);
        let short = i2s::Format { bits: 24, sync: Sync { length: 12, ..format.sync }, ..format };
        let short =
            if format.sync.sides { short } else { i2s::Format { sync: format.sync, ..short } };
        b.controller(A, short, |controller| async move {
            controller.lead_in().await;
            for _ in 0..3 {
                controller.send(&[0xFFFF, 0xFFFF]).await;
            }
        });
        b.enable(A).pass(20);
        assert_eq!(b.flags(A) & !FREQ, 0, "{format:?}");
        b.pass(8);
        assert_eq!(b.flags(A) & !FREQ, AFSDET, "{format:?}");
        // The frame goes on for its 32 bits.
        b.pass(7);
        assert_eq!(b.level(A), 2);
        b.set(A, reg::CLRFR, AFSDET);
        assert_eq!(b.flags(A) & AFSDET, 0);
    }
}

/// RM0456 rev 7 section 69.4.14: "If the external master does not send the FS
/// signal at the expected time, thus generating the signal too late, the LFSDET
/// flag is set".
#[test]
fn a_late_fs_sets_lfsdet() {
    for format in FORMATS {
        let mut b = bench();
        b.setup(A, SLAVE_RECEIVES, frcr(&format), STEREO);
        let length = if format.sync.sides { 20 } else { 1 };
        let long = i2s::Format { bits: 40, sync: Sync { length, ..format.sync }, ..format };
        b.controller(A, long, |controller| async move {
            controller.lead_in().await;
            controller.send(&[1, 0]).await;
            controller.send(&[3, 0]).await;
        });
        b.enable(A).pass(31);
        assert_eq!(b.flags(A) & !FREQ, 0, "{format:?}");
        b.pass(5);
        assert_eq!(b.flags(A) & !FREQ, LFSDET, "{format:?}");
        b.set(A, reg::CLRFR, LFSDET).pass(1);
        assert_eq!(b.flags(A) & LFSDET, 0);
        // The next frame is taken from its FS.
        b.pass(40);
        let samples = b.take(A, 4);
        assert_eq!((samples[0], samples[2]), (1, 3), "{format:?}");
    }
}

/// RM0456 rev 7 section 69.4.15: a slave ends with its frame, or at once if it
/// waits for one.
#[test]
fn a_disabled_slave_completes_its_frame() {
    for format in FORMATS {
        let mut b = bench();
        b.setup(A, SLAVE_RECEIVES, frcr(&format), STEREO).enable(A).disable(A);
        assert!(!b.is_enabled(A));
        b.controller(A, format, |controller| async move {
            controller.lead_in().await;
            for frame in 1..4 {
                controller.send(&[frame, frame + 10]).await;
            }
        });
        b.enable(A).pass(10).disable(A).pass(20);
        assert!(b.is_enabled(A));
        b.pass(10);
        assert!(!b.is_enabled(A));
        b.pass(60);
        assert_eq!((b.take(A, 2), b.level(A), b.flags(A)), (vec![1, 11], 0, 0));
    }
}

/// RM0456 rev 7 section 69.4.4: a block with SYNCEN at 01 takes the clocks of
/// the other, "to configure the SAI in full duplex mode", with a master or
/// "both as slaves with one asynchronous block".
#[test]
fn a_synchronous_block_takes_the_clocks_of_the_other() {
    for format in FORMATS {
        let mut b = bench();
        let heard = b.listener(A, format);
        b.speaker(B, format, vec![vec![5, 6], vec![7, 8]]);
        // The part that sends to block B listens to the clocks of block A.
        let [from, to] = [b.pins(A), b.pins(B)];
        b.wire(from.sck, to.sck);
        b.wire(from.ws, to.ws);
        b.setup(B, SLAVE_RECEIVES | SYNCHRONOUS, frcr(&format), STEREO).enable(B);
        b.setup(A, SENDS, frcr(&format), STEREO).fill(A, &[1, 2, 3, 4]).enable(A).pass(68);
        assert_eq!(b.values(&heard), [(0, 1), (1, 2), (0, 3), (1, 4)], "{format:?}");
        assert_eq!((b.take(B, 4), b.flags(B)), (vec![5, 6, 7, 8], 0));
    }
    let format = i2s::Format::i2s(16, 16);
    let mut b = bench();
    b.setup(B, SLAVE_SENDS, I2S, STEREO).fill(B, &[5, 6]);
    b.setup(A, SLAVE_RECEIVES | SYNCHRONOUS, I2S, STEREO).enable(A).enable(B);
    let wire = [b.pins(A).sd, b.pins(B).sd];
    b.wire(wire[1], wire[0]);
    b.controller(B, format, |controller| async move {
        controller.lead_in().await;
        controller.receive().await;
    });
    b.pass(40);
    assert_eq!(b.take(A, 2), [5, 6]);
}

/// RM0456 rev 7 section 69.4.15: "If an audio block in the SAI operates
/// synchronously with the other one, the one that is the master must be
/// disabled first". The other one ends with the same frame, whenever it is
/// disabled.
#[test]
fn a_synchronous_block_ends_after_its_master() {
    for format in FORMATS {
        for wait in [0, 60] {
            let mut b = bench();
            let wire = [b.pins(A).sd, b.pins(B).sd];
            b.wire(wire[0], wire[1]);
            b.setup(B, SLAVE_RECEIVES | SYNCHRONOUS, frcr(&format), STEREO).enable(B);
            b.setup(A, SENDS, frcr(&format), STEREO).fill(A, &[1, 2, 3, 4]).enable(A);
            b.pass(10).disable(A).pass(wait).disable(B);
            assert_eq!(b.is_enabled(B), wait == 0, "{format:?}");
            b.pass(40);
            assert_eq!((b.is_enabled(A), b.is_enabled(B)), (false, false), "{format:?}");
            assert_eq!((b.take(B, 2), b.level(B)), (vec![1, 2], 0), "{format:?}");
            // They start again.
            b.enable(B).enable(A).pass(50);
            assert_eq!(b.take(B, 2), [3, 4], "{format:?}");
        }
    }
}

/// A block that is a master, or has none, cannot be synchronous, and the one it
/// takes its clocks from stays what it is.
#[test]
fn a_synchronous_block_is_a_slave_of_the_other() {
    let mut b = bench();
    b.setup(A, SENDS | SYNCHRONOUS, I2S, STEREO);
    let what = b.refused(A, reg::CR1, SENDS | SYNCHRONOUS | SAIEN);
    assert_eq!(what, "a synchronous block of an SAI (SAI_xCR1 SYNCEN) as a master");
    let mut b = bench();
    b.setup(A, SLAVE_SENDS | SYNCHRONOUS, I2S, STEREO);
    b.setup(B, SLAVE_SENDS | SYNCHRONOUS, I2S, STEREO);
    let what = b.refused(A, reg::CR1, SLAVE_SENDS | SYNCHRONOUS | SAIEN);
    assert_eq!(what, "two blocks of an SAI that are synchronous with each other");
    let mut b = bench();
    b.setup(B, SENDS, I2S, STEREO).setup(A, SLAVE_SENDS | SYNCHRONOUS, I2S, STEREO).enable(A);
    let what = b.refused(B, reg::CR1, SLAVE_SENDS);
    assert_eq!(
        what,
        "changing MODE or SYNCEN of an SAI block that the other one is synchronous with"
    );
    let mut b = bench();
    let what = b.refused(A, reg::CR1, SLAVE_SENDS | 0b10 << 10);
    assert_eq!(what, "an SAI synchronous with another (SAI_xCR1 SYNCEN), which is not there");
}

/// Lines that a test drives at times of its own.
struct Wires {
    sck: DriverId,
    fs: DriverId,
    sd: DriverId,
}

fn wires(b: &mut Bench) -> Wires {
    let pins = b.pins(A);
    let mut part = b.part();
    let mut driver = |net| {
        let driver = part.driver_add(net, Electrical::PLACEHOLDER);
        part.drive(driver, Drive::Low);
        driver
    };
    Wires { sck: driver(pins.sck), fs: driver(pins.ws), sd: driver(pins.sd) }
}

/// DS14216 rev 5 table 137: for a slave, FS has a setup time of 2.5 ns and a
/// hold time of 1 ns, and SD of 3 and 1 ns.
#[test]
fn a_slave_has_setup_and_hold_times() {
    for (is_fs, offset, expected) in [
        (true, -2_600, None),
        (true, -2_400, Some(FindingKind::SetupTime)),
        (true, 900, Some(FindingKind::HoldTime)),
        (true, 1_100, None),
        (false, -3_100, None),
        (false, -2_900, Some(FindingKind::SetupTime)),
        (false, 900, Some(FindingKind::HoldTime)),
        (false, 1_100, None),
    ] {
        let mut b = bench();
        let wires = wires(&mut b);
        // A frame with FS at its start.
        b.setup(A, SLAVE_RECEIVES, FSPOL | 15, MONAURAL).enable(A);
        let start = b.mcu.now() + Time::from_us(1);
        let sim = &mut b.mcu.sim;
        for bit in 0..8 {
            let fall = start + Time::from_us(bit);
            sim.driver_schedule(wires.sck, Drive::High, fall + Time::from_ns(500));
            sim.driver_schedule(wires.sck, Drive::Low, fall + Time::from_us(1));
        }
        let fs = start + Time::from_us(2);
        sim.driver_schedule(wires.fs, Drive::High, fs + Time::from_ns(50));
        let edge = if is_fs { 5 } else { 4 };
        let at = (start + Time::from_us(edge) + Time::from_ns(500)).as_ps();
        let driver = if is_fs { wires.fs } else { wires.sd };
        let drive = if is_fs { Drive::Low } else { Drive::High };
        sim.driver_schedule(driver, drive, Time::from_ps(at.strict_add_signed(offset)));
        match expected {
            Some(kind) => assert_eq!(b.stops(10), (kind, "an SAI".into()), "{is_fs} {offset}"),
            None => _ = b.pass(10),
        }
    }
}

/// An SCK above half of the APB clock of 4 MHz is a finding (RM0456 rev 7
/// section 69.4.4).
#[test]
fn a_slave_has_an_sck_of_half_of_the_apb_clock() {
    for (half, is_fine) in [(250, true), (240, false)] {
        let mut b = bench();
        b.setup(A, SLAVE_RECEIVES, I2S, STEREO).enable(A);
        b.controller(A, i2s::Format::i2s(16, 16), move |controller| async move {
            let controller = Controller { half: Time::from_ns(half), ..controller };
            controller.lead_in().await;
            controller.send(&[1, 2]).await;
        });
        match is_fine {
            true => assert_eq!(b.pass(20).take(A, 2), [1, 2]),
            false => assert_eq!(b.stops(20), (FindingKind::ClockFrequency, "an SAI".into())),
        }
    }
}

/// Nobody can tell the edges of an SCK that is at no level.
#[test]
fn an_unclear_sck_is_a_finding() {
    let mut b = bench();
    let wires = wires(&mut b);
    b.setup(A, SLAVE_RECEIVES, I2S, STEREO).enable(A).pass(1);
    b.mcu.sim.drive(wires.sck, Drive::HighZ);
    assert_eq!(b.stops(1), (FindingKind::FloatingInput, "an SAI".into()));
}
