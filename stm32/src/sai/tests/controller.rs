//! Tests of a block as a master, with a part on the bus.

use super::*;

/// RM0456 rev 7 sections 69.4.6 and 69.4.7: what makes each of the common
/// formats, as a part reads it.
#[test]
fn a_master_sends_the_common_formats() {
    let wide = 0b10 << 6;
    let high = FSDEF | FSPOL | 31 << 8 | 63;
    let tdm = FSOFF | FSPOL;
    for (cr1, frcr, slotr, format) in [
        (BITS_16, I2S, STEREO, i2s::Format::i2s(16, 16)),
        (BITS_16, FSOFF | FSDEF | 31 << 8 | 63, STEREO | wide, i2s::Format::i2s(32, 16)),
        (0b110 << 5, FSOFF | FSDEF | 31 << 8 | 63, STEREO | wide, i2s::Format::i2s(32, 24)),
        (0b111 << 5, FSOFF | FSDEF | 31 << 8 | 63, STEREO, i2s::Format::i2s(32, 32)),
        (BITS_16, high, STEREO | wide, i2s::Format::left(32, 16)),
        (BITS_16, high, STEREO | wide | 16, i2s::Format::right(32, 16)),
        (0b011 << 5, high, STEREO | 0b01 << 6 | 3, {
            i2s::Format { first_bit: 3, ..i2s::Format::left(16, 10) }
        }),
        (0b010 << 5, tdm | 31, 0xF << 16 | 3 << 8, i2s::Format::tdm(4, 8, 8)),
        (0b101 << 5, tdm | 127, 0xF << 16 | 3 << 8 | wide, i2s::Format::tdm(4, 32, 20)),
        // Two slots to a side.
        (0b010 << 5, FSOFF | FSDEF | 15 << 8 | 31, 0xF << 16 | 3 << 8, {
            i2s::Format { slots: 4, ..i2s::Format::i2s(8, 8) }
        }),
    ] {
        for (order, lsb_first) in [(0, false), (LSBFIRST, true)] {
            for (strobe, sampling) in [(CKSTR, Edge::Rising), (0, Edge::Falling)] {
                let format = i2s::Format { lsb_first, sampling, ..format };
                let mut b = bench();
                b.setup(A, MHZ | cr1 | order | strobe, frcr, slotr);
                let heard = b.listener(A, format);
                let mask = u32::MAX >> (32 - format.data_bits);
                let samples: Vec<_> =
                    (1..=8).map(|n: u32| n.wrapping_mul(0x9E37_79B9) & mask).collect();
                // The bits above a sample do not matter.
                b.fill(A, &samples.iter().map(|sample| sample | !mask).collect::<Vec<_>>());
                b.enable(A).pass(8 * 64 + 20);
                let expected: Vec<_> =
                    (0..8).map(|n| (n as u32 % format.slots, samples[n])).collect();
                assert_eq!(b.values(&heard)[..8], expected, "{format:?}");
            }
        }
    }
}

/// The same for a master that receives.
#[test]
fn a_master_receives_the_common_formats() {
    let wide = 0b10 << 6;
    let high = FSDEF | FSPOL | 31 << 8 | 63;
    for (cr1, frcr, slotr, format) in [
        (BITS_16, I2S, STEREO, i2s::Format::i2s(16, 16)),
        (0b110 << 5, FSOFF | FSDEF | 31 << 8 | 63, STEREO | wide, i2s::Format::i2s(32, 24)),
        (0b111 << 5, high, STEREO, i2s::Format::left(32, 32)),
        (BITS_16, high, STEREO | wide | 16, i2s::Format::right(32, 16)),
        (0b010 << 5, FSOFF | FSPOL | 31, 0xF << 16 | 3 << 8, i2s::Format::tdm(4, 8, 8)),
    ] {
        for (order, lsb_first) in [(0, false), (LSBFIRST, true)] {
            for (strobe, sampling) in [(CKSTR, Edge::Rising), (0, Edge::Falling)] {
                let format = i2s::Format { lsb_first, sampling, ..format };
                let mut b = bench();
                b.setup(A, MHZ | cr1 | order | strobe | RECEIVE, frcr, slotr);
                let mask = u32::MAX >> (32 - format.data_bits);
                let samples: Vec<_> =
                    (1..=8).map(|n: u32| n.wrapping_mul(0x9E37_79B9) & mask).collect();
                let frames = samples.chunks(format.slots as usize).map(<[_]>::to_vec).collect();
                b.speaker(A, format, frames);
                b.enable(A).pass(u64::from(8 / format.slots * frcr_bits(frcr)) + 2);
                assert_eq!(b.level(A), 5, "{format:?}");
                assert_eq!(b.take(A, 8), samples, "{format:?}");
            }
        }
    }
}

fn frcr_bits(frcr: u32) -> u32 {
    (frcr & FRL) + 1
}

/// RM0456 rev 7 section 69.4.3: "enabling the audio block immediately
/// generates the bit clock for the external slaves even if there is no data in
/// the FIFO. However, FS signal generation is conditioned by the presence of
/// data in the FIFO."
#[test]
fn a_sender_has_sck_at_once_and_fs_with_data() {
    let mut b = bench();
    let heard = b.listener(A, i2s::Format::i2s(16, 16));
    b.setup(A, SENDS, I2S, STEREO).enable(A).pass(50);
    assert!(b.edges("PA8", Time::ZERO).len() > 90);
    assert_eq!((b.pad_level("PA9"), b.pad_level("PA10")), (Level::High, Level::Low));
    assert_eq!((b.values(&heard).len(), b.flags(A)), (0, FREQ));
    b.fill(A, &[0x1234, 0xABCD]).pass(35);
    assert_eq!(b.values(&heard), [(0, 0x1234), (1, 0xABCD)]);
}

/// A master that receives needs nothing first.
#[test]
fn a_receiver_has_fs_at_once() {
    let mut b = bench();
    b.speaker(A, i2s::Format::i2s(16, 16), vec![vec![0x1234, 0xABCD]]);
    b.setup(A, RECEIVES, I2S, STEREO).enable(A).pass(35);
    assert_eq!(b.take(A, 2), [0x1234, 0xABCD]);
}

/// RM0456 rev 7 section 69.6.2 CKSTR: "Signals generated by the SAI change on
/// SCK rising edge" with 0, and on the falling one with 1. DS14216 rev 5 table
/// 137 has them valid after 16 and 19 ns at most, and held for 7 and 8.
#[test]
fn the_lines_change_after_their_edge_of_sck() {
    for (strobe, edge) in [(0, Level::High), (CKSTR, Level::Low)] {
        let mut b = bench();
        b.setup(A, MHZ | BITS_16 | strobe, PCM, MONAURAL).fill(A, &[0x5555; 4]).enable(A).pass(60);
        let clocks: Vec<_> = b.edges("PA8", Time::ZERO);
        let after = |pad: &str| -> Vec<(u64, Level)> {
            let changes = b.edges(pad, Time::ZERO).into_iter();
            let offset = |(time, level): (Time, Level)| {
                let of = clocks.iter().rev().find(|clock| clock.0 <= time && clock.1 == edge)?;
                Some(((time - of.0).as_ps() / 1_000, level))
            };
            changes.filter_map(offset).skip(2).collect()
        };
        let (fs, sd) = (after("PA9"), after("PA10"));
        assert!(fs.len() > 4 && sd.len() > 20);
        for (changes, hold, valid) in [(fs, 7, 16), (sd, 8, 19)] {
            for (at, level) in changes {
                assert_eq!(at, if level == Level::Unknown { hold } else { valid });
            }
        }
    }
}

/// RM0456 rev 7 section 69.4.14: an underrun has its slot stored "and the MUTE
/// value (00) is sent until the FIFO is ready to transmit the data
/// corresponding to the slot", as figure 880 has it for slot 1.
#[test]
fn an_underrun_goes_on_with_the_slot_that_was_missing() {
    let mut b = bench();
    let heard = b.listener(A, i2s::Format::i2s(16, 16));
    b.setup(A, SENDS, I2S, STEREO).fill(A, &[1, 2, 3]).enable(A).pass(45);
    assert_eq!(b.flags(A) & OVRUDR, 0);
    b.pass(20);
    assert_eq!(b.flags(A) & OVRUDR, OVRUDR);
    // In slot 0 of the third frame.
    b.pass(10).fill(A, &[4, 5, 6]).set(A, reg::CLRFR, OVRUDR);
    assert_eq!(b.flags(A) & OVRUDR, 0);
    b.pass(64);
    let expected = [(0, 1), (1, 2), (0, 3), (1, 0), (0, 0), (1, 4), (0, 5), (1, 6)];
    assert_eq!(b.values(&heard), expected);
}

/// The same for the slots of one frame that are missing after the first.
#[test]
fn an_underrun_lasts_for_whole_frames() {
    let mut b = bench();
    let heard = b.listener(A, i2s::Format::tdm(4, 8, 8));
    b.setup(A, MHZ | 0b010 << 5 | CKSTR, FSOFF | FSPOL | 31, 0xF << 16 | 3 << 8);
    b.fill(A, &[1, 2]).enable(A).pass(22).fill(A, &[3, 4, 5]).pass(45);
    let expected = [(0, 1), (1, 2), (2, 0), (3, 0), (0, 0), (1, 0), (2, 3), (3, 4)];
    assert_eq!(b.values(&heard), expected);
}

/// RM0456 rev 7 section 69.4.14: an overrun has its slot stored, and the block
/// "stores new data (from a new audio frame) from the slot number that was
/// stored".
#[test]
fn an_overrun_goes_on_with_the_slot_that_was_lost() {
    let mut b = bench();
    let frames = (0..8).map(|frame| vec![2 * frame + 1, 2 * frame + 2]).collect();
    b.speaker(A, i2s::Format::i2s(16, 16), frames);
    b.setup(A, RECEIVES, I2S, STEREO).enable(A).pass(4 * 32 + 5);
    assert_eq!((b.flags(A) & OVRUDR, b.level(A)), (0, 5));
    // Sample 9 finds no place. With one from there on, sample 10 is not taken,
    // and sample 11 is.
    b.pass(14);
    assert_eq!(b.flags(A) & OVRUDR, OVRUDR);
    assert_eq!(b.take(A, 8), [1, 2, 3, 4, 5, 6, 7, 8]);
    b.set(A, reg::CLRFR, OVRUDR).pass(16);
    assert_eq!(b.level(A), 0);
    b.pass(32);
    assert_eq!((b.take(A, 2), b.flags(A) & OVRUDR), (vec![11, 12], 0));
}

/// RM0456 rev 7 section 69.4.15: "All the already started frames are
/// automatically completed before the SAI stops working. The SAIEN bit remains
/// high until the SAI is completely switched off".
#[test]
fn a_disabled_block_completes_its_frame() {
    for (format, frcr) in
        [(i2s::Format::i2s(16, 16), I2S), (i2s::Format::left(16, 16), FSDEF | FSPOL | 15 << 8 | 31)]
    {
        let mut b = bench();
        let heard = b.listener(A, format);
        b.setup(A, SENDS | OUTDRIV, frcr, STEREO).fill(A, &[1, 2, 3, 4]).enable(A).pass(10);
        b.disable(A).pass(20);
        assert!(b.is_enabled(A));
        // Setting SAIEN again "is not taken into account".
        b.enable(A).pass(5);
        assert!(!b.is_enabled(A));
        let now = b.mcu.now();
        b.pass(40);
        assert_eq!(b.edges("PA8", now), []);
        assert_eq!(b.values(&heard), [(0, 1), (1, 2)]);
        // Section 69.4.9: the FIFO keeps the rest until it is flushed.
        assert_eq!(b.level(A), 1);
        b.set(A, reg::CR2, FFLUSH);
        assert_eq!((b.level(A), b.get(A, reg::CR2)), (0, 0));
    }
}

/// A block that waits for its first sample has no frame to complete.
#[test]
fn a_waiting_block_stops_at_once() {
    let mut b = bench();
    b.setup(A, SENDS, I2S, STEREO).enable(A).pass(10).disable(A).pass(2);
    assert!(!b.is_enabled(A));
}

/// RM0456 rev 7 section 69.6.2 OUTDRIV: with 0, "Audio block output driven when
/// SAIEN is set", with 1 "immediately after the setting of this bit".
#[test]
fn outdriv_drives_the_lines_before_saien() {
    let lines = |b: &Bench| ["PA8", "PA9", "PA10"].map(|pad| b.pad_level(pad));
    let floating = [Level::Floating; 3];
    let resting = [Level::High, Level::High, Level::Low];
    let mut b = bench();
    b.setup(A, SENDS, I2S, STEREO).pass(1);
    assert_eq!(lines(&b), floating);
    b.set(A, reg::CR1, SENDS | OUTDRIV).pass(1);
    assert_eq!(lines(&b), resting);
    b.set(A, reg::CR1, SENDS).pass(1);
    assert_eq!(lines(&b), floating);
    b.enable(A).pass(10).disable(A).pass(2);
    assert_eq!(lines(&b), floating);
    // The others rest at the other level.
    b.setup(A, MHZ | BITS_16 | OUTDRIV, PCM, MONAURAL).pass(1);
    assert_eq!(lines(&b), [Level::Low; 3]);
    // A receiver does not drive SD, nor does a slave its clocks.
    b.set(A, reg::CR1, RECEIVES | OUTDRIV).pass(1);
    assert_eq!(lines(&b), [Level::High, Level::Low, Level::Floating]);
    b.set(A, reg::CR1, SENDS | OUTDRIV | SLAVE).pass(1);
    assert_eq!(lines(&b), [Level::Floating, Level::Floating, Level::Low]);
}

/// What SD is at in the middle of each of the 32 bits of the second frame: `1`
/// and `0`, or `z`.
fn sent(b: &mut Bench) -> String {
    b.pass(80);
    // FS is high for the last bit before a frame.
    let fs = b.edges("PA9", Time::ZERO);
    let rises: Vec<_> = fs.iter().filter(|edge| edge.1 == Level::High).collect();
    let sd = b.mcu.pad("PA10").unwrap();
    let levels = (1..33).map(|bit| {
        let time = rises[1].0 + Time::from_us(bit) + Time::from_ns(500);
        match b.mcu.nets().level_at(sd, time) {
            Level::High => '1',
            Level::Low => '0',
            Level::Floating => 'z',
            level => panic!("{level:?}"),
        }
    });
    levels.collect()
}

/// RM0456 rev 7 section 69.4.13, figures 877 and 878: with TRIS, SD is released
/// in an inactive slot, after the sample in a slot before one, and after the
/// slots. Otherwise these are driven with 0.
#[test]
fn tris_releases_sd_where_there_is_no_sample() {
    let data = 0b010 << 5;
    let padded = 0b01 << 6;
    let pulse = FSOFF | FSPOL;
    let sides = FSOFF | FSPOL | FSDEF;
    let (ones, zeros) = ("11111111", "00000000");
    for (frcr, slotr, expected) in [
        // Slots of the size of a sample: 0 and 3 of 4 are active.
        (pulse | 31, 0b1001 << 16 | 3 << 8, [ones, "zzzzzzzz", "zzzzzzzz", ones]),
        // Larger ones: 0 is before an inactive one, and 1 before an active one.
        (pulse | 31, 0b01 << 16 | 1 << 8 | padded, [ones, "zzzzzzzz", "zzzzzzzz", "zzzzzzzz"]),
        (pulse | 31, 0b11 << 16 | 1 << 8 | padded, [ones, zeros, ones, zeros]),
        (pulse | 31, 0b10 << 16 | 1 << 8 | padded, ["zzzzzzzz", "zzzzzzzz", ones, "zzzzzzzz"]),
        // The bits before the sample are 0.
        (pulse | 31, 0b11 << 16 | 1 << 8 | padded | 8, [zeros, ones, zeros, ones]),
        // A frame longer than its slots.
        (pulse | 31, 0b11 << 16 | 1 << 8, [ones, ones, "zzzzzzzz", "zzzzzzzz"]),
        // The same on each side.
        (sides | 15 << 8 | 31, 0b11 << 16 | 1 << 8, [ones, "zzzzzzzz", ones, "zzzzzzzz"]),
        // Two slots on each side: 2 is the first of the second.
        (sides | 15 << 8 | 31, 0b100 << 16 | 3 << 8, ["zzzzzzzz", "zzzzzzzz", ones, "zzzzzzzz"]),
    ] {
        for (tris, is_released) in [(TRIS, true), (0, false)] {
            let mut b = bench();
            b.setup(A, MHZ | data | CKSTR, frcr, slotr).set(A, reg::CR2, tris);
            b.fill(A, &[0xFF; 8]).enable(A);
            let expected = expected.concat();
            let expected = if is_released { expected } else { expected.replace('z', "0") };
            assert_eq!(sent(&mut b), expected, "{frcr:#x} {slotr:#x}");
        }
    }
}

/// RM0456 rev 7 section 69.6.2 MONO: "slot 0 data are duplicated on slot 1",
/// and a receiver discards slot 1.
#[test]
fn mono_has_one_sample_for_both_slots() {
    let mut b = bench();
    let heard = b.listener(A, i2s::Format::i2s(16, 16));
    b.setup(A, SENDS | MONO, I2S, STEREO).fill(A, &[1, 2]).enable(A).pass(67);
    assert_eq!(b.values(&heard), [(0, 1), (1, 1), (0, 2), (1, 2)]);
    let mut b = bench();
    b.speaker(A, i2s::Format::i2s(16, 16), vec![vec![1, 2], vec![3, 4]]);
    b.setup(A, RECEIVES | MONO, I2S, STEREO).enable(A).pass(67);
    assert_eq!((b.take(A, 2), b.level(A)), (vec![1, 3], 0));
    // "It is meaningful only when the number of slots is equal to 2."
    let mut b = bench();
    let heard = b.listener(A, i2s::Format::tdm(4, 8, 8));
    b.setup(A, MHZ | 0b010 << 5 | CKSTR | MONO, FSOFF | FSPOL | 31, 0xF << 16 | 3 << 8);
    b.fill(A, &[1, 2, 3, 4]).enable(A).pass(35);
    assert_eq!(b.values(&heard), [(0, 1), (1, 2), (2, 3), (3, 4)]);
}

/// RM0456 rev 7 section 69.4.13: MUTE "is strobed only at the end of the
/// frame", the frames are 0 or with MUTEVAL the last values, and "The FIFO
/// pointers are still incremented".
#[test]
fn mute_replaces_whole_frames() {
    for (value, last) in [(0, [0, 0]), (MUTEVAL, [1, 2])] {
        let mut b = bench();
        let heard = b.listener(A, i2s::Format::i2s(16, 16));
        b.setup(A, SENDS, I2S, STEREO).fill(A, &[1, 2, 3, 4, 5, 6, 7, 8]).enable(A).pass(10);
        b.set(A, reg::CR2, MUTE | value).pass(64).set(A, reg::CR2, value).pass(60);
        let [left, right] = last;
        let expected =
            [(0, 1), (1, 2), (0, left), (1, right), (0, left), (1, right), (0, 7), (1, 8)];
        assert_eq!(b.values(&heard), expected);
    }
    // With more than two slots, MUTEVAL "is meaningless".
    let mut b = bench();
    let heard = b.listener(A, i2s::Format::tdm(4, 8, 8));
    b.setup(A, MHZ | 0b010 << 5 | CKSTR, FSOFF | FSPOL | 31, 0xF << 16 | 3 << 8);
    b.fill(A, &[1, 2, 3, 4, 5, 6, 7, 8]).enable(A).pass(10);
    b.set(A, reg::CR2, MUTE | MUTEVAL).pass(57);
    assert_eq!(b.values(&heard)[4..], [(0, 0), (1, 0), (2, 0), (3, 0)]);
}

/// DS14216 rev 5 table 137 and DS13633 rev 3 table 150: tsu(SD_A_MR) is 4 ns
/// and th(SD_A_MR) 2 ns. In DS13086 rev 10 table 151 the latter is 1 ns.
#[test]
fn a_change_of_sd_at_its_edge_is_a_finding() {
    for (line, offset, expected) in [
        (Line::U545, -4_100, None),
        (Line::U545, -3_900, Some(FindingKind::SetupTime)),
        (Line::U545, 1_900, Some(FindingKind::HoldTime)),
        (Line::U545, 2_100, None),
        (Line::U585, -4_100, None),
        (Line::U585, -3_900, Some(FindingKind::SetupTime)),
        (Line::U585, 900, Some(FindingKind::HoldTime)),
        (Line::U585, 1_100, None),
        (Line::U595, 1_900, Some(FindingKind::HoldTime)),
        (Line::U595, 2_100, None),
    ] {
        let mut b = bench_on(line);
        let sd = b.pins(A).sd;
        let driver = b.part().driver_add(sd, Electrical::PLACEHOLDER);
        b.mcu.sim.drive(driver, Drive::Low);
        b.setup(A, RECEIVES, I2S, STEREO).enable(A).pass(20);
        let edges = b.edges("PA8", Time::ZERO);
        let rise = edges.iter().rev().find(|edge| edge.1 == Level::High).unwrap().0;
        let at = (rise + Time::from_us(3)).as_ps().strict_add_signed(offset);
        b.mcu.sim.driver_schedule(driver, Drive::High, Time::from_ps(at));
        match expected {
            Some(kind) => assert_eq!(b.stops(5), (kind, "an SAI".into()), "{offset}"),
            None => _ = b.pass(5),
        }
    }
}

/// A receiver reads SD only in the bits of its samples.
#[test]
fn a_floating_sd_is_a_finding_where_it_is_read() {
    let mut b = bench();
    b.setup(A, RECEIVES, FSOFF | FSPOL | 31, 0b10 << 16 | 1 << 8).enable(A).pass(15);
    assert_eq!(b.stops(5), (FindingKind::FloatingInput, "an SAI".into()));
}
