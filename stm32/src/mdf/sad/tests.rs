use super::*;

/// A detector that is at work, with frames of 8 samples and 2 frames to learn.
fn detector(cr: u32, cfgr: u32) -> Sad {
    let enable = Enable { is_on: true, is_active: true, due: None };
    Sad { cr: cr | SADEN, cfgr, enable, ..Sad::default() }
}

impl Sad {
    /// Take a frame of samples with the level `level`, and give the state.
    fn hear(&mut self, level: i32) -> (State, bool) {
        let size = 8 << field(self.cr, FRSIZE).min(6);
        for n in 1..size {
            assert_eq!(self.push(if n % 2 == 0 { level } else { -level } << 8), None);
        }
        let frame = self.push(level << 8).expect("the frame is over");
        (self.state, frame.is_event)
    }
}

const MONITOR: (State, bool) = (State::Monitor, false);

fn of(register: u32, value: u32) -> u32 {
    value << register.trailing_zeros()
}

/// RM0456 rev 7 section 40.4.10: SDLVL is "the average of the absolute value of
/// an amount of PCM samples given by FRSIZE", of which it uses "the 16 MSB".
#[test]
fn the_sound_level_is_the_average_of_a_frame() {
    for (code, size) in [(0, 8), (1, 16), (2, 32), (3, 64), (4, 128), (5, 256), (6, 512), (7, 512)]
    {
        let mut sad = detector(of(FRSIZE, code), 0);
        let frames: Vec<_> = (1..=2 * size).map(|n| sad.push((n % 8 - 4) << 8)).collect();
        let ends: Vec<_> = (1..).zip(&frames).filter(|(_, frame)| frame.is_some()).collect();
        assert_eq!(ends.iter().map(|(n, _)| *n).collect::<Vec<_>>(), [size, 2 * size]);
        assert_eq!(sad.sound, 2);
    }
    let mut sad = detector(0, 0);
    for _ in 0..8 {
        sad.push(-(1 << 23));
    }
    // It has 15 bits.
    assert_eq!(sad.sound, 0x7FFF);
}

/// RM0456 rev 7 section 40.8.12 LFRNB: the learning phase has 2, 4, 8, 16 or 32
/// frames, whose average is the first ANLVL. "During this phase, the SAD cannot
/// trigger."
#[test]
fn the_learning_phase_averages_its_frames() {
    for (code, frames) in [(0, 2), (1, 4), (2, 8), (3, 16), (4, 32), (7, 32)] {
        let mut sad = detector(0, of(LFRNB, code));
        for n in 1..frames {
            assert_eq!(sad.hear(1_000 * (n % 2)), (State::Learn, false));
        }
        assert_eq!(sad.hear(0), MONITOR);
        assert_eq!(sad.noise(), 500);
    }
}

/// RM0456 rev 7 table 400: the thresholds by SNTHR, with SADMOD at 0 over ANLVL
/// and with SADMOD at 1 over ANMIN.
#[test]
fn a_sound_above_the_threshold_is_detected() {
    let gains = [1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0];
    for (code, gain) in (0..).zip(gains) {
        let threshold = (200.0 * gain) as i32;
        for (mode, noise) in [(0, 200), (1, 0)] {
            let cfgr = of(SNTHR, code) | of(ANMIN, if mode == 1 { 200 } else { 0 });
            let mut sad = detector(of(SADMOD, mode), cfgr);
            sad.hear(noise);
            sad.hear(noise);
            let mut quiet = sad.clone();
            assert_eq!(quiet.hear(threshold), MONITOR, "{code} {mode}");
            // ANLVL is up by 1/4096 before it is compared.
            assert_eq!(sad.hear(threshold + 2), (State::Detect, true), "{code} {mode}");
        }
    }
}

/// With SADMOD at 1x, ANLVL with the gain of SNTHR is compared with four times
/// ANMIN, and it follows the sound in any state.
#[test]
fn the_noise_level_can_be_what_is_detected() {
    for mode in [2, 3] {
        let mut sad = detector(of(SADMOD, mode), of(SNTHR, 1) | of(ANMIN, 100) | of(ANSLP, 7));
        sad.hear(190);
        assert_eq!(sad.hear(190), MONITOR);
        // ANLVL goes up by 1/32 a frame, and its double is above 400 after two.
        assert_eq!(sad.hear(5_000), MONITOR);
        assert_eq!((sad.hear(5_000), sad.noise()), ((State::Detect, true), 202));
        sad.hear(5_000);
        assert_eq!(sad.noise(), 208);
    }
}

/// RM0456 rev 7 section 40.4.10: ANLVL_UP is ANLVL * (1 + 2^(ANSLP - 12)), and
/// ANLVL_DN ANLVL * (1 - 2^(ANSLP - 10)).
#[test]
fn the_noise_level_follows_with_the_slopes() {
    for slope in 0..8 {
        let cfgr = of(ANSLP, slope) | of(SNTHR, 9);
        let mut sad = detector(0, cfgr);
        sad.hear(8_192);
        sad.hear(8_192);
        let mut down = sad.clone();
        sad.hear(8_192);
        down.hear(0);
        assert_eq!(sad.noise(), 8_192 + (2 << slope));
        assert_eq!(down.noise(), 8_192 - (8 << slope));
    }
    // "The ANLVL takes the ANLVL_DN value if the current sound level is lower
    // than ANLVL_DN, otherwise [...] ANLVL_UP."
    let mut sad = detector(0, of(ANSLP, 7));
    sad.hear(800);
    sad.hear(800);
    sad.hear(750);
    assert_eq!(sad.noise(), 825);
}

/// RM0456 rev 7 section 40.4.10: "When SADMOD[1:0] = 0, if the new ANLVL value
/// is lower than ANMIN[12:0], ANLVL is replaced by ANMIN." It does not follow a
/// sound above the threshold.
#[test]
fn the_noise_level_has_a_minimum() {
    let mut sad = detector(0, of(ANMIN, 100));
    sad.hear(0);
    sad.hear(0);
    assert_eq!(sad.noise(), 0);
    assert_eq!(sad.hear(0), MONITOR);
    assert_eq!(sad.noise(), 100);
    assert_eq!(sad.hear(1_000), (State::Detect, true));
    assert_eq!(sad.noise(), 100);
}

/// RM0456 rev 7 section 40.8.12 HGOVR, and the example of section 40.7.6: "The
/// SAD DETECT state [...] is maintained during four additional frames due to
/// hangover function value."
#[test]
fn a_detection_is_held_over_quiet_frames() {
    for (code, frames) in [(0, 4), (1, 8), (2, 16), (3, 32), (4, 64), (5, 128), (6, 256), (7, 512)]
    {
        for (detcfg, leaves) in [(0, false), (DETCFG, true)] {
            let mut sad = detector(of(SADMOD, 1) | detcfg, of(HGOVR, code) | of(ANMIN, 33));
            sad.hear(0);
            sad.hear(0);
            assert_eq!(sad.hear(100), (State::Detect, true));
            assert_eq!(sad.hear(100), (State::Detect, false));
            for _ in 0..frames {
                assert_eq!(sad.hear(0), (State::Detect, false));
            }
            assert_eq!(sad.hear(0), (State::Monitor, leaves));
        }
    }
}

/// RM0456 rev 7 table 400: with HYSTEN, a detection ends below the lower
/// threshold.
#[test]
fn the_hysteresis_has_a_lower_threshold() {
    let lower = [1.5, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0];
    for (code, gain) in (0..).zip(lower) {
        for (hysten, holds) in [(HYSTEN, true), (0, code == 0)] {
            let level = (100.0 * gain) as i32 + 1;
            let mut sad = detector(of(SADMOD, 1) | hysten, of(SNTHR, code) | of(ANMIN, 100));
            sad.hear(0);
            sad.hear(0);
            assert_eq!(sad.hear(5_000), (State::Detect, true));
            let state = (0..5).map(|_| sad.hear(level).0).last();
            let expected = if holds { State::Detect } else { State::Monitor };
            assert_eq!(state, Some(expected), "{code}");
            let state = (0..5).map(|_| sad.hear(level - 1).0).last();
            assert_eq!(state, Some(State::Monitor), "{code}");
        }
    }
}

/// RM0456 rev 7 section 40.8.11 DATCAP.
#[test]
fn datcap_selects_the_samples_to_keep() {
    for (datcap, [monitor, detect]) in
        [(0, [false, false]), (1, [false, true]), (2, [true, true]), (3, [true, true])]
    {
        let mut sad = detector(of(SADMOD, 1) | of(DATCAP, datcap), of(ANMIN, 100));
        assert_eq!(sad.captures(), monitor);
        sad.hear(0);
        sad.hear(0);
        assert_eq!(sad.captures(), monitor);
        sad.hear(1_000);
        assert_eq!(sad.captures(), detect);
        // It "is taken into account only when the SADEN = 1".
        sad.enable = Enable::default();
        assert!(sad.captures());
    }
}
