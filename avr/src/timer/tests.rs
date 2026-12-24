//! The counter the timers share.

use super::*;

/// Counting many ticks at once gives what counting them one by one does,
/// in every mode of either width, from any state.
#[test]
fn skipping_ahead_matches_counting_tick_by_tick() {
    let mut seed = 0x2545_F491_4F6C_DD1Du64;
    let mut random = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 24) as u32
    };
    let modes_8: Vec<Mode> = (0..8).filter_map(|wgm| Mode::of_8_bits(wgm).ok()).collect();
    let modes_16: Vec<Mode> = (0..16).filter_map(|wgm| Mode::of_16_bits(wgm).ok()).collect();
    for _ in 0..6000 {
        let (max, modes) =
            if random().is_multiple_of(2) { (0xFF, &modes_8) } else { (0xFFFF, &modes_16) };
        let mode = modes[random() as usize % modes.len()];
        // Values near the ends, where the counter turns, as often as not.
        let value = |random: &mut dyn FnMut() -> u32| {
            let value = random() as u16 & max;
            if random().is_multiple_of(2) { value % 16 } else { max - value % 16 }
        };
        let mut counter = Counter {
            tcnt: value(&mut random),
            max,
            ocr: [(); 3].map(|()| value(&mut random)),
            buffer: [(); 3].map(|()| value(&mut random)),
            channels: 2 + random() as usize % 2,
            icr: value(&mut random),
            mode,
            down: mode.slope == Slope::Dual && random().is_multiple_of(2),
            block_compare: random().is_multiple_of(4),
            compares_off: 0,
        };
        let ticks = u64::from(random() % 1000);
        let mut want = counter;
        let mut want_events = 0;
        for _ in 0..ticks {
            want_events |= want.tick() & !DOWN;
        }
        let mut events = 0;
        counter.advance(ticks, |raised, _| {
            events |= raised & !DOWN;
            true
        });
        let state = |c: &Counter| (c.tcnt, c.ocr, c.down, c.block_compare);
        assert_eq!((state(&counter), events), (state(&want), want_events), "{counter:?}");
    }
}
