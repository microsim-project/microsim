//! The smooth calibration of the STM32F4's RTC: which cycles of RTCCLK the
//! calendar's prescalers do not count, and which they count twice.
//!
//! RM0383 rev 4 section 17.3.11: over a cycle of 2^20 RTCCLK pulses, which
//! cal_cnt counts, CALM masks as many as it says, and CALP "effectively inserts
//! an extra RTCCLK pulse every 2^11 RTCCLK cycles". CALM\[0\] masks "at the
//! moment when cal_cnt\[19:0\] is 0x80000", CALM\[1\] at 0x40000 and 0xC0000,
//! and so on to CALM\[8\] at 0xXX800. CALW16 and CALW8 have the bits of CALM
//! stuck at 0 that take longer than their 16 and 8 seconds, and change no
//! others.
//!
//! The rest is what an STM32F411RET6 does:
//!
//! - cal_cnt starts as the calendar does, when INIT is cleared, and a write of
//!   RTC_CALR does not restart it. With PREDIV_A below 3 it starts at 256, or
//!   at 128 with CALW16 and at 64 with CALW8.
//! - CALP shortens the second tick of ck_apre that ends after cal_cnt is 512,
//!   and every 2048 cycles after it, by a cycle. With PREDIV_A below 3 it does
//!   nothing, as the section has it.
//! - A new value counts from the second tick of ck_apre after its write, where
//!   the section has it "within three ck_apre cycles", and RECALPF falls at the
//!   fourth.
//! - The wakeup timer counts RTCCLK uncalibrated, though figure 159 has the
//!   calibration before its prescaler too. Counting ck_spre, it follows the
//!   calendar.
//!
//! With CALW8 or CALW16, CALP added its cycles elsewhere or not at all, and the
//! model refuses it.
//!
//! The STM32U5's has the same section, RM0456 rev 7 section 63.3.16, and LPCAL,
//! with which cal_cnt counts, and CALM and CALP mask and add, cycles of ck_apre
//! and not of RTCCLK. LPCAL "is ignored (assumed to be 0) when asynchronous
//! prescaler division factor (PREDIV_A+1) is not a power of 2" (section
//! 63.3.8). The model takes the rest from the STM32F411.
// TODO: measure on hardware: all of the U5's, and what cal_cnt starts at when
// LPCAL changes (the model: at 0).

/// RTC_CALR's CALP, CALW8 and CALW16. RM0383 rev 4 section 17.6.16.
pub const CALP: u32 = 1 << 15;
pub const CALW8: u32 = 1 << 14;
pub const CALW16: u32 = 1 << 13;
pub const CALM: u32 = 0x1FF;
/// The STM32U5's LPCAL. RM0456 rev 7 section 63.6.11.
pub const LPCAL: u32 = 1 << 12;
/// RTC_CALR's bits.
pub const CALR_BITS: u32 = CALP | CALW8 | CALW16 | CALM;

/// RTC_CALR as it reads after a write of `value`: with the bits of CALM that
/// CALW8 and CALW16 hold at 0.
pub fn calr_stuck(value: u32) -> u32 {
    let stuck = if value & CALW8 != 0 { 0b11 } else { value >> CALW16.trailing_zeros() & 1 };
    value & !stuck
}

/// A value of RTC_CALR, from a cycle of RTCCLK on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Step {
    /// RTC_CALR.
    calr: u32,
    /// The cycles of RTCCLK from the calendar's start until it counts.
    since: u64,
    /// The pulses that the prescalers have had by then.
    pulses: u64,
    /// The cycle of RTCCLK, a tick of ck_apre, at which cal_cnt was 0.
    count_from: u64,
}

impl Step {
    /// Whether it calibrates ck_apre and not RTCCLK, with PREDIV_A + 1 of
    /// `divider`.
    fn is_low_power(&self, divider: u64) -> bool {
        self.calr & LPCAL != 0 && divider.is_power_of_two()
    }

    /// The pulses in the first `cycles` cycles, of which it counts from
    /// `since` on.
    fn pulses(&self, cycles: u64, divider: u64) -> u64 {
        let counted = |cycles: u64| {
            let cycles = cycles - self.count_from;
            if self.is_low_power(divider) {
                let ticks = low_power_ticks(self.calr, cycles / divider, divider);
                ticks * divider + cycles % divider
            } else {
                pulses(self.calr, cycles, divider)
            }
        };
        self.pulses + counted(cycles.max(self.since)) - counted(self.since)
    }
}

/// How the pulses that the RTC's prescalers count follow from the cycles of
/// RTCCLK since the calendar's start.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Calibration {
    /// The value before the last write, and the last.
    steps: [Step; 2],
}

impl Calibration {
    /// With `calr` in RTC_CALR as the calendar starts.
    pub fn new(calr: u32) -> Self {
        Calibration { steps: [Step { calr, since: 0, pulses: 0, count_from: 0 }; 2] }
    }

    /// Take `calr` from cycle `since` on, with PREDIV_A + 1 of `divider`.
    pub fn change(&mut self, calr: u32, since: u64, divider: u64) {
        let pulses = self.pulses(since, divider);
        let old = self.steps[1];
        let mut step = Step { calr, since, pulses, count_from: old.count_from };
        if step.is_low_power(divider) != old.is_low_power(divider) {
            step.count_from = since.saturating_sub(pulses % divider);
        }
        self.steps = [old, step];
    }

    /// Whether the prescalers count RTCCLK's cycles as they come.
    fn is_plain(&self) -> bool {
        self.steps.iter().all(|step| step.calr & !LPCAL == 0 && step.pulses == step.since)
    }

    /// Whether RTCCLK's cycles count as they come from now on, and have come
    /// at the pace of the calendar's start.
    pub(super) fn is_regular(&self) -> bool {
        let last = self.steps[1];
        last.calr & !LPCAL == 0 && last.pulses == last.since
    }

    /// The pulses in the first `cycles` cycles.
    pub fn pulses(&self, cycles: u64, divider: u64) -> u64 {
        if self.is_plain() {
            return cycles;
        }
        let [old, new] = self.steps;
        let step = if cycles >= new.since { new } else { old };
        step.pulses(cycles, divider)
    }

    /// The first cycle by which `pulses` pulses have come.
    pub fn cycles(&self, pulses: u64, divider: u64) -> u64 {
        if self.is_plain() {
            return pulses;
        }
        // At most one cycle in 2048 is masked and one added, or with LPCAL
        // one tick of ck_apre.
        let slack = pulses / 1024 + 2 * divider;
        let (mut low, mut high) = (pulses.saturating_sub(slack), pulses + slack);
        while low < high {
            let middle = low.midpoint(high);
            if self.pulses(middle, divider) >= pulses {
                high = middle;
            } else {
                low = middle + 1;
            }
        }
        low
    }
}

/// The ticks of ck_apre that count in the first `ticks` with `calr`, which has
/// LPCAL.
fn low_power_ticks(calr: u32, ticks: u64, divider: u64) -> u64 {
    // Section 63.3.16: "CALP is ignored" with PREDIV_A below 3.
    let added = if calr & CALP != 0 && divider > 3 { (ticks + 2048 - 512) / 2048 } else { 0 };
    ticks + added - masked(calr, ticks, 0)
}

/// How many of the first `count` counts of cal_cnt from `start` on CALM masks.
fn masked(calr: u32, count: u64, start: u64) -> u64 {
    // Bit i masks the cycle at which cal_cnt is 2^(19 - i), and each 2^(20 - i)
    // after it.
    let before = |i: u32, count: u64| (count + (1 << (19 - i)) - 1) >> (20 - i);
    let of_bit = |i| before(i, count + start) - before(i, start);
    (0..9).filter(|i| calr >> i & 1 != 0).map(of_bit).sum()
}

/// The pulses in the first `cycles` cycles with `calr` from the start.
fn pulses(calr: u32, cycles: u64, divider: u64) -> u64 {
    let start = match calr {
        _ if divider > 3 => 0,
        calr if calr & CALW8 != 0 => 64,
        calr if calr & CALW16 != 0 => 128,
        _ => 256,
    };
    // A cycle added a tick after cal_cnt is 512 is always in the second tick.
    let added = match calr & CALP != 0 && divider > 3 {
        true => (cycles + 2048 - 512).saturating_sub(divider) / 2048,
        false => 0,
    };
    cycles + added - masked(calr, cycles, start)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The cycle, and the length, of each tick of ck_apre in the first `cycles`
    /// that is not `divider` long.
    fn odd_ticks(calr: u32, divider: u64, cycles: u64) -> Vec<(u64, u64)> {
        let calibration = Calibration::new(calr);
        let end = |tick: u64| calibration.cycles(tick * divider, divider);
        let ticks = (1..).take_while(|&tick| end(tick) <= cycles);
        ticks
            .map(|tick| (tick * divider, end(tick) - end(tick - 1)))
            .filter(|&(_, length)| length != divider)
            .collect()
    }

    /// RM0383 rev 4 section 17.3.11: CALM "specifies the number of RTCCLK
    /// pulses to be masked during the 32-second cycle", and CALP adds 512.
    #[test]
    fn a_cycle_of_2_to_the_20_has_calm_pulses_fewer_and_with_calp_512_more() {
        for calm in [0, 1, 2, 4, 0x55, 0x100, 0x1FF] {
            let fewer = u64::from(calm);
            assert_eq!(pulses(calm, 1 << 20, 128), (1 << 20) - fewer);
            assert_eq!(pulses(CALP | calm, 1 << 20, 128), (1 << 20) + 512 - fewer);
            assert_eq!(pulses(CALP | calm, 1 << 20, 1), (1 << 20) - fewer, "PREDIV_A below 3");
        }
    }

    /// Section 17.3.11: CALM\[0\] masks at cal_cnt 0x80000, CALM\[1\] at
    /// 0x40000 and 0xC0000, CALM\[2\] at 0x20000, 0x60000, 0xA0000 and 0xE0000,
    /// and CALM\[8\] at 0xXX800.
    #[test]
    fn each_bit_of_calm_masks_at_its_own_counts() {
        let masks = |calm: u32, count: u64| pulses(calm, count + 1, 4) == pulses(calm, count, 4);
        for (calm, counts) in [
            (1 << 0, vec![0x80000]),
            (1 << 1, vec![0x40000, 0xC0000]),
            (1 << 2, vec![0x20000, 0x60000, 0xA0000, 0xE0000]),
            (1 << 8, (0..256).map(|i| i << 12 | 0x800).collect()),
        ] {
            let masked: Vec<u64> = (0..1 << 20).filter(|&count| masks(calm, count)).collect();
            assert_eq!(masked, counts, "CALM {calm:#x}");
        }
    }

    /// RM0456 rev 7 section 63.3.16: with LPCAL, CALM masks and CALP adds as
    /// many ticks of ck_apre in 2^20 of them.
    #[test]
    fn with_lpcal_calm_and_calp_count_ticks_of_ck_apre() {
        for (calr, divider, more) in [
            (0x55, 128, -0x55_i64),
            (CALP, 128, 512),
            (CALP | 0x1FF, 4, 1),
            (CALP | 0x1FF, 2, -0x1FF),
        ] {
            let calibration = Calibration::new(LPCAL | calr);
            let pulses = calibration.pulses(divider << 20, divider);
            assert_eq!(
                pulses / divider,
                (1_u64 << 20).wrapping_add_signed(more),
                "{calr:#x} {divider}"
            );
            assert_eq!(pulses % divider, 0);
        }
    }

    /// The prescaler keeps its phase as LPCAL changes, and what was counted
    /// before.
    #[test]
    fn the_ticks_go_on_as_lpcal_changes() {
        let mut calibration = Calibration::new(0x100);
        // The 40th tick, a cycle late by the one masked at 0x800.
        let since = calibration.cycles(40 * 128, 128);
        assert_eq!(since, 40 * 128 + 1);
        calibration.change(LPCAL | 0x100, since, 128);
        let masked = since + 128 * 0x800;
        assert_eq!(calibration.cycles((40 + 0x800) * 128, 128), masked);
        assert_eq!(calibration.pulses(masked + 128, 128), (40 + 0x800) * 128);
        assert_eq!(calibration.cycles((41 + 0x800) * 128, 128), masked + 256);
        let back = masked + 256;
        calibration.change(0, back, 128);
        assert_eq!(calibration.cycles((42 + 0x800) * 128, 128), back + 128);
        assert!(!calibration.is_regular());
        assert!(Calibration::new(LPCAL).is_regular());
    }

    /// The pulses counted by the end of the first long ticks on an
    /// STM32F411RET6, whose counter is ahead with PREDIV_A below 3.
    #[test]
    fn the_long_ticks_come_where_the_chip_has_them() {
        for (calr, divider, ends) in [
            (0x100, 0x80, [0x880, 0x1800]),
            (0x100, 0x40, [0x840, 0x1800]),
            (0x100, 8, [0x808, 0x1800]),
            (0x100, 4, [0x804, 0x1800]),
            (0x100, 3, [0x702, 0x1701]),
            (0x100, 2, [0x702, 0x1700]),
            (0x100, 1, [0x701, 0x1700]),
            (0x1FF, 0x80, [0x880, 0x1000]),
            (0x1FF, 1, [0x701, 0xF00]),
            (0x080, 0x80, [0x1080, 0x3000]),
            (0x080, 3, [0xF03, 0x2F01]),
            (CALW16 | 0x080, 0x80, [0x1080, 0x3000]),
            (CALW16 | 0x100, 3, [0x783, 0x1782]),
            (CALW16 | 0x100, 1, [0x781, 0x1780]),
            (CALW8 | 0x100, 0x80, [0x880, 0x1800]),
            (CALW8 | 0x100, 3, [0x7C2, 0x17C1]),
            (CALW8 | 0x100, 1, [0x7C1, 0x17C0]),
        ] {
            let found: Vec<_> = odd_ticks(calr, divider, 0x3100).into_iter().take(2).collect();
            assert_eq!(found, ends.map(|end| (end, divider + 1)), "{calr:#x}, {divider}");
        }
    }

    /// The same of the short ticks of CALP, and with CALM the long ones too.
    #[test]
    fn calp_shortens_the_second_tick_after_its_count() {
        for (divider, first) in [(4, 0x208), (8, 0x210), (0x20, 0x240), (0x80, 0x300)] {
            let ends = [0, 1, 2, 3].map(|i| (first + 0x800 * i, divider - 1));
            assert_eq!(odd_ticks(CALP, divider, 0x1B80), ends, "{divider}");
        }
        let ends = [(0x208, 3), (0x804, 5), (0xA08, 3), (0x1004, 5), (0x1208, 3)];
        assert_eq!(odd_ticks(CALP | 0x1FF, 4, 0x1400), ends);
        assert_eq!(odd_ticks(CALP, 1, 0x1400), []);
    }

    /// Pulses and cycles agree over a change of the calibration.
    #[test]
    fn a_pulse_comes_at_the_first_cycle_that_has_it() {
        let mut calibration = Calibration::new(CALP | 0x1FF);
        calibration.change(0x155, 5000, 128);
        for pulses in 1..20_000 {
            let cycles = calibration.cycles(pulses, 128);
            assert!(calibration.pulses(cycles, 128) >= pulses);
            assert!(calibration.pulses(cycles - 1, 128) < pulses);
        }
    }

    /// RM0383 rev 4 section 17.6.16: "CALM\[1:0\] are stuck at '00' when
    /// CALW8='1'" and "CALM\[0\] is stuck at '0' when CALW16='1'", as on an
    /// STM32F411RET6.
    #[test]
    fn calw8_and_calw16_hold_the_low_bits_of_calm_at_0() {
        for (written, read) in [(0x1FF, 0x1FF), (0x21FF, 0x21FE), (0x41FF, 0x41FC)] {
            assert_eq!(calr_stuck(written), read);
        }
        assert_eq!((CALW16, CALW8), (0x2000, 0x4000));
    }
}
