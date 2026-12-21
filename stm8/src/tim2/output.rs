//! The output stage of a timer channel: OCi, and TIM1's complementary OCiN,
//! from OCiREF. RM0016 rev 14 sections 17.5.7 and 17.5.8, and table 38.
//!
//! Each output is disabled, and its pin its port's, or enabled, active or
//! inactive, at the level its polarity bit gives: active is high with CCiP
//! or CCiNP clear. An output that goes active waits for the dead time first,
//! and one that goes inactive does at once, so that a pulse shorter than the
//! dead time is lost (figures 73 to 75).

use microsim_core::sim::net::{Drive, DriverId};

/// One output of a channel, OCi or OCiN.
#[derive(Clone, Debug)]
pub struct Output {
    pub driver: DriverId,
    pub driven: Drive,
    /// None while the output is disabled, else whether it is to be active.
    target: Option<bool>,
    /// The cycle from which the output is to be active.
    since: u64,
    /// The cycles it waits from then before it goes active.
    delay: u64,
}

impl Output {
    pub fn new(driver: DriverId) -> Output {
        Output { driver, driven: Drive::HighZ, target: None, since: 0, delay: 0 }
    }

    /// Aim at `target` from `cycle`, going active `delay` cycles after it
    /// is first to be.
    pub fn aim(&mut self, target: Option<bool>, delay: u64, cycle: u64) {
        let was_active = self.target == Some(true);
        if target == Some(true) && !was_active {
            self.since = cycle;
        }
        self.target = target;
        self.delay = delay;
    }

    /// Go inactive at `cycle`, to be active again a delay later if the
    /// target is: what a falling MOE does (section 17.5.8).
    pub fn restart(&mut self, cycle: u64) {
        self.since = cycle;
    }

    fn active(&self, cycle: u64) -> bool {
        self.target == Some(true) && cycle >= self.since + self.delay
    }

    /// What the output drives at `cycle`, active low with `polarity`.
    pub fn drive(&self, cycle: u64, polarity: bool) -> Drive {
        match self.target {
            None => Drive::HighZ,
            Some(_) if self.active(cycle) != polarity => Drive::High,
            Some(_) => Drive::Low,
        }
    }

    /// The cycle after `cycle` at which the output goes active, if it waits
    /// for its delay.
    pub fn pending(&self, cycle: u64) -> Option<u64> {
        let at = self.since + self.delay;
        (self.target == Some(true) && at > cycle).then_some(at)
    }
}

/// The bits that decide the outputs of a channel.
#[derive(Clone, Copy, Debug)]
pub struct Control {
    /// MOE, which TIM2 and TIM3, without it, have as set.
    pub moe: bool,
    pub ossi: bool,
    pub ossr: bool,
    /// CCiE and CCiNE.
    pub enabled: bool,
    pub enabled_n: bool,
    /// OCiREF.
    pub reference: bool,
    /// Whether the idle levels OISi and OISiN are active, with the
    /// polarities.
    pub idle: bool,
    pub idle_n: bool,
    /// The dead time, in cycles.
    pub dead_time: u64,
}

/// Whether OCi and OCiN are disabled (None) or active, and the delay of
/// each, for a channel with a complementary output if `complementary`.
/// RM0016 rev 14 table 38, sections 17.5.7 and 17.5.8.
pub fn targets(control: Control, complementary: bool) -> [(Option<bool>, u64); 2] {
    let Control { moe, ossi, ossr, enabled, enabled_n, reference, .. } = control;
    let dead = control.dead_time;
    // Off state: enabled, at the inactive level.
    let off = |on: bool| if on { Some(false) } else { None };
    if !complementary {
        // Section 17.5.8: "Each output channel is driven with the level
        // programmed in the OISi bits ... as soon as MOE = 0", if OSSI is
        // set.
        let main = match (moe, enabled) {
            (true, true) => Some(reference),
            (false, true) if ossi => Some(control.idle),
            _ => None,
        };
        return [(main, 0), (None, 0)];
    }
    match (moe, enabled, enabled_n) {
        #[expect(clippy::match_same_arms, reason = "one arm per row of the table")]
        (true, false, false) => [(None, 0), (None, 0)],
        (true, true, false) => [(Some(reference), 0), (off(ossr), 0)],
        // Section 17.5.7, note: "When only OCiN is enabled ..., it is not
        // complemented and becomes active as soon as OCiREF is high."
        (true, false, true) => [(off(ossr), 0), (Some(reference), 0)],
        (true, true, true) => [(Some(reference), dead), (Some(!reference), dead)],
        // Figure 78: with MOE clear and OSSI set, both outputs of a channel
        // in use take their idle levels after a dead time, even OCiN with
        // CCiNE clear.
        (false, _, _) if ossi && (enabled || enabled_n) => {
            [(Some(control.idle), dead), (Some(control.idle_n), dead)]
        }
        (false, _, _) => [(None, 0), (None, 0)],
    }
}

/// The dead time of DTG in TIM1_DTR, in cycles of tCK_PSC, which is
/// fMASTER's. Section 17.7.31.
pub fn dead_time(dtg: u8) -> u64 {
    let dtg = u64::from(dtg);
    match dtg >> 5 {
        0..=3 => dtg,
        4 | 5 => (64 + (dtg & 0x3F)) * 2,
        6 => (32 + (dtg & 0x1F)) * 8,
        _ => (32 + (dtg & 0x1F)) * 16,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RM0016 rev 14 section 17.7.31: "DTG[7:5] = 0xx => DT= DTG[7:0] x
    /// tdtg with tdtg = tCK_PSC", 10x gives (64 + DTG[5:0]) × 2, 110 gives
    /// (32 + DTG[4:0]) × 8 and 111 gives (32 + DTG[4:0]) × 16. At 8 MHz,
    /// 0x7F is 15875 ns, 0x80 16 µs, 0xC0 32 µs and 0xFF 126 µs.
    #[test]
    fn dtg_gives_the_dead_time_in_four_ranges() {
        let ns = |dtg| dead_time(dtg) * 125;
        assert_eq!([ns(0), ns(0x7F)], [0, 15_875]);
        assert_eq!([ns(0x80), ns(0xBF)], [16_000, 31_750]);
        assert_eq!([ns(0xC0), ns(0xDF)], [32_000, 63_000]);
        assert_eq!([ns(0xE0), ns(0xFF)], [64_000, 126_000]);
    }
}
