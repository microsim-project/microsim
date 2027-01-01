//! The sound activity detector of the ADF: RM0456 rev 7 section 40.4.10.

use super::{Enable, field};

// ADF_SADCR, section 40.8.11.
pub const SADEN: u32 = 1 << 0;
pub const DATCAP: u32 = 0b11 << 1;
pub const DETCFG: u32 = 1 << 3;
pub const HYSTEN: u32 = 1 << 7;
pub const FRSIZE: u32 = 0b111 << 8;
pub const SADMOD: u32 = 0b11 << 12;
pub const SADCR_BITS: u32 = SADMOD | FRSIZE | HYSTEN | DETCFG | DATCAP | SADEN;

// ADF_SADCFGR, section 40.8.12.
pub const SNTHR: u32 = 0b1111;
pub const ANSLP: u32 = 0b111 << 4;
pub const LFRNB: u32 = 0b111 << 8;
pub const HGOVR: u32 = 0b111 << 12;
pub const ANMIN: u32 = 0x1FFF << 16;
pub const SADCFGR_BITS: u32 = ANMIN | HGOVR | LFRNB | ANSLP | SNTHR;

/// Twice the gains of table 400 by SNTHR. THRL has the one before.
const GAINS: [u64; 10] = [3, 4, 6, 8, 12, 16, 24, 32, 48, 64];

/// The largest level of 15 bits.
const LEVEL_MAX: u64 = 0x7FFF;

/// How many bits below the point ANLVL has inside the detector, so that the
/// small steps of its slopes count. The manual does not say how many.
// TODO: measure on hardware.
const FRACTION: u32 = 16;

/// SADST.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum State {
    #[default]
    Learn = 0b00,
    Monitor = 0b01,
    Detect = 0b11,
}

/// What the end of a frame brings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// The sound detection event, sddet_evt.
    pub is_event: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Sad {
    pub cr: u32,
    pub cfgr: u32,
    pub enable: Enable,
    pub state: State,
    /// The sum of the samples of a frame, and how many it has.
    frame: (u64, u32),
    /// The same of the levels of the learning phase.
    learnt: (u64, u32),
    /// The sound level of the last frame.
    pub sound: u32,
    noise: u64,
    /// The frames for which the detection is still held without a sound.
    hangover: u32,
}

impl Sad {
    /// Start with the learning phase.
    pub fn start(&mut self) {
        *self = Sad { cr: self.cr, cfgr: self.cfgr, enable: self.enable, ..Sad::default() };
    }

    /// The ambient noise level, ANLVL.
    pub fn noise(&self) -> u32 {
        (self.noise >> FRACTION) as u32
    }

    /// Whether a sample goes to the FIFO by DATCAP, which "is taken into
    /// account only when the SADEN = 1".
    pub fn captures(&self) -> bool {
        match field(self.cr, DATCAP) {
            _ if !self.enable.is_active() => true,
            0 => false,
            1 => self.state == State::Detect,
            _ => true,
        }
    }

    /// Take a sample of the filter, of which it uses "the 16 MSB".
    pub fn push(&mut self, sample: i32) -> Option<Frame> {
        self.frame.0 += u64::from((sample >> 8).unsigned_abs());
        self.frame.1 += 1;
        let size = 8 << field(self.cr, FRSIZE).min(6);
        if self.frame.1 < size {
            return None;
        }
        let (sum, _) = std::mem::take(&mut self.frame);
        let sound = (sum / u64::from(size)).min(LEVEL_MAX);
        self.sound = sound as u32;
        let before = self.state;
        if before == State::Learn {
            self.learn(sound);
        } else {
            self.compare(sound);
        }
        let (was, is) = (before == State::Detect, self.state == State::Detect);
        let is_event = if self.cr & DETCFG != 0 { was != is } else { !was && is };
        Some(Frame { is_event })
    }

    /// The average of the first frames is the first noise level.
    fn learn(&mut self, sound: u64) {
        self.learnt.0 += sound;
        self.learnt.1 += 1;
        let frames = 2 << field(self.cfgr, LFRNB).min(4);
        if self.learnt.1 == frames {
            self.noise = (self.learnt.0 << FRACTION) / u64::from(frames);
            self.state = State::Monitor;
        }
    }

    /// Figure 380, for a frame after the learning phase.
    fn compare(&mut self, sound: u64) {
        let mode = field(self.cr, SADMOD);
        let minimum = u64::from(field(self.cfgr, ANMIN)) << FRACTION;
        let noise = self.noise_next(sound, if mode == 0 { minimum } else { 0 });
        let step = field(self.cfgr, SNTHR) as usize;
        let is_low = self.cr & HYSTEN != 0 && self.state == State::Detect;
        let gain = GAINS[if is_low { step.saturating_sub(1) } else { step }];
        let sound = sound << FRACTION;
        let is_loud = match mode {
            0 => 2 * sound > noise * gain,
            1 => 2 * sound > minimum * gain,
            _ => noise * gain > 2 * 4 * minimum,
        };
        if is_loud {
            self.state = State::Detect;
            self.hangover = 4 << field(self.cfgr, HGOVR);
        } else if self.hangover == 0 {
            self.state = State::Monitor;
        } else {
            self.hangover -= 1;
        }
        // "The ANLVL is not updated if the current sound level is higher than
        // the threshold level, except if SADMOD[1:0] = 10". It "is computed
        // when SADMOD[1:0] is 00 or 10".
        if mode > 1 || mode == 0 && !is_loud {
            self.noise = noise;
        }
    }

    /// The noise level after a frame, by ANSLP.
    fn noise_next(&self, sound: u64, minimum: u64) -> u64 {
        let slope = field(self.cfgr, ANSLP);
        let down = self.noise - (self.noise >> (10 - slope));
        let up = self.noise + (self.noise >> (12 - slope));
        let next = if sound << FRACTION < down { down } else { up };
        next.clamp(minimum, LEVEL_MAX << FRACTION)
    }
}

#[cfg(test)]
mod tests;
