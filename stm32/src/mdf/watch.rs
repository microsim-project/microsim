//! What watches the input of a filter in the MDF: the out-of-limit detector OLD
//! and the short-circuit detector SCD, RM0456 rev 7 sections 39.4.9 and 39.4.7.

use super::chain::Cic;
use super::{Enable, field};

// MDF_OLDxCR, section 39.8.9.
pub const OLDEN: u32 = 1 << 0;
pub const THINB: u32 = 1 << 1;
pub const BKOLD: u32 = 0b1111 << 4;
pub const ACICN: u32 = 0b11 << 12;
pub const ACICD: u32 = 0b1_1111 << 17;
pub const OLDCR_BITS: u32 = ACICD | ACICN | BKOLD | THINB | OLDEN;

// MDF_SCDxCR, section 39.8.13.
pub const SCDEN: u32 = 1 << 0;
pub const BKSCD: u32 = 0b1111 << 4;
pub const SCDT: u32 = 0xFF << 12;
pub const SCDCR_BITS: u32 = SCDT | BKSCD | SCDEN;

/// What the last sample of the OLD's own filter has shown.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Limits {
    /// Its condition is met.
    pub is_met: bool,
    pub is_above: bool,
    pub is_below: bool,
}

/// The out-of-limit detector.
#[derive(Clone, Debug)]
pub struct Old {
    pub cr: u32,
    /// OLDTHL and OLDTHH, of 26 bits.
    pub thresholds: [u32; 2],
    pub enable: Enable,
    cic: Cic,
    pub limits: Limits,
}

impl Default for Old {
    fn default() -> Old {
        Old {
            cr: 0,
            thresholds: [0; 2],
            enable: Enable::default(),
            cic: Cic::new(1, 1),
            limits: Limits::default(),
        }
    }
}

impl Old {
    /// Start anew, or stop, as the ACTIVE flag changes.
    pub fn start(&mut self) {
        self.cic = Cic::new(field(self.cr, ACICN) as usize, field(self.cr, ACICD) + 1);
        self.limits = Limits::default();
    }

    /// Take a sample of the input. Returns whether the filter has given one,
    /// with which the limits are compared.
    pub fn push(&mut self, sample: i32) -> bool {
        if !self.enable.is_active() {
            return false;
        }
        let Some(value) = self.cic.push(sample) else { return false };
        let [low, high] = self.thresholds.map(|threshold| (threshold << 6) as i32 >> 6);
        let (is_below, is_above) = (value < low, value > high);
        // "if the signal is lower than OLDTHH and higher than OLDTHL", and
        // otherwise "lower than OLDTHL or higher than OLDTHH".
        let is_met = match self.cr & THINB {
            0 => is_below || is_above,
            _ => low < value && value < high,
        };
        self.limits = Limits { is_met, is_above, is_below };
        true
    }

    /// The break signals that it has high.
    pub fn breaks(&self) -> u32 {
        if self.limits.is_met { field(self.cr, BKOLD) } else { 0 }
    }
}

/// The short-circuit detector.
#[derive(Clone, Debug, Default)]
pub struct Scd {
    pub cr: u32,
    pub enable: Enable,
    /// The last bit.
    last: bool,
    /// How many equal ones there were, up to the threshold.
    count: u32,
}

impl Scd {
    /// Start anew, or stop, as the ACTIVE flag changes.
    pub fn start(&mut self) {
        self.count = 0;
    }

    /// How many equal bits are an event.
    // Not settled: the description of SCDT has "2: 3 consecutive 1's or 0's
    // generate an event", one more than its value. Figure 334 has SCDT at 6 and
    // its event with the sixth equal bit.
    // TODO: measure on hardware.
    fn threshold(&self) -> u32 {
        field(self.cr, SCDT).max(1) + 1
    }

    /// Take a bit.
    pub fn push(&mut self, is_high: bool) {
        if self.enable.is_active() {
            let count = if is_high == self.last { self.count } else { 0 };
            (self.last, self.count) = (is_high, (count + 1).min(self.threshold()));
        }
    }

    /// Whether the last bits are a short circuit.
    pub fn is_met(&self) -> bool {
        self.enable.is_active() && self.count == self.threshold()
    }

    /// The break signals that it has high.
    pub fn breaks(&self) -> u32 {
        if self.is_met() { field(self.cr, BKSCD) } else { 0 }
    }
}
