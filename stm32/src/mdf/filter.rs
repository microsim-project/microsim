//! A digital filter with its FIFO, and the ways in which it acquires samples:
//! RM0456 rev 7 sections 40.4.7, 40.4.8 and 40.4.11.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;

use super::chain::{Cic, HighPass, Reshape, is_scale, scale};
use super::{Enable, field, refused, undefined};

// MDF_DFLTxCR, section 40.8.5.
pub const DFLTEN: u32 = 1 << 0;
pub const DMAEN: u32 = 1 << 1;
pub const FTH: u32 = 1 << 2;
pub const ACQMOD: u32 = 0b111 << 4;
pub const TRGSENS: u32 = 1 << 8;
pub const TRGSRC: u32 = 0b1111 << 12;
pub const NBDIS: u32 = 0xFF << 20;
pub const CR_BITS: u32 = NBDIS | TRGSRC | TRGSENS | ACQMOD | FTH | DMAEN | DFLTEN;
pub const DFLTRUN: u32 = 1 << 30;

// MDF_DFLTxCICR, section 40.8.6.
pub const DATSRC: u32 = 0b11;
pub const CICMOD: u32 = 0b111 << 4;
pub const MCICD: u32 = 0x1FF << 8;
pub const SCALE: u32 = 0b11_1111 << 20;
pub const CICR_BITS: u32 = SCALE | MCICD | CICMOD | DATSRC;

// MDF_DFLTxRSFR, section 40.8.7.
pub const RSFLTBYP: u32 = 1 << 0;
pub const RSFLTD: u32 = 1 << 4;
pub const HPFBYP: u32 = 1 << 7;
pub const HPFC: u32 = 0b11 << 8;
pub const RSFR_BITS: u32 = HPFC | HPFBYP | RSFLTD | RSFLTBYP;

pub const BSSEL: u32 = 0b1_1111;
pub const SKPDLY: u32 = 0x7F;

// MDF_DFLTxISR, section 40.8.10. MDF_DFLTxIER has the bits at the same places.
pub const FTHF: u32 = 1 << 0;
pub const DOVRF: u32 = 1 << 1;
pub const RXNEF: u32 = 1 << 3;
pub const SATF: u32 = 1 << 9;
pub const CKABF: u32 = 1 << 10;
pub const RFOVRF: u32 = 1 << 11;
pub const SDDETF: u32 = 1 << 12;
pub const SDLVLF: u32 = 1 << 13;

/// The samples that the FIFO holds: table 388.
pub const FIFO: usize = 4;
/// The cycles of the processing clock that the reshape filter takes for a
/// sample.
const RESHAPE_CYCLES: u64 = 24;

/// What starts an acquisition, and ends it, by ACQMOD.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Continuous,
    Single,
    TriggeredContinuous,
    TriggeredSingle,
    Window,
}

#[derive(Clone, Debug)]
pub struct Filter {
    pub bssel: u32,
    /// MDF_DFLTxCR, without DFLTEN, which is write-only, and the flags.
    pub cr: u32,
    pub cicr: u32,
    /// A SCALE that is written, and the cycle from which on it is applied.
    pub scale: Option<(u32, u64)>,
    pub rsfr: u32,
    pub skpdly: u32,
    /// The samples that are still to be skipped.
    pub skips: u32,
    pub ier: u32,
    /// MDF_DFLTxISR without RXNEF and FTHF, which the FIFO gives.
    pub flags: u32,
    pub enable: Enable,
    pub runs: bool,
    /// The cycle at which a trigger starts an acquisition.
    pub starts_at: Option<u64>,
    /// The same for the end of a window.
    pub ends_at: Option<u64>,
    /// The samples of this acquisition that are still to be discarded.
    discards: u32,
    cic: Cic,
    reshape: Reshape,
    /// The samples that the reshape filter has taken towards the next.
    reshape_count: u32,
    /// Until when the reshape filter is at work, and the sample it gives then.
    pub reshaping: Option<(u64, Option<i32>)>,
    high_pass: HighPass,
    pub fifo: VecDeque<i32>,
    /// The FIFO has reached its threshold, and has not been empty since.
    pub requests: bool,
}

impl Default for Filter {
    fn default() -> Filter {
        Filter {
            bssel: 0,
            cr: 0,
            cicr: 0,
            scale: None,
            rsfr: 0,
            skpdly: 0,
            skips: 0,
            ier: 0,
            flags: 0,
            enable: Enable::default(),
            runs: false,
            starts_at: None,
            ends_at: None,
            discards: 0,
            cic: Cic::new(1, 2),
            reshape: Reshape::default(),
            reshape_count: 0,
            reshaping: None,
            high_pass: HighPass::default(),
            fifo: VecDeque::new(),
            requests: false,
        }
    }
}

impl Filter {
    pub fn mode(&self) -> Mode {
        match field(self.cr, ACQMOD) {
            1 => Mode::Single,
            2 => Mode::TriggeredContinuous,
            3 => Mode::TriggeredSingle,
            4 => Mode::Window,
            _ => Mode::Continuous,
        }
    }

    /// Check what DFLTEN starts the filter with.
    pub fn check(&self) -> Result<(), PeripheralFault> {
        if !matches!(field(self.cicr, CICMOD), 4 | 5) {
            return undefined("a reserved CIC filter of the ADF (ADF_DFLT0CICR CICMOD)");
        }
        if field(self.cicr, DATSRC) > 1 {
            return refused("the ADC as the source of the ADF, which the chip does not connect");
        }
        Ok(())
    }

    /// Start an acquisition: "the decimation counters and filter taps are
    /// reset".
    pub fn start(&mut self) {
        let order = field(self.cicr, CICMOD) as usize;
        self.cic = Cic::new(order, field(self.cicr, MCICD).max(1) + 1);
        (self.reshape, self.high_pass) = (Reshape::default(), HighPass::default());
        (self.reshape_count, self.reshaping) = (0, None);
        self.discards = field(self.cr, NBDIS);
        self.runs = true;
    }

    /// End the acquisition.
    pub fn end(&mut self) {
        (self.runs, self.reshaping) = (false, None);
    }

    /// DFLTEN is cleared: "This action resets the filter and flushes the
    /// RXFIFO".
    pub fn reset(&mut self) {
        self.end();
        (self.starts_at, self.ends_at) = (None, None);
        self.fifo.clear();
    }

    /// Take a sample of the input, at `cycle` of the kernel clock, of which the
    /// processing clock has one in `divider`. Returns what the filter gives at
    /// once.
    pub fn push(&mut self, sample: i32, cycle: u64, divider: u64) -> Option<i32> {
        if !self.enable.is_active() {
            return None;
        }
        if self.skips > 0 {
            self.skips -= 1;
            return None;
        }
        if !self.runs {
            return None;
        }
        let value = self.cic.push(sample)?;
        let (value, saturates) = scale(value, field(self.cicr, SCALE));
        self.saturation_note(saturates);
        if self.rsfr & RSFLTBYP != 0 {
            return Some(self.finish(value));
        }
        if self.reshaping.is_some() {
            self.flags |= RFOVRF;
            return None;
        }
        let (value, saturates) = self.reshape.push(value);
        self.saturation_note(saturates);
        self.reshape_count += 1;
        let decimation = if self.rsfr & RSFLTD != 0 { 1 } else { 4 };
        let is_due = self.reshape_count == decimation;
        if is_due {
            self.reshape_count = 0;
        }
        self.reshaping = Some((cycle + RESHAPE_CYCLES * divider, is_due.then_some(value)));
        None
    }

    /// What the filter gives for `value`, past the reshape filter.
    pub fn finish(&mut self, value: i32) -> i32 {
        if self.rsfr & HPFBYP != 0 {
            return value;
        }
        let (value, saturates) = self.high_pass.push(value, field(self.rsfr, HPFC));
        self.saturation_note(saturates);
        value
    }

    fn saturation_note(&mut self, saturates: bool) {
        if saturates {
            self.flags |= SATF;
        }
    }

    /// Whether a sample that the filter gives is discarded.
    pub fn discards(&mut self) -> bool {
        let is_discarded = self.discards > 0;
        self.discards -= u32::from(is_discarded);
        is_discarded
    }

    /// Keep a sample in the FIFO. One that it has no room for is dropped.
    pub fn keep(&mut self, sample: i32) {
        if self.fifo.len() < FIFO {
            self.fifo.push_back(sample);
        } else {
            self.flags |= DOVRF;
        }
    }

    fn is_at_threshold(&self) -> bool {
        self.fifo.len() >= if self.cr & FTH != 0 { FIFO / 2 } else { 1 }
    }

    /// "As soon as one of the RXFIFO reaches the threshold level, the DMA
    /// request is asserted". It is "as long as the RXFIFO is not empty".
    pub fn requests_follow(&mut self) -> bool {
        self.requests = !self.fifo.is_empty() && (self.requests || self.is_at_threshold());
        self.requests && self.cr & DMAEN != 0
    }

    pub fn isr(&self) -> u32 {
        let flag = |is: bool, flag: u32| if is { flag } else { 0 };
        self.flags | flag(!self.fifo.is_empty(), RXNEF) | flag(self.is_at_threshold(), FTHF)
    }

    /// The cycle at which something of the filter is due by itself.
    pub fn due(&self) -> Option<u64> {
        let scale = self.scale.map(|(_, at)| at);
        let reshaping = self.reshaping.map(|(until, _)| until);
        [self.enable.due(), self.starts_at, self.ends_at, scale, reshaping]
            .into_iter()
            .flatten()
            .min()
    }

    /// Check a SCALE before it is written.
    pub fn scale_check(value: u32) -> Result<(), PeripheralFault> {
        if is_scale(field(value, SCALE)) {
            Ok(())
        } else {
            undefined("a reserved gain of a digital filter (DFLTxCICR SCALE)")
        }
    }
}
