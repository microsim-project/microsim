//! TI mode, as a controller and as a target: section 27.5.13 of RM0490 rev 6
//! and its figure 294.
//!
//! SCK idles low, each bit goes out, MSB first, at its rising edge and is
//! sampled at the falling one, whatever CPOL, CPHA and LSBFIRST say. NSS is the
//! controller's to drive, whatever SSM, SSI and SSOE say. It is high for the
//! period of SCK before the first bit of each frame, which is the last bit of
//! the frame before if they follow each other, and low otherwise.
//!
//! The controller decides at the rising edge of a frame's last bit whether
//! another follows without a gap. If its data comes later, a frame starts anew
//! with a period for the pulse.
//!
//! A target takes a frame after an NSS that is high as SCK samples. It drives
//! MISO from then on, at a level nobody knows until the first bit, and keeps
//! the last bit for tRELEASE after SCK has sampled it, unless another frame
//! follows: half a period of the SCK that its own BR gives, and 5 periods of
//! PCLK, in the middle of the 4 to 6 that the section has.
//!
//! An NSS that is high within a frame sets FRE in a target, which a read of
//! SPIx_SR clears. The frame goes on, as section 27.5.11 has "the NSS pulse is
//! ignored".
// TODO: check on hardware what a target receives after such an NSS pulse. The
// section adds that "the error detection may result in the loss of two data
// bytes". And whether BSY of a target clears between frames that follow each
// other. The model has it low for the half period after the last sample.
//!
//! Not modelled, and a fault: frames of 4 and 5 bits, to which the controller
//! adds a "dummy data bit" whose details the section does not give.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};

use super::target::BY;
use super::{BR, Disabled, Frame, Regs, Shifter};

impl Shifter<'_> {
    /// Shift frames while there are any, from the cycle after now, and return
    /// when the last ended.
    pub(super) async fn run_ti(&self) -> Result<u64, Disabled> {
        let mut start = self.cx.now() + 1;
        // Whether the last bit of a frame had the pulse of the next.
        let mut pulsed = false;
        loop {
            self.until(start).await?;
            let Some(frame) = self.take() else { return Ok(start) };
            if !pulsed {
                self.cx.access(|regs, _| regs.frame_start = start + 2 * self.half);
                self.drive(self.pins.sck, true);
                self.drive(self.pins.nss, true);
                self.until(start + self.half).await?;
                self.drive(self.pins.sck, false);
                start += 2 * self.half;
                self.until(start).await?;
            }
            pulsed = self.ti_frame(start, frame).await?;
            start += 2 * u64::from(self.bits) * self.half;
        }
    }

    /// Shift one frame, whose first bit starts at `start`, which is now.
    /// Returns once the last bit is in, the cycle after the edge that samples
    /// it, with whether another frame follows.
    async fn ti_frame(&self, start: u64, Frame { out, input }: Frame) -> Result<bool, Disabled> {
        let mut received = 0;
        let mut follows = false;
        for index in 0..self.bits {
            let shift = self.bits - 1 - index;
            let rising = start + 2 * u64::from(index) * self.half;
            let falling = rising + self.half;
            self.until(rising).await?;
            follows = index == self.bits - 1 && self.cx.regs(|regs| regs.has_frame());
            self.drive(self.pins.sck, true);
            self.drive(self.pins.nss, follows);
            if let Some(out) = out {
                self.drive(self.pins.mosi, out >> shift & 1 != 0);
            }
            self.until(falling).await?;
            self.drive(self.pins.sck, false);
            if let Some(input) = input {
                self.until(falling + 1).await?;
                received |= u16::from(self.bit_at(input, falling)) << shift;
            }
        }
        let end = start + 2 * u64::from(self.bits) * self.half;
        self.received(input.map(|_| received), end - self.half, end);
        Ok(follows)
    }
}

impl Regs {
    /// An edge of SCK, to `high`, at `time`, for a target in TI mode.
    pub(super) fn ti_edge(&mut self, time: Time, high: bool, cx: &mut BusCx) {
        if high {
            self.ti_rising(time, cx);
        } else {
            self.ti_falling(time, cx);
        }
    }

    /// Put the next bit out, if a frame is under way or starts.
    fn ti_rising(&mut self, time: Time, cx: &mut BusCx) {
        if self.target.edges == 0 {
            if !self.target.pulsed {
                return;
            }
            self.target.pulsed = false;
            self.target.release = None;
            self.start_shifting(time);
        }
        let index = self.target.edges / 2;
        self.target.edges += 1;
        self.target.miso = self.bit(self.target.out, index);
        if index == self.bits() - 1 {
            self.check_speed(time, cx);
        }
    }

    /// Sample a bit, and NSS.
    fn ti_falling(&mut self, time: Time, cx: &mut BusCx) {
        let level = cx.nets.level_at(self.pins.nss_in, time);
        if let Some(finding) = Finding::unclear_input(level, self.pins.nss_in, time, BY) {
            cx.report(finding);
        }
        let pulse = level == Level::High;
        if self.target.edges == 0 {
            if pulse && self.target.release.is_none() {
                self.target.miso = Drive::Unknown;
            }
            self.target.pulsed = pulse;
            return;
        }
        self.capture(self.target.edges / 2, time, cx);
        self.target.edges += 1;
        if self.target.edges < 2 * self.bits() {
            self.fre |= pulse;
            return;
        }
        self.target.edges = 0;
        self.target.pulsed = pulse;
        if !pulse {
            let half = self.pclk << ((self.cr1 & BR) >> 3);
            self.target.release = Some(cx.cycle + half + 5 * self.pclk);
        }
    }

    /// What a target in TI mode drives MISO with, if it sends.
    pub(super) fn ti_miso(&self) -> Drive {
        let target = &self.target;
        let drives = target.in_frame() || target.pulsed || target.release.is_some();
        if drives { target.miso } else { Drive::HighZ }
    }
}
