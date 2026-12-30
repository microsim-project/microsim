//! TI mode: section 68.5.1 of RM0456 rev 7 and its figure 857.
//!
//! SP selects it, and with it [`Regs::format`] fixes the settings of the clock,
//! of NSS and of the order of the bits. SCK idles low, each bit goes out, MSB
//! first, at its rising edge and is captured at the falling one, as with CPHA.
//! NSS is high for the period of SCK before the first bit of each frame, which
//! is the last bit of the frame before if they follow each other, and low
//! otherwise.
//!
//! The controller decides at the rising edge of a frame's last bit whether
//! another follows without a gap. If its data come later, or RxFIFO has no room
//! under MASRX, a frame starts anew with a period for the pulse. CSUSP after
//! that edge ends the transfer after the frame that follows.
//!
//! A target takes a frame after an NSS that is high as SCK falls. It drives
//! MISO from then on, at a level nobody knows until the first bit, and keeps
//! the last bit for TRELEASE after SCK has captured it, unless another frame
//! follows: half a period of the SCK that its own MBR gives, and 3 periods of
//! the kernel clock, in the middle of the 2 to 4 that the section has.
//!
//! An NSS that is high within a frame sets TIFRE in a target. The frame goes
//! on, as section 68.5.2 has "the NSS pulse is ignored".
// TODO: check on hardware what a target receives after such an NSS pulse, as the
// section adds that "the error detection may result in the loss of a few data
// frames".
//!
//! Not modelled, and a fault: the CRC, as neither section says whether NSS has
//! a pulse for it.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{Finding, PeripheralFault};

use super::controller::{Disabled, Shifter};
use super::{
    BY_TARGET as BY, BusCx, CPHA, CPOL, LSBFRST, MASRX, MBR, MIDI, MSSI, RDIOM, RDIOP, Regs, SP,
    SSIOP, SSM, SSOE, SSOM, TIFRE,
};

/// SP for TI mode: section 68.8.4.
pub(super) const TI: u32 = 0b001 << 19;

/// The settings of SPI_CFG2 that TI mode has fixed.
const FIXED: u32 = CPOL | CPHA | LSBFRST | SSOM | SSOE | SSIOP | SSM | RDIOP | RDIOM | MSSI | MIDI;

impl Regs {
    pub(super) fn is_ti(&self) -> bool {
        self.cfg2 & SP == TI
    }

    /// SPI_CFG2 with the settings that TI mode fixes, in TI mode.
    pub(super) fn format(&self) -> u32 {
        if self.is_ti() { self.cfg2 & !FIXED | CPHA | SSOE | SSIOP } else { self.cfg2 }
    }

    /// Whether a frame follows the one that a controller has in its last bit.
    fn ti_follows(&self) -> bool {
        if self.suspending || self.is_complete() {
            return false;
        }
        let has_data = !self.sends() || !self.tx.is_empty();
        // The frame that comes in still needs its place.
        let has_room = !self.receives() || self.rx.len() + 1 < self.capacity();
        has_data && (self.cr1 & MASRX == 0 || has_room)
    }

    /// An edge of SCK, to `high`, at `time`, for a target.
    pub(super) fn ti_edge(
        &mut self,
        time: Time,
        high: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if high {
            self.ti_rising(time, cx)
        } else {
            self.ti_falling(time, cx);
            Ok(())
        }
    }

    /// Put the next bit out, if a frame is under way or starts.
    fn ti_rising(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.target.in_frame() {
            if !self.target.pulsed {
                return Ok(());
            }
            self.frame_start(time, true, cx)?;
        }
        let index = self.target.edges / 2;
        self.target.edges += 1;
        self.target.miso = self.bit(self.target.frame, index);
        if index == self.target.frame.bits - 1 {
            self.speed_check(time, cx)?;
        }
        Ok(())
    }

    /// Capture a bit, and NSS.
    fn ti_falling(&mut self, time: Time, cx: &mut BusCx) {
        let net = self.pins.nss.input;
        let level = cx.nets.level_at(net, time);
        if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
            cx.report(finding);
        }
        let pulse = level == Level::High;
        if !self.target.in_frame() {
            if pulse && self.target.release.is_none() {
                self.target.miso = Drive::Unknown;
            }
            self.target.pulsed = pulse;
            return;
        }
        self.capture(self.target.edges / 2, time, cx);
        self.target.edges += 1;
        if self.target.edges < 2 * self.target.frame.bits {
            if pulse {
                self.flags |= TIFRE;
            }
            return;
        }
        self.target.edges = 0;
        self.target.pulsed = pulse;
        if !pulse {
            let half = self.pclk << ((self.cfg1 & MBR) >> MBR.trailing_zeros());
            self.target.release = Some(cx.cycle + half + 3 * self.pclk);
        }
    }

    /// What a target drives MISO with, if it sends.
    pub(super) fn ti_miso(&self) -> Drive {
        let target = &self.target;
        let drives = target.in_frame() || target.pulsed || target.release.is_some();
        if drives { target.miso } else { Drive::HighZ }
    }
}

impl Shifter<'_> {
    /// Have SCK and NSS pulse from `start`, which is now, before a frame that
    /// does not follow another. Returns when the frame starts, half a period
    /// before its first bit.
    pub(super) async fn ti_pulse(&self, start: u64) -> Result<u64, Disabled> {
        self.drive(self.pins.sck, true);
        self.drive(self.pins.nss, true);
        self.at(start + self.half).await?;
        self.drive(self.pins.sck, false);
        Ok(start + self.half)
    }

    /// Drive NSS for the bit that starts now, and return whether a frame
    /// follows its own.
    pub(super) fn ti_nss(&self, is_last: bool) -> bool {
        let follows = is_last && self.cx.regs(|regs| regs.ti_follows());
        self.drive(self.pins.nss, follows);
        follows
    }
}
