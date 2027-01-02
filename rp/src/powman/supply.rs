//! The registers of the core voltage regulator and of the brown-out detector:
//! RP2350 datasheet sections 6.3 and 7.6.2.
//!
//! The regulator holds its output at 1.1 V. Firmware that has unlocked it can
//! let go of the output, where the board has another supply for DVDD. As the
//! switched core goes off and comes back, the regulator and the detector take
//! the settings that VREG_LP_ENTRY, VREG_LP_EXIT, BOD_LP_ENTRY and BOD_LP_EXIT
//! have for them, unless SEQ_CFG says otherwise. The detector itself is in
//! [`crate::brown_out`].
//!
//! Not modelled, and faults: another output voltage, as the datasheet does not
//! say how long the output takes to get there, letting go of the output that
//! DVDD is on, the start of the regulator once it has let go, its reset by
//! RST_N, its low-power mode with DVDD on another supply, which the datasheet
//! warns of, the isolation of the two and a reserved VSEL of the detector. The
//! load and the temperature have no effect.
// TODO: check on hardware that STARTUP stays set as section 6.3.4 says, and
// whether the low-power mode needs UNLOCK, as the Pico SDK has it.

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;

use crate::brown_out::{self, Detector};
use crate::regulator::Output;

pub(super) const FIRST: u32 = VREG_CTRL;
pub(super) const LAST: u32 = BOD_LP_EXIT;
pub(super) const VREG_CTRL: u32 = 0x04;
pub(super) const VREG_STS: u32 = 0x08;
pub(super) const VREG: u32 = 0x0C;
pub(super) const VREG_LP_ENTRY: u32 = 0x10;
pub(super) const VREG_LP_EXIT: u32 = 0x14;
pub(super) const BOD_CTRL: u32 = 0x18;
pub(super) const BOD: u32 = 0x1C;
pub(super) const BOD_LP_ENTRY: u32 = 0x20;
pub(super) const BOD_LP_EXIT: u32 = 0x24;

/// Of VREG_CTRL (table 511).
const RST_N: u32 = 1 << 15;
const UNLOCK: u32 = 1 << 13;
const ISOLATE: u32 = 1 << 12;
const DISABLE_VOLTAGE_LIMIT: u32 = 1 << 8;
const HT_TH: u32 = 7 << 4;
pub(super) const VREG_CTRL_RESET: u32 = RST_N | 5 << 4;

/// Of VREG_STS (table 512).
const VOUT_OK: u32 = 1 << 4;
const STARTUP: u32 = 1 << 0;

/// Of VREG, VREG_LP_ENTRY and VREG_LP_EXIT (tables 513 to 515).
const VSEL: u32 = 0x1F << 4;
const MODE: u32 = 1 << 2;
const HIZ: u32 = 1 << 1;
/// 1.10 V.
pub(super) const VREG_RESET: u32 = 0x0B << 4;
pub(super) const VREG_LP_ENTRY_RESET: u32 = VREG_RESET | MODE;

/// The highest VSEL of BOD that is not reserved (table 517): 1.204 V.
const BOD_VSEL_LAST: u32 = 0x11 << 4;
/// Table 518: BOD's after reset, without EN.
pub(super) const BOD_LP_ENTRY_RESET: u32 = brown_out::RP2350.reset & !brown_out::EN;

const OFF: &str = "turning off the regulator that DVDD is on";

pub(super) struct Supply {
    output: Output,
    pub(super) detector: Detector,
    ctrl: u32,
    vreg: u32,
    /// The regulator has had no change of its settings since it started.
    starting: bool,
    /// VREG_OUTPUT_LOW of INTR.
    pub(super) fell: bool,
    /// VREG_LP_ENTRY and VREG_LP_EXIT, and BOD's.
    vreg_lp: [u32; 2],
    bod_lp: [u32; 2],
}

impl Supply {
    /// As after power-on.
    pub(super) fn new(output: Output, detector: Detector) -> Supply {
        Supply {
            output,
            detector,
            ctrl: VREG_CTRL_RESET,
            vreg: VREG_RESET,
            starting: true,
            fell: false,
            vreg_lp: [VREG_LP_ENTRY_RESET, VREG_RESET],
            bod_lp: [BOD_LP_ENTRY_RESET, brown_out::RP2350.reset],
        }
    }

    /// The block is reset after `cause`: "The regulator's operating mode
    /// defaults to Normal, at initial power up or after a reset event".
    pub(super) fn reset(&mut self, cause: Reset, cx: &mut BusCx) {
        let mut detector = self.detector.clone();
        detector.reset(cause, cx.time());
        *self = Supply::new(self.output, detector);
        self.drive(cx);
    }

    fn drive(&self, cx: &mut BusCx) {
        if let Some(driver) = self.output.driver {
            cx.drive(driver, if self.vreg & HIZ == 0 { Drive::High } else { Drive::HighZ });
        }
    }

    pub(super) fn read(&self, offset: u32) -> u32 {
        match offset {
            VREG_CTRL => self.ctrl,
            // "VOUT_OK will also go low if the regulator is placed in
            // high-impedance mode."
            VREG_STS => {
                let regulates = if self.vreg & HIZ == 0 { VOUT_OK } else { 0 };
                regulates | if self.starting { STARTUP } else { 0 }
            }
            VREG => self.vreg,
            VREG_LP_ENTRY => self.vreg_lp[0],
            VREG_LP_EXIT => self.vreg_lp[1],
            BOD => self.detector.read(),
            BOD_LP_ENTRY => self.bod_lp[0],
            BOD_LP_EXIT => self.bod_lp[1],
            _ => 0,
        }
    }

    pub(super) fn write(
        &mut self,
        offset: u32,
        bits: u32,
        cx: &mut BusCx,
    ) -> Result<(), &'static str> {
        match offset {
            VREG_CTRL if bits & RST_N == 0 => {
                return Err("a reset of the regulator by RST_N of VREG_CTRL");
            }
            VREG_CTRL if bits & ISOLATE != 0 => {
                return Err("the isolation of the regulator by VREG_CTRL");
            }
            VREG_CTRL => {
                let kept = self.ctrl & UNLOCK;
                self.ctrl = kept | bits & (RST_N | UNLOCK | DISABLE_VOLTAGE_LIMIT | HT_TH);
            }
            VREG_STS => return Err("a write to a read-only register"),
            // It "must first be unlocked".
            VREG if self.ctrl & UNLOCK == 0 => {}
            VREG => self.vreg_set(bits & (VSEL | HIZ), cx)?,
            VREG_LP_ENTRY | VREG_LP_EXIT => {
                let bits = bits & (VSEL | MODE | HIZ);
                self.vreg_check(bits)?;
                self.vreg_lp[usize::from(offset == VREG_LP_EXIT)] = bits;
            }
            BOD_CTRL if bits & ISOLATE != 0 => {
                return Err("the isolation of the brown-out detector by BOD_CTRL");
            }
            BOD_CTRL => {}
            _ => {
                let bits = bits & (VSEL | brown_out::EN);
                if bits & VSEL > BOD_VSEL_LAST {
                    return Err("a reserved threshold of the brown-out detector");
                }
                match offset {
                    BOD => self.detector.write(bits, cx.time()),
                    BOD_LP_ENTRY => self.bod_lp[0] = bits,
                    _ => self.bod_lp[1] = bits,
                }
            }
        }
        Ok(())
    }

    /// Whether the regulator can have the settings `bits`.
    fn vreg_check(&self, bits: u32) -> Result<(), &'static str> {
        match bits {
            _ if bits & VSEL != VREG_RESET => Err("another output voltage of the regulator"),
            _ if bits & HIZ != 0 && self.output.supplies_core => Err(OFF),
            _ => Ok(()),
        }
    }

    fn vreg_set(&mut self, bits: u32, cx: &mut BusCx) -> Result<(), &'static str> {
        self.vreg_check(bits)?;
        if bits == self.vreg {
            return Ok(());
        }
        if bits & HIZ == 0 {
            return Err("the start of the regulator once turned off");
        }
        (self.vreg, self.starting, self.fell) = (bits, false, true);
        self.drive(cx);
        Ok(())
    }

    /// The switched core goes off. The regulator takes its settings for that if
    /// `vreg`, and the detector if `bod`.
    pub(super) fn low_enter(
        &mut self,
        [vreg, bod]: [bool; 2],
        now: Time,
        cx: &mut BusCx,
    ) -> Result<(), &'static str> {
        let entry = self.vreg_lp[0];
        if vreg {
            if entry & (MODE | HIZ) == MODE {
                // "Don't put the regulator into low-power mode if DVDD is being
                // powered from an external supply."
                if !self.output.supplies_core {
                    return Err("the regulator's low-power mode with DVDD on another supply");
                }
                self.starting = false;
            } else {
                self.vreg_set(entry & !MODE, cx)?;
            }
        }
        if bod {
            self.detector.write(self.bod_lp[0], now);
        }
        Ok(())
    }

    /// The switched core is on again. The detector takes its settings for that
    /// if `bod`, and the regulator always.
    pub(super) fn low_exit(
        &mut self,
        bod: bool,
        now: Time,
        cx: &mut BusCx,
    ) -> Result<(), &'static str> {
        if self.vreg_lp[1] & (MODE | HIZ) == MODE {
            return Err(
                "a power-up that leaves the regulator in its low-power mode (VREG_LP_EXIT)",
            );
        }
        self.vreg_set(self.vreg_lp[1] & !MODE, cx)?;
        if bod {
            self.detector.write(self.bod_lp[1], now);
        }
        Ok(())
    }
}
