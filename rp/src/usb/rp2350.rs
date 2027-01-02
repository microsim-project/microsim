//! What the RP2350's controller has beside the RP2040's: RP2350 datasheet
//! section 12.7.2, whose section and table numbers are the ones here.
//!
//! The PHY is isolated after reset. Until firmware clears PHY_ISO of MAIN_CTRL
//! the controller is not on the bus, whatever else it is set up as, and no host
//! sees it. Meanwhile, and as long as PULLDOWN_EN of SIE_CTRL stays as after
//! reset, both lines are pulled down.
//!
//! The fixes that LINESTATE_TUNING enables are on after reset. With one
//! cleared, the controller is as the RP2040's. That goes for those which wake
//! the device by any signalling, have it read a buffer control register twice,
//! and keep a corrupted ACK from hanging it (erratum RP2040-E15). The model has
//! no error that DEV_RX_ERR_QUIESCE or SIE_RX_CHATTER_SE0_FIX would tell from
//! one without them.
//!
//! The endpoint's errors are those of a device: EP_TX_ERROR counts the INs
//! without a valid ACK, up to 3, and EP_RX_ERROR notes data with an error, and
//! with the wrong PID.
//!
//! Not modelled, and a fault:
//!
//! - DP and DM as GPIOs (USBPHY_AS_GPIO), and swapped (SWAP_DPDM) on the bus
//! - PHY_ISO set while the controller is on the bus
//! - the delays and longer timeouts of LINESTATE_TUNING, which are off after
//!   reset
//! - SM_STATE, and the watchdog of the device's state machine
// TODO: check on hardware: what RETRY_COUNT of NAK_POLL counts (the model: the
// NAKs to EPx since START_TRANS, up to 1023), whether a NAK that stops EPx sets
// NAK_REC too (the model: yes), whether EP_TX_ERROR starts again after an IN
// that has worked, as a host's count does (the model: no), whether a short
// packet sets TRANS_COMPLETE of a host (the model: only if it is empty or its
// buffer has LAST_BUFF, by table 1313) and BUFF_STATUS with an interrupt for
// every two buffers (the model: of a host, and not of a device), and whether
// signalling too short for a resume sets RESUME of SIE_STATUS (the model: yes).

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use super::buffers::Buffer;
use super::{
    ENDPOINT_ERROR, EP0_STOP_ON_SHORT_PACKET, LINESTATE_TUNING, NAK_POLL, RX_SHORT_PACKET, Usb,
};
use crate::Shared;
use crate::bus::Refused;
use crate::clocks::USB_HZ;

pub(super) const SOF_TIMESTAMP_RAW: u32 = 0x100;
pub(super) const SOF_TIMESTAMP_LAST: u32 = 0x104;
pub(super) const SM_STATE: u32 = 0x108;
pub(super) const EP_TX_ERROR: u32 = 0x10C;
pub(super) const EP_RX_ERROR: u32 = 0x110;
pub(super) const DEV_SM_WATCHDOG: u32 = 0x114;

// NAK_POLL (table 1320).
pub(super) const EPX_STOPPED_ON_NAK: u32 = 1 << 27;
pub(super) const STOP_EPX_ON_NAK: u32 = 1 << 26;
/// The most that RETRY_COUNT has, in its two fields.
const RETRIES: u32 = 0x3FF;

// USB_MUXING (table 1322).
pub(super) const SWAP_DPDM: u32 = 1 << 31;
pub(super) const USBPHY_AS_GPIO: u32 = 1 << 4;

// LINESTATE_TUNING (table 1327).
/// DEV_LS_WAKE_FIX.
pub(super) const WAKE_FIX: u32 = 1 << 7;
/// SIE_RX_BITSTUFF_FIX.
pub(super) const BITSTUFF_FIX: u32 = 1 << 4;
/// DEV_BUFF_CONTROL_DOUBLE_READ_FIX.
pub(super) const DOUBLE_READ_FIX: u32 = 1 << 3;
/// MULTI_HUB_FIX, LINESTATE_DELAY and RCV_DELAY.
const DELAYS: u32 = 7;
const TUNING: u32 = 0xFFF;
#[cfg(feature = "rp2350")]
pub(super) const TUNING_RESET: u32 = 0xF8;

/// The bits of an endpoint in EP_RX_ERROR, for endpoint 0 (table 1336).
pub(super) const EP_RX_TRANSACTION: u32 = 1 << 0;
pub(super) const EP_RX_SEQ: u32 = 1 << 1;
/// The most that a count of EP_TX_ERROR has (table 1335).
const TX_ERRORS: u32 = 3;

// DEV_SM_WATCHDOG (table 1337).
const FIRED: u32 = 1 << 20;
const ENABLE: u32 = 1 << 18;
/// RESET and LIMIT.
const WATCHDOG: u32 = 1 << 19 | 0x3_FFFF;

/// What only the RP2350's controller has.
#[derive(Clone)]
pub(super) struct Own {
    /// LINESTATE_TUNING.
    tuning: u32,
    /// EPX_STOPPED_ON_NAK.
    pub stopped_on_nak: bool,
    /// RETRY_COUNT.
    pub naks: u32,
    /// SOF_TIMESTAMP_LAST.
    pub frame_at: u32,
    tx_errors: u32,
    rx_errors: u32,
    watchdog: u32,
}

/// The counter of SOF_TIMESTAMP_RAW, "free-running" at 48 MHz, at `now`. The
/// model has it start with the simulation.
pub(super) fn timestamp(now: Time) -> u32 {
    let cycles = u128::from(now.as_ps()) * u128::from(USB_HZ) / 1_000_000_000_000;
    (cycles & 0x1F_FFFF) as u32
}

/// The bits of the RP2350's own registers that a write of 1 clears: see
/// [`Block::clears`](crate::bus::Block::clears).
pub(super) fn clears(offset: u32) -> u32 {
    match offset {
        NAK_POLL => EPX_STOPPED_ON_NAK,
        EP_TX_ERROR | EP_RX_ERROR => !0,
        DEV_SM_WATCHDOG => FIRED,
        _ => 0,
    }
}

impl Own {
    /// The state after reset, with LINESTATE_TUNING as `tuning`.
    pub fn new(tuning: u32) -> Own {
        Own {
            tuning,
            stopped_on_nak: false,
            naks: 0,
            frame_at: 0,
            tx_errors: 0,
            rx_errors: 0,
            watchdog: 0,
        }
    }

    /// Whether the chip has the fix `fix` of LINESTATE_TUNING, and it is
    /// enabled.
    pub fn fixes(&self, fix: u32) -> bool {
        self.tuning & fix != 0
    }

    /// EPX_STOPPED_ON_NAK and RETRY_COUNT of NAK_POLL.
    pub fn nak_status(&self) -> u32 {
        let stopped = if self.stopped_on_nak { EPX_STOPPED_ON_NAK } else { 0 };
        stopped | self.naks >> 6 << 28 | (self.naks & 0x3F) << 10
    }

    pub fn read(&self, offset: u32, cx: &BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            LINESTATE_TUNING => self.tuning,
            SOF_TIMESTAMP_RAW if !cx.shared::<Shared>().clocks.usb_runs(cx.time()) => {
                let what = "a read of SOF_TIMESTAMP_RAW without a clk_usb of 48 MHz";
                return Err(Refused::Unmodelled(what));
            }
            SOF_TIMESTAMP_RAW => timestamp(cx.time()),
            SOF_TIMESTAMP_LAST => self.frame_at,
            SM_STATE => {
                let what = "the state of the USB controller's modules (SM_STATE)";
                return Err(Refused::Unmodelled(what));
            }
            EP_TX_ERROR => self.tx_errors,
            EP_RX_ERROR => self.rx_errors,
            DEV_SM_WATCHDOG => self.watchdog,
            _ => return Err(Refused::NoModel),
        })
    }

    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        match offset {
            LINESTATE_TUNING if value & DELAYS != 0 => {
                let what = "the delays of the USB controller for hubs (MULTI_HUB_FIX, \
                            LINESTATE_DELAY, RCV_DELAY)";
                return Err(Refused::Unmodelled(what));
            }
            LINESTATE_TUNING => self.tuning = value & TUNING,
            // "Write to each field to reset the counter to 0."
            EP_TX_ERROR => {
                let written = (value | value >> 1) & 0x5555_5555;
                self.tx_errors &= !(written | written << 1);
            }
            EP_RX_ERROR => self.rx_errors &= !value,
            DEV_SM_WATCHDOG if value & ENABLE != 0 => {
                let what = "the watchdog of the USB device's state machine (DEV_SM_WATCHDOG)";
                return Err(Refused::Unmodelled(what));
            }
            DEV_SM_WATCHDOG => self.watchdog = value & WATCHDOG,
            // Read-only, as the registers that both chips have.
            SOF_TIMESTAMP_RAW | SOF_TIMESTAMP_LAST | SM_STATE => {}
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}

/// Nothing of this happens on the RP2040.
impl Usb {
    /// An IN to `endpoint` has had no valid ACK. The count is as a host's, "so
    /// software can detect if the host has probably halted the endpoint after
    /// three consecutive errors" (section 12.7.2.2.4).
    pub(super) fn error_tx(&mut self, endpoint: u8) {
        if !self.variant.is_rp2350 {
            return;
        }
        let shift = 2 * u32::from(endpoint);
        if self.own.tx_errors >> shift & TX_ERRORS != TX_ERRORS {
            self.own.tx_errors += 1 << shift;
        }
        self.status_set(ENDPOINT_ERROR);
    }

    /// Data to `endpoint` has had the error `error`, a bit of endpoint 0's in
    /// EP_RX_ERROR.
    pub(super) fn error_rx(&mut self, endpoint: u8, error: u32) {
        if self.variant.is_rp2350 {
            self.own.rx_errors |= error << (2 * u32::from(endpoint));
            self.status_set(ENDPOINT_ERROR);
        }
    }

    /// Less data has come than its buffer has room for.
    pub(super) fn short_packet(&mut self) {
        if self.variant.is_rp2350 {
            self.status_set(RX_SHORT_PACKET);
        }
    }

    /// Whether a short packet in `buffer` stops its endpoint of the device:
    /// "For EP0 this is controlled by SIE_CTRL.EP0_STOP_ON_SHORT_PACKET"
    /// (section 12.7.2.2.3).
    pub(super) fn stops_on_short(&self, buffer: &Buffer) -> bool {
        let of_ep0 = buffer.endpoint() == 0;
        self.variant.is_rp2350 && (!of_ep0 || self.sie_ctrl & EP0_STOP_ON_SHORT_PACKET != 0)
    }

    /// The device has answered EPx with a NAK. Returns whether that stops the
    /// transfer, by STOP_EPX_ON_NAK.
    pub(super) fn nak_stops(&mut self) -> bool {
        if !self.variant.is_rp2350 {
            return false;
        }
        self.own.naks = (self.own.naks + 1).min(RETRIES);
        let stops = self.nak_poll & STOP_EPX_ON_NAK != 0;
        self.own.stopped_on_nak |= stops;
        stops
    }
}
