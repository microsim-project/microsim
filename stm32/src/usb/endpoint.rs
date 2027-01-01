//! An endpoint of the USB, or a channel of the host: USB_CHEPnR, and what a
//! transaction does to it.

use microsim_core::PeripheralFault;

use super::{undefined, unmodelled};

// USB_CHEPnR, section 71.6.7.
pub const VTRX: u32 = 1 << 15;
pub const DTOGRX: u32 = 1 << 14;
pub const STATRX: u32 = 0b11 << 12;
pub const SETUP: u32 = 1 << 11;
pub const UTYPE: u32 = 0b11 << 9;
pub const EPKIND: u32 = 1 << 8;
pub const VTTX: u32 = 1 << 7;
pub const DTOGTX: u32 = 1 << 6;
pub const STATTX: u32 = 0b11 << 4;
pub const EA: u32 = 0b1111;

/// UTYPE's values (table 742).
pub const BULK: u32 = 0b00 << 9;
pub const CONTROL: u32 = 0b01 << 9;
pub const ISOCHRONOUS: u32 = 0b10 << 9;
pub const INTERRUPT: u32 = 0b11 << 9;

/// The values of STATRX and STATTX (tables 741 and 744).
pub const DISABLED: u32 = 0b00;
pub const STALL: u32 = 0b01;
pub const NAK: u32 = 0b10;
pub const VALID: u32 = 0b11;

/// The bits that a write of 1 toggles.
const TOGGLES: u32 = DTOGRX | STATRX | DTOGTX | STATTX;
/// The bits that software sets as it writes them.
const PLAIN: u32 = UTYPE | EPKIND | EA;

// What only a host has a use for.
pub const THREE_ERR_RX: u32 = 0b11 << 29;
pub const THREE_ERR_TX: u32 = 0b11 << 27;
pub const ERR_RX: u32 = 1 << 26;
pub const ERR_TX: u32 = 1 << 25;
pub const LS_EP: u32 = 1 << 24;
/// The device's last answer was a NAK. [`NAK`] is a status.
pub const NAKED: u32 = 1 << 23;
pub const DEVADDR: u32 = 0x7F << 16;

/// The bits that a write of 0 clears, and a write of 1 leaves.
const DEVICE_FLAGS: u32 = VTRX | VTTX;
const HOST_FLAGS: u32 = DEVICE_FLAGS | THREE_ERR_RX | THREE_ERR_TX | ERR_RX | ERR_TX | NAKED;

/// Which way the data of a transaction goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    /// From the USB: the IN of a device, or the OUT and SETUP of a host.
    Tx,
    /// To the USB: the OUT and SETUP of a device, or the IN of a host.
    Rx,
}

/// What goes wrong with a transaction of a host, as THREE_ERR_TX and
/// THREE_ERR_RX have it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    Timeout = 0b01,
    /// An error that the CRC finds.
    Data = 0b10,
    Protocol = 0b11,
}

/// The bits of a direction.
struct Bits {
    valid: u32,
    toggle: u32,
    status: u32,
    error: u32,
    three_errors: u32,
}

impl Way {
    const fn bits(self) -> Bits {
        match self {
            Way::Tx => Bits {
                valid: VTTX,
                toggle: DTOGTX,
                status: STATTX,
                error: ERR_TX,
                three_errors: THREE_ERR_TX,
            },
            Way::Rx => Bits {
                valid: VTRX,
                toggle: DTOGRX,
                status: STATRX,
                error: ERR_RX,
                three_errors: THREE_ERR_RX,
            },
        }
    }

    fn other(self) -> Way {
        match self {
            Way::Tx => Way::Rx,
            Way::Rx => Way::Tx,
        }
    }
}

/// An endpoint, or a channel of the host.
#[derive(Clone, Copy, Debug, Default)]
pub struct Endpoint {
    /// USB_CHEPnR.
    pub value: u32,
    /// The flow control of a double-buffered endpoint is on, which starts with
    /// "the end of the first transaction occurring after having set DBL_BUF"
    /// (section 71.5.3).
    flows: bool,
}

impl Endpoint {
    /// Take a write of USB_CHEPnR.
    pub fn write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & (LS_EP | DEVADDR) != 0 {
            return unmodelled("the host's bits of USB_CHEPnR");
        }
        self.write_bits(value, DEVICE_FLAGS, PLAIN)?;
        self.flows &= self.is_double();
        Ok(())
    }

    /// Take a write of USB_CHEPnR in host mode.
    pub fn channel_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & LS_EP != 0 {
            return unmodelled("a low-speed device behind a hub (USB_CHEPnR LS_EP)");
        }
        let was_disabled = [Way::Tx, Way::Rx].map(|way| self.status(way) == DISABLED);
        self.write_bits(value, HOST_FLAGS, PLAIN | DEVADDR | SETUP)?;
        // "This bit changes its value only for control endpoints."
        if !self.is_control() {
            self.value &= !SETUP;
        }
        // Firmware fills both buffers before it enables a channel again, with
        // the toggles as the last transfer left them, as ST's HAL does.
        // TODO: measure on hardware that the flow control starts anew.
        let starts = [Way::Tx, Way::Rx].map(|way| self.status(way) == VALID);
        let is_anew = was_disabled[0] && starts[0] || was_disabled[1] && starts[1];
        self.flows &= self.is_double() && !is_anew;
        Ok(())
    }

    /// Take a write in which a 0 clears `flags`, and which sets `plain`.
    fn write_bits(&mut self, value: u32, flags: u32, plain: u32) -> Result<(), PeripheralFault> {
        if value >> 31 != 0 {
            return unmodelled(super::RESERVED);
        }
        let stays = flags & value | SETUP & !plain | TOGGLES;
        self.value = self.value & stays ^ value & TOGGLES | value & plain;
        Ok(())
    }

    /// A reset of the USB clears all "except the VTRX and VTTX bits" (section
    /// 71.6.7).
    pub fn reset(&mut self) {
        *self = Endpoint { value: self.value & (VTRX | VTTX), flows: false };
    }

    pub fn number(self) -> u32 {
        self.value & EA
    }

    pub fn is_control(self) -> bool {
        self.value & UTYPE == CONTROL
    }

    pub fn is_isochronous(self) -> bool {
        self.value & UTYPE == ISOCHRONOUS
    }

    /// Whether it is a double-buffered bulk endpoint, by DBL_BUF.
    pub fn is_double(self) -> bool {
        self.value & (UTYPE | EPKIND) == BULK | EPKIND
    }

    /// Whether it takes only the data of a status stage, by STATUS_OUT.
    pub fn is_status_out(self) -> bool {
        self.value & (UTYPE | EPKIND) == CONTROL | EPKIND
    }

    /// STATRX or STATTX.
    pub fn status(self, way: Way) -> u32 {
        let status = way.bits().status;
        (self.value & status) >> status.trailing_zeros()
    }

    /// Whether the data goes as DATA1, or is to.
    pub fn toggle(self, way: Way) -> bool {
        self.value & way.bits().toggle != 0
    }

    /// Whether a transaction of `way` has ended that firmware has yet to clear.
    pub fn has_ended(self, way: Way) -> bool {
        self.value & way.bits().valid != 0
    }

    /// The status that a token of `way` finds, once the endpoint is known to be
    /// enabled for it.
    pub fn answer(self, way: Way) -> Result<u32, PeripheralFault> {
        let status = self.status(way);
        let is_single = self.is_isochronous() && self.value & EPKIND != 0;
        let is_paired = self.is_double() || self.is_isochronous() && !is_single;
        if is_paired && self.status(way.other()) != DISABLED {
            return undefined("a double-buffered endpoint of the USB enabled in both directions");
        }
        if self.is_isochronous() && status != VALID {
            return undefined("an isochronous endpoint of the USB in the status STALL or NAK");
        }
        let conflicts = self.toggle(Way::Tx) == self.toggle(Way::Rx);
        Ok(if self.flows && status == VALID && conflicts { NAK } else { status })
    }

    /// Which of its two buffer descriptors a transaction of `way` uses: 0 for
    /// USB_CHEP_TXRXBD_n, or 1 for USB_CHEP_RXTXBD_n.
    ///
    /// A double buffer starts with the first, whatever its direction: "the
    /// relationship between the buffer flag value and the used packet buffer is
    /// the same in both cases" (section 71.5.3). Tables 735 to 738 have a
    /// reception start with the second. The same USB in the STM32F303 starts
    /// with the first (RM0316 rev 10 table 180 and section 32.6.2), and both
    /// ST's HAL and TinyUSB read the packets so.
    // TODO: measure that on hardware.
    pub fn descriptor(self, way: Way) -> usize {
        let is_double = self.is_double() || self.is_isochronous() && self.value & EPKIND == 0;
        usize::from(if is_double { self.toggle(way) } else { way == Way::Rx })
    }

    /// A transaction of `way` has ended as it should.
    pub fn ended(&mut self, way: Way) {
        let bits = way.bits();
        self.value ^= bits.toggle;
        // "This bit is kept frozen while VTRX bit is at 1".
        if self.is_control() && way == Way::Rx && !self.has_ended(way) {
            self.value &= !SETUP;
        }
        self.value |= bits.valid;
        if !self.is_isochronous() && !self.flows {
            self.status_set(way, NAK);
        }
        self.flows = self.is_double();
    }

    /// It has taken the request of a SETUP.
    ///
    /// The SETUP PID sets DTOGTX and clears DTOGRX, which then toggles as the
    /// data gets its ACK, so that the next data is expected as DATA1.
    pub fn set_up(&mut self) {
        self.value |= DTOGTX | DTOGRX | SETUP | VTRX;
        self.status_set(Way::Tx, NAK);
        self.status_set(Way::Rx, NAK);
    }

    // ---- a channel of the host ----

    /// DEVADDR and EA: what the channel talks to.
    pub fn target(self) -> (u8, u8) {
        ((self.value >> DEVADDR.trailing_zeros()) as u8 & 0x7F, self.number() as u8)
    }

    /// Whether the next transaction that transmits is a SETUP.
    pub fn is_setup(self) -> bool {
        self.value & SETUP != 0
    }

    /// Whether the host serves the channel once in each frame.
    pub fn is_periodic(self) -> bool {
        matches!(self.value & UTYPE, ISOCHRONOUS | INTERRUPT)
    }

    /// The device has acknowledged a transaction of `way`, or an isochronous
    /// one is over.
    ///
    /// A double-buffered channel stays enabled, and any other is disabled
    /// (section 71.6.7).
    pub fn channel_ended(&mut self, way: Way) {
        let bits = way.bits();
        if self.is_setup() && way == Way::Tx {
            self.value = self.value & !SETUP | DTOGTX | DTOGRX;
        } else {
            self.value ^= bits.toggle;
        }
        self.value |= bits.valid;
        self.flows = self.is_double();
        if !self.is_double() {
            self.status_set(way, DISABLED);
        }
    }

    /// The device has answered a transaction of `way` with `answer`, [`NAK`] or
    /// [`STALL`].
    pub fn channel_refused(&mut self, way: Way, answer: u32) {
        self.value |= way.bits().valid | if answer == NAK { NAKED } else { 0 };
        self.status_set(way, answer);
    }

    /// A transaction of `way` has failed, as the third in a row or later if
    /// `is_third`. The host tries again, but for an isochronous one.
    pub fn channel_failed(&mut self, way: Way, failure: Failure, is_third: bool) {
        let bits = way.bits();
        self.value |= bits.valid | bits.error;
        if self.is_isochronous() {
            self.status_set(way, DISABLED);
        } else if is_third {
            let code = (failure as u32) << bits.three_errors.trailing_zeros();
            self.value = self.value & !bits.three_errors | code;
        }
    }

    /// At the start of a frame, "NAK state is moved to VALID by hardware".
    pub fn channel_retry(&mut self) {
        for way in [Way::Tx, Way::Rx] {
            if self.status(way) == NAK {
                self.status_set(way, VALID);
            }
        }
    }

    fn status_set(&mut self, way: Way, status: u32) {
        let bits = way.bits().status;
        self.value = self.value & !bits | status << bits.trailing_zeros();
    }
}
