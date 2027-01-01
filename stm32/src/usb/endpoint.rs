//! An endpoint of the USB: USB_CHEPnR, and what a transaction does to it.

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

/// The values of STATRX and STATTX (tables 741 and 744).
pub const DISABLED: u32 = 0b00;
pub const STALL: u32 = 0b01;
pub const NAK: u32 = 0b10;
pub const VALID: u32 = 0b11;

/// The bits that a write of 1 toggles.
const TOGGLES: u32 = DTOGRX | STATRX | DTOGTX | STATTX;
/// The bits that software sets as it writes them.
const PLAIN: u32 = UTYPE | EPKIND | EA;
/// LS_EP and DEVADDR, which only a host has a use for. Its other bits can only
/// be cleared, and NAK is the hardware's.
const HOST: u32 = 1 << 24 | 0x7F << 16;

/// Which way the data of a transaction goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    /// To the host.
    In,
    /// From the host.
    Out,
}

/// The bits of a direction.
struct Bits {
    valid: u32,
    toggle: u32,
    status: u32,
}

impl Way {
    const fn bits(self) -> Bits {
        match self {
            Way::In => Bits { valid: VTTX, toggle: DTOGTX, status: STATTX },
            Way::Out => Bits { valid: VTRX, toggle: DTOGRX, status: STATRX },
        }
    }

    fn other(self) -> Way {
        match self {
            Way::In => Way::Out,
            Way::Out => Way::In,
        }
    }
}

/// An endpoint.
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
        if value & HOST != 0 {
            return unmodelled("the host's bits of USB_CHEPnR");
        }
        if value >> 31 != 0 {
            return unmodelled(super::RESERVED);
        }
        let flags = (VTRX | VTTX) & value | SETUP;
        self.value = self.value & (flags | TOGGLES) ^ value & TOGGLES | value & PLAIN;
        self.flows &= self.is_double();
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
        let conflicts = self.toggle(Way::In) == self.toggle(Way::Out);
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
        usize::from(if is_double { self.toggle(way) } else { way == Way::Out })
    }

    /// A transaction of `way` has ended as it should.
    pub fn ended(&mut self, way: Way) {
        let bits = way.bits();
        self.value ^= bits.toggle;
        // "This bit is kept frozen while VTRX bit is at 1".
        if self.is_control() && way == Way::Out && !self.has_ended(way) {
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
        self.status_set(Way::In, NAK);
        self.status_set(Way::Out, NAK);
    }

    fn status_set(&mut self, way: Way, status: u32) {
        let bits = way.bits().status;
        self.value = self.value & !bits | status << bits.trailing_zeros();
    }
}
