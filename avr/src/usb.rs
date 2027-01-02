//! The USB device controller of the ATmega16U4/32U4 and ATmega8U2/16U2/32U2.
//!
//! These are Atmel-7766J chapters 21 and 22, and Atmel-7799E chapters 20
//! and 21. The sections cited are Atmel-7766J's unless they say otherwise.
//!
//! The ATmega16U2's controller, of [`Kind::WithoutVbus`], has no VBUS pad
//! and so no UHWCON, USBSTA or USBINT, no low speed and no UEBCHX, and it
//! has REGCR, which disables the USB pads' regulator. Its UDCON has RSTCPU
//! at bit 2 (Atmel-7799E section 21.18.1). The rest is as on the ATmega32U4.
//!
//! Modelled: the general registers, UHWCON, USBCON, USBSTA and USBINT, with
//! the VBUS pad and its transition interrupt (section 21.11), the device's
//! general registers, UDCON, UDINT, UDIEN, UDADDR, UDFNUM and UDMFN, and
//! the endpoints at their registers, UENUM to UEINT, with the transfers of
//! control, bulk, interrupt and isochronous endpoints. Clearing USBE resets the
//! device (section 21.6.2), and while USBE is clear or FRZCLK set only the
//! registers of section 21.7.3 can be accessed.
//!
//! The device attaches to the bus with the pull-up on D+, or on D- at low
//! speed, which the ATmega32U4's LSM selects (section 21.8). UDCON's DETACH
//! switches it, and on the ATmega32U4 VBUS too (sections 21.11 and 22.2). It
//! pulls the line to the chip's VCC: the regulator of the USB pads, UVREGE or
//! REGDIS and the voltage at UCAP, is not modelled.
//!
//! [`bus`] hears the bus with the clock from the PLL: a reset, which disables
//! the endpoints and clears UDADDR, its end, start-of-frame packets, a suspend
//! and the end of a resume. It signals a remote wake-up on a suspended bus
//! (RMWKUP). At low speed there are no start-of-frame packets, and the clock
//! can come from the RC oscillator (section 21.4). Without that clock the
//! controller still takes signalling for WAKEUPI. With FRZCLK set the rest is
//! missed, as on the chip, and so it is in a sleep mode that stops the main
//! clock, where with FRZCLK clear WAKEUPI is missed too. With FRZCLK clear and
//! no usable clock, a host that signals is a fault while the chip is awake.
//!
//! With RSTCPU set, the end of a reset of the bus resets the chip but for this
//! controller. Section 21.6.1 has the controller "reset, but not disabled", and
//! section 22.4 has it follow "the same behavior than after a standard USB End
//! of Reset". So its registers stay as that leaves them. The PLL is reset with
//! the rest of the chip, so the controller has no clock until the firmware
//! starts the PLL again. The datasheets do not say so.
//!
//! Not modelled, and a fault when used: packets with an error, and so FNCERR,
//! and on the ATmega16U2 direct drive of D+ and D- and reading them (UPOE).
//!
//! The VBUS pad is read while OTGPADE enables it. Section 21.11 has the VBUS
//! bit follow the pad and VBUSTI "set each time the VBUS state changes". It
//! does not say what the bit reads while the pad is disabled. On an ATmega32U4
//! on a Pro Micro board it reads 0, and enabling the pad with VBUS present sets
//! VBUSTI too.
//! The pad's level is that of its net: the 1.4 V of "Session_valid" is not
//! modelled.

pub mod bus;
pub mod endpoints;

use std::ops::Bound;

use bus::Heard;
use endpoints::{Dpram, Endpoints};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::usb::Speed;

use crate::layout::{Layout, ModelledRegister};
use crate::{Shared, power, sleep};

// Data-space addresses, of the USB controller on the ATmega32U4. The
// ATmega328P has none.
pub const UHWCON: u16 = 0xD7;
pub const USBCON: u16 = 0xD8;
pub const USBSTA: u16 = 0xD9;
pub const USBINT: u16 = 0xDA;
pub const UDCON: u16 = 0xE0;
pub const UDINT: u16 = 0xE1;
pub const UDIEN: u16 = 0xE2;
pub const UDADDR: u16 = 0xE3;
pub const UDFNUML: u16 = 0xE4;
pub const UDFNUMH: u16 = 0xE5;
pub const UDMFN: u16 = 0xE6;
pub const UEINTX: u16 = 0xE8;
pub const UENUM: u16 = 0xE9;
pub const UERST: u16 = 0xEA;
pub const UECONX: u16 = 0xEB;
pub const UECFG0X: u16 = 0xEC;
pub const UECFG1X: u16 = 0xED;
pub const UESTA0X: u16 = 0xEE;
pub const UESTA1X: u16 = 0xEF;
pub const UEIENX: u16 = 0xF0;
pub const UEDATX: u16 = 0xF1;
pub const UEBCLX: u16 = 0xF2;
pub const UEBCHX: u16 = 0xF3;
pub const UEINT: u16 = 0xF4;
/// REGCR, which the ATmega32U4 does not have: the model knows it at the
/// ATmega16U2's address, Atmel-7799E section 20.10.3.
pub const REGCR: u16 = 0x63;

/// REGCR's REGDIS, which disables the regulator. Bits 7 to 1 are reserved.
const REGCR_REGDIS: u8 = 1;

/// UPOE, the direct drive of D+ and D-, which the ATmega32U4 does not have:
/// the model knows it at the ATmega16U2's address, Atmel-7799E section
/// 20.10.2.
pub const UPOE: u16 = 0xFB;

// Bits of UPOE, Atmel-7799E section 20.10.2: UPWE, the direct drive mode,
// and UPDRV, the levels it drives. Bits 3 and 2 are reserved, and DPI and
// DMI, bits 1 and 0, are read-only.
const UPOE_UPWE: u8 = 0b11 << 6;
const UPOE_UPDRV: u8 = 0b11 << 4;
const UPOE_DPI_DMI: u8 = 0b11;
/// UPWE of table 20-2's "Direct drive of DP/DM (UPDRV[1:0] values)". 00
/// disables direct drive, and 01 and 11 are reserved.
const UPOE_UPWE_DIRECT: u8 = 0b10 << 6;
const STOPPED_UPOE: &str = "UPOE while the USB controller's clock is stopped (USBCON USBE, FRZCLK)";

/// UHWCON's UVREGE, the USB pad regulator enable, section 21.13.1. The
/// other bits are reserved.
const UHWCON_UVREGE: u8 = 1;

// Bits of USBCON, section 21.13.1. Bits 6 and 3 to 1 are reserved.
const USBCON_USBE: u8 = 1 << 7;
const USBCON_FRZCLK: u8 = 1 << 5;
const USBCON_OTGPADE: u8 = 1 << 4;
const USBCON_VBUSTE: u8 = 1;
const USBCON_BITS: u8 = USBCON_USBE | USBCON_FRZCLK | USBCON_OTGPADE | USBCON_VBUSTE;
/// USBCON after reset: FRZCLK set.
const USBCON_RESET: u8 = USBCON_FRZCLK;
/// USBCON's bits without a VBUS pad, Atmel-7799E section 20.10.1. Bits 6
/// and 4 to 0 are reserved.
const USBCON_BITS_WITHOUT_VBUS: u8 = USBCON_USBE | USBCON_FRZCLK;

// Bits of USBSTA, section 21.13.1: ID, which always reads 1, and VBUS.
const USBSTA_ID: u8 = 1 << 1;
const USBSTA_VBUS: u8 = 1;

/// USBINT's VBUSTI, section 21.13.1. The other bits are reserved.
const USBINT_VBUSTI: u8 = 1;

// Bits of UDCON, section 22.18.1. Bits 7 to 4 are reserved.
const UDCON_RSTCPU: u8 = 1 << 3;
const UDCON_LSM: u8 = 1 << 2;
const UDCON_RMWKUP: u8 = 1 << 1;
const UDCON_DETACH: u8 = 1;
const UDCON_BITS: u8 = UDCON_RSTCPU | UDCON_LSM | UDCON_RMWKUP | UDCON_DETACH;
/// UDCON's RSTCPU without a VBUS pad, Atmel-7799E section 21.18.1, where
/// bits 7 to 3 are reserved and there is no LSM.
const UDCON_RSTCPU_WITHOUT_VBUS: u8 = 1 << 2;
const UDCON_BITS_WITHOUT_VBUS: u8 = UDCON_RSTCPU_WITHOUT_VBUS | UDCON_RMWKUP | UDCON_DETACH;
/// UDCON after reset: DETACH set.
const UDCON_RESET: u8 = UDCON_DETACH;

/// The flags of UDINT and their enables in UDIEN, section 22.18.1: UPRSMI,
/// EORSMI, WAKEUPI, EORSTI, SOFI and SUSPI. Bits 7 and 1 are reserved.
const UDINT_FLAGS: u8 = 0b0111_1101;
const UDINT_UPRSMI: u8 = 1 << 6;
const UDINT_EORSMI: u8 = 1 << 5;
const UDINT_WAKEUPI: u8 = 1 << 4;
const UDINT_EORSTI: u8 = 1 << 3;
const UDINT_SOFI: u8 = 1 << 2;
const UDINT_SUSPI: u8 = 1;

/// UDADDR's ADDEN, the address enable, section 22.18.1. Bits 6 to 0 are
/// UADD, the address.
const UDADDR_ADDEN: u8 = 1 << 7;

/// The registers the model implements, sections 21.13.1, 22.18.1 and
/// 22.18.2.
pub const REGISTERS: [ModelledRegister; 23] = [
    ModelledRegister { name: "UHWCON", bytes: &[UHWCON], reset: Some(0) },
    ModelledRegister { name: "USBCON", bytes: &[USBCON], reset: Some(USBCON_RESET as u32) },
    ModelledRegister { name: "USBSTA", bytes: &[USBSTA], reset: Some(USBSTA_ID as u32) },
    ModelledRegister { name: "USBINT", bytes: &[USBINT], reset: Some(0) },
    ModelledRegister { name: "UDCON", bytes: &[UDCON], reset: Some(UDCON_RESET as u32) },
    ModelledRegister { name: "UDINT", bytes: &[UDINT], reset: Some(0) },
    ModelledRegister { name: "UDIEN", bytes: &[UDIEN], reset: Some(0) },
    ModelledRegister { name: "UDADDR", bytes: &[UDADDR], reset: Some(0) },
    ModelledRegister { name: "UDFNUM", bytes: &[UDFNUML, UDFNUMH], reset: Some(0) },
    ModelledRegister { name: "UDMFN", bytes: &[UDMFN], reset: Some(0) },
    ModelledRegister { name: "UEINTX", bytes: &[UEINTX], reset: Some(0) },
    ModelledRegister { name: "UENUM", bytes: &[UENUM], reset: Some(0) },
    ModelledRegister { name: "UERST", bytes: &[UERST], reset: Some(0) },
    ModelledRegister { name: "UECONX", bytes: &[UECONX], reset: Some(0) },
    ModelledRegister { name: "UECFG0X", bytes: &[UECFG0X], reset: Some(0) },
    ModelledRegister { name: "UECFG1X", bytes: &[UECFG1X], reset: Some(0) },
    ModelledRegister { name: "UESTA0X", bytes: &[UESTA0X], reset: Some(0) },
    ModelledRegister { name: "UESTA1X", bytes: &[UESTA1X], reset: Some(0) },
    ModelledRegister { name: "UEIENX", bytes: &[UEIENX], reset: Some(0) },
    ModelledRegister { name: "UEDATX", bytes: &[UEDATX], reset: Some(0) },
    ModelledRegister { name: "UEBCLX", bytes: &[UEBCLX], reset: Some(0) },
    ModelledRegister { name: "UEBCHX", bytes: &[UEBCHX], reset: Some(0) },
    ModelledRegister { name: "UEINT", bytes: &[UEINT], reset: Some(0) },
];

/// The registers of a controller of [`Kind::WithoutVbus`], Atmel-7799E
/// sections 20.10 and 21.18. UPOE's DPI and DMI read the pins, so it has no
/// reset value of its own.
pub const REGISTERS_WITHOUT_VBUS: [ModelledRegister; 21] = [
    ModelledRegister { name: "REGCR", bytes: &[REGCR], reset: Some(0) },
    ModelledRegister { name: "USBCON", bytes: &[USBCON], reset: Some(USBCON_RESET as u32) },
    ModelledRegister { name: "UDCON", bytes: &[UDCON], reset: Some(UDCON_RESET as u32) },
    ModelledRegister { name: "UDINT", bytes: &[UDINT], reset: Some(0) },
    ModelledRegister { name: "UDIEN", bytes: &[UDIEN], reset: Some(0) },
    ModelledRegister { name: "UDADDR", bytes: &[UDADDR], reset: Some(0) },
    ModelledRegister { name: "UDFNUM", bytes: &[UDFNUML, UDFNUMH], reset: Some(0) },
    ModelledRegister { name: "UDMFN", bytes: &[UDMFN], reset: Some(0) },
    ModelledRegister { name: "UEINTX", bytes: &[UEINTX], reset: Some(0) },
    ModelledRegister { name: "UENUM", bytes: &[UENUM], reset: Some(0) },
    ModelledRegister { name: "UERST", bytes: &[UERST], reset: Some(0) },
    ModelledRegister { name: "UECONX", bytes: &[UECONX], reset: Some(0) },
    ModelledRegister { name: "UECFG0X", bytes: &[UECFG0X], reset: Some(0) },
    ModelledRegister { name: "UECFG1X", bytes: &[UECFG1X], reset: Some(0) },
    ModelledRegister { name: "UESTA0X", bytes: &[UESTA0X], reset: Some(0) },
    ModelledRegister { name: "UESTA1X", bytes: &[UESTA1X], reset: Some(0) },
    ModelledRegister { name: "UEIENX", bytes: &[UEIENX], reset: Some(0) },
    ModelledRegister { name: "UEDATX", bytes: &[UEDATX], reset: Some(0) },
    ModelledRegister { name: "UEBCLX", bytes: &[UEBCLX], reset: Some(0) },
    ModelledRegister { name: "UEINT", bytes: &[UEINT], reset: Some(0) },
    ModelledRegister { name: "UPOE", bytes: &[UPOE], reset: None },
];

/// Which USB controller a chip has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The ATmega16U4/32U4's, with the VBUS pad.
    WithVbus,
    /// The ATmega8U2/16U2/32U2's, without one.
    WithoutVbus,
}

impl Kind {
    /// The registers of a controller of this kind.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Kind::WithVbus => &REGISTERS,
            Kind::WithoutVbus => &REGISTERS_WITHOUT_VBUS,
        }
    }

    /// The memory of a controller of this kind and its endpoints.
    pub fn dpram(self) -> Dpram {
        match self {
            Kind::WithVbus => Dpram::as_on_the_atmega32u4(),
            Kind::WithoutVbus => Dpram::as_on_the_atmega16u2(),
        }
    }

    fn usbcon_bits(self) -> u8 {
        match self {
            Kind::WithVbus => USBCON_BITS,
            Kind::WithoutVbus => USBCON_BITS_WITHOUT_VBUS,
        }
    }

    fn udcon_bits(self) -> u8 {
        match self {
            Kind::WithVbus => UDCON_BITS,
            Kind::WithoutVbus => UDCON_BITS_WITHOUT_VBUS,
        }
    }

    fn rstcpu(self) -> u8 {
        match self {
            Kind::WithVbus => UDCON_RSTCPU,
            Kind::WithoutVbus => UDCON_RSTCPU_WITHOUT_VBUS,
        }
    }

    /// How long SE0 lasts before the controller takes it for a reset: "a
    /// minimum duration of 2.5µs" (section 22.4), or "a minimal duration of
    /// 100μs" (Atmel-7799E section 21.4).
    pub fn reset_after(self) -> Time {
        match self {
            Kind::WithVbus => Time::from_ns(2500),
            Kind::WithoutVbus => Time::from_us(100),
        }
    }

    /// The flags of UDINT that can be cleared only while the controller has
    /// its clock.
    ///
    /// Atmel-7799E section 21.18.2 says so of all but WAKEUPI: "USB clocks must
    /// be enabled before". Atmel-7766J section 22.18.1 says so of UPRSMI and
    /// WAKEUPI. But the algorithm of its section 6.10.2 clears WAKEUPI before
    /// it enables the PLL, so the model allows that.
    fn clocked_flags(self) -> u8 {
        match self {
            Kind::WithVbus => UDINT_UPRSMI,
            Kind::WithoutVbus => UDINT_FLAGS & !UDINT_WAKEUPI,
        }
    }
}

/// The interrupt vector numbers of the controller on a device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    /// The USB General interrupt: VBUSTI and the flags of UDINT.
    pub general: u32,
    /// The USB Endpoint interrupt.
    pub endpoint: u32,
}

impl Vectors {
    /// The vectors on the ATmega32U4, table 9-1, counted from 0.
    #[cfg(test)]
    pub fn as_on_the_atmega32u4() -> Self {
        Vectors { general: 10, endpoint: 11 }
    }
}

// What accessing a register that needs the controller's clock faults with
// while the clock is stopped.
const STOPPED_UDADDR: &str =
    "UDADDR while the USB controller's clock is stopped (USBCON USBE, FRZCLK)";
const STOPPED_UDFNUM: &str =
    "UDFNUM while the USB controller's clock is stopped (USBCON USBE, FRZCLK)";
const STOPPED_UDMFN: &str =
    "UDMFN while the USB controller's clock is stopped (USBCON USBE, FRZCLK)";
const STOPPED_ENDPOINTS: &str =
    "UENUM to UEINT while the USB controller's clock is stopped (USBCON USBE, FRZCLK)";

// What selecting another endpoint is a finding of with FRZCLK set.
const FROZEN_UENUM: &str =
    "a write of UENUM that is lost, as the USB controller's clock is frozen (USBCON FRZCLK)";

// What writing a device register faults with while the device is in reset.
const DISABLED_UDCON: &str = "writing UDCON while the USB controller is disabled (USBCON USBE)";
const DISABLED_UDIEN: &str = "writing UDIEN while the USB controller is disabled (USBCON USBE)";

// What a remote wake-up faults with.
const REPEATED_WAKE_UP: &str = "a remote wake-up after one that was asked for without a suspend of \
                                the USB bus and is still set (UDCON RMWKUP)";
const STOPPED_WAKE_UP: &str = "a remote wake-up while the USB controller has no clock (UDCON \
                               RMWKUP, PLLCSR PLLE)";
const DETACHED_WAKE_UP: &str = "detaching the USB device before its remote wake-up has ended \
                                (UDCON RMWKUP, DETACH)";

const ATTACHED_SPEED: &str =
    "changing the speed of the USB device while it is attached (UDCON LSM, DETACH)";

const STOPPED_FLAG: &str = "clearing a flag of UDINT while the USB controller has no clock (USBCON \
                            FRZCLK, PLLCSR PLLE)";

/// What findings about the VBUS pad name it by.
const BY: &str = "the USB controller's VBUS pad";

/// The electrical characteristics of the pull-ups on D+ and D-.
///
/// The datasheets do not give its resistance. USB 2.0 section 7.1.5.1 has a
/// device pull its line up through 1.5 kΩ, within 5%.
pub(crate) const PULL_UP: Electrical = Electrical { pull_up: 1_500.0, ..Electrical::PLACEHOLDER };

/// The controller's pads, sections 2.2.8, 2.2.9 and 2.2.13.
#[derive(Clone, Copy, Debug)]
pub struct Pads {
    pub dp: NetId,
    pub dm: NetId,
    /// What pulls D+ up while a full-speed device is attached.
    pub dp_pull_up: DriverId,
    /// What pulls D- up while a low-speed device is attached.
    pub dm_pull_up: DriverId,
    /// The VBUS pad, where the chip and its package have it.
    pub vbus: Option<NetId>,
    /// Tells the controller's side of the bus, with a high level, that the
    /// device is attached.
    pub attached: DriverId,
    /// Asks that side for a remote wake-up, with a high level, until its end.
    pub wake_up: DriverId,
    /// Changes when that side has heard something.
    pub heard: NetId,
}

/// The lines of an idle bus, by their level.
struct Idle {
    high: NetId,
    low: NetId,
}

#[derive(Clone, Debug)]
pub struct Usb {
    kind: Kind,
    regcr: u8,
    uhwcon: u8,
    usbcon: u8,
    /// USBSTA's VBUS: the pad's level while OTGPADE enables it.
    vbus: bool,
    usbint: u8,
    /// The cycle at which VBUSTI was raised.
    vbusti_at: u64,
    udcon: u8,
    udint: u8,
    /// The flags of UDINT that were raised last, and the cycle of it.
    raised: (u8, u64),
    udien: u8,
    udaddr: u8,
    /// The frame number of the last start-of-frame packet.
    udfnum: u16,
    /// The bus is suspended, as far as the controller has heard.
    suspended: bool,
    /// RMWKUP was set while the bus was not suspended, and so does nothing.
    early: bool,
    /// `pads.wake_up` is high.
    asking: bool,
    /// The chip is in a sleep mode that stops the controller's clock.
    halted: bool,
    /// Since which cycle the endpoints request their interrupt.
    endpoints_request: Option<u64>,
    pads: Pads,
    /// The VBUS pad's level when last read while enabled, so that an unclear
    /// level is reported once.
    level: Option<Level>,
    /// While the device is attached: until when it has heard the bus.
    heard: Option<Time>,
    /// What the function is to stop the run with.
    fault: Option<PeripheralFault>,
    /// The function is to reset the chip, by RSTCPU.
    resets_chip: bool,
    /// The endpoints for after that reset, which leaves them as they are.
    kept: Option<Endpoints>,
    layout: Layout,
    vectors: Vectors,
}

impl Usb {
    /// The controller of `kind` as after reset, with its registers and
    /// vectors where a device has them, and its pads.
    pub fn placed(kind: Kind, layout: Layout, vectors: Vectors, pads: Pads) -> Self {
        Usb {
            kind,
            regcr: 0,
            uhwcon: 0,
            usbcon: USBCON_RESET,
            vbus: false,
            usbint: 0,
            vbusti_at: 0,
            udcon: UDCON_RESET,
            udint: 0,
            raised: (0, 0),
            udien: 0,
            udaddr: 0,
            udfnum: 0,
            suspended: false,
            early: false,
            asking: false,
            halted: false,
            endpoints_request: None,
            pads,
            level: None,
            heard: None,
            fault: None,
            resets_chip: false,
            kept: None,
            layout,
            vectors,
        }
    }

    /// Take up what the pads have done by `cx.cycle`.
    fn catch_up(&mut self, cx: &mut BusCx) {
        self.vbus_follow(cx);
        for heard in bus::take_heard(cx) {
            self.take_up(heard, cx);
        }
        self.endpoints_follow(cx);
        self.listen(cx);
        self.attachment_follow(cx);
        self.wake_up_follow(cx);
        let enabled = self.udaddr & UDADDR_ADDEN != 0;
        let address = if enabled { self.udaddr & !UDADDR_ADDEN } else { 0 };
        bus::set(cx, self.clocked() && !self.halted, self.speed(), address);
    }

    /// Take up at `cx.cycle` the flags that transactions have raised.
    fn endpoints_follow(&mut self, cx: &mut BusCx) {
        if cx.shared::<Shared>().usb_endpoints.has_unseen() {
            let cycle = cx.cycle;
            cx.shared_mut::<Shared>().usb_endpoints.see(cycle);
        }
        let requested = cx.shared::<Shared>().usb_endpoints.requested_at();
        // Another flag that is raised does not take the request back.
        let since = |at: u64| self.endpoints_request.map_or(at, |before| before.min(at));
        self.endpoints_request = requested.map(since);
    }

    /// Raise a flag of UDINT at `cycle`.
    fn raise(&mut self, flag: u8, cycle: u64) {
        if self.udint & flag == 0 {
            let same = if self.raised.1 == cycle { self.raised.0 } else { 0 };
            self.raised = (same | flag, cycle);
            self.udint |= flag;
        }
    }

    /// Take up at `cx.cycle` what the controller has heard on the bus. One that
    /// was heard before the device was detached is lost.
    fn take_up(&mut self, heard: Heard, cx: &mut BusCx) {
        let cycle = cx.cycle;
        if !self.attached() {
            return;
        }
        match heard {
            // Section 22.7: UADD "contains the default address 00h after a
            // power-up or USB reset", and ADDEN is cleared "when an USB reset
            // is received".
            Heard::Reset => {
                self.udaddr = 0;
                cx.shared_mut::<Shared>().usb_endpoints.bus_reset(cycle);
            }
            Heard::EndOfReset => {
                self.raise(UDINT_EORSTI, cycle);
                self.resets_chip |= self.udcon & self.kind.rstcpu() != 0;
            }
            Heard::StartOfFrame(frame) => {
                self.udfnum = frame;
                self.raise(UDINT_SOFI, cycle);
            }
            // Section 22.8: "When the SUSPI interrupt is triggered, if the
            // WAKEUPI interrupt bit was already set, it is cleared by
            // hardware."
            Heard::Suspend => {
                self.udint &= !UDINT_WAKEUPI;
                self.raise(UDINT_SUSPI, cycle);
                self.suspended = true;
            }
            // Section 22.10: "When the controller starts to send the "upstream
            // resume", the UPRSMI interrupt is triggered", and "SUSPI is
            // cleared by hardware". Atmel-7799E section 21.10 says the same,
            // but its section 21.18.2 has UPRSMI set when the controller "has
            // successfully sent the Upstream Resume sequence". An ATmega32U4 on
            // a Pro Micro board sets it at the start.
            Heard::WakeUp => {
                self.raise(UDINT_UPRSMI, cycle);
                self.udint &= !UDINT_SUSPI;
            }
            // Section 22.10: "RMWKUP is cleared by hardware at the end of the
            // "upstream resume"". Atmel-7799E section 21.10 says the same, but
            // its section 21.18.1 has the bit "immediately cleared by
            // hardware". An ATmega32U4 on a Pro Micro board clears it 4.36 ms
            // after it sets UPRSMI.
            Heard::EndOfWakeUp => self.udcon &= !UDCON_RMWKUP,
            Heard::EndOfResume => self.raise(UDINT_EORSMI, cycle),
        }
    }

    /// Whether the device is attached to the bus. Section 22.2: the pull-up
    /// "will be activated as soon as the DETACH bit is cleared and VBUS is
    /// present", and section 21.11: "The USB peripheral cannot attach to the
    /// bus while VBUS bit is not set." Without a VBUS pad it is "as soon as the
    /// DETACH bit is cleared" (Atmel-7799E section 21.2).
    ///
    /// The datasheet does not say what disabling the VBUS pad does to a device
    /// that has attached. An ATmega32U4 on a Pro Micro board stays attached
    /// with OTGPADE clear for 1 ms, as Arduino's core has it before a remote
    /// wake-up.
    fn attached(&self) -> bool {
        let pad_is_off = self.usbcon & USBCON_OTGPADE == 0;
        let has_vbus = self.vbus || pad_is_off && self.heard.is_some();
        self.udcon & UDCON_DETACH == 0 && (has_vbus || self.kind == Kind::WithoutVbus)
    }

    /// The speed that LSM selects. Section 21.8: it "allows to select an
    /// internal pull up on D- (Low Speed mode) or D+ (Full Speed mode) data
    /// lines."
    fn speed(&self) -> Speed {
        match self.kind {
            Kind::WithVbus if self.udcon & UDCON_LSM != 0 => Speed::Low,
            Kind::WithVbus | Kind::WithoutVbus => Speed::Full,
        }
    }

    /// Which line the bus idles with high and which with low: the one that the
    /// device pulls up, and the other.
    fn idle_levels(&self) -> Idle {
        let Pads { dp, dm, .. } = self.pads;
        match self.speed() {
            Speed::Full | Speed::High => Idle { high: dp, low: dm },
            Speed::Low => Idle { high: dm, low: dp },
        }
    }

    /// Pull D+ or D- up from `cx.cycle` on while the device is attached.
    fn attachment_follow(&mut self, cx: &mut BusCx) {
        let attached = self.attached();
        if attached != self.heard.is_some() {
            self.heard = attached.then(|| cx.time());
            self.drive(attached, cx);
        }
        if !attached {
            self.suspended = false;
            if self.wakes_host() {
                self.fault = Some(PeripheralFault::Undefined { what: DETACHED_WAKE_UP });
            }
        }
    }

    /// Whether RMWKUP asks for a remote wake-up that is yet to end.
    fn wakes_host(&self) -> bool {
        self.udcon & UDCON_RMWKUP != 0 && !self.early
    }

    /// Ask for a remote wake-up at `cx.cycle` while RMWKUP does and the
    /// controller has its clock.
    fn wake_up_follow(&mut self, cx: &mut BusCx) {
        let asks = self.wakes_host() && self.clocked() && !self.halted;
        if asks != self.asking {
            self.asking = asks;
            cx.drive(self.pads.wake_up, if asks { Drive::High } else { Drive::Low });
        }
    }

    fn drive(&self, attached: bool, cx: &mut BusCx) {
        let pull = |on| if on { Drive::PullUp } else { Drive::HighZ };
        cx.drive(self.pads.dp_pull_up, pull(attached && self.speed() == Speed::Full));
        cx.drive(self.pads.dm_pull_up, pull(attached && self.speed() == Speed::Low));
        cx.drive(self.pads.attached, if attached { Drive::High } else { Drive::Low });
    }

    /// Hear what the bus has done by `cx.cycle` while the device is attached,
    /// which needs no clock. Section 22.8: "the WAKEUPI interrupt is triggered
    /// as soon as there are non-idle patterns on the data lines", also "if the
    /// controller is not in the "suspend" mode", and "if the SUSPI interrupt
    /// bit was already set, it is cleared by hardware".
    ///
    /// Section 22.18.1 has WAKEUPI set by a signal "from the lines (not by an
    /// upstream resume)". An ATmega32U4 on a Pro Micro board sets it by its own
    /// too, together with UPRSMI.
    ///
    /// That chip hears nothing in power-down mode with FRZCLK clear, whether or
    /// not the PLL is on. The host's resume does not wake it then, and once
    /// something else does, WAKEUPI is clear. With FRZCLK set the resume wakes
    /// it. The model has the same in the other modes that stop the main clock.
    fn listen(&mut self, cx: &BusCx) {
        let Some(heard) = self.heard else { return };
        let now = cx.time();
        self.heard = Some(now);
        if self.halted && self.clocked() {
            return;
        }
        let went = |net, level| {
            let since = (Bound::Excluded(heard), Bound::Included(now));
            cx.nets.changes_in(net, since).any(|change| change.to == level)
        };
        let idle = self.idle_levels();
        if went(idle.high, Level::Low) || went(idle.low, Level::High) {
            self.suspended = false;
            if self.wakes_host() && !self.clocked() {
                self.fault = Some(bus::PREEMPTED);
            }
            self.raise(UDINT_WAKEUPI, cx.cycle);
            self.udint &= !UDINT_SUSPI;
            let missing = cx.shared::<Shared>().usb.missing_clock();
            if let Some(fault) = missing.filter(|_| !self.halted) {
                self.fault = Some(fault);
            }
        }
    }

    /// Take up the VBUS pad's level at `cx.cycle`: USBSTA's VBUS follows it
    /// while OTGPADE is set, and VBUSTI is raised as VBUS changes (section
    /// 21.11). A pad that floats, or whose level nobody knows, reads as low
    /// and is a finding.
    fn vbus_follow(&mut self, cx: &mut BusCx) {
        let enabled = self.usbcon & USBCON_OTGPADE != 0;
        let vbus = match self.pads.vbus.filter(|_| enabled) {
            Some(net) => {
                let time = cx.clock.time_of_edge(cx.cycle);
                let level = cx.nets.level_at(net, time);
                if self.level != Some(level)
                    && let Some(finding) = Finding::unclear_input(level, net, time, BY)
                {
                    cx.report(finding);
                }
                self.level = Some(level);
                level == Level::High
            }
            None => {
                self.level = None;
                false
            }
        };
        if vbus != self.vbus {
            self.vbus = vbus;
            if self.usbint & USBINT_VBUSTI == 0 {
                self.vbusti_at = cx.cycle;
            }
            self.usbint |= USBINT_VBUSTI;
        }
    }

    /// Whether the controller's clock inputs run: USBE set and FRZCLK clear
    /// (section 21.13.1).
    fn clocked(&self) -> bool {
        self.usbcon & (USBCON_USBE | USBCON_FRZCLK) == USBCON_USBE
    }

    /// Fault with `what` where a register is accessed while the
    /// controller's clock inputs are stopped. Section 21.7.3: with FRZCLK set
    /// "it is still possible to access to the following registers: USBCON,
    /// USBSTA, USBINT, UDCON (detach, ..), UDINT, UDIEN". Clearing USBE
    /// disables "the USB controller clock inputs" too (section 21.13.1).
    fn needs_clock(&self, what: &'static str) -> Result<(), PeripheralFault> {
        if self.clocked() { Ok(()) } else { Err(PeripheralFault::Undefined { what }) }
    }

    /// Fault where an endpoint's register is read while USBE holds the
    /// controller in reset.
    fn needs_enabled(&self) -> Result<(), PeripheralFault> {
        if self.usbcon & USBCON_USBE != 0 { Ok(()) } else { self.needs_clock(STOPPED_ENDPOINTS) }
    }

    /// Whether FRZCLK keeps UENUM from taking a write of `value`.
    ///
    /// Section 21.7.3 leaves UENUM out of the registers that are accessible
    /// then. An ATmega32U4 on a Pro Micro board ignores the write, also once
    /// the clock runs again. That is a finding, unless the endpoint is the
    /// selected one.
    fn uenum_is_frozen(&self, value: u8, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.needs_enabled()?;
        if self.clocked() {
            return Ok(false);
        }
        if value != cx.shared::<Shared>().usb_endpoints.read(UENUM) {
            cx.report(Finding::undefined_register(cx.time(), FROZEN_UENUM));
        }
        Ok(true)
    }

    /// Read UEDATX with no data in the bank: a finding, and 0.
    ///
    /// The datasheets do not say what it reads. An ATmega32U4 on a Pro Micro
    /// board gives values that mean nothing, and the data that the host sends
    /// later is all there. A read past the end of a packet has UEBCLX count on
    /// below 0, until the bank is freed. The model does not.
    fn uedat_read_empty(&self, cx: &mut BusCx) -> u8 {
        cx.report(Finding::undefined_register(cx.time(), endpoints::NO_DATA));
        0
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector. VBUSTI requests the general interrupt
    /// with VBUSTE set, and the flags of UDINT with their enables in UDIEN
    /// (figure 21-9). The endpoints request the endpoint interrupt (figure
    /// 22-5). A flag raised at one clock edge is seen from the next edge on,
    /// as the timers' flags are.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        let vbus = self.usbint & USBINT_VBUSTI != 0
            && self.usbcon & USBCON_VBUSTE != 0
            && self.vbusti_at < cycle;
        let (raised, at) = self.raised;
        let seen = if at < cycle { self.udint } else { self.udint & !raised };
        let device = seen & self.udien != 0;
        let general = if vbus || device { 1 << self.vectors.general } else { 0 };
        let endpoints = self.endpoints_request.is_some_and(|since| since < cycle);
        let endpoint = if endpoints { 1 << self.vectors.endpoint } else { 0 };
        general | endpoint
    }

    /// Read the register at `addr` during `cx.cycle`.
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        self.catch_up(cx);
        Ok(match self.layout.model(addr) {
            REGCR => self.regcr,
            // Atmel-7799E section 20.10.2: DPI and DMI reflect the D+ and D-
            // pins. The datasheet gives no input levels for the USB pads.
            UPOE => {
                let what = "reading D+ and D- (UPOE DPI, DMI)";
                return Err(PeripheralFault::Unmodelled { what });
            }
            UHWCON => self.uhwcon,
            USBCON => self.usbcon,
            USBSTA => USBSTA_ID | if self.vbus { USBSTA_VBUS } else { 0 },
            USBINT => self.usbint,
            UDCON => self.udcon,
            UDINT => self.udint,
            UDIEN => self.udien,
            UDADDR => {
                self.needs_clock(STOPPED_UDADDR)?;
                self.udaddr
            }
            addr @ (UDFNUML | UDFNUMH) => {
                self.needs_clock(STOPPED_UDFNUM)?;
                self.udfnum.to_le_bytes()[usize::from(addr - UDFNUML)]
            }
            // FNCERR is 0, as a packet with an error faults.
            UDMFN => {
                self.needs_clock(STOPPED_UDMFN)?;
                0
            }
            // An ATmega32U4 on a Pro Micro board reads the selected endpoint's
            // registers with FRZCLK set as with it clear.
            //
            // Atmel-7799E section 20.5.3 lists "DPRAM direct access registers
            // (DPADD7:0, UEDATX)" among those still accessible with FRZCLK
            // set, but the chip has no DPADD, and section 21.7.3 of
            // Atmel-7766J does not list UEDATX. No hardware test settles
            // which: the model faults on UEDATX too.
            addr @ UEINTX..=UEINT => {
                if addr == UEDATX {
                    self.needs_clock(STOPPED_ENDPOINTS)?;
                    let byte = cx.shared_mut::<Shared>().usb_endpoints.take()?;
                    byte.unwrap_or_else(|| self.uedat_read_empty(cx))
                } else {
                    self.needs_enabled()?;
                    cx.shared::<Shared>().usb_endpoints.read(addr)
                }
            }
            addr => unreachable!("not a USB register: {addr:#x}"),
        })
    }

    /// Write a register at `cx.cycle`.
    ///
    /// Each register's reserved bits are "reserved" and not to be set or
    /// modified (sections 21.13.1 and 22.18.1): setting one faults.
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        let reserved = |bits: u8, what| {
            if value & !bits != 0 { Err(PeripheralFault::Undefined { what }) } else { Ok(()) }
        };
        match self.layout.model(addr) {
            // Atmel-7799E section 20.10.3. Section 20.5.3 does not list REGCR
            // among the registers that FRZCLK leaves accessible, as section
            // 21.7.3 does not list UHWCON: it is the pads' regulator, not the
            // controller.
            REGCR => {
                reserved(REGCR_REGDIS, "setting a reserved bit of REGCR")?;
                self.regcr = value;
            }
            // Atmel-7799E section 20.8: "The USB controller has to be enabled
            // to write a value", and section 20.5.3 does not list UPOE among
            // the registers that FRZCLK leaves accessible.
            UPOE => self.upoe_write(value & !UPOE_DPI_DMI)?,
            UHWCON => {
                reserved(UHWCON_UVREGE, "setting a reserved bit of UHWCON")?;
                self.uhwcon = value;
            }
            USBCON => {
                reserved(self.kind.usbcon_bits(), "setting a reserved bit of USBCON")?;
                self.usbcon_write(value, cx)?;
            }
            // Section 21.13.1: USBSTA is read-only.
            USBSTA => {}
            // VBUSTI "shall be cleared by software". Like the flags of UDINT
            // it is cleared by writing 0, and the model has writing 1 do
            // nothing, as there.
            USBINT => {
                reserved(USBINT_VBUSTI, "setting a reserved bit of USBINT")?;
                self.usbint &= value;
            }
            UDCON => {
                reserved(self.kind.udcon_bits(), "setting a reserved bit of UDCON")?;
                self.udcon_write(value, cx)?;
            }
            // Section 22.18.1: each flag "shall be cleared by software.
            // Setting by software has no effect."
            UDINT => {
                reserved(UDINT_FLAGS, "setting a reserved bit of UDINT")?;
                let cleared = self.udint & !value;
                let clocked = cx.shared::<Shared>().usb.clocked(cx.time());
                if cleared & self.kind.clocked_flags() != 0 && !clocked {
                    return Err(PeripheralFault::Undefined { what: STOPPED_FLAG });
                }
                self.udint &= value;
            }
            UDIEN => {
                reserved(UDINT_FLAGS, "setting a reserved bit of UDIEN")?;
                self.device_enabled(value != self.udien, DISABLED_UDIEN)?;
                self.udien = value;
            }
            UDADDR => {
                self.needs_clock(STOPPED_UDADDR)?;
                self.udaddr_write(value);
            }
            // Section 22.18.1: UDFNUM and UDMFN are read-only.
            UDFNUML | UDFNUMH => self.needs_clock(STOPPED_UDFNUM)?,
            UDMFN => self.needs_clock(STOPPED_UDMFN)?,
            addr @ UEINTX..=UEINT => {
                if addr == UENUM && self.uenum_is_frozen(value, cx)? {
                    return Ok(());
                }
                self.needs_clock(STOPPED_ENDPOINTS)?;
                let cycle = cx.cycle;
                cx.shared_mut::<Shared>().usb_endpoints.write(addr, value, cycle)?;
            }
            addr => unreachable!("not a USB register: {addr:#x}"),
        }
        self.catch_up(cx);
        Ok(())
    }

    /// Write USBCON. Section 21.6.2: clearing USBE "acts as an hardware
    /// reset" of the controller, which section 22.2 has reset the device's
    /// registers, "Note that DETACH is set". RSTCPU too "is reset when the
    /// USB controller is disabled" (section 22.18.1), and ADDEN is cleared
    /// "when the macro is disabled (USBE cleared)" (section 22.7). The
    /// endpoints and their banks are reset too.
    ///
    /// The VBUS pad is not part of the reset: OTGPADE "can be set/cleared
    /// even if USBE=0. That allows the VBUS detection even if the USB macro
    /// is disable."
    ///
    /// Freezing the clock in the middle of a packet that the device sends
    /// faults, as the datasheets do not say what becomes of the packet.
    fn usbcon_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let frozen = value & USBCON_USBE != 0 && value & USBCON_FRZCLK != 0;
        if frozen && cx.shared::<Shared>().usb.sending {
            return Err(PeripheralFault::Undefined {
                what: "freezing the USB controller's clock while it sends a packet (USBCON FRZCLK)",
            });
        }
        let asks = self.wakes_host();
        self.usbcon = value;
        if asks && self.clocked() && !cx.shared::<Shared>().usb.has_source(cx.time()) {
            return Err(PeripheralFault::Undefined { what: STOPPED_WAKE_UP });
        }
        if value & USBCON_USBE == 0 {
            self.udcon = UDCON_RESET;
            self.early = false;
            self.udint = 0;
            self.udien = 0;
            self.udaddr = 0;
            self.udfnum = 0;
            cx.shared_mut::<Shared>().usb_endpoints.reset();
        }
        Ok(())
    }

    /// Fault with `what` where a write that `changes` a device register comes
    /// while USBE holds the device in reset (section 22.2). The datasheet does
    /// not say what such a write does. One that leaves the register as the
    /// reset has it is nothing either way, and LUFA's start-up makes some.
    fn device_enabled(&self, changes: bool, what: &'static str) -> Result<(), PeripheralFault> {
        if self.usbcon & USBCON_USBE != 0 || !changes {
            Ok(())
        } else {
            Err(PeripheralFault::Undefined { what })
        }
    }

    /// Write UDCON. The datasheet does not say what changing LSM does while the
    /// device is attached: it faults, unless the same write detaches the
    /// device.
    ///
    /// Section 22.18.1: RMWKUP is "set to send an "upstream-resume" to the
    /// host", and "Clearing by software has no effect." It adds that "the SUSPI
    /// bit must be set". An ATmega32U4 on a Pro Micro board wakes its host also
    /// once the firmware has cleared SUSPI, as Arduino's core does. With FRZCLK
    /// set RMWKUP waits there for the clock. Set while the bus is not suspended
    /// it stays set and does nothing, also at the next suspend. The datasheets
    /// do not say what setting it again does then, nor what it does without a
    /// clock from the PLL: both fault.
    fn udcon_write(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.device_enabled(value != self.udcon, DISABLED_UDCON)?;
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        let lsm = if self.kind == Kind::WithVbus { UDCON_LSM } else { 0 };
        if (value ^ self.udcon) & lsm != 0 && self.attached() && value & UDCON_DETACH == 0 {
            return undefined(ATTACHED_SPEED);
        }
        let asks = value & !self.udcon & UDCON_RMWKUP != 0;
        if self.early && self.suspended && value & UDCON_RMWKUP != 0 {
            return undefined(REPEATED_WAKE_UP);
        }
        let clockless = self.clocked() && !cx.shared::<Shared>().usb.has_source(cx.time());
        if asks && self.suspended && clockless {
            return undefined(STOPPED_WAKE_UP);
        }
        if asks {
            self.early = !self.suspended;
        }
        self.udcon = value | self.udcon & UDCON_RMWKUP;
        Ok(())
    }

    /// Write UDADDR. Section 22.18.1: ADDEN is set by writing 1, and
    /// "Clearing by software has no effect."
    ///
    /// Section 22.7: "ADDEN and UADD shall not be written at the same time".
    /// LUFA does so all the same, and the firmware of the Arduino Uno's
    /// ATmega16U2 with it, which works on hardware. So both take effect.
    ///
    /// The register table marks ADDEN write-only, but has hardware clear it,
    /// which only something that reads it back could tell. The model reads
    /// it back.
    fn udaddr_write(&mut self, value: u8) {
        self.udaddr = value | self.udaddr & UDADDR_ADDEN;
    }

    /// The controller has started a handler. Its flags are cleared only by
    /// software (sections 21.13.1 and 22.18.1), so nothing changes.
    pub fn acknowledge(&mut self, _: u32) {}

    /// Write UPOE, whose DPI and DMI are read-only, Atmel-7799E section
    /// 20.10.2. With direct drive disabled, UPDRV is "relevant only when
    /// one of the direct drive modes for USB is enable", and reads of the
    /// register fault, so the model keeps nothing. Direct drive itself
    /// faults: the datasheet gives no levels for the USB pads.
    fn upoe_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        self.needs_clock(STOPPED_UPOE)?;
        if value & !(UPOE_UPWE | UPOE_UPDRV) != 0 {
            return Err(PeripheralFault::Undefined { what: "setting a reserved bit of UPOE" });
        }
        match value & UPOE_UPWE {
            0 => Ok(()),
            UPOE_UPWE_DIRECT => {
                let what = "driving D+ and D- directly (UPOE UPWE)";
                Err(PeripheralFault::Unmodelled { what })
            }
            _ => Err(PeripheralFault::Undefined {
                what: "a reserved USB direct drive mode (UPOE UPWE)",
            }),
        }
    }
}

/// The USB controller of `kind` with its registers and vectors where a
/// device has them, and its pads.
pub fn placed(kind: Kind, layout: Layout, vectors: Vectors, pads: Pads) -> Async<Usb> {
    Async::new(Usb::placed(kind, layout, vectors, pads), behaviour)
}

/// Take up what the pads do whenever one changes, and after a write, which can
/// enable the VBUS pad and attach the device.
async fn behaviour(cx: Cx<Usb>) {
    let pads = cx.regs(|usb| usb.pads);
    loop {
        if let Some(fault) = cx.access(|usb, bus| {
            usb.catch_up(bus);
            if std::mem::take(&mut usb.resets_chip) {
                usb.kept = Some(bus.shared::<Shared>().usb_endpoints.clone());
                bus.hold_in_reset(Reset::Usb);
            }
            usb.fault.take()
        }) {
            cx.fault(fault);
        }
        let attached = cx.regs(|usb| usb.heard.is_some());
        let bus = [pads.dp, pads.dm].into_iter().filter(|_| attached);
        let changed = bus.chain([pads.heard]).chain(pads.vbus).map(|net| cx.changed(net));
        first(std::iter::once(cx.written()).chain(changed)).await;
    }
}

impl MemoryMapped for Usb {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Usb::read(self, addr as u16, cx).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Usb::write(self, addr as u16, value as u8, cx)
    }
}

impl Registers for Usb {
    fn interrupts(&self, cycle: u64) -> u64 {
        Usb::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        Usb::acknowledge(self, vector);
        false
    }

    /// Section 21.7.2: power-down mode "halts all the clocks (CPU and
    /// peripherals)", and the controller wakes the chip by WAKEUPI and VBUSTI.
    /// So the controller has no clock, whatever FRZCLK says. Table 7-1 has the
    /// same for the other modes that stop the main clock. After the wake it
    /// hears the bus as FRZCLK says. See [`Usb::listen`] on WAKEUPI.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let halted = mode.and_then(sleep::Mode::of).is_some_and(sleep::Mode::stops_main_clock);
        if halted == self.halted {
            return Ok(false);
        }
        if halted && self.clocked() && cx.shared::<Shared>().usb.sending {
            return Err(PeripheralFault::Undefined {
                what: "a sleep mode that stops the USB controller's clock while it sends a packet",
            });
        }
        if !halted {
            // What the bus did in the sleep needs no clock.
            self.catch_up(cx);
        }
        self.halted = halted;
        self.catch_up(cx);
        Ok(true)
    }

    /// A reset by the USB bus leaves the controller as it is, and attached.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        if cause == Reset::Usb {
            // The pads are back as at power-on.
            self.drive(self.heard.is_some(), cx);
            if let Some(endpoints) = self.kept.take() {
                cx.shared_mut::<Shared>().usb_endpoints = endpoints;
            }
        } else {
            self.clone_from(initial);
        }
    }

    /// See `power.rs`.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == power::STOP && self.usbcon & USBCON_USBE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "stopping the clock of the USB controller while it is enabled (PRR1 PRUSB, \
                       USBCON USBE)",
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
