//! The USB controller, as a full-speed device or a host: RP2040 datasheet
//! section 4.1, and RP2350 datasheet section 12.7.
//!
//! The RP2350's is the same with its errata fixed and some additions, and
//! [`rp2350`] says what that changes. Sections, tables and measurements are the
//! RP2040's where the chip is not named.
//!
//! It has two blocks on the bus, the registers and the DPSRAM. This has the
//! registers, [`buffers`] what the controller does with the buffers that the
//! DPSRAM holds and describes, [`bus`] what it does on the bus, and [`host`]
//! that in host mode.
//!
//! The controller runs on `clk_usb`, in a clock domain of its own. That has to
//! be at 48 MHz (section 4.1.2.1), and is a fault otherwise. The model goes at
//! exactly 48 MHz for one within 0.25% of it, the limit of USB 2.0 section
//! 7.1.11. An event on the bus while the system clock is not faster by 10% is a
//! finding, as the chip may lose it (errata RP2040-E16 and RP2350-E12).
//!
//! So is an AVAILABLE that firmware sets in a buffer control register together
//! with the bits next to it, or less than a cycle of `clk_usb` after them. The
//! controller may see it before the others then (section 4.1.2.7.1). The
//! datasheet's example, `dev_lowlevel`, does that. It is none while the device
//! is not attached, or with both clocks at one frequency. Nor is it for a
//! device with the RP2350's fix.
//!
//! The device attaches to the bus with PULLUP_EN of SIE_CTRL. Before that,
//! firmware has to enable the controller, connect it to the PHY with TO_PHY and
//! SOFTCON of USB_MUXING, and say that VBUS is there with the override in
//! USB_PWR, as the Pico SDK, TinyUSB and the datasheet's example do.
//!
//! RESUME of SIE_CTRL wakes a suspended host: the device drives K for 10 ms.
//! The datasheet does not say for how long, and USB 2.0 has 1 to 15 ms (section
//! 7.1.7.7). As TinyUSB says in `dcd_remote_wakeup`, the RESUME of SIE_STATUS
//! is not set when the device has initiated the resume itself.
//!
//! The controller hangs if the ACK to the data of an IN is corrupted, or a
//! start of frame is in its place (erratum RP2040-E15). That is a finding. A
//! hung controller stays attached, but takes and sends nothing until RESETS
//! resets it.
//!
//! In host mode, which HOST_NDEVICE of MAIN_CTRL selects, the controller pulls
//! both lines down with PULLDOWN_EN of SIE_CTRL, and is on the bus from then
//! on. SPEED of SIE_STATUS says what device is there. A write of 1 to it clears
//! HOST_CONN_DIS alone, as TinyUSB reads the speed after that. The host resets
//! a device 100 ms after that attaches, for 50 ms, and with RESET_BUS, and has
//! its speed in SPEED after the reset. RESUME of SIE_CTRL wakes a suspended
//! bus. A frame sent to a suspended device without that is a finding of the
//! device.
//!
//! START_TRANS starts a transfer of EPx, which reads its registers in the
//! DPSRAM from then on. So an AVAILABLE is only too early while a transfer goes
//! on. A START_TRANS less than two cycles of `clk_usb` after the other bits of
//! SIE_CTRL is a finding too (section 4.1.2.9). The status of every other
//! packet of a transfer is in the wrong half of the buffer control register, as
//! on the chip (erratum RP2040-E4).
//!
//! The interrupt endpoints of INT_EP_CTRL are polled after a start of frame, or
//! after a keep-alive at low speed, before EPx has its turn. Each is polled in
//! the first frame after firmware enables it, and then at its interval. One
//! that has no time left in a frame has its turn in the next.
//!
//! A device ignores INT_EP_CTRL, which table 426 has for the host alone: every
//! device with embassy-rp sets all of it. Before that, embassy-rp writes 0 to
//! every word up to INTS. So the registers of the PHY can be written as long as
//! USBPHY_DIRECT_OVERRIDE stays 0, without which USBPHY_DIRECT does nothing.
//! The trim of the pull-downs is kept, and is a fault for a host, which has
//! them on. Offset 0x88, where table 418 has no register, takes a 0 too.
//!
//! The registers of the type WC have a bit cleared by a write of 1 to it. The
//! alias for the atomic clear does that too, for the bits it names: the
//! datasheet's example and TinyUSB clear them so.
//!
//! The Pico SDK sets TRANSCEIVER_PD as firmware starts, while the reset
//! controller still holds the USB controller in reset, once it has read that
//! SIE_CTRL has its reset value (`runtime_init_usb_power_down` of its version
//! 2.3.1). So the register can be read in reset, and written. Whether the write
//! lasts until the reset is released is not known: after one, the register
//! faults until all of it is written.
//!
//! A B0 or B1 chip has two errata that a B2 has not. A token to an endpoint
//! whose bit of EP_ABORT is set has every endpoint send NAKs until the
//! controller is reset (RP2040-E2), which is a finding. After a reset of the
//! bus the device is not connected, and hears nothing, until the bus was idle
//! for 800 µs (RP2040-E5). That is a finding if it takes longer than a host has
//! to leave the device alone. The Pico SDK's workaround for it, which forces
//! the lines to idle through GPIO15, is a fault.
//!
//! Not modelled, and a fault:
//!
//! - a SETUP to a device that RP2040-E2 has sending NAKs
//! - an isochronous transaction that is on the bus as a frame is to start
//! - PREAMBLE_EN of SIE_CTRL and INTEP_PREAMBLE of ADDR_ENDP1 to ADDR_ENDP15,
//!   for a low-speed device behind a hub
//! - VBUS_EN of SIE_CTRL, to switch VBUS by a pin
//! - RESUME of SIE_CTRL while the bus is not suspended
//! - the overrides of the PHY, a read of its pins in USBPHY_DIRECT, its weaker
//!   pull-up (RPU_OPT) and the direct drive of its pins
//! - VBUS detection by a pin
//! - another answer than an ACK to the data of an IN, such as a NAK
// TODO: check on hardware: whether TRANSCEIVER_PD written in reset is set
// after it, whether a reset of the bus clears the device's address (the model:
// no, as TinyUSB does it), when CONNECTED is set (the model: as a reset of the
// bus ends, by erratum RP2040-E5) and cleared (the model: as the device
// detaches), whether SUSPENDED is cleared as the bus resumes (the model: yes),
// what the controller answers to an OUT with the wrong data PID (the model:
// ACK, and it drops the data, by USB 2.0 section 8.6.3), whether it checks
// that PID while the buffer is not available (the model: no), whether a STALL
// needs AVAILABLE for an OUT (the model: no, as TinyUSB does not set it),
// whether an endpoint that is not enabled answers (the model: no), for how
// long the device drives a remote wakeup (the model: 10 ms), when RESUME of
// SIE_CTRL clears itself (the model: at once), and what it does if the bus is
// not suspended, whether a hung controller sets a bit of SIE_STATUS for the
// corrupted ACK or answers EP_ABORT (the model: neither), in host mode whether
// a reset, a suspend and a resume raise HOST_CONN_DIS as they change SPEED (the
// model: yes, by table 439), whether a keep-alive counts as a frame (the model:
// no), and whether the host drives the resume on after a remote wakeup (the
// model: no). Of the host's transfers, whether the buffer
// selector goes back to buffer 0 with START_TRANS (the model: yes, as erratum
// RP2040-E4 has the wrong half only for transfers of several packets, and
// TinyUSB relies on it), whether it does with bit 12 of the buffer control
// register (the model: no, as table 417 has that for a device only), whether a
// buffer whose status went to the wrong half is used again (the model: no),
// what follows RX_TIMEOUT, a CRC error or a bit stuffing error (the model: the
// transfer ends), and what a STALL of an OUT leaves in the buffer control
// register (the model: neither AVAILABLE nor a length). Of the interrupt
// endpoints that the host polls, whether they are polled while a transfer of
// EPx goes on (the model: yes, between its transactions and before them in a
// frame, though section 4.1.2.9 has it "when there are no software controlled
// transactions taking place"), whether the first poll is in the first frame
// (the model: yes), whether a poll without a buffer counts for the interval
// (the model: yes), and whether a STALL, an ACK and data with the wrong PID set
// their bits of SIE_STATUS (the model: yes). Of an isochronous endpoint,
// whether an IN has the data PID of its buffer control register (the model:
// yes), whether an IN ends with a status phase (the model: yes, though section
// 4.1.2.8.2 has it "go to idle", as its buffer would never be free again
// otherwise), and whether data with an error uses up the buffer (the model:
// no).

use microsim_core::peripheral::task::Registers;
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, FindingKind, PeripheralFault, sim};
use microsim_proto::usb::{Connection, Pins, Role, Speed};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::clocks::USB_HZ;

mod buffers;
mod bus;
mod host;
mod rp2350;
#[cfg(all(test, any(feature = "rp2040", feature = "rp2350")))]
mod tests;

use buffers::{BUFFER_CONTROLS, Buffers, Settling, word};
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub(crate) use bus::run;
use rp2350::Own;

const ADDR_ENDP: u32 = 0x00;
/// The first and the last of ADDR_ENDP1 to ADDR_ENDP15.
const ADDR_ENDP1: u32 = 0x04;
const ADDR_ENDP15: u32 = 0x3C;
const MAIN_CTRL: u32 = 0x40;
const SOF_WR: u32 = 0x44;
const SOF_RD: u32 = 0x48;
const SIE_CTRL: u32 = 0x4C;
const SIE_STATUS: u32 = 0x50;
const INT_EP_CTRL: u32 = 0x54;
const BUFF_STATUS: u32 = 0x58;
const BUFF_CPU_SHOULD_HANDLE: u32 = 0x5C;
const EP_ABORT: u32 = 0x60;
const EP_ABORT_DONE: u32 = 0x64;
const EP_STALL_ARM: u32 = 0x68;
const NAK_POLL: u32 = 0x6C;
const EP_STATUS_STALL_NAK: u32 = 0x70;
const USB_MUXING: u32 = 0x74;
const USB_PWR: u32 = 0x78;
const USBPHY_DIRECT: u32 = 0x7C;
const USBPHY_DIRECT_OVERRIDE: u32 = 0x80;
const USBPHY_TRIM: u32 = 0x84;
/// The RP2350's. On the RP2040, table 418 has no register there.
const LINESTATE_TUNING: u32 = 0x88;
const INTR: u32 = 0x8C;
const INTE: u32 = 0x90;
const INTF: u32 = 0x94;
const INTS: u32 = 0x98;

/// The registers that the model implements, with the reset values of MAIN_CTRL,
/// SIE_CTRL and USB_MUXING, and what the chip has beside those of both. The
/// others are faults.
macro_rules! registers {
    ([$main_ctrl:expr, $sie_ctrl:expr, $muxing:expr], [$($own:expr),* $(,)?]) => {
        &[
            Modelled { name: "ADDR_ENDP", offset: ADDR_ENDP, reset: Some(0) },
            Modelled { name: "ADDR_ENDP1", offset: 0x04, reset: Some(0) },
            Modelled { name: "ADDR_ENDP2", offset: 0x08, reset: Some(0) },
            Modelled { name: "ADDR_ENDP3", offset: 0x0C, reset: Some(0) },
            Modelled { name: "ADDR_ENDP4", offset: 0x10, reset: Some(0) },
            Modelled { name: "ADDR_ENDP5", offset: 0x14, reset: Some(0) },
            Modelled { name: "ADDR_ENDP6", offset: 0x18, reset: Some(0) },
            Modelled { name: "ADDR_ENDP7", offset: 0x1C, reset: Some(0) },
            Modelled { name: "ADDR_ENDP8", offset: 0x20, reset: Some(0) },
            Modelled { name: "ADDR_ENDP9", offset: 0x24, reset: Some(0) },
            Modelled { name: "ADDR_ENDP10", offset: 0x28, reset: Some(0) },
            Modelled { name: "ADDR_ENDP11", offset: 0x2C, reset: Some(0) },
            Modelled { name: "ADDR_ENDP12", offset: 0x30, reset: Some(0) },
            Modelled { name: "ADDR_ENDP13", offset: 0x34, reset: Some(0) },
            Modelled { name: "ADDR_ENDP14", offset: 0x38, reset: Some(0) },
            Modelled { name: "ADDR_ENDP15", offset: 0x3C, reset: Some(0) },
            Modelled { name: "MAIN_CTRL", offset: MAIN_CTRL, reset: Some($main_ctrl) },
            Modelled { name: "SOF_WR", offset: SOF_WR, reset: None },
            Modelled { name: "SOF_RD", offset: SOF_RD, reset: Some(0) },
            Modelled { name: "SIE_CTRL", offset: SIE_CTRL, reset: Some($sie_ctrl) },
            Modelled { name: "SIE_STATUS", offset: SIE_STATUS, reset: Some(0) },
            Modelled { name: "INT_EP_CTRL", offset: INT_EP_CTRL, reset: Some(0) },
            Modelled { name: "BUFF_STATUS", offset: BUFF_STATUS, reset: Some(0) },
            Modelled { name: "BUFF_CPU_SHOULD_HANDLE", offset: BUFF_CPU_SHOULD_HANDLE, reset: Some(0) },
            Modelled { name: "EP_ABORT", offset: EP_ABORT, reset: Some(0) },
            Modelled { name: "EP_ABORT_DONE", offset: EP_ABORT_DONE, reset: Some(0) },
            Modelled { name: "EP_STALL_ARM", offset: EP_STALL_ARM, reset: Some(0) },
            Modelled { name: "NAK_POLL", offset: NAK_POLL, reset: Some(NAK_POLL_RESET) },
            Modelled { name: "EP_STATUS_STALL_NAK", offset: EP_STATUS_STALL_NAK, reset: Some(0) },
            Modelled { name: "USB_MUXING", offset: USB_MUXING, reset: Some($muxing) },
            Modelled { name: "USB_PWR", offset: USB_PWR, reset: Some(0) },
            Modelled { name: "USBPHY_DIRECT", offset: USBPHY_DIRECT, reset: None },
            Modelled { name: "USBPHY_DIRECT_OVERRIDE", offset: USBPHY_DIRECT_OVERRIDE, reset: Some(0) },
            Modelled { name: "USBPHY_TRIM", offset: USBPHY_TRIM, reset: Some(TRIM_RESET) },
            Modelled { name: "INTR", offset: INTR, reset: Some(0) },
            Modelled { name: "INTE", offset: INTE, reset: Some(0) },
            Modelled { name: "INTF", offset: INTF, reset: Some(0) },
            Modelled { name: "INTS", offset: INTS, reset: Some(0) },
            $($own),*
        ]
    };
}

/// What differs between the chips.
pub(crate) struct Variant {
    pub registers: &'static [Modelled],
    /// What the controller is called on the bus.
    name: &'static str,
    /// The finding of an event with a system clock too slow for USB.
    slow: &'static str,
    /// MAIN_CTRL, SIE_CTRL, USB_MUXING and LINESTATE_TUNING after reset.
    main_ctrl: u32,
    sie_ctrl: u32,
    muxing: u32,
    /// The last is 0 on the RP2040, which has none of the fixes it enables.
    tuning: u32,
    /// The chip has errata RP2040-E2 and RP2040-E5, as a B0 or B1 has.
    is_b1: bool,
    is_rp2350: bool,
}

#[cfg(feature = "rp2040")]
pub(crate) static RP2040_B1: Variant = Variant { is_b1: true, ..RP2040 };
#[cfg(feature = "rp2040")]
pub(crate) static RP2040_B2: Variant = RP2040;

#[cfg(feature = "rp2040")]
const RP2040: Variant = Variant {
    registers: registers!([0, 0, 0], []),
    name: "the RP2040's USB controller",
    slow: "RP2040-E16, a USB event with clk_sys less than 10% faster than clk_usb",
    main_ctrl: 0,
    sie_ctrl: 0,
    muxing: 0,
    tuning: 0,
    is_b1: false,
    is_rp2350: false,
};

#[cfg(feature = "rp2350")]
pub(crate) static RP2350: Variant = Variant {
    registers: registers!(
        [PHY_ISO, PULLDOWN_EN, TO_PHY],
        [
            Modelled {
                name: "LINESTATE_TUNING",
                offset: LINESTATE_TUNING,
                reset: Some(rp2350::TUNING_RESET),
            },
            // It runs on through a reset: see `rp2350`.
            Modelled { name: "SOF_TIMESTAMP_RAW", offset: rp2350::SOF_TIMESTAMP_RAW, reset: None },
            Modelled {
                name: "SOF_TIMESTAMP_LAST",
                offset: rp2350::SOF_TIMESTAMP_LAST,
                reset: Some(0),
            },
            Modelled { name: "SM_STATE", offset: rp2350::SM_STATE, reset: None },
            Modelled { name: "EP_TX_ERROR", offset: rp2350::EP_TX_ERROR, reset: Some(0) },
            Modelled { name: "EP_RX_ERROR", offset: rp2350::EP_RX_ERROR, reset: Some(0) },
            Modelled { name: "DEV_SM_WATCHDOG", offset: rp2350::DEV_SM_WATCHDOG, reset: Some(0) },
        ]
    ),
    name: "the RP2350's USB controller",
    slow: "RP2350-E12, a USB event with clk_sys less than 10% faster than clk_usb",
    main_ctrl: PHY_ISO,
    sie_ctrl: PULLDOWN_EN,
    muxing: TO_PHY,
    tuning: rp2350::TUNING_RESET,
    is_b1: false,
    is_rp2350: true,
};

/// COUNT of SOF_WR and SOF_RD (tables 422 and 423).
const FRAME: u16 = 0x7FF;

/// ADDRESS of ADDR_ENDP (table 419).
const ADDRESS: u32 = 0x7F;
const ENDPOINT_SHIFT: u32 = 16;
const ENDPOINT: u32 = 0xF << ENDPOINT_SHIFT;
/// INTEP_DIR and INTEP_PREAMBLE of ADDR_ENDP1 to ADDR_ENDP15 (table 420).
const INTEP_DIR: u32 = 1 << 25;
const INTEP_PREAMBLE: u32 = 1 << 26;
/// INT_EP_ACTIVE of INT_EP_CTRL (table 426).
const INT_EP_ACTIVE: u32 = 0xFFFE;

/// DELAY_FS and DELAY_LS of NAK_POLL (table 432).
const NAK_DELAY: u32 = 0x3FF;
const DELAY_FS_SHIFT: u32 = 16;
const NAK_POLL_RESET: u32 = 0x0010_0010;

// MAIN_CTRL (table 421).
const SIM_TIMING: u32 = 1 << 31;
/// The RP2350's alone.
const PHY_ISO: u32 = 1 << 2;
const HOST_NDEVICE: u32 = 1 << 1;
const CONTROLLER_EN: u32 = 1 << 0;

// SIE_CTRL (table 424).
const EP0_INT_STALL: u32 = 1 << 31;
const EP0_DOUBLE_BUF: u32 = 1 << 30;
const EP0_INT_1BUF: u32 = 1 << 29;
const EP0_INT_2BUF: u32 = 1 << 28;
const EP0_INT_NAK: u32 = 1 << 27;
/// The RP2350's alone.
const EP0_STOP_ON_SHORT_PACKET: u32 = 1 << 19;
const TRANSCEIVER_PD: u32 = 1 << 18;
const PULLUP_EN: u32 = 1 << 16;
const PULLDOWN_EN: u32 = 1 << 15;
// These two clear themselves.
const RESET_BUS: u32 = 1 << 13;
const WAKE: u32 = 1 << 12;
const KEEP_ALIVE_EN: u32 = 1 << 10;
const SOF_EN: u32 = 1 << 9;
const SOF_SYNC: u32 = 1 << 8;
// The first and the last of these clear themselves too.
const STOP_TRANS: u32 = 1 << 4;
const RECEIVE_DATA: u32 = 1 << 3;
const SEND_DATA: u32 = 1 << 2;
const SEND_SETUP: u32 = 1 << 1;
const START_TRANS: u32 = 1 << 0;
/// The bits that clear themselves.
const SELF_CLEARING: u32 = RESET_BUS | WAKE | STOP_TRANS | START_TRANS;
/// The bits for host mode.
const HOST_BITS: u32 = PULLDOWN_EN
    | RESET_BUS
    | KEEP_ALIVE_EN
    | SOF_EN
    | SOF_SYNC
    | STOP_TRANS
    | RECEIVE_DATA
    | SEND_DATA
    | SEND_SETUP
    | START_TRANS;
const SIE_CTRL_BITS: u32 = EP0_INT_STALL
    | EP0_DOUBLE_BUF
    | EP0_INT_1BUF
    | EP0_INT_2BUF
    | EP0_INT_NAK
    | TRANSCEIVER_PD
    | PULLUP_EN
    | WAKE
    | HOST_BITS;
/// What the rest of SIE_CTRL is, for the fault.
const SIE_CTRL_UNMODELLED: [(u32, &str); 5] = [
    (7 << 24, "the direct drive of the USB pins (DIRECT_EN, DIRECT_DP, DIRECT_DM)"),
    (1 << 17, "the weaker pull-up of the USB PHY (RPU_OPT)"),
    (1 << 11, "the switch of VBUS by the USB host (VBUS_EN)"),
    (1 << 6, "a low-speed USB device behind a hub (PREAMBLE_EN)"),
    (!SIE_CTRL_BITS, "a reserved bit of SIE_CTRL"),
];

// SIE_STATUS (table 425).
const DATA_SEQ_ERROR: u32 = 1 << 31;
const ACK_REC: u32 = 1 << 30;
const STALL_REC: u32 = 1 << 29;
const NAK_REC: u32 = 1 << 28;
const RX_TIMEOUT: u32 = 1 << 27;
const BIT_STUFF_ERROR: u32 = 1 << 25;
const CRC_ERROR: u32 = 1 << 24;
/// The RP2350's alone, as RX_SHORT_PACKET is.
const ENDPOINT_ERROR: u32 = 1 << 23;
const BUS_RESET: u32 = 1 << 19;
const TRANS_COMPLETE: u32 = 1 << 18;
const SETUP_REC: u32 = 1 << 17;
const CONNECTED: u32 = 1 << 16;
const RX_SHORT_PACKET: u32 = 1 << 12;
const RESUME: u32 = 1 << 11;
const SPEED: u32 = 3 << 8;
const LOW_SPEED: u32 = 1 << 8;
const FULL_SPEED: u32 = 2 << 8;
const SUSPENDED: u32 = 1 << 4;
const VBUS_DETECTED: u32 = 1 << 0;

// USB_MUXING (table 434).
const SOFTCON: u32 = 1 << 3;
const TO_PHY: u32 = 1 << 0;

// USB_PWR (table 435).
const VBUS_DETECT_OVERRIDE_EN: u32 = 1 << 3;
const VBUS_DETECT: u32 = 1 << 2;

/// The enables of USBPHY_DIRECT_OVERRIDE (table 437), and those that the RP2350
/// has besides.
const OVERRIDES: u32 = 0x9FFF;
const RP2350_OVERRIDES: u32 = 7 << 16;
/// DM_PULLDN_TRIM and DP_PULLDN_TRIM of USBPHY_TRIM (table 438).
const TRIM: u32 = 0x1F1F;
const TRIM_RESET: u32 = 0x1F1F;

// INTR, INTE, INTF and INTS (tables 439 to 442).
const INT_EP_STALL_NAK: u32 = 1 << 19;
const INT_ABORT_DONE: u32 = 1 << 18;
const INT_DEV_SOF: u32 = 1 << 17;
const INT_DEV_SUSPEND: u32 = 1 << 14;
const INT_DEV_CONN_DIS: u32 = 1 << 13;
const INT_BUFF_STATUS: u32 = 1 << 4;
const INT_HOST_SOF: u32 = 1 << 2;
const INT_HOST_CONN_DIS: u32 = 1 << 0;
/// The interrupt of RESUME in SIE_STATUS, DEV_RESUME_FROM_HOST or HOST_RESUME.
const INT_DEV_RESUME: u32 = 1 << 15;
const INT_HOST_RESUME: u32 = 1 << 1;
const INTERRUPTS: u32 = 0xF_FFFF;
/// The RP2350 has the bits 23 to 20 besides.
const RP2350_INTERRUPTS: u32 = 0xFF_FFFF;
const INT_EPX_STOPPED_ON_NAK: u32 = 1 << 23;
/// The interrupts whose source is a bit of SIE_STATUS, with the bit.
const FROM_STATUS: [(u32, u32); 11] = [
    (1 << 21, ENDPOINT_ERROR),
    (1 << 20, RX_SHORT_PACKET),
    (1 << 16, SETUP_REC),
    (1 << 12, BUS_RESET),
    (1 << 11, VBUS_DETECTED),
    (1 << 10, STALL_REC),
    (1 << 9, CRC_ERROR),
    (1 << 8, BIT_STUFF_ERROR),
    (1 << 6, RX_TIMEOUT),
    (1 << 5, DATA_SEQ_ERROR),
    (1 << 3, TRANS_COMPLETE),
];

/// "The DPSRAM is accessible as a 32-bit wide memory at address 0 of the USB
/// controller (0x50100000)", of 4 kB (section 4.1.2.7).
pub(crate) const DPSRAM_SIZE: u32 = 0x1000;

/// The pull-up on DP with RPU_OPT clear, "1K2" (table 424).
const PULL_UP: Electrical = Electrical { pull_up: 1200.0, ..Electrical::PLACEHOLDER };

/// The pull-downs on DP and DM: RPD of USB 2.0 table 7-7.
const PULL_DOWN: Electrical = Electrical { pull_down: 15_000.0, ..Electrical::PLACEHOLDER };

/// What the controller is wired to.
#[derive(Clone, Copy)]
struct Wires {
    pins: Pins,
    connection: Connection,
    pull_up: DriverId,
    /// Those on DP and DM.
    pull_downs: [DriverId; 2],
}

/// What START_TRANS has started.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Transfer {
    /// The next packet is the SETUP.
    setup: bool,
    /// Whether the data goes out or in, if any does.
    is_out: Option<bool>,
    /// It waits for a start of frame, by SOF_SYNC.
    syncs: bool,
    /// It waits until then, after a NAK.
    after: Time,
    /// A transaction of it is on the bus.
    runs: bool,
    /// It ends with that transaction, by STOP_TRANS.
    stops: bool,
}

#[derive(Clone)]
pub(crate) struct Usb {
    interrupt: u32,
    wires: Wires,
    address: u8,
    /// ENDPOINT of ADDR_ENDP, for host mode.
    endpoint: u8,
    main_ctrl: u32,
    sie_ctrl: u32,
    /// When firmware last changed a bit of SIE_CTRL other than START_TRANS.
    sie_changed_at: Time,
    /// The delays of NAK_POLL, and the RP2350's STOP_EPX_ON_NAK.
    nak_poll: u32,
    /// ADDR_ENDP1 to ADDR_ENDP15, after a spare.
    polled: [u32; 16],
    /// INT_EP_CTRL.
    int_ep_ctrl: u32,
    /// The transfer of the host that firmware has started.
    transfer: Option<Transfer>,
    /// SIE_CTRL was written while the controller was in reset, and not
    /// since.
    written_in_reset: bool,
    muxing: u32,
    pwr: u32,
    /// USBPHY_TRIM.
    trim: u32,
    /// The bits of SIE_STATUS of the type WC.
    status: u32,
    /// The number of the last frame, and in host mode that of the next.
    frame: u16,
    frame_next: u16,
    /// The device on the host's bus, once the host has reset it, and what SPEED
    /// of SIE_STATUS says.
    speed: Option<Speed>,
    speed_shown: Option<Speed>,
    /// The host is to reset the bus, or does.
    resets_bus: bool,
    /// The bus is suspended, whatever firmware has cleared of SIE_STATUS.
    suspended: bool,
    /// Firmware has set RESUME of SIE_CTRL, and the device is to wake the host
    /// or does, or the host the bus.
    wakes: bool,
    /// It has met erratum RP2040-E15, and "must be reset".
    hung: bool,
    buffers: Buffers,
    variant: &'static Variant,
    /// What only the RP2350 has.
    own: Own,
    /// DEV_SOF, DEV_SUSPEND, DEV_CONN_DIS, HOST_SOF and HOST_CONN_DIS of INTR,
    /// which are bits of their own.
    latched: u32,
    inte: u32,
    intf: u32,
    /// INTS as it was last looked at, and the interrupts of it that were raised
    /// at the cycle `raised_at`.
    ints: u32,
    fresh: u32,
    raised_at: u64,
}

impl Usb {
    pub(crate) fn new(
        sim: &mut sim::Builder,
        [dp, dm]: [NetId; 2],
        interrupt: u32,
        variant: &'static Variant,
    ) -> Usb {
        let pins = Pins { dp, dm };
        let connection = Connection::new(sim, pins, variant.name);
        let pull_up = sim.driver_add(dp, PULL_UP);
        let pull_downs = [dp, dm].map(|net| sim.driver_add(net, PULL_DOWN));
        let wires = Wires { pins, connection, pull_up, pull_downs };
        let usb = Usb::with(interrupt, wires, variant);
        for driver in pull_downs {
            sim.drive(driver, usb.pull_down());
        }
        usb
    }

    /// The controller after reset.
    fn with(interrupt: u32, wires: Wires, variant: &'static Variant) -> Usb {
        Usb {
            interrupt,
            wires,
            address: 0,
            endpoint: 0,
            main_ctrl: variant.main_ctrl,
            sie_ctrl: variant.sie_ctrl,
            sie_changed_at: Time::ZERO,
            nak_poll: NAK_POLL_RESET,
            polled: [0; 16],
            int_ep_ctrl: 0,
            transfer: None,
            written_in_reset: false,
            muxing: variant.muxing,
            pwr: 0,
            trim: TRIM_RESET,
            status: 0,
            frame: 0,
            frame_next: 0,
            speed: None,
            speed_shown: None,
            resets_bus: false,
            suspended: false,
            wakes: false,
            hung: false,
            buffers: Buffers::new(variant),
            variant,
            own: Own::new(variant.tuning),
            latched: 0,
            inte: 0,
            intf: 0,
            ints: 0,
            fresh: 0,
            raised_at: 0,
        }
    }

    fn is_attached(&self) -> bool {
        self.sie_ctrl & PULLUP_EN != 0
    }

    fn is_host(&self) -> bool {
        self.main_ctrl & HOST_NDEVICE != 0
    }

    /// What the controller is on the bus, if it is on it.
    ///
    /// The RP2350's is not while its PHY is isolated. Its pull-downs are on
    /// after reset, so that they alone do not make it a host: it has to be
    /// enabled as one, and connected to the PHY or told to do something.
    fn role(&self) -> Option<Role> {
        let host = HOST_NDEVICE | CONTROLLER_EN;
        let connected = self.muxing == TO_PHY | SOFTCON;
        let acts = self.sie_ctrl & HOST_BITS & !PULLDOWN_EN != 0;
        let pulls_as_host =
            !self.variant.is_rp2350 || self.main_ctrl & host == host && (connected || acts);
        if self.is_isolated() {
            None
        } else if self.is_attached() {
            Some(Role::Device)
        } else if self.sie_ctrl & PULLDOWN_EN != 0 && pulls_as_host {
            Some(Role::Host)
        } else {
            None
        }
    }

    /// Whether the RP2350's PHY is isolated from the controller.
    fn is_isolated(&self) -> bool {
        self.main_ctrl & PHY_ISO != 0
    }

    /// What the pull-downs of DP and DM do. Isolated, they are as the latches
    /// of the RP2350's PHY have them after reset, which is on.
    fn pull_down(&self) -> Drive {
        let on = self.is_isolated() || self.sie_ctrl & PULLDOWN_EN != 0;
        if on { Drive::PullDown } else { Drive::HighZ }
    }

    /// Whether the model has the controller as it is set up, which it only
    /// needs while it is on the bus.
    fn check(&self, cx: &BusCx) -> Result<(), Refused> {
        let modes: &[(bool, &str)] = if self.is_host() {
            let without = self.sie_ctrl & PULLDOWN_EN == 0;
            &[
                (self.is_attached(), "the pull-up of a USB device (PULLUP_EN) in host mode"),
                (
                    without && self.sie_ctrl & HOST_BITS != 0,
                    "a USB host without its pull-downs (PULLDOWN_EN)",
                ),
            ]
        } else {
            let what = "a bit of SIE_CTRL for host mode while the USB controller is a device";
            let pull_downs = if self.variant.is_rp2350 { PULLDOWN_EN } else { 0 };
            &[
                (self.sie_ctrl & HOST_BITS & !pull_downs != 0, what),
                (
                    self.role().is_some() && self.sie_ctrl & PULLDOWN_EN != 0,
                    "a USB device attached with its pull-downs on (PULLDOWN_EN)",
                ),
            ]
        };
        if let Some((_, what)) = modes.iter().find(|(is, _)| *is) {
            return Err(Refused::Unmodelled(what));
        }
        let Some(role) = self.role() else { return Ok(()) };
        let vbus = VBUS_DETECT_OVERRIDE_EN | VBUS_DETECT;
        let runs = cx.shared::<Shared>().clocks.usb_runs(cx.time());
        let checks = [
            (
                role == Role::Host && self.trim != TRIM_RESET,
                "",
                "a USB host with other pull-downs than after reset (USBPHY_TRIM)",
            ),
            (
                self.main_ctrl & CONTROLLER_EN == 0,
                "a USB device attached with the controller disabled (CONTROLLER_EN)",
                "a USB host with the controller disabled (CONTROLLER_EN)",
            ),
            (
                self.muxing != TO_PHY | SOFTCON,
                "a USB device attached with USB_MUXING other than TO_PHY and SOFTCON",
                "a USB host with USB_MUXING other than TO_PHY and SOFTCON",
            ),
            (
                role == Role::Device && self.pwr & vbus != vbus,
                "a USB device attached without VBUS_DETECT and its override in USB_PWR",
                "",
            ),
            (
                self.sie_ctrl & TRANSCEIVER_PD != 0,
                "a USB device attached with its transceiver powered down (TRANSCEIVER_PD)",
                "a USB host with its transceiver powered down (TRANSCEIVER_PD)",
            ),
            (
                !runs,
                "a USB device attached without a clk_usb of 48 MHz",
                "a USB host without a clk_usb of 48 MHz",
            ),
        ];
        match checks.iter().find(|(is, ..)| *is) {
            None => Ok(()),
            Some((_, device, host)) => {
                Err(Refused::Unmodelled(if role == Role::Device { device } else { host }))
            }
        }
    }

    /// Tell the clocks that the controller is on the bus, or not any more.
    fn share(&self, cx: &mut BusCx) {
        let attached = self.role().is_some();
        if cx.shared::<Shared>().usb_attached != attached {
            cx.shared_mut::<Shared>().usb_attached = attached;
        }
    }

    // ---- what the bus side does ----

    /// Set bits of SIE_STATUS.
    fn status_set(&mut self, bits: u32) {
        let changed = bits & !self.status;
        self.status |= bits;
        // "Set when the device suspend state changes", and "Set when the device
        // connection state changes" (table 439).
        if changed & SUSPENDED != 0 {
            self.latched |= INT_DEV_SUSPEND;
        }
        if changed & CONNECTED != 0 {
            self.latched |= INT_DEV_CONN_DIS;
        }
    }

    fn suspend(&mut self) {
        self.suspended = true;
        self.status_set(SUSPENDED);
    }

    /// The bus has resumed, or been reset, and is not suspended any more.
    fn awake(&mut self) {
        self.suspended = false;
        if self.status & SUSPENDED != 0 {
            self.status &= !SUSPENDED;
            self.latched |= INT_DEV_SUSPEND;
        }
    }

    fn detached(&mut self) {
        (self.suspended, self.wakes) = (false, false);
        (self.speed, self.speed_shown, self.resets_bus) = (None, None, false);
        self.transfer = None;
        if self.status & CONNECTED != 0 {
            self.status &= !CONNECTED;
            self.latched |= INT_DEV_CONN_DIS;
        }
    }

    fn start_of_frame(&mut self, frame: u16, now: Time) {
        self.frame = frame;
        self.own.frame_at = rp2350::timestamp(now);
        self.latched |= INT_DEV_SOF;
    }

    // ---- what it does as the host ----

    /// Report a START_TRANS that firmware sets too early after the other bits.
    ///
    /// It "should be set separately to the rest of the data in the SIE_CTRL
    /// register", so that "at least two clk_usb cycles have passed", "because
    /// the processor clock clk_sys can be asynchronous to the clk_usb clock"
    /// (section 4.1.2.9).
    fn start_check(&self, cx: &mut BusCx) {
        let now = cx.time();
        let cycles = Time::from_ps(2_000_000_000_000_u64.div_ceil(USB_HZ));
        let is_early = now - self.sie_changed_at < cycles;
        if is_early && !cx.shared::<Shared>().clocks.usb_is_as_sys(now) {
            let by = "START_TRANS of SIE_CTRL, set less than two clk_usb cycles after the other \
                      bits,";
            let kind = FindingKind::SetupTime;
            cx.report(Finding { kind, net: None, time: now, by, component: () });
        }
    }

    /// A device has attached to the host at `speed`, or detached.
    ///
    /// After a reset the device attaches anew.
    fn speed_set(&mut self, speed: Option<Speed>) {
        self.speed = speed;
        (self.resets_bus, self.suspended, self.wakes) = (false, false, false);
        self.transfer = None;
        self.buffers.poll_end();
        self.speed_follow();
    }

    /// Have SPEED of SIE_STATUS as the bus is. It has the speed of the device
    /// but for while the host resets, suspends or resumes the bus, as on an
    /// RP2040 B1.
    fn speed_follow(&mut self) {
        let hidden = self.resets_bus || self.suspended || self.wakes;
        let shown = self.speed.filter(|_| !hidden);
        // "raised when a device is connected or disconnected (i.e. when
        // SIE_STATUS.SPEED changes)"
        if shown != self.speed_shown {
            self.speed_shown = shown;
            self.latched |= INT_HOST_CONN_DIS;
        }
    }

    /// "Host and device will go into suspend if neither Keep Alive / SOF frames
    /// are enabled" (table 425).
    fn host_suspend(&mut self) {
        self.suspended = true;
        self.status |= SUSPENDED;
        self.speed_follow();
    }

    /// "Host: Device has initiated a remote resume" (table 425).
    fn host_resume(&mut self) {
        self.suspended = false;
        self.status |= RESUME;
        self.speed_follow();
    }

    /// The host itself has ended the suspend of the bus, or begins to.
    /// SUSPENDED is clear then, as on an RP2040 B1.
    fn host_awake(&mut self) {
        self.suspended = false;
        self.status &= !SUSPENDED;
        self.speed_follow();
    }

    /// The host has resumed the bus.
    fn host_woken(&mut self) {
        self.wakes = false;
        self.speed_follow();
    }

    /// Whether the host starts frames on a bus at `speed`.
    fn starts_frames(&self, speed: Speed) -> bool {
        let enable = if speed == Speed::Full { SOF_EN } else { KEEP_ALIVE_EN };
        self.sie_ctrl & enable != 0
    }

    /// The host has sent the start of `frame`. It "will increment the frame
    /// number by 1 each time" (table 418).
    fn frame_sent(&mut self, frame: u16) {
        self.frame = frame;
        self.frame_next = (frame + 1) & FRAME;
        self.latched |= INT_HOST_SOF;
    }

    /// Write SIE_CTRL, with what it does at once.
    fn sie_ctrl_write(&mut self, value: u32, now: Time) -> Result<(), &'static str> {
        let own = if self.variant.is_rp2350 { EP0_STOP_ON_SHORT_PACKET } else { 0 };
        let refused = SIE_CTRL_UNMODELLED.iter().find(|(bits, _)| value & !own & bits != 0);
        if let Some((_, what)) = refused {
            return Err(what);
        }
        if value & WAKE != 0 {
            if !self.suspended {
                return Err(match self.is_host() {
                    true => "a resume of the bus (RESUME) that is not suspended",
                    false => "remote wakeup (RESUME) on a USB that is not suspended",
                });
            }
            self.wakes = true;
        }
        if value & RESET_BUS != 0 {
            if self.speed.is_none() {
                return Err("a reset of the bus (RESET_BUS) without a USB device");
            }
            self.resets_bus = true;
            self.speed_follow();
        }
        let kept = value & !SELF_CLEARING;
        if kept != self.sie_ctrl {
            self.sie_changed_at = now;
        }
        self.transfer_control(value)?;
        (self.sie_ctrl, self.written_in_reset) = (kept, false);
        Ok(())
    }

    /// Write a register of those that say how the controller and its PHY are
    /// connected, MAIN_CTRL or USB_MUXING to LINESTATE_TUNING.
    fn phy_write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let is_rp2350 = self.variant.is_rp2350;
        match offset {
            MAIN_CTRL if value & SIM_TIMING != 0 => {
                return unmodelled("the USB controller with timings for simulation (SIM_TIMING)");
            }
            MAIN_CTRL => {
                let own = if is_rp2350 { PHY_ISO } else { 0 };
                let was_on_bus = self.role().is_some();
                self.main_ctrl = value & (own | HOST_NDEVICE | CONTROLLER_EN);
                if self.is_isolated() && was_on_bus {
                    return unmodelled("the isolation of the USB PHY (PHY_ISO) on the bus");
                }
            }
            USB_MUXING if is_rp2350 && value & rp2350::USBPHY_AS_GPIO != 0 => {
                return unmodelled("the USB pins as GPIOs (USBPHY_AS_GPIO)");
            }
            USB_MUXING => {
                let own = if is_rp2350 { rp2350::SWAP_DPDM } else { 0 };
                self.muxing = value & (own | 0xF);
            }
            USB_PWR if value & !(VBUS_DETECT_OVERRIDE_EN | VBUS_DETECT) != 0 => {
                return unmodelled("the overrides in USB_PWR for host mode");
            }
            USB_PWR => self.pwr = value,
            USBPHY_DIRECT_OVERRIDE
                if value & OVERRIDES != 0 || is_rp2350 && value & RP2350_OVERRIDES != 0 =>
            {
                return unmodelled("the direct control of the USB PHY (USBPHY_DIRECT_OVERRIDE)");
            }
            // USBPHY_DIRECT does nothing without an override.
            USBPHY_DIRECT | USBPHY_DIRECT_OVERRIDE => {}
            USBPHY_TRIM => self.trim = value & TRIM,
            // embassy-rp zeroes everything up to INTS, and works on the chip.
            LINESTATE_TUNING if !is_rp2350 && value == 0 => {}
            LINESTATE_TUNING if is_rp2350 => self.own.write(offset, value)?,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// Take START_TRANS and STOP_TRANS as written to SIE_CTRL.
    fn transfer_control(&mut self, value: u32) -> Result<(), &'static str> {
        match (value & START_TRANS != 0, value & STOP_TRANS != 0) {
            (false, false) => {}
            _ if !self.is_host() => {
                return Err("START_TRANS or STOP_TRANS while the USB controller is a device");
            }
            (true, true) => return Err("START_TRANS and STOP_TRANS at once"),
            (false, true) => match &mut self.transfer {
                Some(transfer) if transfer.runs => transfer.stops = true,
                transfer => *transfer = None,
            },
            (true, false) => {
                let is_out = match value & (SEND_DATA | RECEIVE_DATA) {
                    0 => None,
                    SEND_DATA => Some(true),
                    RECEIVE_DATA => Some(false),
                    _ => return Err("START_TRANS with both SEND_DATA and RECEIVE_DATA"),
                };
                let setup = value & SEND_SETUP != 0;
                if !setup && is_out.is_none() {
                    return Err("START_TRANS without anything to send or receive");
                }
                if self.speed.is_none() {
                    return Err("START_TRANS without a USB device");
                }
                if self.transfer.is_some() {
                    return Err("START_TRANS while a USB transfer goes on");
                }
                let syncs = value & SOF_SYNC != 0;
                let after = Time::ZERO;
                self.transfer =
                    Some(Transfer { setup, is_out, syncs, after, runs: false, stops: false });
                self.buffers.host_start();
                self.own.naks = 0;
            }
        }
        Ok(())
    }

    /// The interrupt endpoints that are for an OUT, with the bits of
    /// INT_EP_CTRL.
    fn polled_outs(&self) -> u32 {
        let slots = self.polled.iter().enumerate();
        slots.filter(|(_, bits)| *bits & INTEP_DIR != 0).fold(0, |outs, (slot, _)| outs | 1 << slot)
    }

    /// How long the host waits before it tries again after a NAK: "the wait
    /// time in microseconds" (table 418).
    fn nak_delay(&self) -> Time {
        let shift = if self.speed == Some(Speed::Low) { 0 } else { DELAY_FS_SHIFT };
        Time::from_us((self.nak_poll >> shift & NAK_DELAY).into())
    }

    /// Whether the controller may read the buffer control register at
    /// `register` at any moment.
    fn is_reading(&self, register: usize) -> bool {
        match self.role() {
            None => false,
            Some(Role::Device) => true,
            Some(Role::Host) if register == BUFFER_CONTROLS.start => self.transfer.is_some(),
            Some(Role::Host) => {
                let slot = (register - BUFFER_CONTROLS.start) / 8;
                register.is_multiple_of(8) && self.int_ep_ctrl & 1 << slot != 0
            }
        }
    }

    // ---- the interrupt ----

    /// The events that erratum RP2040-E16 or RP2350-E12 lists as able to be
    /// lost.
    fn losable(&self) -> u32 {
        self.status & LOSABLE | self.latched & INT_HOST_SOF
    }

    fn vbus_detected(&self) -> bool {
        self.pwr & VBUS_DETECT_OVERRIDE_EN != 0 && self.pwr & VBUS_DETECT != 0
    }

    /// INTR.
    fn raw(&self) -> u32 {
        let vbus = if self.vbus_detected() { VBUS_DETECTED } else { 0 };
        let status = self.status | vbus;
        let any = |set: bool, bit: u32| if set { bit } else { 0 };
        FROM_STATUS
            .iter()
            .filter(|(_, source)| status & source != 0)
            .fold(self.latched, |interrupts, (interrupt, _)| interrupts | interrupt)
            | any(
                status & RESUME != 0,
                if self.is_host() { INT_HOST_RESUME } else { INT_DEV_RESUME },
            )
            | any(self.buffers.status() != 0, INT_BUFF_STATUS)
            | any(self.buffers.abort_done != 0, INT_ABORT_DONE)
            | any(self.buffers.stall_nak != 0, INT_EP_STALL_NAK)
            | any(self.own.stopped_on_nak, INT_EPX_STOPPED_ON_NAK)
    }

    /// The bits of INTE and INTF.
    fn interrupt_bits(&self) -> u32 {
        if self.variant.is_rp2350 { RP2350_INTERRUPTS } else { INTERRUPTS }
    }

    /// Note at `cycle` which interrupts were raised since the last look.
    fn note(&mut self, cycle: u64) {
        let ints = self.raw() & self.inte | self.intf;
        if self.raised_at != cycle {
            (self.fresh, self.raised_at) = (0, cycle);
        }
        self.fresh = (self.fresh | ints & !self.ints) & ints;
        self.ints = ints;
    }

    /// Read SIE_STATUS.
    ///
    /// The datasheet does not say what LINE_STATE has for each state of the
    /// bus. The Pico SDK's workaround for erratum RP2040-E5 has DP in the lower
    /// bit, and DM in the higher.
    fn status(&self, cx: &BusCx) -> u32 {
        let [dp, dm] = self.wires.connection.levels(cx.nets, cx.time());
        let high = |level, bit: u32| if level == Level::High { bit } else { 0 };
        let lines = if self.role().is_some() { high(dp, 1 << 2) | high(dm, 1 << 3) } else { 0 };
        let speed = match self.speed_shown {
            None => 0,
            Some(Speed::Low) => LOW_SPEED,
            Some(Speed::Full | Speed::High) => FULL_SPEED,
        };
        self.status | lines | speed | if self.vbus_detected() { VBUS_DETECTED } else { 0 }
    }
}

/// The events in SIE_STATUS that errata RP2040-E16 and RP2350-E12 list as able
/// to be lost, there or in INTR.
const LOSABLE: u32 = DATA_SEQ_ERROR
    | ACK_REC
    | RX_TIMEOUT
    | BIT_STUFF_ERROR
    | CRC_ERROR
    | TRANS_COMPLETE
    | SETUP_REC
    | STALL_REC
    | NAK_REC
    | RX_SHORT_PACKET;

/// Report an event that a system clock too slow for USB may lose on the chip.
///
/// Errata RP2040-E16 and RP2350-E12: the signals "are correctly registered"
/// only with a faster `clk_sys`, by "at least 10%".
fn sys_check(variant: &Variant, cx: &mut BusCx) {
    let sys_hz = cx.shared::<Shared>().clocks.sys_hz(cx.time()).unwrap_or(0);
    if 10 * sys_hz < 11 * USB_HZ {
        cx.report(Finding::erratum(cx.time(), variant.slow));
    }
}

impl Block for Usb {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let value = match offset {
            LINESTATE_TUNING | rp2350::SOF_TIMESTAMP_RAW.. if self.variant.is_rp2350 => {
                self.own.read(offset, cx)?
            }
            SIE_CTRL if self.written_in_reset => {
                return Err(Refused::Unmodelled("what SIE_CTRL holds after a write in reset"));
            }
            SOF_WR => return Err(Refused::Unmodelled("a read of SOF_WR, which is write-only")),
            ADDR_ENDP => u32::from(self.address) | u32::from(self.endpoint) << ENDPOINT_SHIFT,
            MAIN_CTRL => self.main_ctrl,
            SOF_RD => {
                self.latched &= !(INT_DEV_SOF | INT_HOST_SOF);
                u32::from(self.frame)
            }
            SIE_CTRL => self.sie_ctrl,
            SIE_STATUS => self.status(cx),
            BUFF_STATUS => self.buffers.status(),
            BUFF_CPU_SHOULD_HANDLE => self.buffers.should_handle(),
            EP_ABORT => self.buffers.abort,
            EP_ABORT_DONE => self.buffers.abort_done,
            EP_STALL_ARM => self.buffers.stall_arm,
            ADDR_ENDP1..=ADDR_ENDP15 => self.polled[offset as usize / 4],
            INT_EP_CTRL => self.int_ep_ctrl,
            NAK_POLL => self.nak_poll | self.own.nak_status(),
            EP_STATUS_STALL_NAK => self.buffers.stall_nak,
            USB_MUXING => self.muxing,
            USB_PWR => self.pwr,
            USBPHY_DIRECT => {
                return Err(Refused::Unmodelled("a read of the USB PHY's pins (USBPHY_DIRECT)"));
            }
            // A write that sets one is a fault.
            USBPHY_DIRECT_OVERRIDE => 0,
            USBPHY_TRIM => self.trim,
            INTR => self.raw(),
            INTE => self.inte,
            INTF => self.intf,
            INTS => self.raw() & self.inte | self.intf,
            _ => return Err(Refused::NoModel),
        };
        self.note(cx.cycle);
        Ok(value)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let mut new = self.clone();
        match offset {
            ADDR_ENDP => {
                new.address = (value & ADDRESS) as u8;
                new.endpoint = ((value & ENDPOINT) >> ENDPOINT_SHIFT) as u8;
            }
            ADDR_ENDP1..=ADDR_ENDP15 if value & INTEP_PREAMBLE != 0 => {
                return unmodelled("a low-speed USB device behind a hub (INTEP_PREAMBLE)");
            }
            ADDR_ENDP1..=ADDR_ENDP15 => {
                new.polled[offset as usize / 4] = value & (INTEP_DIR | ENDPOINT | ADDRESS);
            }
            INT_EP_CTRL => {
                new.int_ep_ctrl = value & INT_EP_ACTIVE;
                new.buffers.poll_added(new.int_ep_ctrl & !self.int_ep_ctrl);
            }
            // SOF_RD has the number at once, and the next frame the one after
            // it, as on an RP2040 B1.
            SOF_WR => {
                new.frame = value as u16 & FRAME;
                new.frame_next = (new.frame + 1) & FRAME;
            }
            SIE_CTRL => new.sie_ctrl_write(value, cx.time()).or_else(unmodelled)?,
            SIE_STATUS => {
                new.status &= !value;
                // "Cleared by writing to SIE_STATUS.SUSPENDED", and to
                // CONNECTED (table 439).
                if value & SUSPENDED != 0 {
                    new.latched &= !INT_DEV_SUSPEND;
                }
                if value & CONNECTED != 0 {
                    new.latched &= !INT_DEV_CONN_DIS;
                }
                // The speed itself stays: see the module.
                if value & SPEED != 0 {
                    new.latched &= !INT_HOST_CONN_DIS;
                }
            }
            BUFF_STATUS => new.buffers.handled(value),
            EP_ABORT if self.is_host() && value != 0 => {
                return unmodelled("EP_ABORT in host mode, as it is for a device only");
            }
            EP_ABORT => new.buffers.abort_set(value),
            NAK_POLL => {
                let own = if self.variant.is_rp2350 { rp2350::STOP_EPX_ON_NAK } else { 0 };
                new.nak_poll = value & (own | NAK_DELAY << DELAY_FS_SHIFT | NAK_DELAY);
                new.own.stopped_on_nak &= value & rp2350::EPX_STOPPED_ON_NAK == 0;
            }
            EP_ABORT_DONE => new.buffers.abort_done &= !value,
            EP_STALL_ARM => new.buffers.stall_arm = value & 3,
            EP_STATUS_STALL_NAK => new.buffers.stall_nak &= !value,
            MAIN_CTRL | USB_MUXING..=LINESTATE_TUNING => new.phy_write(offset, value)?,
            rp2350::SOF_TIMESTAMP_RAW.. if self.variant.is_rp2350 => {
                new.own.write(offset, value)?;
            }
            INTE => new.inte = value & self.interrupt_bits(),
            INTF => new.intf = value & self.interrupt_bits(),
            // Read-only: writes "are ignored" (appendix A.1.2).
            SOF_RD | BUFF_CPU_SHOULD_HANDLE | INTR | INTS => {}
            _ => return Err(Refused::NoModel),
        }
        new.check(cx)?;
        if new.pull_down() != self.pull_down() {
            for driver in self.wires.pull_downs {
                cx.drive(driver, new.pull_down());
            }
        }
        *self = new;
        if offset == SIE_CTRL && value & START_TRANS != 0 {
            self.start_check(cx);
        }
        self.share(cx);
        self.note(cx.cycle);
        Ok(())
    }

    fn clears(&self, offset: u32) -> u32 {
        match offset {
            SIE_STATUS | BUFF_STATUS | EP_ABORT_DONE | EP_STATUS_STALL_NAK => !0,
            _ if self.variant.is_rp2350 => rp2350::clears(offset),
            _ => 0,
        }
    }

    fn reset(&mut self) {
        *self = Usb {
            written_in_reset: self.written_in_reset,
            ..Usb::with(self.interrupt, self.wires, self.variant)
        };
    }

    fn reads_in_reset(&self) -> bool {
        true
    }

    fn write_in_reset(&mut self, offset: u32, value: u32) -> bool {
        let known = (offset, value) == (SIE_CTRL, self.variant.sie_ctrl | TRANSCEIVER_PD);
        self.written_in_reset |= known;
        known
    }

    /// An interrupt raised at one edge of `clk_usb` is requested from the next.
    fn interrupts(&self, cycle: u64) -> u64 {
        let fresh = if self.raised_at == cycle { self.fresh } else { 0 };
        if self.ints & !fresh != 0 { 1 << self.interrupt } else { 0 }
    }
}

/// The registers and the DPSRAM, on the bus.
#[derive(Clone)]
pub(crate) struct Controller {
    pub usb: Bus<Usb>,
    /// The address that the DPSRAM starts at.
    start: u32,
    dpsram: Vec<u8>,
    settling: Settling,
}

impl Controller {
    pub(crate) fn new(usb: Bus<Usb>, dpsram: u32) -> Controller {
        Controller {
            usb,
            start: dpsram,
            dpsram: vec![0; DPSRAM_SIZE as usize],
            settling: Settling::default(),
        }
    }

    /// The bytes of the DPSRAM that an access is to, if it is to that.
    fn span(&self, address: u32, size: Size) -> Option<std::ops::Range<usize>> {
        let start = address.checked_sub(self.start).filter(|start| *start < DPSRAM_SIZE)? as usize;
        Some(start..start + size.bytes() as usize)
    }

    fn reset_check(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        match self.usb.in_reset(cx) {
            true => Err(PeripheralFault::Unmodelled {
                what: "an access to the USB controller's DPSRAM while RESETS holds it in reset",
            }),
            false => Ok(()),
        }
    }

    /// Report an AVAILABLE that firmware has set in the buffer control register
    /// at `register`, which was `old`, too early.
    ///
    /// The bit "should be set separately to the rest of the data in the buffer
    /// control register", so that "at least one clk_usb cycle has passed". That
    /// "is not necessary" if both clocks run "at the same frequency" (section
    /// 4.1.2.7.1).
    fn available_check(&mut self, register: usize, old: u32, cx: &mut BusCx) {
        let new = word(&self.dpsram, register);
        if register == BUFFER_CONTROLS.start {
            self.usb.block.buffers.host_written();
        }
        let period = Time::from_ps(1_000_000_000_000_u64.div_ceil(USB_HZ));
        let now = cx.time();
        if !self.settling.is_early(register, old, new, now, period) {
            return;
        }
        // The RP2350's device takes a register only if it reads it twice alike.
        let usb = &self.usb.block;
        let reads_twice =
            usb.role() == Some(Role::Device) && usb.own.fixes(rp2350::DOUBLE_READ_FIX);
        if usb.is_reading(register)
            && !reads_twice
            && !cx.shared::<Shared>().clocks.usb_is_as_sys(now)
        {
            let by = "AVAILABLE of a USB buffer control register, set less than a clk_usb cycle \
                      after the bits next to it,";
            let kind = FindingKind::SetupTime;
            cx.report(Finding { kind, net: None, time: now, by, component: () });
        }
    }
}

/// The DPSRAM "Supports 8/16/32-bit accesses", and "does not support set /
/// clear aliases" (section 4.1.2.7).
impl MemoryMapped for Controller {
    fn read(&mut self, address: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let Some(span) = self.span(address, size) else {
            return self.usb.read(address, size, cx);
        };
        self.usb.clock_check(cx)?;
        self.reset_check(cx)?;
        cx.shared::<Shared>().accesses.count(address);
        let bytes = self.dpsram[span].iter().rev();
        Ok(bytes.fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(span) = self.span(address, size) else {
            return self.usb.write(address, size, value, cx);
        };
        self.usb.clock_check(cx)?;
        self.reset_check(cx)?;
        cx.shared::<Shared>().accesses.count(address);
        let register = span.start & !3;
        let old = BUFFER_CONTROLS.contains(&register).then(|| word(&self.dpsram, register));
        for (byte, value) in self.dpsram[span].iter_mut().zip(value.to_le_bytes()) {
            *byte = value;
        }
        if let Some(old) = old {
            self.available_check(register, old, cx);
        }
        Ok(())
    }
}

impl Registers for Controller {
    fn interrupts(&self, cycle: u64) -> u64 {
        self.usb.block.interrupts(cycle)
    }

    /// The DPSRAM keeps what it holds, as an SRAM has no reset.
    fn reset_alone(&mut self, initial: &Controller, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.usb.clone_from(&initial.usb);
        Ok(())
    }

    /// The DPSRAM keeps what it holds, but for a loss of power.
    fn reset(&mut self, initial: &Controller, cause: Reset, _: &mut BusCx) {
        self.usb.clone_from(&initial.usb);
        if matches!(cause, Reset::PowerOn | Reset::Standby | Reset::Shutdown) {
            self.dpsram.fill(0);
        }
    }
}
