//! The USB controller as a full-speed device: RP2040 datasheet section 4.1.
//!
//! It has two blocks on the bus, the registers and the DPSRAM. This has the
//! registers, [`buffers`] what the controller does with the buffers that the
//! DPSRAM holds and describes, and [`bus`] its side of the bus.
//!
//! The controller runs on `clk_usb`, in a clock domain of its own. That has to
//! be at 48 MHz (section 4.1.2.1), and is a fault otherwise. The model goes at
//! exactly 48 MHz for one within 0.25% of it, the limit of USB 2.0 section
//! 7.1.11. An event on the bus while the system clock is not faster by 10% is a
//! finding, as the chip may lose it (erratum RP2040-E16).
//!
//! So is an AVAILABLE that firmware sets in a buffer control register together
//! with the bits next to it, or less than a cycle of `clk_usb` after them. The
//! controller may see it before the others then (section 4.1.2.7.1). The
//! datasheet's example, `dev_lowlevel`, does that. It is none while the device
//! is not attached, or with both clocks at one frequency.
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
//! The model is of a B2 chip, which has errata RP2040-E2 and RP2040-E5 fixed.
//!
//! Not modelled, and a fault:
//!
//! - host mode, and the registers that only it has
//! - remote wakeup (RESUME of SIE_CTRL) while the bus is not suspended
//! - the overrides and the trim of the PHY, its weaker pull-up (RPU_OPT) and
//!   the direct drive of its pins
//! - VBUS detection by a pin
//! - another answer than an ACK to the data of an IN, such as a NAK
// TODO: check on hardware: whether TRANSCEIVER_PD written in reset is set after
// it, whether a reset of the bus clears the device's address (the model: no, as
// TinyUSB does it), when CONNECTED is set (the model: as a reset of the bus
// ends, by erratum RP2040-E5) and cleared (the model: as the device detaches),
// whether SUSPENDED is cleared as the bus resumes (the model: yes), what the
// controller answers to an OUT with the wrong data PID (the model: ACK, and it
// drops the data, by USB 2.0 section 8.6.3), whether it checks that PID while
// the buffer is not available (the model: no), whether a STALL needs AVAILABLE
// for an OUT (the model: no, as TinyUSB does not set it), whether an endpoint
// that is not enabled answers (the model: no), for how long the device drives
// a remote wakeup (the model: 10 ms), when RESUME of SIE_CTRL clears itself
// (the model: at once), and what it does if the bus is not suspended, whether
// a hung controller sets a bit of SIE_STATUS for the corrupted ACK or answers
// EP_ABORT (the model: neither), and of an
// isochronous endpoint, whether an IN has the data PID of its buffer control
// register (the model: yes), whether an IN ends with a status phase (the model:
// yes, though section 4.1.2.8.2 has it "go to idle", as its buffer would never
// be free again otherwise), and whether data with an error uses up the buffer
// (the model: no).

use microsim_core::peripheral::task::Registers;
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, FindingKind, PeripheralFault, sim};
use microsim_proto::usb::{Connection, Pins};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::clocks::USB_HZ;

mod buffers;
mod bus;
#[cfg(test)]
mod tests;

use buffers::{BUFFER_CONTROLS, Buffers, Settling, word};
pub(crate) use bus::run;

const ADDR_ENDP: u32 = 0x00;
const MAIN_CTRL: u32 = 0x40;
const SOF_RD: u32 = 0x48;
const SIE_CTRL: u32 = 0x4C;
const SIE_STATUS: u32 = 0x50;
const BUFF_STATUS: u32 = 0x58;
const BUFF_CPU_SHOULD_HANDLE: u32 = 0x5C;
const EP_ABORT: u32 = 0x60;
const EP_ABORT_DONE: u32 = 0x64;
const EP_STALL_ARM: u32 = 0x68;
const EP_STATUS_STALL_NAK: u32 = 0x70;
const USB_MUXING: u32 = 0x74;
const USB_PWR: u32 = 0x78;
const INTR: u32 = 0x8C;
const INTE: u32 = 0x90;
const INTF: u32 = 0x94;
const INTS: u32 = 0x98;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "ADDR_ENDP", offset: ADDR_ENDP, reset: Some(0) },
    Modelled { name: "MAIN_CTRL", offset: MAIN_CTRL, reset: Some(0) },
    Modelled { name: "SOF_RD", offset: SOF_RD, reset: Some(0) },
    Modelled { name: "SIE_CTRL", offset: SIE_CTRL, reset: Some(0) },
    Modelled { name: "SIE_STATUS", offset: SIE_STATUS, reset: Some(0) },
    Modelled { name: "BUFF_STATUS", offset: BUFF_STATUS, reset: Some(0) },
    Modelled { name: "BUFF_CPU_SHOULD_HANDLE", offset: BUFF_CPU_SHOULD_HANDLE, reset: Some(0) },
    Modelled { name: "EP_ABORT", offset: EP_ABORT, reset: Some(0) },
    Modelled { name: "EP_ABORT_DONE", offset: EP_ABORT_DONE, reset: Some(0) },
    Modelled { name: "EP_STALL_ARM", offset: EP_STALL_ARM, reset: Some(0) },
    Modelled { name: "EP_STATUS_STALL_NAK", offset: EP_STATUS_STALL_NAK, reset: Some(0) },
    Modelled { name: "USB_MUXING", offset: USB_MUXING, reset: Some(0) },
    Modelled { name: "USB_PWR", offset: USB_PWR, reset: Some(0) },
    Modelled { name: "INTR", offset: INTR, reset: Some(0) },
    Modelled { name: "INTE", offset: INTE, reset: Some(0) },
    Modelled { name: "INTF", offset: INTF, reset: Some(0) },
    Modelled { name: "INTS", offset: INTS, reset: Some(0) },
];

/// ADDRESS of ADDR_ENDP (table 419).
const ADDRESS: u32 = 0x7F;

// MAIN_CTRL (table 421).
const SIM_TIMING: u32 = 1 << 31;
const HOST_NDEVICE: u32 = 1 << 1;
const CONTROLLER_EN: u32 = 1 << 0;

// SIE_CTRL (table 424).
const EP0_INT_STALL: u32 = 1 << 31;
const EP0_DOUBLE_BUF: u32 = 1 << 30;
const EP0_INT_1BUF: u32 = 1 << 29;
const EP0_INT_2BUF: u32 = 1 << 28;
const EP0_INT_NAK: u32 = 1 << 27;
const TRANSCEIVER_PD: u32 = 1 << 18;
const PULLUP_EN: u32 = 1 << 16;
/// It clears itself, and so is not in what the model keeps.
const WAKE: u32 = 1 << 12;
const SIE_CTRL_BITS: u32 = EP0_INT_STALL
    | EP0_DOUBLE_BUF
    | EP0_INT_1BUF
    | EP0_INT_2BUF
    | EP0_INT_NAK
    | TRANSCEIVER_PD
    | PULLUP_EN
    | WAKE;
/// What the rest of SIE_CTRL is, for the fault.
const SIE_CTRL_UNMODELLED: [(u32, &str); 4] = [
    (7 << 24, "the direct drive of the USB pins (DIRECT_EN, DIRECT_DP, DIRECT_DM)"),
    (1 << 17, "the weaker pull-up of the USB PHY (RPU_OPT)"),
    (0xAF5F, "a bit of SIE_CTRL for host mode"),
    (!SIE_CTRL_BITS, "a reserved bit of SIE_CTRL"),
];

// SIE_STATUS (table 425).
const DATA_SEQ_ERROR: u32 = 1 << 31;
const ACK_REC: u32 = 1 << 30;
const RX_TIMEOUT: u32 = 1 << 27;
const BIT_STUFF_ERROR: u32 = 1 << 25;
const CRC_ERROR: u32 = 1 << 24;
const BUS_RESET: u32 = 1 << 19;
const TRANS_COMPLETE: u32 = 1 << 18;
const SETUP_REC: u32 = 1 << 17;
const CONNECTED: u32 = 1 << 16;
const RESUME: u32 = 1 << 11;
const SUSPENDED: u32 = 1 << 4;
const VBUS_DETECTED: u32 = 1 << 0;

// USB_MUXING (table 434).
const SOFTCON: u32 = 1 << 3;
const TO_PHY: u32 = 1 << 0;

// USB_PWR (table 435).
const VBUS_DETECT_OVERRIDE_EN: u32 = 1 << 3;
const VBUS_DETECT: u32 = 1 << 2;

// INTR, INTE, INTF and INTS (tables 439 to 442).
const INT_EP_STALL_NAK: u32 = 1 << 19;
const INT_ABORT_DONE: u32 = 1 << 18;
const INT_DEV_SOF: u32 = 1 << 17;
const INT_DEV_SUSPEND: u32 = 1 << 14;
const INT_DEV_CONN_DIS: u32 = 1 << 13;
const INT_BUFF_STATUS: u32 = 1 << 4;
const INTERRUPTS: u32 = 0xF_FFFF;
/// The interrupts whose source is a bit of SIE_STATUS, with the bit.
const FROM_STATUS: [(u32, u32); 9] = [
    (1 << 16, SETUP_REC),
    (1 << 15, RESUME),
    (1 << 12, BUS_RESET),
    (1 << 11, VBUS_DETECTED),
    (1 << 9, CRC_ERROR),
    (1 << 8, BIT_STUFF_ERROR),
    (1 << 6, RX_TIMEOUT),
    (1 << 5, DATA_SEQ_ERROR),
    (1 << 3, TRANS_COMPLETE),
];

/// "The DPSRAM is accessible as a 32-bit wide memory at address 0 of the USB
/// controller (0x50100000)", of 4 kB (section 4.1.2.7).
const DPSRAM_SIZE: usize = 0x1000;

/// The pull-up on DP with RPU_OPT clear, "1K2" (table 424).
const PULL_UP: Electrical = Electrical { pull_up: 1200.0, ..Electrical::PLACEHOLDER };

/// What tells the controller that RESETS holds it in reset: a net inside the
/// chip, which is high then.
#[derive(Clone, Copy)]
pub(crate) struct Held(NetId, DriverId);

impl Held {
    pub(crate) fn new(sim: &mut sim::Builder) -> Held {
        let net = sim.net_add("USBCTRL_RESET");
        Held(net, sim.driver_add(net, Electrical::PLACEHOLDER))
    }

    pub(crate) fn drive(self, held: bool, cx: &mut BusCx) {
        cx.drive(self.1, if held { Drive::High } else { Drive::Low });
    }
}

/// What the device is wired to.
#[derive(Clone, Copy)]
struct Wires {
    pins: Pins,
    connection: Connection,
    pull_up: DriverId,
    held: Held,
}

#[derive(Clone)]
pub(crate) struct Usb {
    interrupt: u32,
    wires: Wires,
    address: u8,
    main_ctrl: u32,
    sie_ctrl: u32,
    /// SIE_CTRL was written while the controller was in reset, and not
    /// since.
    written_in_reset: bool,
    muxing: u32,
    pwr: u32,
    /// The bits of SIE_STATUS of the type WC.
    status: u32,
    frame: u16,
    /// The bus is suspended, whatever firmware has cleared of SIE_STATUS.
    suspended: bool,
    /// Firmware has set RESUME of SIE_CTRL, and the device is to wake the host
    /// or does.
    wakes: bool,
    /// It has met erratum RP2040-E15, and "must be reset".
    hung: bool,
    buffers: Buffers,
    /// DEV_SOF, DEV_SUSPEND and DEV_CONN_DIS of INTR, which are bits of their
    /// own.
    latched: u32,
    inte: u32,
    intf: u32,
    /// INTS as it was last looked at, and the interrupts of it that were raised
    /// at the cycle `raised_at`.
    ints: u32,
    fresh: u32,
    raised_at: u64,
    /// How often RESETS had put the controller into reset when the registers
    /// were last looked at.
    resets: u32,
}

impl Usb {
    pub(crate) fn new(
        sim: &mut sim::Builder,
        [dp, dm]: [NetId; 2],
        held: Held,
        interrupt: u32,
    ) -> Usb {
        let pins = Pins { dp, dm };
        let connection = Connection::new(sim, pins, "the RP2040's USB controller");
        let wires = Wires { pins, connection, pull_up: sim.driver_add(dp, PULL_UP), held };
        Usb::with(interrupt, wires)
    }

    /// The controller after reset.
    fn with(interrupt: u32, wires: Wires) -> Usb {
        Usb {
            interrupt,
            wires,
            address: 0,
            main_ctrl: 0,
            sie_ctrl: 0,
            written_in_reset: false,
            muxing: 0,
            pwr: 0,
            status: 0,
            frame: 0,
            suspended: false,
            wakes: false,
            hung: false,
            buffers: Buffers::default(),
            latched: 0,
            inte: 0,
            intf: 0,
            ints: 0,
            fresh: 0,
            raised_at: 0,
            resets: 0,
        }
    }

    /// Reset the registers if RESETS has put the controller into reset since
    /// they were last looked at.
    fn sync(&mut self, cx: &BusCx) {
        let resets = cx.shared::<Shared>().usb_resets;
        if resets != self.resets {
            self.reset();
            (self.written_in_reset, self.resets) = (false, resets);
        }
    }

    fn is_attached(&self) -> bool {
        self.sie_ctrl & PULLUP_EN != 0
    }

    /// Whether the model has the controller as it is set up, which it only
    /// needs while the device is attached.
    fn check(&self, cx: &BusCx) -> Result<(), Refused> {
        if !self.is_attached() {
            return Ok(());
        }
        let vbus = VBUS_DETECT_OVERRIDE_EN | VBUS_DETECT;
        Err(Refused::Unmodelled(if self.main_ctrl & CONTROLLER_EN == 0 {
            "a USB device attached with the controller disabled (CONTROLLER_EN)"
        } else if self.muxing != TO_PHY | SOFTCON {
            "a USB device attached with USB_MUXING other than TO_PHY and SOFTCON"
        } else if self.pwr & vbus != vbus {
            "a USB device attached without VBUS_DETECT and its override in USB_PWR"
        } else if self.sie_ctrl & TRANSCEIVER_PD != 0 {
            "a USB device attached with its transceiver powered down (TRANSCEIVER_PD)"
        } else if !cx.shared::<Shared>().clocks.usb_runs(cx.time()) {
            "a USB device attached without a clk_usb of 48 MHz"
        } else {
            return Ok(());
        }))
    }

    /// Tell the clocks that the device has attached, or detached.
    fn share(&self, cx: &mut BusCx) {
        let attached = self.is_attached();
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
        if self.status & CONNECTED != 0 {
            self.status &= !CONNECTED;
            self.latched |= INT_DEV_CONN_DIS;
        }
    }

    fn start_of_frame(&mut self, frame: u16) {
        self.frame = frame;
        self.latched |= INT_DEV_SOF;
    }

    // ---- the interrupt ----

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
            | any(self.buffers.status() != 0, INT_BUFF_STATUS)
            | any(self.buffers.abort_done != 0, INT_ABORT_DONE)
            | any(self.buffers.stall_nak != 0, INT_EP_STALL_NAK)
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
        let high = |net, bit: u32| if cx.nets.level(net) == Level::High { bit } else { 0 };
        let Pins { dp, dm } = self.wires.pins;
        let lines = if self.is_attached() { high(dp, 1 << 2) | high(dm, 1 << 3) } else { 0 };
        self.status | lines | if self.vbus_detected() { VBUS_DETECTED } else { 0 }
    }
}

/// The events in SIE_STATUS that erratum RP2040-E16 lists as able to be lost,
/// there or in INTR.
const LOSABLE: u32 = DATA_SEQ_ERROR
    | ACK_REC
    | RX_TIMEOUT
    | BIT_STUFF_ERROR
    | CRC_ERROR
    | TRANS_COMPLETE
    | SETUP_REC;

/// Report an event that a system clock too slow for USB may lose on the chip.
///
/// Erratum RP2040-E16: the signals "are correctly registered" only with a
/// faster `clk_sys`, by "at least 10%".
fn sys_check(cx: &mut BusCx) {
    let sys_hz = cx.shared::<Shared>().clocks.sys_hz(cx.time()).unwrap_or(0);
    if 10 * sys_hz < 11 * USB_HZ {
        let by = "RP2040-E16, a USB event with clk_sys less than 10% faster than clk_usb";
        cx.report(Finding::erratum(cx.time(), by));
    }
}

impl Block for Usb {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.sync(cx);
        let value = match offset {
            SIE_CTRL if self.written_in_reset => {
                return Err(Refused::Unmodelled("what SIE_CTRL holds after a write in reset"));
            }
            ADDR_ENDP => u32::from(self.address),
            MAIN_CTRL => self.main_ctrl,
            SOF_RD => {
                self.latched &= !INT_DEV_SOF;
                u32::from(self.frame)
            }
            SIE_CTRL => self.sie_ctrl,
            SIE_STATUS => self.status(cx),
            BUFF_STATUS => self.buffers.status(),
            BUFF_CPU_SHOULD_HANDLE => self.buffers.should_handle(),
            EP_ABORT => self.buffers.abort,
            EP_ABORT_DONE => self.buffers.abort_done,
            EP_STALL_ARM => self.buffers.stall_arm,
            EP_STATUS_STALL_NAK => self.buffers.stall_nak,
            USB_MUXING => self.muxing,
            USB_PWR => self.pwr,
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
        self.sync(cx);
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        let mut new = self.clone();
        match offset {
            ADDR_ENDP if value & !ADDRESS != 0 => {
                return unmodelled("ENDPOINT of ADDR_ENDP, for host mode");
            }
            ADDR_ENDP => new.address = value as u8,
            MAIN_CTRL if value & HOST_NDEVICE != 0 => {
                return unmodelled("the USB controller in host mode (HOST_NDEVICE)");
            }
            MAIN_CTRL if value & SIM_TIMING != 0 => {
                return unmodelled("the USB controller with timings for simulation (SIM_TIMING)");
            }
            MAIN_CTRL => new.main_ctrl = value & CONTROLLER_EN,
            SIE_CTRL => {
                let refused = SIE_CTRL_UNMODELLED.iter().find(|(bits, _)| value & bits != 0);
                if let Some((_, what)) = refused {
                    return unmodelled(what);
                }
                if value & WAKE != 0 {
                    if !self.suspended {
                        return unmodelled("remote wakeup (RESUME) on a USB that is not suspended");
                    }
                    new.wakes = true;
                }
                (new.sie_ctrl, new.written_in_reset) = (value & !WAKE, false);
            }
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
            }
            BUFF_STATUS => new.buffers.handled(value),
            EP_ABORT => new.buffers.abort_set(value),
            EP_ABORT_DONE => new.buffers.abort_done &= !value,
            EP_STALL_ARM => new.buffers.stall_arm = value & 3,
            EP_STATUS_STALL_NAK => new.buffers.stall_nak &= !value,
            USB_MUXING => new.muxing = value & 0xF,
            USB_PWR if value & !(VBUS_DETECT_OVERRIDE_EN | VBUS_DETECT) != 0 => {
                return unmodelled("the overrides in USB_PWR for host mode");
            }
            USB_PWR => new.pwr = value,
            INTE => new.inte = value & INTERRUPTS,
            INTF => new.intf = value & INTERRUPTS,
            // Read-only: writes "are ignored" (appendix A.1.2).
            SOF_RD | BUFF_CPU_SHOULD_HANDLE | INTR | INTS => {}
            _ => return Err(Refused::NoModel),
        }
        new.check(cx)?;
        *self = new;
        self.share(cx);
        self.note(cx.cycle);
        Ok(())
    }

    fn clears(&self, offset: u32) -> u32 {
        match offset {
            SIE_STATUS | BUFF_STATUS | EP_ABORT_DONE | EP_STATUS_STALL_NAK => !0,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        *self = Usb {
            written_in_reset: self.written_in_reset,
            resets: self.resets,
            ..Usb::with(self.interrupt, self.wires)
        };
    }

    fn reads_in_reset(&self) -> bool {
        true
    }

    fn write_in_reset(&mut self, offset: u32, value: u32) -> bool {
        let known = (offset, value) == (SIE_CTRL, TRANSCEIVER_PD);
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
            dpsram: vec![0; DPSRAM_SIZE],
            settling: Settling::default(),
        }
    }

    /// The bytes of the DPSRAM that an access is to, if it is to that.
    fn span(&self, address: u32, size: Size) -> Option<std::ops::Range<usize>> {
        let start = address.checked_sub(self.start)? as usize;
        (start < DPSRAM_SIZE).then(|| start..start + size.bytes() as usize)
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
        let period = Time::from_ps(1_000_000_000_000_u64.div_ceil(USB_HZ));
        let now = cx.time();
        if !self.settling.is_early(register, old, new, now, period) {
            return;
        }
        self.usb.block.sync(cx);
        if self.usb.block.is_attached() && !cx.shared::<Shared>().clocks.usb_is_as_sys(now) {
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
    fn reset(&mut self, initial: &Controller, cause: Reset, _: &mut BusCx) {
        self.usb.clone_from(&initial.usb);
        if cause == Reset::PowerOn {
            self.dpsram.fill(0);
        }
    }
}
