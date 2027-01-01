//! The USB Serial/JTAG controller: a full-speed USB device with a serial port.
//! TRM 1.4 chapter 30.
//!
//! The hardware answers the host, in [`mod@bus`], with the descriptors in
//! [`mod@descriptors`]. Firmware only sees the bytes of the serial port, in a
//! buffer of 64 for each direction. That to the host is the host's from the
//! 64th byte or WR_DONE on, until the host has read it. WR_DONE with an empty
//! buffer sends a packet without data, as ESP-IDF's driver relies on, and does
//! nothing while the buffer is the host's.
//!
//! The endpoints are EP1 for the data of the serial port, EP2 IN for its
//! notifications, which never come, and EP2 OUT and EP3 IN for JTAG.
//!
//! # Resets
//!
//! By RTS without DTR the host resets the chip, after the status stage of the
//! request that changes them. "The USB Serial/JTAG Controller itself is not
//! affected by SRST" (section 30.3.4): here it keeps its state, with its
//! registers, through every reset but that of the chip, so that the host does
//! not lose it.
//!
//! Table 30.4-2 names clearing RTS "Exit reset", as if the chip was held until
//! then. Table 30.4-1 clears the download flag with the same step, and the chip
//! would not see the flag if it was. Here the reset is a pulse.
// TODO: measure on hardware:
// - whether RTS holds the chip in reset, and whether a request that repeats the lines resets it
//   again, which here it does not
// - which resets the controller keeps which of its state through
// - what becomes of the buffers with a reset of the bus, here nothing
// - whether WR_DONE does something while the buffer is the host's
// - whether SERIAL_OUT_RECV_PKT comes for a packet without data, as it does here
// - whether D+ keeps its pull-up with USB_PAD_ENABLE clear, as ESP-IDF's `gpio_ll_pullup_dis`
//   suggests
//!
//! # Clocks
//!
//! The device runs from the 48 MHz of the PLL, and firmware's accesses take
//! effect at once. It needs the PLL, and APB_CLK with 10 MHz or more, with
//! which it "will still function with most hosts" (section 30.4). A token to it
//! without them is a fault.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - JTAG: commands to EP2, and the requests that set its clock and its lines
//! - a reset with the download flag set
//! - the states and addresses of the endpoints, USB_SERIAL_JTAG_*_EPn_ST
//! - in CONF0: an external PHY, D+ and D- exchanged, other input thresholds,
//!   and pulls but the pull-up of D+
//! - the test of the pads, and the memory without its power

mod bus;
mod descriptors;

use std::collections::VecDeque;

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{self, Time};
use microsim_proto::usb::packet::DataPid;
use microsim_proto::usb::{Connection, Pins};

pub(crate) use self::bus::run;
use self::descriptors::descriptor;
use crate::Shared;
use crate::block::{Model, READ_ONLY, Refused, WRITE_ONLY, is_chip_reset};
use crate::pads::usb_pads_set;
use crate::rtc_cntl::Cause;
use crate::system::USB_DEVICE;

const EP1: u32 = 0x00;
const EP1_CONF: u32 = 0x04;
const INT_RAW: u32 = 0x08;
const INT_ST: u32 = 0x0C;
const INT_ENA: u32 = 0x10;
const INT_CLR: u32 = 0x14;
const CONF0: u32 = 0x18;
const TEST: u32 = 0x1C;
const JFIFO_ST: u32 = 0x20;
const FRAM_NUM: u32 = 0x24;
const MISC_CONF: u32 = 0x44;
const MEM_CONF: u32 = 0x48;
const DATE: u32 = 0x80;

/// The fields of USB_SERIAL_JTAG_EP1_CONF_REG (register 30.6).
const WR_DONE: u32 = 1 << 0;
const SERIAL_IN_EP_DATA_FREE: u32 = 1 << 1;
const SERIAL_OUT_EP_DATA_AVAIL: u32 = 1 << 2;

/// The interrupts, by their bits in USB_SERIAL_JTAG_INT_RAW_REG (register
/// 30.16).
const SOF: u32 = 1 << 1;
const SERIAL_OUT_RECV_PKT: u32 = 1 << 2;
const SERIAL_IN_EMPTY: u32 = 1 << 3;
const PID_ERR: u32 = 1 << 4;
const CRC5_ERR: u32 = 1 << 5;
const CRC16_ERR: u32 = 1 << 6;
const STUFF_ERR: u32 = 1 << 7;
const IN_TOKEN_REC_IN_EP1: u32 = 1 << 8;
const USB_BUS_RESET: u32 = 1 << 9;
const OUT_EP1_ZERO_PAYLOAD: u32 = 1 << 10;
const OUT_EP2_ZERO_PAYLOAD: u32 = 1 << 11;
const INTERRUPTS: u32 = 0xFFF;

/// The fields of USB_SERIAL_JTAG_CONF0_REG (register 30.2).
const PHY_SEL: u32 = 1 << 0;
const EXCHG_PINS: u32 = 3 << 1;
const VREF_OVERRIDE: u32 = 1 << 7;
const PAD_PULL_OVERRIDE: u32 = 1 << 8;
const DP_PULLUP: u32 = 1 << 9;
const OTHER_PULLS: u32 = 7 << 10;
const PULLUP_VALUE: u32 = 1 << 13;
const USB_PAD_ENABLE: u32 = 1 << 14;
const CONF0_BITS: u32 = 0x7FFF;

/// The fields of USB_SERIAL_JTAG_JFIFO_ST_REG (register 30.7): both FIFOs are
/// empty, as JTAG has no model.
const JFIFOS_EMPTY: u32 = 1 << 2 | 1 << 6;
const JFIFO_RESETS: u32 = 3 << 8;

const USB_MEM_PD: u32 = 1 << 0;
const USB_MEM_CLK_EN: u32 = 1 << 1;

/// The clock of the PHY in Hz (section 30.2).
pub(crate) const HZ: u64 = 48_000_000;

/// The size of a packet and of a buffer (section 30.3.1).
const PACKET: usize = 64;

/// The lowest APB_CLK that the device works with, in Hz (section 30.4).
const APB_LEAST_HZ: u64 = 10_000_000;

/// The pull-ups of D+ in ohms, by PULLUP_VALUE (register 30.2).
const PULL_UPS: [f64; 2] = [2200.0, 1100.0];

/// The directions of an endpoint, as an index.
const OUT: usize = 0;
const IN: usize = 1;

/// The endpoints for each direction, with endpoint 0 (section 30.2).
const ENDPOINTS: [usize; 2] = [3, 4];

/// What the line coding always is: 9600 Bd, one stop bit, no parity and 8 data
/// bits (table 30.3-1).
const LINE_CODING: [u8; 7] = [0x80, 0x25, 0, 0, 0, 0, 8];

/// What connects the device to the bus.
#[derive(Clone, Copy)]
pub(crate) struct Wires {
    pins: Pins,
    connection: Connection,
    /// By PULLUP_VALUE.
    pull_ups: [DriverId; 2],
}

impl Wires {
    pub fn new(sim: &mut sim::Builder, dp: NetId, dm: NetId) -> Wires {
        let pins = Pins { dp, dm };
        let connection = Connection::new(sim, pins, "the ESP32-C3's USB Serial/JTAG");
        let pull_ups = PULL_UPS
            .map(|pull_up| sim.driver_add(dp, Electrical { pull_up, ..Electrical::PLACEHOLDER }));
        Wires { pins, connection, pull_ups }
    }
}

/// What the device does once the host has taken the status stage.
#[derive(Clone, Copy)]
enum Action {
    Nothing,
    Address(u8),
    Configure(u8),
    /// DTR and RTS.
    Lines([bool; 2]),
}

/// What endpoint 0 does since the last SETUP.
#[derive(Clone)]
enum Control {
    /// It sends data, and the host wants so many bytes more.
    Send(Vec<u8>, usize),
    /// It takes so many bytes more.
    Take(usize),
    /// The status stage of a request to the device, and of one to the host.
    StatusIn(Action),
    StatusOut,
    Stalled,
}

/// How the device answers a token.
enum Answer {
    /// Take the data, or send this.
    Data(DataPid, Vec<u8>),
    Nak,
    Stall,
    Nothing,
}

#[derive(Clone)]
pub(crate) struct UsbDevice {
    /// The bit of its interrupt among the sources of the interrupt matrix.
    source: u32,
    /// The address of the RTC controller.
    rtc_cntl: u32,
    mac: [u8; 6],
    wires: Wires,
    int_raw: u32,
    int_ena: u32,
    conf0: u32,
    jfifo_resets: u32,
    misc_conf: u32,
    mem_conf: u32,
    date: u32,
    /// The chip was let out of the reset that the device starts with.
    is_started: bool,
    /// The device's address, once the host has reset it.
    address: Option<u8>,
    configuration: u8,
    /// By direction and number, as the next two.
    toggles: [[DataPid; 4]; 2],
    halted: [[bool; 4]; 2],
    control: Control,
    /// The number of the last frame.
    frame: u16,
    /// What firmware has for the host, and whether it is the host's.
    tx: Vec<u8>,
    is_flushed: bool,
    rx: VecDeque<u8>,
    /// DTR and RTS.
    lines: [bool; 2],
    /// The chip is to start in the download mode.
    downloads: bool,
}

impl UsbDevice {
    pub fn new(source: u32, rtc_cntl: u32, mac: [u8; 6], wires: Wires) -> UsbDevice {
        UsbDevice {
            source,
            rtc_cntl,
            mac,
            wires,
            int_raw: SERIAL_IN_EMPTY,
            int_ena: 0,
            conf0: USB_PAD_ENABLE | DP_PULLUP,
            jfifo_resets: 0,
            misc_conf: 0,
            mem_conf: USB_MEM_CLK_EN,
            date: 0x0200_7300,
            is_started: false,
            address: None,
            configuration: 0,
            toggles: [[DataPid::Data0; 4]; 2],
            halted: [[false; 4]; 2],
            control: Control::Stalled,
            frame: 0,
            tx: Vec::new(),
            is_flushed: false,
            rx: VecDeque::new(),
            lines: [false; 2],
            downloads: false,
        }
    }

    fn requests(&self) -> u32 {
        self.int_raw & self.int_ena
    }

    fn has_pads(&self) -> bool {
        self.conf0 & USB_PAD_ENABLE != 0
    }

    /// Have the pull-ups of D+ as CONF0 has them. Without PAD_PULL_OVERRIDE the
    /// hardware has the one on.
    fn pull_ups_drive(&self, bus: &mut BusCx) {
        let is_on = self.conf0 & (PAD_PULL_OVERRIDE | DP_PULLUP) != PAD_PULL_OVERRIDE;
        let chosen = usize::from(self.conf0 & PULLUP_VALUE != 0);
        for (n, pull_up) in self.wires.pull_ups.into_iter().enumerate() {
            bus.drive(pull_up, if is_on && n == chosen { Drive::PullUp } else { Drive::HighZ });
        }
    }

    fn conf0_set(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let why = if value & PHY_SEL != 0 {
            Some("an external USB PHY")
        } else if value & EXCHG_PINS == EXCHG_PINS {
            Some("the exchange of D+ and D-")
        } else if value & VREF_OVERRIDE != 0 {
            Some("other input thresholds of D+ and D-")
        } else if value & PAD_PULL_OVERRIDE != 0 && value & OTHER_PULLS != 0 {
            Some("a pull-down of D+ or a pull of D-")
        } else {
            None
        };
        if let Some(why) = why {
            return Err(Refused::Unmodelled(why));
        }
        usb_pads_set(bus, value & USB_PAD_ENABLE != 0)?;
        self.conf0 = value & CONF0_BITS;
        self.pull_ups_drive(bus);
        Ok(())
    }

    /// Refuse a transaction without the clocks that it needs.
    fn clocks_check(bus: &BusCx) -> Result<(), Refused> {
        let clocks = &bus.shared::<Shared>().clocks;
        let what = if clocks.pll().is_none() {
            "a transaction with the USB Serial/JTAG while the PLL does not run"
        } else if clocks.apb.beat().rate().hz < APB_LEAST_HZ {
            "a transaction with the USB Serial/JTAG with an APB_CLK below 10 MHz"
        } else if !USB_DEVICE.is_open(bus) {
            "a transaction with the USB Serial/JTAG while its clock is off"
        } else {
            return Ok(());
        };
        Err(Refused::Undefined(what))
    }

    // ---- what the bus has it do ----

    /// The host resets the bus.
    fn bus_reset(&mut self) {
        self.int_raw |= USB_BUS_RESET;
        self.address = Some(0);
        self.control = Control::Stalled;
        self.configure(0);
    }

    /// Take a configuration, with which the endpoints start anew (USB 2.0
    /// section 9.1.1.5).
    fn configure(&mut self, configuration: u8) {
        self.configuration = configuration;
        for direction in [OUT, IN] {
            self.toggles[direction][1..].fill(DataPid::Data0);
            self.halted[direction].fill(false);
        }
    }

    fn setup(&mut self, request: [u8; 8]) -> Result<(), Refused> {
        // Both stages that follow start with DATA1 (USB 2.0 section 8.5.3).
        (self.toggles[OUT][0], self.toggles[IN][0]) = (DataPid::Data1, DataPid::Data1);
        self.control = self.request(request)?;
        Ok(())
    }

    /// What to do on a request: USB 2.0 section 9.4, and tables 30.3-1 and
    /// 30.3-4.
    fn request(&mut self, request: [u8; 8]) -> Result<Control, Refused> {
        let [kind, code, value, value_high, index, index_high, length, length_high] = request;
        let length = usize::from(u16::from_le_bytes([length, length_high]));
        let send = |mut data: Vec<u8>| {
            data.truncate(length);
            Control::Send(data, length)
        };
        let value = [value_high, value];
        let done = Control::StatusIn(Action::Nothing);
        let endpoint = UsbDevice::endpoint(index).filter(|_| index_high == 0);
        Ok(match (kind, code, value, [index_high, index]) {
            // GET_STATUS: it is self-powered.
            (0x80, 0, [0, 0], [0, 0]) => send(vec![1, 0]),
            (0x81, 0, [0, 0], [0, 0..=2]) => send(vec![0, 0]),
            (0x82, 0, [0, 0], _) if let Some([direction, number]) = endpoint => {
                send(vec![self.halted[direction][number].into(), 0])
            }
            // CLEAR_FEATURE and SET_FEATURE of ENDPOINT_HALT.
            (0x02, 1 | 3, [0, 0], _)
                if let Some([direction, number]) = endpoint.filter(|[_, number]| *number > 0) =>
            {
                self.halted[direction][number] = code == 3;
                if code == 1 {
                    self.toggles[direction][number] = DataPid::Data0;
                }
                done
            }
            (0x00, 5, [0, address @ 0..=127], [0, 0]) => {
                Control::StatusIn(Action::Address(address))
            }
            (0x80, 6, value, _) => match descriptor(value, self.mac) {
                Some(data) => send(data),
                None => Control::Stalled,
            },
            (0x80, 8, [0, 0], [0, 0]) => send(vec![self.configuration]),
            (0x00, 9, [0, configuration @ 0..=1], [0, 0]) => {
                Control::StatusIn(Action::Configure(configuration))
            }
            // GET_INTERFACE: each has one setting.
            (0x81, 10, [0, 0], [0, 0..=2]) => send(vec![0]),
            // SET_LINE_CODING and GET_LINE_CODING.
            (0x21, 0x20, _, [0, 0]) if length > 0 => Control::Take(length),
            (0xA1, 0x21, _, [0, 0]) => send(LINE_CODING.to_vec()),
            // SET_CONTROL_LINE_STATE: DTR is bit 0 and RTS bit 1.
            (0x21, 0x22, [_, lines], [0, 0]) => {
                Control::StatusIn(Action::Lines([lines & 1 != 0, lines & 2 != 0]))
            }
            // SET_INTERFACE and SEND_BREAK.
            (0x01, 11, [0, 0], [0, 0..=2]) | (0x21, 0x23, _, [0, 0]) => done,
            (0x40, 0 | 1, ..) | (0xC0, 2, ..) => {
                return Err(Refused::Unmodelled("a request to the JTAG of the USB Serial/JTAG"));
            }
            _ => Control::Stalled,
        })
    }

    /// The direction and the number of the endpoint with `address`, as in
    /// bEndpointAddress.
    fn endpoint(address: u8) -> Option<[usize; 2]> {
        let (direction, number) = (usize::from(address >> 7), usize::from(address & 0x7F));
        (number < ENDPOINTS[direction]).then_some([direction, number])
    }

    /// Whether the data to endpoint `number` came with `pid` before.
    fn has_taken(&self, number: usize, pid: DataPid) -> bool {
        let is_there = number == 0 || number < ENDPOINTS[OUT] && self.configuration != 0;
        is_there && !self.halted[OUT][number] && self.toggles[OUT][number] != pid
    }

    fn answer(&self, direction: usize, number: usize) -> Answer {
        if number >= ENDPOINTS[direction] || number > 0 && self.configuration == 0 {
            return Answer::Nothing;
        }
        if self.halted[direction][number] {
            return Answer::Stall;
        }
        let pid = self.toggles[direction][number];
        let data = match (direction, number, &self.control) {
            (IN, 0, Control::Send(data, _)) => &data[..data.len().min(PACKET)],
            // The host may end the data stage early (USB 2.0 section 8.5.3).
            (IN, 0, Control::StatusIn(_))
            | (OUT, 0, Control::Take(_) | Control::Send(..) | Control::StatusOut)
            | (OUT, 2, _) => &[],
            (_, 0, _) => return Answer::Stall,
            (IN, 1, _) if self.is_flushed => &self.tx[..],
            (OUT, 1, _) if self.rx.is_empty() => &[],
            _ => return Answer::Nak,
        };
        Answer::Data(pid, data.to_vec())
    }

    /// Take `data` to endpoint `number`.
    fn received(&mut self, number: usize, data: Vec<u8>) -> Result<(), Refused> {
        let toggle = &mut self.toggles[OUT][number];
        *toggle = toggle.other();
        match number {
            0 => {
                self.control = match self.control {
                    Control::Take(left) if data.len() == PACKET && left > PACKET => {
                        Control::Take(left - PACKET)
                    }
                    Control::Take(_) => Control::StatusIn(Action::Nothing),
                    _ => Control::Stalled,
                };
            }
            1 => {
                let is_empty = data.is_empty();
                self.int_raw |= SERIAL_OUT_RECV_PKT;
                self.int_raw |= if is_empty { OUT_EP1_ZERO_PAYLOAD } else { 0 };
                self.rx = data.into();
            }
            _ if data.is_empty() => self.int_raw |= OUT_EP2_ZERO_PAYLOAD,
            _ => return Err(Refused::Unmodelled("a JTAG command to the USB Serial/JTAG")),
        }
        Ok(())
    }

    /// The host has taken the data of endpoint `number`.
    fn sent(&mut self, number: usize, bus: &mut BusCx) -> Result<(), Refused> {
        let toggle = &mut self.toggles[IN][number];
        *toggle = toggle.other();
        if number != 0 {
            self.tx.clear();
            self.is_flushed = false;
            self.int_raw |= SERIAL_IN_EMPTY;
            return Ok(());
        }
        match &mut self.control {
            Control::Send(data, left) => {
                let count = data.len().min(PACKET);
                data.drain(..count);
                *left -= count;
                // A short packet ends the data stage, and so does the last byte
                // that the host wants (USB 2.0 section 8.5.3.2).
                if count < PACKET || *left == 0 {
                    self.control = Control::StatusOut;
                }
                Ok(())
            }
            Control::StatusIn(action) => {
                let action = *action;
                self.control = Control::Stalled;
                self.act(action, bus)
            }
            _ => unreachable!("endpoint 0 sent nothing"),
        }
    }

    fn act(&mut self, action: Action, bus: &mut BusCx) -> Result<(), Refused> {
        match action {
            Action::Nothing => {}
            Action::Address(address) => self.address = Some(address),
            Action::Configure(configuration) => self.configure(configuration),
            Action::Lines(lines) if lines == self.lines => {}
            Action::Lines(lines) => {
                self.lines = lines;
                // Table 30.3-2.
                match lines {
                    [dtr, false] => self.downloads = dtr,
                    [false, true] if self.downloads => {
                        return Err(Refused::Unmodelled(
                            "a reset into the download mode by the USB Serial/JTAG",
                        ));
                    }
                    [false, true] => Cause::UsbSerialCore.reset(self.rtc_cntl, Time::ZERO, bus),
                    [true, true] => {}
                }
            }
        }
        Ok(())
    }
}

impl Model for UsbDevice {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            EP1 => {
                let what = "a read of the USB Serial/JTAG's buffer while it is empty";
                self.rx.pop_front().ok_or(Refused::Undefined(what))?.into()
            }
            EP1_CONF => {
                (if self.is_flushed { 0 } else { SERIAL_IN_EP_DATA_FREE })
                    | if self.rx.is_empty() { 0 } else { SERIAL_OUT_EP_DATA_AVAIL }
            }
            INT_RAW => self.int_raw,
            INT_ST => self.requests(),
            INT_ENA => self.int_ena,
            INT_CLR => return Err(WRITE_ONLY),
            CONF0 => self.conf0,
            TEST => 0,
            JFIFO_ST => JFIFOS_EMPTY | self.jfifo_resets,
            FRAM_NUM => self.frame.into(),
            MISC_CONF => self.misc_conf,
            MEM_CONF => self.mem_conf,
            DATE => self.date,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match offset {
            EP1 if self.is_flushed => {
                let what = "a write to the USB Serial/JTAG's buffer while it is the host's";
                return Err(Refused::Undefined(what));
            }
            EP1 => {
                self.tx.push(value as u8);
                self.is_flushed = self.tx.len() == PACKET;
            }
            EP1_CONF => self.is_flushed |= value & WR_DONE != 0,
            // "R/WTC/SS".
            INT_RAW | INT_CLR => self.int_raw &= !value,
            INT_ST | FRAM_NUM => return Err(READ_ONLY),
            INT_ENA => self.int_ena = value & INTERRUPTS,
            CONF0 => self.conf0_set(value, bus)?,
            TEST if value & 0xF != 0 => {
                return Err(Refused::Unmodelled("the test of the USB's pads"));
            }
            TEST => {}
            JFIFO_ST => self.jfifo_resets = value & JFIFO_RESETS,
            MISC_CONF => self.misc_conf = value & 1,
            MEM_CONF if value & USB_MEM_PD != 0 => {
                return Err(Refused::Unmodelled("the USB's memory without its power"));
            }
            MEM_CONF => self.mem_conf = value & USB_MEM_CLK_EN,
            DATE => self.date = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.requests() != 0) << self.source
    }

    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        if is_chip_reset(cause) {
            self.clone_from(initial);
        } else if self.is_started {
            usb_pads_set(bus, self.has_pads()).expect("no output of a GPIO is on after a reset");
            self.pull_ups_drive(bus);
        }
    }

    fn reset_alone(&mut self, initial: &Self, bus: &mut BusCx) {
        self.clone_from(initial);
        // The device starts at once, so that the pull-up stays on.
        self.is_started = true;
        self.pull_ups_drive(bus);
    }
}
