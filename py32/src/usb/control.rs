//! Endpoint 0: RM sections 34.4.7 and 34.5.5.
//!
//! A control transfer goes on from its SETUP until its status stage has ended,
//! or a STALL. The controller tells its stages apart by the request's direction
//! and by DataEnd. A write of USB_EP0CSR after the host gave the transfer up
//! changes nothing of it, as firmware can be late to see SetupEnd.
//!
//! The status stage of a write request, or of one without data, goes on once
//! firmware has set ServicedOutPktRdy. Without DataEnd it sets SetupEnd too.
//! The manual says so of a host that is early (section 34.4.7.4). The Rust
//! crate musb relies on it in SET_ADDRESS, whose status stage it tells by
//! SetupEnd.
// TODO: check on hardware: whether the status stage of a transfer that the host
// ends early is acknowledged (the model: yes), and whether USB_EP0CSR's DataEnd
// and SendStall read as set until they are cleared (the model: no, as the
// manual has them write-only).

use microsim_core::PeripheralFault;
use microsim_proto::usb::packet::DataPid;

use super::{InAnswer, OutAnswer, RESERVED, undefined};

// The low byte of USB_EP0CSR (RM section 34.5.5).
pub const SERVICED_SETUP_END: u8 = 1 << 7;
pub const SERVICED_OUT_PKT_RDY: u8 = 1 << 6;
pub const SEND_STALL: u8 = 1 << 5;
pub const SETUP_END: u8 = 1 << 4;
pub const DATA_END: u8 = 1 << 3;
pub const SENT_STALL: u8 = 1 << 2;
pub const IN_PKT_RDY: u8 = 1 << 1;
pub const OUT_PKT_RDY: u8 = 1 << 0;

/// Bit 7 of a request's bmRequestType: its data goes to the host (USB 2.0 table
/// 9-2).
const TO_HOST: u8 = 1 << 7;

/// The FIFO's size, which is also the endpoint's maximum packet size: RM
/// section 34.4.
const SIZE: usize = 64;

const OUTSIDE: PeripheralFault = PeripheralFault::Unmodelled {
    what: "an IN or OUT to endpoint 0 of the USB device outside a control transfer",
};

/// A control transfer in progress.
#[derive(Clone, Copy, Debug)]
struct Transfer {
    /// Its data goes to the host.
    to_host: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Control {
    transfer: Option<Transfer>,
    /// The packet that OutPktRdy tells of, and how much of it was read.
    received: Option<(Vec<u8>, usize)>,
    /// What was written to the FIFO for the host.
    filling: Vec<u8>,
    in_pkt_rdy: bool,
    data_end: bool,
    send_stall: bool,
    sent_stall: bool,
    setup_end: bool,
    /// The toggle of the next data packet each way is DATA1.
    in_toggle: bool,
    out_toggle: bool,
    /// It requests its interrupt.
    pub raised: bool,
}

impl Control {
    /// Whether a transfer goes on, whose end USB_CR's ADD waits for.
    pub fn is_busy(&self) -> bool {
        self.transfer.is_some()
    }

    // ---- the bus ----

    /// Take `request` from a SETUP. One in the middle of a transfer ends that
    /// and sets SetupEnd (RM section 34.4.7.4).
    ///
    /// The status stage of a request without data is an IN, whatever its
    /// direction (USB 2.0 figure 8-37).
    pub fn setup(&mut self, request: [u8; 8]) {
        let to_host = request[0] & TO_HOST != 0 && request[6..] != [0, 0];
        *self = Control {
            transfer: Some(Transfer { to_host }),
            received: Some((request.into(), 0)),
            setup_end: self.setup_end || self.transfer.is_some(),
            sent_stall: self.sent_stall,
            // USB 2.0 section 8.5.3.
            in_toggle: true,
            out_toggle: true,
            raised: true,
            ..Control::default()
        };
    }

    /// What it answers to an OUT with `length` bytes. RM section 34.4.7.4 has
    /// those that get a STALL.
    pub fn answer_out(&self, pid: DataPid, length: usize) -> Result<OutAnswer, PeripheralFault> {
        let transfer = self.transfer.ok_or(OUTSIDE)?;
        Ok(if self.send_stall {
            OutAnswer::Stall
        } else if (pid == DataPid::Data1) != self.out_toggle {
            OutAnswer::Repeated
        } else if self.received.is_some() {
            OutAnswer::Nak
        } else if transfer.to_host {
            if length == 0 { OutAnswer::Status } else { OutAnswer::Stall }
        } else if self.data_end || length > SIZE {
            OutAnswer::Stall
        } else {
            OutAnswer::Take
        })
    }

    /// It has sent `answer` to an OUT with `data`.
    pub fn answered_out(&mut self, answer: OutAnswer, data: Vec<u8>) {
        match answer {
            OutAnswer::Take => {
                self.received = Some((data, 0));
                self.out_toggle = !self.out_toggle;
                self.raised = true;
            }
            OutAnswer::Status => self.end(),
            OutAnswer::Stall => self.stalled(),
            OutAnswer::Repeated | OutAnswer::Nak => {}
        }
    }

    /// What it answers to an IN. In a write request, or one without data, that
    /// is the status stage, which waits for firmware to take the packet before.
    pub fn answer_in(&self) -> Result<InAnswer, PeripheralFault> {
        let transfer = self.transfer.ok_or(OUTSIDE)?;
        let data = |data| InAnswer::Data(super::pid(self.in_toggle), data);
        Ok(if self.send_stall {
            InAnswer::Stall
        } else if self.received.is_some() {
            InAnswer::Nak
        } else if !transfer.to_host {
            InAnswer::Data(DataPid::Data1, Vec::new())
        } else if self.in_pkt_rdy {
            data(self.filling.clone())
        } else if self.data_end {
            InAnswer::Stall
        } else {
            InAnswer::Nak
        })
    }

    /// The host has acknowledged the data of an IN: RM section 34.4.7.3.
    pub fn acknowledged(&mut self) {
        if self.transfer.is_some_and(|transfer| !transfer.to_host) {
            return self.end();
        }
        self.empty();
        self.in_toggle = !self.in_toggle;
        self.raised = true;
    }

    /// The transfer has ended with its status stage. SetupEnd is set if that
    /// came before DataEnd, or before the last data was sent.
    fn end(&mut self) {
        self.setup_end |= !self.data_end || self.in_pkt_rdy;
        self.finish();
    }

    /// It has sent a STALL.
    pub fn stalled(&mut self) {
        self.sent_stall = true;
        self.finish();
    }

    fn finish(&mut self) {
        self.empty();
        (self.transfer, self.data_end, self.send_stall) = (None, false, false);
        self.raised = true;
    }

    fn empty(&mut self) {
        self.filling.clear();
        self.in_pkt_rdy = false;
    }

    // ---- the registers ----

    pub fn status(&self) -> u8 {
        let flag = |set: bool, bit: u8| if set { bit } else { 0 };
        flag(self.setup_end, SETUP_END)
            | flag(self.sent_stall, SENT_STALL)
            | flag(self.in_pkt_rdy, IN_PKT_RDY)
            | flag(self.received.is_some(), OUT_PKT_RDY)
    }

    /// COUNT0, which is "valid for reading when OutPktRdy is set to 1".
    pub fn count(&self) -> Result<u8, PeripheralFault> {
        match &self.received {
            Some((data, _)) => Ok(data.len() as u8),
            None => undefined("COUNT0 of USB_EP0CSR with OutPktRdy clear"),
        }
    }

    pub fn write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & SERVICED_OUT_PKT_RDY != 0 {
            self.received = None;
        }
        self.setup_end &= value & SERVICED_SETUP_END == 0;
        self.sent_stall &= value & SENT_STALL != 0;
        let Some(transfer) = self.transfer else {
            self.empty();
            return Ok(());
        };
        self.send_stall |= value & SEND_STALL != 0;
        self.data_end |= value & DATA_END != 0;
        if value & IN_PKT_RDY != 0 && !self.in_pkt_rdy {
            if !transfer.to_host {
                return undefined("InPktRdy of USB_EP0CSR in a request without data to the host");
            }
            if self.received.is_some() {
                return undefined("InPktRdy of USB_EP0CSR with OutPktRdy set");
            }
            self.in_pkt_rdy = true;
        }
        Ok(())
    }

    /// Read a byte from the FIFO.
    pub fn pop(&mut self) -> Result<u8, PeripheralFault> {
        let byte = self.received.as_mut().and_then(|(data, read)| {
            *read += 1;
            data.get(*read - 1).copied()
        });
        byte.map_or_else(|| undefined(super::EMPTY), Ok)
    }

    /// Write a byte to the FIFO.
    pub fn push(&mut self, byte: u8) -> Result<(), PeripheralFault> {
        if self.received.is_some() {
            return undefined("a write of a USB FIFO that holds a received packet");
        }
        if self.in_pkt_rdy || self.filling.len() == SIZE {
            return undefined(super::FULL);
        }
        self.filling.push(byte);
        Ok(())
    }
}

/// What the high byte of USB_EP0CSR takes: COUNT0 is read-only, and the rest
/// reserved.
pub fn write_count(value: u8) -> Result<(), PeripheralFault> {
    if value & 1 << 7 != 0 { Err(RESERVED) } else { Ok(()) }
}
