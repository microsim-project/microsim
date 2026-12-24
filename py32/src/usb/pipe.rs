//! Endpoints 1 to 5: RM sections 34.4.5, 34.4.6, 34.4.9, 34.4.10 and 34.5.6 to
//! 34.5.8.
//!
//! An endpoint has one FIFO, which IN and OUT share, so it is an IN or an OUT
//! endpoint as Mode says. The FIFO holds two packets if the maximum packet size
//! is at most half of it.
//!
//! With two, InPktRdy is clear again at once while there is room for another
//! packet, which requests the interrupt, as each packet does that was sent
//! (section 34.4.5.1). A packet that has the FIFO to itself so gives two.
//! Puya's HID examples hang without the second, as the first comes before they
//! wait. The second of two received packets requests the interrupt once
//! firmware has cleared OutPktRdy for the first, which sets it again (section
//! 34.4.6.1).
// TODO: check on hardware: both of those, whether FlushFIFO requests the
// interrupt (the model: no), what a partly read packet leaves in OUTCOUNT (the
// model: its whole length), and what the endpoint answers without a maximum
// packet size or the other way (the model: a fault).

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_proto::usb::packet::DataPid;

use super::{EMPTY, FULL, InAnswer, OutAnswer, RESERVED, undefined};

// The byte of USB_INEPxCSR at 0x15 (RM section 34.5.6).
pub const IN_CLR_DATA_TOG: u8 = 1 << 6;
pub const IN_SENT_STALL: u8 = 1 << 5;
pub const IN_SEND_STALL: u8 = 1 << 4;
pub const IN_FLUSH_FIFO: u8 = 1 << 3;
pub const UNDER_RUN: u8 = 1 << 2;
pub const FIFO_NOT_EMPTY: u8 = 1 << 1;
pub const IN_PKT_RDY: u8 = 1 << 0;

// The byte at 0x14.
pub const AUTO_SET: u8 = 1 << 7;
pub const ISO: u8 = 1 << 6;
pub const MODE: u8 = 1 << 5;
pub const IN_DMAE: u8 = 1 << 4;
pub const FRC_DATA_TOG: u8 = 1 << 3;

// The byte of USB_OUTEPxCSR at 0x19 (RM section 34.5.7).
pub const OUT_CLR_DATA_TOG: u8 = 1 << 7;
pub const OUT_SENT_STALL: u8 = 1 << 6;
pub const OUT_SEND_STALL: u8 = 1 << 5;
pub const OUT_FLUSH_FIFO: u8 = 1 << 4;
pub const FIFO_FULL: u8 = 1 << 1;
pub const OUT_PKT_RDY: u8 = 1 << 0;

// The byte at 0x18, with ISO as above.
pub const AUTO_CLEAR: u8 = 1 << 7;
pub const OUT_DMAE: u8 = 1 << 5;

/// The unit of INMAXP and OUTMAXP. RM section 34.5.6 has INMAXP in 8 bytes, and
/// Puya's driver writes both so.
const UNIT: usize = 8;

const ISOCHRONOUS: &str = "an isochronous endpoint of the USB device (ISO)";
const DMA: &str = "the DMA requests of the USB device (DMAE)";

/// One way through an endpoint.
#[derive(Clone, Debug, Default)]
struct Way {
    /// INMAXP or OUTMAXP.
    max: u8,
    /// The settings in the lowest byte of its register.
    settings: u8,
    /// The toggle of the next data packet is DATA1.
    toggle: bool,
    send_stall: bool,
    sent_stall: bool,
}

impl Way {
    fn max(&self) -> usize {
        usize::from(self.max) * UNIT
    }
}

#[derive(Clone, Debug)]
pub struct Pipe {
    /// The size of its FIFO.
    size: usize,
    r#in: Way,
    out: Way,
    under_run: bool,
    /// The packets in the FIFO, which wait for the host or for firmware.
    packets: VecDeque<Vec<u8>>,
    /// What was written since the last packet.
    filling: Vec<u8>,
    /// How much of the first received packet was read.
    read: usize,
    /// The first packet was sent, and may be acknowledged.
    sent: bool,
    /// It requests its interrupt for IN, and that for OUT.
    pub raised: [bool; 2],
}

impl Pipe {
    pub fn new(size: usize) -> Pipe {
        Pipe {
            size,
            r#in: Way::default(),
            out: Way::default(),
            under_run: false,
            packets: VecDeque::new(),
            filling: Vec::new(),
            read: 0,
            sent: false,
            raised: [false; 2],
        }
    }

    pub fn is_in(&self) -> bool {
        self.r#in.settings & MODE != 0
    }

    /// The way that Mode selects.
    fn way(&self) -> &Way {
        if self.is_in() { &self.r#in } else { &self.out }
    }

    /// The most packets that the FIFO holds.
    fn capacity(&self) -> usize {
        if 2 * self.way().max() <= self.size { 2 } else { 1 }
    }

    fn is_full(&self) -> bool {
        self.packets.len() == self.capacity()
    }

    // ---- the bus ----

    /// Check that it is set up for a transaction with the host, one with an IN
    /// or not.
    fn check(&self, is_in: bool) -> Result<(), PeripheralFault> {
        if self.is_in() != is_in {
            return undefined("a USB token against the direction of its endpoint (Mode)");
        }
        if self.way().max == 0 {
            return undefined("a USB token to an endpoint with its maximum packet size at 0");
        }
        Ok(())
    }

    /// What it answers to an OUT with `length` bytes.
    pub fn answer_out(&self, pid: DataPid, length: usize) -> Result<OutAnswer, PeripheralFault> {
        self.check(false)?;
        Ok(if self.out.send_stall {
            OutAnswer::Stall
        } else if (pid == DataPid::Data1) != self.out.toggle {
            OutAnswer::Repeated
        } else if self.is_full() {
            OutAnswer::Nak
        } else if length > self.out.max() {
            return undefined("a USB packet longer than its endpoint's OUTMAXP");
        } else {
            OutAnswer::Take
        })
    }

    /// It has sent `answer` to an OUT with `data`.
    pub fn answered_out(&mut self, answer: OutAnswer, data: Vec<u8>) {
        match answer {
            OutAnswer::Take => {
                self.packets.push_back(data);
                self.out.toggle = !self.out.toggle;
                self.raised[1] |= self.packets.len() == 1;
            }
            OutAnswer::Stall => {
                self.out.sent_stall = true;
                self.raised[1] = true;
            }
            OutAnswer::Repeated | OutAnswer::Nak | OutAnswer::Status => {}
        }
    }

    /// What it answers to an IN. A NAK sets UnderRun, by the Chinese manual
    /// V0.7. V0.2 can be read as clearing it.
    pub fn answer_in(&mut self) -> Result<InAnswer, PeripheralFault> {
        self.check(true)?;
        if self.r#in.send_stall {
            return Ok(InAnswer::Stall);
        }
        let Some(data) = self.packets.front() else {
            self.under_run = true;
            return Ok(InAnswer::Nak);
        };
        self.sent = true;
        Ok(InAnswer::Data(super::pid(self.r#in.toggle), data.clone()))
    }

    /// Whether the packet that was sent needs no ACK: section 34.4.10.1.
    pub fn is_forced(&self) -> bool {
        self.r#in.settings & FRC_DATA_TOG != 0
    }

    /// The host has acknowledged the packet that was sent, which leaves the
    /// FIFO unless that was flushed meanwhile.
    pub fn acknowledged(&mut self) {
        if std::mem::take(&mut self.sent) {
            self.raised[0] = true;
            self.packets.pop_front();
            self.r#in.toggle = !self.r#in.toggle;
        }
    }

    /// It has sent a STALL to an IN. Section 34.5.6: "at this point the FIFO
    /// should be cleared and InPktRdy should also be cleared".
    pub fn stalled_in(&mut self) {
        self.r#in.sent_stall = true;
        self.packets.clear();
        self.filling.clear();
        self.raised[0] = true;
    }

    // ---- USB_INEPxCSR ----

    pub fn in_settings(&self) -> u8 {
        self.r#in.settings
    }

    pub fn in_max(&self) -> u8 {
        self.r#in.max
    }

    pub fn in_status(&self) -> u8 {
        let flag = |set: bool, bit: u8| if set { bit } else { 0 };
        flag(self.r#in.sent_stall, IN_SENT_STALL)
            | flag(self.r#in.send_stall, IN_SEND_STALL)
            | flag(self.under_run, UNDER_RUN)
            | flag(self.is_in() && !self.packets.is_empty(), FIFO_NOT_EMPTY)
            | flag(self.is_in() && self.is_full(), IN_PKT_RDY)
    }

    pub fn write_in_settings(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & 0b111 != 0 {
            return Err(RESERVED);
        }
        if value & ISO != 0 {
            return Err(PeripheralFault::Unmodelled { what: ISOCHRONOUS });
        }
        if value & IN_DMAE != 0 {
            return Err(PeripheralFault::Unmodelled { what: DMA });
        }
        if (value ^ self.r#in.settings) & MODE != 0 && !self.is_empty() {
            return undefined("a change of a USB endpoint's Mode with data in its FIFO");
        }
        self.r#in.settings = value;
        Ok(())
    }

    fn is_empty(&self) -> bool {
        self.packets.is_empty() && self.filling.is_empty()
    }

    pub fn write_in_max(&mut self, value: u8) -> Result<(), PeripheralFault> {
        let is_in = self.is_in();
        self.check_max(value, is_in)?;
        self.r#in.max = value;
        Ok(())
    }

    /// Check a maximum packet size for an IN endpoint, or else an OUT one.
    fn check_max(&self, value: u8, is_in: bool) -> Result<(), PeripheralFault> {
        if usize::from(value) * UNIT > self.size {
            return undefined("a maximum packet size longer than the FIFO of its USB endpoint");
        }
        let is_changed = self.is_in() == is_in && self.way().max != value;
        if is_changed && !self.is_empty() {
            return undefined("a change of a maximum packet size with data in the USB FIFO");
        }
        Ok(())
    }

    /// Write the byte with InPktRdy. FIFONotEmpty stays as it is: section
    /// 34.5.6 would have software clear it, which FlushFIFO is for.
    pub fn write_in_status(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & 1 << 7 != 0 {
            return Err(RESERVED);
        }
        self.under_run &= value & UNDER_RUN != 0;
        self.r#in.sent_stall &= value & IN_SENT_STALL != 0;
        self.r#in.send_stall = value & IN_SEND_STALL != 0;
        if value & IN_CLR_DATA_TOG != 0 {
            self.r#in.toggle = false;
        }
        if value & IN_FLUSH_FIFO != 0 && self.is_in() {
            self.sent = false;
            if self.packets.pop_front().is_none() {
                self.filling.clear();
            }
        }
        if value & IN_PKT_RDY != 0 && !(self.is_in() && self.is_full()) {
            self.packet_ready()?;
        }
        Ok(())
    }

    /// InPktRdy is set, by firmware or by AutoSet.
    fn packet_ready(&mut self) -> Result<(), PeripheralFault> {
        if !self.is_in() || self.r#in.max == 0 {
            return undefined("InPktRdy of a USB endpoint without Mode or INMAXP");
        }
        self.packets.push_back(std::mem::take(&mut self.filling));
        self.raised[0] |= !self.is_full();
        Ok(())
    }

    // ---- USB_OUTEPxCSR and USB_OUTCOUNT ----

    pub fn out_settings(&self) -> u8 {
        self.out.settings
    }

    pub fn out_max(&self) -> u8 {
        self.out.max
    }

    pub fn out_status(&self) -> u8 {
        let flag = |set: bool, bit: u8| if set { bit } else { 0 };
        flag(self.out.sent_stall, OUT_SENT_STALL)
            | flag(self.out.send_stall, OUT_SEND_STALL)
            | flag(!self.is_in() && self.is_full(), FIFO_FULL)
            | flag(!self.is_in() && !self.packets.is_empty(), OUT_PKT_RDY)
    }

    pub fn write_out_settings(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & 0b1111 != 0 {
            return Err(RESERVED);
        }
        if value & ISO != 0 {
            return Err(PeripheralFault::Unmodelled { what: ISOCHRONOUS });
        }
        if value & OUT_DMAE != 0 {
            return Err(PeripheralFault::Unmodelled { what: DMA });
        }
        self.out.settings = value;
        Ok(())
    }

    pub fn write_out_max(&mut self, value: u8) -> Result<(), PeripheralFault> {
        self.check_max(value, false)?;
        self.out.max = value;
        Ok(())
    }

    /// Write the byte with OutPktRdy, which writing 0 clears. DataError and
    /// OverRun are only for isochronous endpoints, and never set.
    pub fn write_out_status(&mut self, value: u8) {
        self.out.sent_stall &= value & OUT_SENT_STALL != 0;
        self.out.send_stall = value & OUT_SEND_STALL != 0;
        if value & OUT_CLR_DATA_TOG != 0 {
            self.out.toggle = false;
        }
        if !self.is_in() && (value & OUT_FLUSH_FIFO != 0 || value & OUT_PKT_RDY == 0) {
            self.packet_taken();
        }
    }

    /// OutPktRdy is cleared, by firmware or by AutoClear.
    fn packet_taken(&mut self) {
        self.read = 0;
        self.raised[1] |= self.packets.pop_front().is_some() && !self.packets.is_empty();
    }

    pub fn count(&self) -> Result<u16, PeripheralFault> {
        match self.packets.front() {
            Some(data) if !self.is_in() => Ok(data.len() as u16),
            _ => undefined("USB_OUTCOUNT with OutPktRdy clear"),
        }
    }

    // ---- the FIFO ----

    pub fn pop(&mut self) -> Result<u8, PeripheralFault> {
        let packet = self.packets.front().filter(|_| !self.is_in());
        let Some(&byte) = packet.and_then(|data| data.get(self.read)) else {
            return undefined(EMPTY);
        };
        self.read += 1;
        if self.out.settings & AUTO_CLEAR != 0 && self.read == self.out.max() {
            self.packet_taken();
        }
        Ok(byte)
    }

    pub fn push(&mut self, byte: u8) -> Result<(), PeripheralFault> {
        if !self.is_in() {
            return undefined("a write of the USB FIFO of an endpoint without Mode");
        }
        if self.is_full() || self.filling.len() == self.r#in.max() {
            return undefined(FULL);
        }
        self.filling.push(byte);
        if self.r#in.settings & AUTO_SET != 0 && self.filling.len() == self.r#in.max() {
            self.packet_ready()?;
        }
        Ok(())
    }
}
