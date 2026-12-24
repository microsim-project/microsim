//! Endpoints 1 to 5: RM sections 34.4.5, 34.4.6, 34.4.8 to 34.4.10 and 34.5.6
//! to 34.5.8.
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
//!
//! An isochronous endpoint has neither handshakes nor toggles, and ignores
//! SendStall (section 34.4.8). An IN without a packet to send gets an empty one
//! and sets UnderRun. An OUT without room is lost and sets OverRun. One whose
//! CRC finds an error is taken, with DataError.
//!
//! An IN endpoint requests DMA while its FIFO has room for more of a packet,
//! and an OUT endpoint while the first received packet has bytes left to read.
//! The packets for which DMAMode has no interrupt are those of OUTMAXP. The
//! others then do not request DMA.
// TODO: check on hardware: both of those, whether FlushFIFO requests the
// interrupt (the model: no), what a partly read packet leaves in OUTCOUNT (the
// model: its whole length), and what the endpoint answers without a maximum
// packet size or the other way (the model: a fault). Of isochronous endpoints:
// whether an IN before the SOF that ISO Update waits for sets UnderRun (the
// model: no, as InPktRdy is set), whether the packets that wait stay so when
// ISO Update is cleared (the model: yes), whether OverRun requests the
// interrupt (the model: no), and what a bit stuffing error leaves in the FIFO
// (the model: a fault). Of the DMA requests: when the request falls (the model:
// with the access to the last byte).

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
pub const DATA_ERROR: u8 = 1 << 3;
pub const OVER_RUN: u8 = 1 << 2;
pub const FIFO_FULL: u8 = 1 << 1;
pub const OUT_PKT_RDY: u8 = 1 << 0;

// The byte at 0x18, with ISO as above.
pub const AUTO_CLEAR: u8 = 1 << 7;
pub const OUT_DMAE: u8 = 1 << 5;
pub const DMA_MODE: u8 = 1 << 4;

/// The unit of INMAXP and OUTMAXP. RM section 34.5.6 has INMAXP in 8 bytes, and
/// Puya's driver writes both so.
const UNIT: usize = 8;

const TOO_LONG: &str = "a USB packet longer than its endpoint's OUTMAXP";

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

/// A packet in the FIFO.
#[derive(Clone, Debug)]
struct Loaded {
    data: Vec<u8>,
    /// Its CRC found an error.
    error: bool,
    /// It waits for a SOF, as ISO Update had it when it was loaded.
    waits: bool,
}

#[derive(Clone, Debug)]
pub struct Pipe {
    /// The size of its FIFO.
    size: usize,
    r#in: Way,
    out: Way,
    under_run: bool,
    over_run: bool,
    /// USB_CR's ISO Update.
    pub iso_update: bool,
    /// The packets in the FIFO, which wait for the host or for firmware.
    packets: VecDeque<Loaded>,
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
            over_run: false,
            iso_update: false,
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

    pub fn is_isochronous(&self) -> bool {
        self.way().settings & ISO != 0
    }

    /// Whether it requests DMA.
    pub fn requests_dma(&self) -> bool {
        if self.is_in() {
            let is_enabled = self.r#in.settings & IN_DMAE != 0;
            is_enabled && !self.is_full() && self.filling.len() < self.r#in.max()
        } else {
            let first = self.packets.front();
            self.out.settings & OUT_DMAE != 0
                && first.is_some_and(|first| {
                    let is_served = self.out.settings & DMA_MODE == 0 || !self.interrupts(first);
                    is_served && self.read < first.data.len()
                })
        }
    }

    /// Whether a received packet requests the interrupt.
    fn interrupts(&self, packet: &Loaded) -> bool {
        self.out.settings & DMA_MODE == 0 || packet.data.len() != self.out.max()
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
            return undefined(TOO_LONG);
        } else {
            OutAnswer::Take
        })
    }

    /// It has sent `answer` to an OUT with `data`.
    pub fn answered_out(&mut self, answer: OutAnswer, data: Vec<u8>) {
        match answer {
            OutAnswer::Take => {
                self.receive(data, false);
                self.out.toggle = !self.out.toggle;
            }
            OutAnswer::Stall => {
                self.out.sent_stall = true;
                self.raised[1] = true;
            }
            OutAnswer::Repeated | OutAnswer::Nak | OutAnswer::Status => {}
        }
    }

    /// Take a packet from the host.
    fn receive(&mut self, data: Vec<u8>, error: bool) {
        let packet = Loaded { data, error, waits: false };
        self.raised[1] |= self.packets.is_empty() && self.interrupts(&packet);
        self.packets.push_back(packet);
    }

    /// Take the data of an isochronous OUT, whose CRC found an error or not.
    pub fn isochronous_out(&mut self, data: Vec<u8>, error: bool) -> Result<(), PeripheralFault> {
        self.check(false)?;
        if data.len() > self.out.max() {
            return undefined(TOO_LONG);
        }
        if self.is_full() {
            self.over_run = true;
        } else {
            self.receive(data, error);
        }
        Ok(())
    }

    /// A frame starts, for which packets may have waited.
    pub fn start_of_frame(&mut self) {
        self.packets.iter_mut().for_each(|packet| packet.waits = false);
    }

    /// What it answers to an IN. A NAK sets UnderRun, by the Chinese manual
    /// V0.7. V0.2 can be read as clearing it.
    pub fn answer_in(&mut self) -> Result<InAnswer, PeripheralFault> {
        self.check(true)?;
        if self.is_isochronous() {
            if self.r#in.settings & FRC_DATA_TOG != 0 {
                return undefined("FrcDataTog of an isochronous USB endpoint");
            }
            self.under_run |= self.packets.is_empty();
            let packet = self.packets.front().filter(|packet| !packet.waits);
            self.sent = packet.is_some();
            return Ok(InAnswer::Once(packet.map_or(Vec::new(), |packet| packet.data.clone())));
        }
        if self.r#in.send_stall {
            return Ok(InAnswer::Stall);
        }
        let Some(packet) = self.packets.front() else {
            self.under_run = true;
            return Ok(InAnswer::Nak);
        };
        self.sent = true;
        Ok(InAnswer::Data(super::pid(self.r#in.toggle), packet.data.clone()))
    }

    /// Whether the packet that was sent needs no ACK: section 34.4.10.1.
    pub fn is_forced(&self) -> bool {
        self.r#in.settings & FRC_DATA_TOG != 0
    }

    /// The host has acknowledged the packet that was sent, or it needs no ACK.
    /// It leaves the FIFO unless that was flushed meanwhile.
    pub fn acknowledged(&mut self) {
        if std::mem::take(&mut self.sent) {
            self.raised[0] = true;
            self.packets.pop_front();
            self.r#in.toggle ^= !self.is_isochronous();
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
        let (data, waits) = (std::mem::take(&mut self.filling), self.iso_update);
        self.packets.push_back(Loaded { data, error: false, waits });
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
            | flag(
                !self.is_in() && self.packets.front().is_some_and(|first| first.error),
                DATA_ERROR,
            )
            | flag(self.over_run, OVER_RUN)
            | flag(!self.is_in() && self.is_full(), FIFO_FULL)
            | flag(!self.is_in() && !self.packets.is_empty(), OUT_PKT_RDY)
    }

    pub fn write_out_settings(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & 0b1111 != 0 {
            return Err(RESERVED);
        }
        if value & (OUT_DMAE | DMA_MODE) == DMA_MODE {
            return undefined("DMAMode of a USB endpoint without DMAE");
        }
        self.out.settings = value;
        Ok(())
    }

    pub fn write_out_max(&mut self, value: u8) -> Result<(), PeripheralFault> {
        self.check_max(value, false)?;
        self.out.max = value;
        Ok(())
    }

    /// Write the byte with OutPktRdy, which writing 0 clears. DataError goes
    /// with its packet.
    pub fn write_out_status(&mut self, value: u8) {
        self.over_run &= value & OVER_RUN != 0;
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
        if self.packets.pop_front().is_some() {
            self.raised[1] |= self.packets.front().is_some_and(|next| self.interrupts(next));
        }
    }

    pub fn count(&self) -> Result<u16, PeripheralFault> {
        match self.packets.front() {
            Some(packet) if !self.is_in() => Ok(packet.data.len() as u16),
            _ => undefined("USB_OUTCOUNT with OutPktRdy clear"),
        }
    }

    // ---- the FIFO ----

    pub fn pop(&mut self) -> Result<u8, PeripheralFault> {
        let packet = self.packets.front().filter(|_| !self.is_in());
        let Some(&byte) = packet.and_then(|packet| packet.data.get(self.read)) else {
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
