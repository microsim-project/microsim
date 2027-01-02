//! The receive FIFO and the transmit FIFOs, which share a RAM: RM0456 rev 7
//! sections 72.11 and 72.16.5.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_proto::usb::packet::DataPid;

/// The least size of a FIFO in words, by OTG_GRXFSIZ and OTG_DIEPTXFx.
const LEAST: u32 = 16;

/// Section 72.16.5: "10 words (for setup packets)", which no other packet gets.
const SETUP_WORDS: u32 = 10;

/// Section 72.16.5: "The maximum number of packets maintained by the core at
/// any time in an IN endpoint FIFO is eight".
const MOST_PACKETS: usize = 8;

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The words that `bytes` bytes take.
pub(super) fn words(bytes: usize) -> u32 {
    bytes.div_ceil(4) as u32
}

/// PKTSTS of OTG_GRXSTSR, sections 72.15.7 and 72.15.8. Those of data and of
/// its end are the same in both modes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Of device mode.
    GlobalNak = 0b0001,
    Data = 0b0010,
    DataDone = 0b0011,
    /// Of device mode.
    SetupDone = 0b0100,
    /// Of host mode.
    ToggleError = 0b0101,
    /// Of device mode.
    Setup = 0b0110,
    /// Of host mode.
    Halted = 0b0111,
}

/// DPID of OTG_GRXSTSR, and RXDPID of OTG_DOEPTSIZx.
pub(super) fn pid_code(pid: DataPid) -> u32 {
    match pid {
        DataPid::Data0 => 0b00,
        DataPid::Data2 => 0b01,
        DataPid::Data1 => 0b10,
        DataPid::MData => 0b11,
    }
}

/// An entry of the receive FIFO.
#[derive(Clone, Debug)]
pub struct Entry {
    pub status: Status,
    pub endpoint: usize,
    /// What the data has come as.
    pub pid: DataPid,
    /// The number of the frame that it has come in.
    pub frame: u16,
    pub data: Vec<u8>,
}

impl Entry {
    /// An entry without data.
    pub fn of(status: Status, endpoint: usize) -> Entry {
        Entry { status, endpoint, pid: DataPid::Data0, frame: 0, data: Vec::new() }
    }

    /// Its status word, as in OTG_GRXSTSR.
    pub fn word(&self) -> u32 {
        let count = self.data.len() as u32;
        u32::from(self.frame & 0xF) << 21
            | (self.status as u32) << 17
            | pid_code(self.pid) << 15
            | count << 4
            | self.endpoint as u32
    }

    fn words(&self) -> u32 {
        1 + words(self.data.len())
    }
}

/// The receive FIFO.
#[derive(Clone, Debug)]
pub struct Receive {
    /// OTG_GRXFSIZ.
    pub size: u32,
    queue: VecDeque<Entry>,
    /// The packet whose status word has been read, and how many bytes of its
    /// data have.
    current: Option<(Entry, usize)>,
}

/// The transmit FIFOs of `endpoints` endpoints after a reset.
pub fn transmits(endpoints: usize) -> Vec<Transmit> {
    (0..endpoints as u32).map(Transmit::new).collect()
}

impl Receive {
    /// The FIFO after a reset, with `size` words.
    pub fn new(size: u32) -> Receive {
        Receive { size, queue: VecDeque::new(), current: None }
    }

    pub fn flush(&mut self) {
        self.queue.clear();
        self.current = None;
    }

    /// Whether there is nothing in it.
    pub fn is_empty(&self) -> bool {
        self.queue.is_empty() && self.current.is_none()
    }

    /// The entry that OTG_GRXSTSR shows.
    pub fn first(&self) -> Option<&Entry> {
        self.queue.front()
    }

    fn free(&self) -> u32 {
        let unread = self.current.as_ref().map_or(0, |(entry, at)| words(entry.data.len() - at));
        self.size.saturating_sub(unread + self.queue.iter().map(Entry::words).sum::<u32>())
    }

    /// Whether there is space for a packet of `bytes` bytes, or for a SETUP.
    pub fn has_space(&self, bytes: usize, is_setup: bool) -> bool {
        // Of a packet of data there may be the word of the end of its transfer.
        let (reserved, end) = if is_setup { (0, 0) } else { (SETUP_WORDS, 1) };
        self.free() >= reserved + 1 + words(bytes) + end
    }

    /// Whether there is space for two packets of data, of `bytes` bytes.
    pub fn has_space_for_both(&self, bytes: [usize; 2]) -> bool {
        self.free() > SETUP_WORDS + bytes.map(|bytes| 1 + words(bytes)).iter().sum::<u32>()
    }

    /// Whether there is space for a packet of `bytes` bytes to the host, and
    /// the word of the end of its transfer.
    pub fn has_host_space(&self, bytes: usize) -> bool {
        self.free() >= words(bytes) + 2
    }

    pub fn push(&mut self, entry: Entry) {
        self.queue.push_back(entry);
    }

    /// Whether data of a packet is still to be read whose status word has been.
    pub fn is_reading(&self) -> bool {
        self.current.is_some()
    }

    /// Take the first entry, whose data follows.
    pub fn pop(&mut self) -> Result<Option<Entry>, PeripheralFault> {
        if self.current.is_some() {
            return undefined("a read of OTG_GRXSTSP with data of the last packet still to read");
        }
        let entry = self.queue.pop_front();
        self.current = entry.clone().filter(|entry| !entry.data.is_empty()).map(|entry| (entry, 0));
        Ok(entry)
    }

    /// Read a word of data, and the packet when it was the last.
    pub fn read(&mut self) -> Result<(u32, Option<Entry>), PeripheralFault> {
        let Some((entry, at)) = &mut self.current else {
            return undefined("a read of the empty receive FIFO of the OTG");
        };
        let mut word = [0; 4];
        let rest = &entry.data[*at..];
        let count = rest.len().min(4);
        word[..count].copy_from_slice(&rest[..count]);
        *at += count;
        let is_read = *at == entry.data.len();
        let entry = if is_read { self.current.take().map(|(entry, _)| entry) } else { None };
        Ok((u32::from_le_bytes(word), entry))
    }
}

/// A transmit FIFO.
#[derive(Clone, Debug)]
pub struct Transmit {
    /// OTG_DIEPTXFx, with the depth at bit 16 and the start at bit 0.
    pub config: u32,
    /// The packets in it, and the start of one that is not yet whole.
    packets: VecDeque<Vec<u8>>,
    partial: Vec<u8>,
}

impl Transmit {
    /// FIFO `n` after a reset.
    pub fn new(n: u32) -> Transmit {
        let config = 0x0200_0200 + 0x200 * n;
        Transmit { config, packets: VecDeque::new(), partial: Vec::new() }
    }

    fn depth(&self) -> u32 {
        self.config >> 16
    }

    pub fn flush(&mut self) {
        self.packets.clear();
        self.partial.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.packets.is_empty() && self.partial.is_empty()
    }

    /// The bytes and the packets in it that are whole.
    pub fn held(&self) -> (usize, usize) {
        (self.packets.iter().map(Vec::len).sum(), self.packets.len())
    }

    /// The free words, as OTG_DTXFSTSx has them.
    pub fn free(&self) -> u32 {
        let packets = self.packets.iter().map(|packet| words(packet.len()));
        self.depth().saturating_sub(packets.sum::<u32>() + words(self.partial.len()))
    }

    /// Whether TXFE says so, which by TXFELVL is of a FIFO that is half or
    /// completely empty.
    pub fn has_room(&self, completely: bool) -> bool {
        if completely { self.is_empty() } else { self.free() >= self.depth().div_ceil(2) }
    }

    /// Write a word of a packet of `size` bytes, and return how many words it
    /// lacks then.
    pub fn push(&mut self, word: u32, size: usize) -> Result<usize, PeripheralFault> {
        if self.free() == 0 {
            return undefined("a write to a full transmit FIFO of the OTG");
        }
        if self.packets.len() == MOST_PACKETS {
            return undefined("a ninth packet in a transmit FIFO of the OTG");
        }
        self.partial.extend(word.to_le_bytes());
        if self.partial.len() < size {
            return Ok((size - self.partial.len()).div_ceil(4));
        }
        self.partial.truncate(size);
        self.packets.push_back(std::mem::take(&mut self.partial));
        Ok(0)
    }

    /// Whether it has space for a whole packet of `size` bytes.
    pub fn takes(&self, size: usize) -> bool {
        self.packets.len() < MOST_PACKETS && self.free() >= words(size)
    }

    /// The packet to send next, which stays until it is [`taken`](Self::take).
    pub fn first(&self) -> Option<&Vec<u8>> {
        self.packets.front()
    }

    pub fn take(&mut self) {
        self.packets.pop_front();
    }
}

/// Check that the receive FIFO, which starts at the first word, is in the RAM
/// of `words` words.
pub fn receive_check(receive: &Receive, words: u32) -> Result<(), PeripheralFault> {
    if !(LEAST..=words).contains(&receive.size) {
        return undefined("the OTG with OTG_GRXFSIZ below 16 words or beyond its RAM");
    }
    Ok(())
}

/// The words in the RAM of a transmit FIFO with `config`, from the first to the
/// one after the last.
fn range(config: u32) -> [u32; 2] {
    let start = config & 0xFFFF;
    [start, start + (config >> 16)]
}

/// Check that the transmit FIFO with `config` is in the RAM of `words` words,
/// and overlaps neither the receive FIFO nor one of `others`.
pub fn transmit_check(
    config: u32,
    receive: &Receive,
    words: u32,
    mut others: impl Iterator<Item = u32>,
) -> Result<(), PeripheralFault> {
    let [start, end] = range(config);
    if end - start < LEAST || end > words {
        return undefined("a transmit FIFO of the OTG with fewer than 16 words or beyond its RAM");
    }
    let overlaps = |[other, its_end]: [u32; 2]| start < its_end && other < end;
    if overlaps([0, receive.size]) || others.any(|other| overlaps(range(other))) {
        return undefined("a transmit FIFO of the OTG that overlaps another FIFO");
    }
    Ok(())
}
