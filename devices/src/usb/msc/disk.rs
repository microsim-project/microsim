//! A disk over USB, as a test sees it.

use microsim_proto::usb::transaction::{Direction, Endpoint};

use super::{Malformed, MassStorage};
use crate::usb::descriptor::EndpointDescriptor;
use crate::usb::request::request;
use crate::usb::{ControlError, Enumerated, Host, RequestError, TransferError};

/// The Bulk-Only Mass Storage Reset, whose bmRequestType is that of a class
/// request to an interface (BOT table 3.1).
const RESET: (u8, u8) = (0b0010_0001, 0xFF);

/// dCBWSignature and dCSWSignature (BOT sections 5.1 and 5.2).
const COMMAND_SIGNATURE: u32 = 0x4342_5355;
const STATUS_SIGNATURE: u32 = 0x5342_5355;

/// The length of a command status wrapper (BOT section 5.2).
const STATUS_LENGTH: usize = 13;

// Operation codes (SCSI tables 202, 164, 58, 119, 97 and 216).
const TEST_UNIT_READY: u8 = 0x00;
const REQUEST_SENSE: u8 = 0x03;
const INQUIRY: u8 = 0x12;
const READ_CAPACITY_10: u8 = 0x25;
const READ_10: u8 = 0x28;
const WRITE_10: u8 = 0x2A;

/// The length of fixed format sense data without additional bytes, and of the
/// standard INQUIRY data that hosts ask for (SCSI tables 27 and 59).
const SENSE_LENGTH: u8 = 18;
const INQUIRY_LENGTH: u8 = 36;

/// The sense key UNIT ATTENTION, which tells once of a change, such as a reset.
const UNIT_ATTENTION: u8 = 6;

/// How often [`Disk::open`] asks a disk whether it is ready while it answers
/// with a UNIT ATTENTION.
const ATTEMPTS: u32 = 4;

/// Why a command to a disk failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DiskError {
    /// The device has no interface with SCSI commands over the Bulk-Only
    /// Transport.
    NoDisk,
    /// A request failed, or a descriptor was malformed, which is a finding too.
    Request(RequestError),
    /// The device halted the endpoint for commands, or an endpoint again after
    /// its halt was cleared, or did not respond.
    Transfer(TransferError),
    /// The status of a command broke the specification, which is a finding too.
    Malformed(Malformed),
    /// The device returned the status "phase error" (BOT section 5.3.3.1).
    Phase,
    /// The command failed for this reason.
    Sense(Sense),
    /// The command passed, but the device processed that many bytes less than
    /// it has.
    Residue(u32),
}

impl From<RequestError> for DiskError {
    fn from(error: RequestError) -> DiskError {
        DiskError::Request(error)
    }
}

impl From<ControlError> for DiskError {
    fn from(error: ControlError) -> DiskError {
        DiskError::Request(error.into())
    }
}

/// Why a command failed, by its sense data (SCSI table 27).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sense {
    /// SENSE KEY, such as 2 for NOT READY.
    pub key: u8,
    /// ADDITIONAL SENSE CODE.
    pub code: u8,
    /// ADDITIONAL SENSE CODE QUALIFIER.
    pub qualifier: u8,
}

/// The data of a command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Data<'a> {
    None,
    /// So many bytes from the device.
    In(u32),
    Out(&'a [u8]),
}

/// What came of a command.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Reply {
    /// The data from the device, without what it says is not relevant.
    pub data: Vec<u8>,
    /// Whether the command passed. [`Disk::sense`] tells why not.
    pub is_passed: bool,
    /// dCSWDataResidue: how many bytes less than asked the device processed.
    pub residue: u32,
}

/// The disk of a USB mass storage device. Its methods are for use inside tasks.
///
/// It is logical unit 0 of the device.
pub struct Disk {
    host: Host,
    control: Endpoint,
    interface: u8,
    data_out: Endpoint,
    data_in: Endpoint,
    /// dCBWTag of the next command.
    tag: u32,
    block_count: u64,
    block_size: u32,
}

impl Disk {
    /// Open the first disk of `device`, which `host` has enumerated: select the
    /// configuration that has it, wait until it is ready, and read its
    /// capacity.
    ///
    /// A disk that is not ready for another reason than a UNIT ATTENTION is an
    /// error.
    pub async fn open(host: &Host, device: &Enumerated) -> Result<Disk, DiskError> {
        let mut found = None;
        for configuration in &device.configurations {
            if let Some(storage) = host.checked(MassStorage::find(configuration))? {
                found = Some((configuration.value, storage));
                break;
            }
        }
        let (configuration, storage) = found.ok_or(DiskError::NoDisk)?;
        let mut host = host.clone();
        let mut control = device.control;
        host.configuration_set(&mut control, configuration).await?;
        let endpoint = |descriptor: &EndpointDescriptor| Endpoint {
            max_packet: usize::from(descriptor.max_packet),
            ..Endpoint::new(control.address, descriptor.number())
        };
        let mut disk = Disk {
            host,
            control,
            interface: storage.interface,
            data_out: endpoint(&storage.data_out),
            data_in: endpoint(&storage.data_in),
            tag: 1,
            block_count: 0,
            block_size: 0,
        };
        disk.inquiry().await?;
        disk.ready_wait().await?;
        disk.capacity_read().await?;
        Ok(disk)
    }

    /// How many blocks the disk had when it was opened.
    pub fn block_count(&self) -> u64 {
        self.block_count
    }

    /// The size of a block in bytes.
    pub fn block_size(&self) -> u32 {
        self.block_size
    }

    /// READ (10): read `count` blocks from block `first` on (SCSI section
    /// 3.16).
    pub async fn read(&mut self, first: u32, count: u16) -> Result<Vec<u8>, DiskError> {
        let length = u32::from(count) * self.block_size;
        Ok(self.pass(&block_command(READ_10, first, count), Data::In(length)).await?.data)
    }

    /// WRITE (10): write `data` to the blocks from `first` on (SCSI section
    /// 3.60).
    ///
    /// Panics if `data` is not a whole number of blocks, or more than 65535.
    pub async fn write(&mut self, first: u32, data: &[u8]) -> Result<(), DiskError> {
        let size = self.block_size as usize;
        assert!(data.len().is_multiple_of(size), "a disk is written by whole blocks");
        let count = u16::try_from(data.len() / size).expect("at most 65535 blocks at once");
        self.pass(&block_command(WRITE_10, first, count), Data::Out(data)).await?;
        Ok(())
    }

    /// TEST UNIT READY: ask whether the disk is ready, and return why not if it
    /// is not (SCSI section 3.53).
    pub async fn ready_test(&mut self) -> Result<(), DiskError> {
        self.pass(&[TEST_UNIT_READY, 0, 0, 0, 0, 0], Data::None).await?;
        Ok(())
    }

    /// REQUEST SENSE: ask why the last command failed (SCSI section 3.37).
    pub async fn sense(&mut self) -> Result<Sense, DiskError> {
        let command = [REQUEST_SENSE, 0, 0, 0, SENSE_LENGTH, 0];
        let reply = self.command(&command, Data::In(SENSE_LENGTH.into())).await?;
        // A device may return less, but the key and the codes have to be there.
        match reply.data[..] {
            [0x70 | 0x71, _, key, _, _, _, _, _, _, _, _, _, code, qualifier, ..]
                if reply.is_passed =>
            {
                Ok(Sense { key: key & 0xF, code, qualifier })
            }
            _ => Err(self.malformed("USB mass storage, a REQUEST SENSE without sense data")),
        }
    }

    /// INQUIRY: read the standard data of the disk, of 36 bytes, with its
    /// vendor and product (SCSI section 3.6).
    pub async fn inquiry(&mut self) -> Result<Vec<u8>, DiskError> {
        let command = [INQUIRY, 0, 0, 0, INQUIRY_LENGTH, 0];
        let reply = self.command(&command, Data::In(INQUIRY_LENGTH.into())).await?;
        if !reply.is_passed {
            return Err(DiskError::Sense(self.sense().await?));
        }
        if reply.data.len() < 5 {
            return Err(self.malformed("USB mass storage, INQUIRY data shorter than 5 bytes"));
        }
        Ok(reply.data)
    }

    /// Send a command, the bytes of `command`, with `data`, and take its
    /// status (BOT section 5).
    ///
    /// An endpoint that the device halts during the data or the status is
    /// cleared, as the specification has the host do. After a phase error or a
    /// status that is not valid, the host resets the device.
    ///
    /// Panics if `command` does not have 1 to 16 bytes.
    pub async fn command(&mut self, command: &[u8], data: Data<'_>) -> Result<Reply, DiskError> {
        let tag = self.tag;
        self.tag = tag.wrapping_add(1);
        let wrapper = wrapper(tag, command, data);
        if let Err(error) = self.host.bulk_out(&mut self.data_out, &wrapper).await {
            return Err(self.recover(DiskError::Transfer(error)).await);
        }
        let received = self.data_move(data).await?;
        let status = self.status_receive().await?;
        self.status_read(tag, data, received, &status).await
    }

    /// Do the data stage of a command, which ends early if the device halts the
    /// endpoint (BOT section 5.3.2). Returns the data from the device.
    async fn data_move(&mut self, data: Data<'_>) -> Result<Vec<u8>, DiskError> {
        let (received, result, direction) = match data {
            Data::In(length) if length != 0 => {
                let (received, result) = self.data_receive(length as usize).await;
                (received, result, Direction::In)
            }
            Data::Out(bytes) if !bytes.is_empty() => {
                let result = self.host.bulk_out(&mut self.data_out, bytes).await;
                (Vec::new(), result, Direction::Out)
            }
            _ => return Ok(Vec::new()),
        };
        match result {
            Ok(()) => {}
            Err(TransferError::Stall) => self.halt_clear(direction).await?,
            Err(error) => return Err(self.recover(DiskError::Transfer(error)).await),
        }
        Ok(received)
    }

    /// Take `length` bytes from the device, or less if a short packet or a halt
    /// ends them. What came before a halt is kept, as a device ends data that
    /// is shorter than asked like that (BOT section 6.7.2).
    async fn data_receive(&mut self, length: usize) -> (Vec<u8>, Result<(), TransferError>) {
        let mut data = Vec::new();
        while data.len() < length {
            let most = self.data_in.max_packet.min(length - data.len());
            match self.host.bulk_in(&mut self.data_in, most).await {
                Ok(packet) => {
                    data.extend_from_slice(&packet);
                    if packet.len() < self.data_in.max_packet {
                        break;
                    }
                }
                Err(error) => return (data, Err(error)),
            }
        }
        (data, Ok(()))
    }

    /// Take the status of a command, as BOT figure 2 has it: once more after
    /// clearing a halt.
    async fn status_receive(&mut self) -> Result<Vec<u8>, DiskError> {
        let mut result = self.host.bulk_in(&mut self.data_in, STATUS_LENGTH).await;
        if result == Err(TransferError::Stall) {
            self.halt_clear(Direction::In).await?;
            result = self.host.bulk_in(&mut self.data_in, STATUS_LENGTH).await;
        }
        match result {
            Ok(status) => Ok(status),
            Err(TransferError::Overflow(_)) => Err(self.status_reject(NOT_VALID).await),
            Err(error) => Err(self.recover(DiskError::Transfer(error)).await),
        }
    }

    /// Read the status of the command with `tag` (BOT section 6.3).
    async fn status_read(
        &mut self,
        tag: u32,
        asked: Data<'_>,
        mut data: Vec<u8>,
        status: &[u8],
    ) -> Result<Reply, DiskError> {
        let word = |at: usize| {
            let bytes = status.get(at..at + 4)?;
            Some(u32::from_le_bytes(bytes.try_into().expect("four bytes")))
        };
        let (Some(STATUS_SIGNATURE), Some(theirs), Some(residue), &[.., code]) =
            (word(0), word(4), word(8), status)
        else {
            return Err(self.status_reject(NOT_VALID).await);
        };
        if status.len() != STATUS_LENGTH || theirs != tag {
            return Err(self.status_reject(NOT_VALID).await);
        }
        match code {
            0 | 1 if residue <= asked.length() => {}
            2 => return Err(self.recover(DiskError::Phase).await),
            _ => return Err(self.status_reject(NOT_MEANINGFUL).await),
        }
        // "The host shall ignore any data received beyond that which is
        // relevant."
        data.truncate((asked.length() - residue) as usize);
        Ok(Reply { data, is_passed: code == 0, residue })
    }

    /// Send a command that is to pass and to move all of its data.
    async fn pass(&mut self, command: &[u8], data: Data<'_>) -> Result<Reply, DiskError> {
        let reply = self.command(command, data).await?;
        if !reply.is_passed {
            return Err(DiskError::Sense(self.sense().await?));
        }
        if reply.residue != 0 {
            return Err(DiskError::Residue(reply.residue));
        }
        if let Data::In(length) = data
            && reply.data.len() != length as usize
        {
            return Err(self.malformed(
                "USB mass storage, a status without a residue after data shorter than asked",
            ));
        }
        Ok(reply)
    }

    /// Ask the disk whether it is ready until it has no more to tell of what
    /// has changed.
    async fn ready_wait(&mut self) -> Result<(), DiskError> {
        for _ in 1..ATTEMPTS {
            match self.ready_test().await {
                Err(DiskError::Sense(Sense { key: UNIT_ATTENTION, .. })) => {}
                result => return result,
            }
        }
        self.ready_test().await
    }

    /// READ CAPACITY (10) (SCSI section 3.22).
    async fn capacity_read(&mut self) -> Result<(), DiskError> {
        let command = [READ_CAPACITY_10, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let data = self.pass(&command, Data::In(8)).await?.data;
        let word = |at: usize| {
            u32::from_be_bytes(data[at..at + 4].try_into().expect("four of eight bytes"))
        };
        let (last, size) = (word(0), word(4));
        if size == 0 {
            return Err(self.malformed("USB mass storage, a disk with blocks of 0 bytes"));
        }
        (self.block_count, self.block_size) = (u64::from(last) + 1, size);
        Ok(())
    }

    async fn halt_clear(&mut self, direction: Direction) -> Result<(), DiskError> {
        let endpoint = match direction {
            Direction::In => &mut self.data_in,
            Direction::Out => &mut self.data_out,
        };
        self.host.halt_clear(&mut self.control, endpoint, direction).await?;
        Ok(())
    }

    /// Do a Reset Recovery (BOT section 5.3.4) because of `error`, and return
    /// it, or why the recovery failed.
    async fn recover(&mut self, error: DiskError) -> DiskError {
        let (kind, code) = RESET;
        let reset = request(kind, code, 0, self.interface.into(), 0);
        if let Err(error) = self.host.control_write(&mut self.control, reset, &[]).await {
            return error.into();
        }
        for direction in [Direction::In, Direction::Out] {
            if let Err(error) = self.halt_clear(direction).await {
                return error;
            }
        }
        error
    }

    /// Report `what` about the status of a command, and reset the device.
    async fn status_reject(&mut self, what: &'static str) -> DiskError {
        let error = self.malformed(what);
        self.recover(error).await
    }

    fn malformed(&self, what: &'static str) -> DiskError {
        self.host.report(what);
        DiskError::Malformed(Malformed(what))
    }
}

/// What breaks BOT sections 6.3.1 and 6.3.2.
const NOT_VALID: &str = "USB mass storage, a command status wrapper that is not valid";
const NOT_MEANINGFUL: &str = "USB mass storage, a command status wrapper that is not meaningful";

impl Data<'_> {
    /// How many bytes it has.
    fn length(self) -> u32 {
        match self {
            Data::None => 0,
            Data::In(length) => length,
            Data::Out(bytes) => u32::try_from(bytes.len()).expect("a command has less than 4 GiB"),
        }
    }
}

/// The command block wrapper of `command` (BOT table 5.1).
fn wrapper(tag: u32, command: &[u8], data: Data<'_>) -> [u8; 31] {
    assert!((1..=16).contains(&command.len()), "a command to a USB disk has 1 to 16 bytes");
    let mut wrapper = [0; 31];
    wrapper[..4].copy_from_slice(&COMMAND_SIGNATURE.to_le_bytes());
    wrapper[4..8].copy_from_slice(&tag.to_le_bytes());
    wrapper[8..12].copy_from_slice(&data.length().to_le_bytes());
    // bmCBWFlags: data to the host.
    wrapper[12] = if matches!(data, Data::In(_)) { 0x80 } else { 0 };
    wrapper[14] = command.len() as u8;
    wrapper[15..15 + command.len()].copy_from_slice(command);
    wrapper
}

/// READ (10) or WRITE (10) of `count` blocks from `first` on (SCSI tables 97
/// and 216).
fn block_command(code: u8, first: u32, count: u16) -> [u8; 10] {
    let [a, b, c, d] = first.to_be_bytes();
    let [high, low] = count.to_be_bytes();
    [code, 0, a, b, c, d, 0, high, low, 0]
}
