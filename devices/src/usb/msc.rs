//! Disks over USB: devices of the Mass Storage Class with the Bulk-Only
//! Transport and SCSI commands.
//!
//! Written from "Universal Serial Bus Mass Storage Class, Bulk-Only Transport",
//! revision 1.0 of 31 September 1999, cited as BOT, and Seagate's "SCSI
//! Commands Reference Manual", 100293068 revision J of October 2016, cited as
//! SCSI.
//!
//! [`MassStorage::find`] finds the interface in a configuration, and a [`Disk`]
//! uses it: it reads and writes blocks, and sends any other command. What is in
//! the blocks, such as a file system, is for its user.

use super::descriptor::{Configuration, EndpointDescriptor, Malformed, TransferType};

mod disk;
#[cfg(test)]
mod tests;

pub use disk::{Data, Disk, DiskError, Reply, Sense};

/// bInterfaceClass, bInterfaceSubClass and bInterfaceProtocol of an interface
/// with SCSI commands over the Bulk-Only Transport (BOT table 4.5).
const INTERFACE: (u8, u8, u8) = (0x08, 0x06, 0x50);

/// The interface and the endpoints of a disk.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MassStorage {
    /// The number of the interface, which requests go to.
    pub interface: u8,
    /// The endpoint for commands, and for data to the device.
    pub data_out: EndpointDescriptor,
    /// The endpoint for data to the host, and for the status of a command.
    pub data_in: EndpointDescriptor,
}

impl MassStorage {
    /// Find the first disk of `configuration`. Returns `None` if it has none,
    /// and how its descriptors break the specification if they do.
    pub fn find(configuration: &Configuration) -> Result<Option<MassStorage>, Malformed> {
        let Some(interface) = configuration.interfaces.iter().find(|interface| {
            (interface.class, interface.subclass, interface.protocol) == INTERFACE
        }) else {
            return Ok(None);
        };
        let bulk = |is_in| {
            interface.endpoints.iter().find(|endpoint| {
                endpoint.is_in() == is_in && endpoint.transfer_type() == TransferType::Bulk
            })
        };
        let (Some(data_out), Some(data_in)) = (bulk(false), bulk(true)) else {
            return Err(Malformed(
                "USB mass storage, a Bulk-Only interface without a pair of bulk endpoints",
            ));
        };
        Ok(Some(MassStorage {
            interface: interface.number,
            data_out: data_out.clone(),
            data_in: data_in.clone(),
        }))
    }
}
