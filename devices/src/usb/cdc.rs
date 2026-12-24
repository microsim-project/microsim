//! Serial ports over USB: devices of the Communications Device Class with the
//! Abstract Control Model, CDC-ACM.
//!
//! Written from "Class Definitions for Communications Devices", revision 1.2
//! with errata 1 of 3 November 2010, cited as CDC, and "Subclass Specification
//! for PSTN Devices", revision 1.2 of 9 February 2007, cited as PSTN.
//!
//! Such a device has a communications interface, whose class-specific requests
//! and notifications are about the state of the line, and a data interface with
//! the bytes themselves. [`Acm::find`] finds the two in a configuration, and
//! an [`AcmPort`] uses them.

use super::descriptor::{Configuration, EndpointDescriptor, Interface, Malformed, TransferType};

mod port;
#[cfg(test)]
mod tests;

pub use port::{AcmPort, PortError};

/// The interface class of the communications interface (CDC table 3).
const COMMUNICATIONS: u8 = 0x02;

/// The interface subclass of the Abstract Control Model (CDC table 4).
const ABSTRACT_CONTROL_MODEL: u8 = 0x02;

/// The interface class of the data interface (CDC table 6).
const DATA: u8 = 0x0a;

/// The bDescriptorType of a functional descriptor (CDC table 12).
const CS_INTERFACE: u8 = 0x24;

// The bDescriptorSubtype of functional descriptors (CDC table 13).
const HEADER: u8 = 0x00;
const ABSTRACT_CONTROL_MANAGEMENT: u8 = 0x02;
const UNION: u8 = 0x06;

/// Bit D1 of bmCapabilities: the device supports the requests about the line
/// coding and the control lines (PSTN table 4).
const LINE_REQUESTS: u8 = 1 << 1;

/// The interfaces and endpoints of a CDC-ACM serial port.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Acm {
    /// The number of the communications interface, which requests go to.
    pub interface: u8,
    /// bmCapabilities of the Abstract Control Management descriptor, or 0
    /// without one (PSTN section 5.3.2).
    pub capabilities: u8,
    /// The endpoint for notifications, which a device can do without (CDC
    /// section 3.4.1).
    pub notifications: Option<EndpointDescriptor>,
    /// The endpoint for bytes to the device.
    pub data_out: EndpointDescriptor,
    /// The endpoint for bytes to the host.
    pub data_in: EndpointDescriptor,
}

impl Acm {
    /// Find the first CDC-ACM serial port of `configuration`. Returns `None` if
    /// it has none, and how its descriptors break the class specifications if
    /// they do.
    pub fn find(configuration: &Configuration) -> Result<Option<Acm>, Malformed> {
        let interfaces = &configuration.interfaces;
        let Some(communications) = interfaces.iter().find(|interface| {
            interface.class == COMMUNICATIONS && interface.subclass == ABSTRACT_CONTROL_MODEL
        }) else {
            return Ok(None);
        };
        let functional = functional_descriptors(communications)?;
        let of = |subtype| functional.iter().find(|descriptor| descriptor[2] == subtype);
        let capabilities = match of(ABSTRACT_CONTROL_MANAGEMENT) {
            None => 0,
            Some(&&[_, _, _, capabilities]) => capabilities,
            Some(_) => {
                return Err(Malformed(
                    "USB CDC, an Abstract Control Management descriptor that is not 4 bytes long",
                ));
            }
        };
        let Some(union) = of(UNION) else {
            return Err(Malformed("USB CDC, a communications interface without a union"));
        };
        let in_union = |interface: &&Interface| union[3..].contains(&interface.number);
        let Some(data) =
            interfaces.iter().filter(in_union).find(|interface| interface.class == DATA)
        else {
            return Err(Malformed("USB CDC, a union of an ACM device without a data interface"));
        };
        let (data_out, data_in) = data_endpoints(data)?;
        let notifications = communications.endpoints.iter().find(|endpoint| endpoint.is_in());
        if notifications.is_some_and(|endpoint| {
            endpoint.transfer_type() == TransferType::Interrupt && endpoint.interval == 0
        }) {
            return Err(Malformed("USB, an interrupt endpoint whose bInterval is 0"));
        }
        Ok(Some(Acm {
            interface: communications.number,
            capabilities,
            notifications: notifications.cloned(),
            data_out,
            data_in,
        }))
    }

    /// Whether the device supports the requests about the line coding and the
    /// control lines.
    pub fn has_line_requests(&self) -> bool {
        self.capabilities & LINE_REQUESTS != 0
    }
}

/// The functional descriptors of `interface`, the first of which "shall be a
/// header functional descriptor" (CDC section 5.2).
fn functional_descriptors(interface: &Interface) -> Result<Vec<&[u8]>, Malformed> {
    let descriptors = interface.extra.iter().map(Vec::as_slice);
    let functional: Vec<&[u8]> =
        descriptors.filter(|descriptor| descriptor[1] == CS_INTERFACE).collect();
    if functional.iter().any(|descriptor| descriptor.len() < 4) {
        return Err(Malformed("USB CDC, a functional descriptor shorter than 4 bytes"));
    }
    if functional.first().is_none_or(|first| first[2] != HEADER) {
        return Err(Malformed("USB CDC, functional descriptors that do not start with a header"));
    }
    Ok(functional)
}

/// The endpoints of a data interface, OUT and IN: "either isochronous or bulk",
/// and "in pairs of the same type" (CDC section 3.5.2).
fn data_endpoints(data: &Interface) -> Result<(EndpointDescriptor, EndpointDescriptor), Malformed> {
    let endpoint = |is_in| data.endpoints.iter().find(|endpoint| endpoint.is_in() == is_in);
    match (endpoint(false), endpoint(true)) {
        (Some(output), Some(input))
            if output.transfer_type() == input.transfer_type()
                && matches!(
                    input.transfer_type(),
                    TransferType::Bulk | TransferType::Isochronous
                ) =>
        {
            Ok((output.clone(), input.clone()))
        }
        _ => Err(Malformed(
            "USB CDC, a data interface without a pair of bulk or isochronous endpoints",
        )),
    }
}

/// The stop bits of a character, bCharFormat (PSTN table 17).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StopBits {
    One,
    OneAndAHalf,
    Two,
}

/// The parity of a character, bParityType (PSTN table 17).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parity {
    None,
    Odd,
    Even,
    Mark,
    Space,
}

/// How characters go over the line behind the device (PSTN table 17).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LineCoding {
    /// dwDTERate, in bits per second.
    pub rate: u32,
    pub stop_bits: StopBits,
    pub parity: Parity,
    /// bDataBits: 5, 6, 7, 8 or 16.
    pub data_bits: u8,
}

impl LineCoding {
    /// 8 data bits, no parity and one stop bit, at `rate` bits per second.
    pub fn new(rate: u32) -> LineCoding {
        LineCoding { rate, stop_bits: StopBits::One, parity: Parity::None, data_bits: 8 }
    }

    /// The line coding structure.
    ///
    /// Panics if `data_bits` is not 5, 6, 7, 8 or 16.
    fn to_bytes(self) -> [u8; 7] {
        assert!(is_data_bits(self.data_bits), "a character has 5, 6, 7, 8 or 16 data bits");
        let [a, b, c, d] = self.rate.to_le_bytes();
        [a, b, c, d, self.stop_bits as u8, self.parity as u8, self.data_bits]
    }

    fn parse(bytes: &[u8]) -> Result<LineCoding, Malformed> {
        let &[a, b, c, d, stop_bits, parity, data_bits] = bytes else {
            return Err(Malformed("USB CDC, a line coding that is not 7 bytes long"));
        };
        let stop_bits = match stop_bits {
            0 => StopBits::One,
            1 => StopBits::OneAndAHalf,
            2 => StopBits::Two,
            _ => return Err(Malformed("USB CDC, a bCharFormat other than 0 to 2")),
        };
        let parity = match parity {
            0 => Parity::None,
            1 => Parity::Odd,
            2 => Parity::Even,
            3 => Parity::Mark,
            4 => Parity::Space,
            _ => return Err(Malformed("USB CDC, a bParityType other than 0 to 4")),
        };
        if !is_data_bits(data_bits) {
            return Err(Malformed("USB CDC, a bDataBits other than 5, 6, 7, 8 or 16"));
        }
        let rate = u32::from_le_bytes([a, b, c, d]);
        Ok(LineCoding { rate, stop_bits, parity, data_bits })
    }
}

fn is_data_bits(count: u8) -> bool {
    matches!(count, 5..=8 | 16)
}

/// The state of the line that a SERIAL_STATE notification gives (PSTN table
/// 31).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SerialState {
    /// bRxCarrier, DCD.
    pub carrier: bool,
    /// bTxCarrier, DSR.
    pub ready: bool,
    /// bBreak.
    pub is_break: bool,
    /// bRingSignal.
    pub ring: bool,
    /// bFraming.
    pub framing_error: bool,
    /// bParity.
    pub parity_error: bool,
    /// bOverRun.
    pub overrun: bool,
}

impl SerialState {
    fn parse(bitmap: u16) -> Result<SerialState, Malformed> {
        if bitmap >> 7 != 0 {
            return Err(Malformed("USB CDC, a SERIAL_STATE with a reserved bit set"));
        }
        let bit = |index: u8| bitmap >> index & 1 != 0;
        Ok(SerialState {
            carrier: bit(0),
            ready: bit(1),
            is_break: bit(2),
            ring: bit(3),
            framing_error: bit(4),
            parity_error: bit(5),
            overrun: bit(6),
        })
    }
}
