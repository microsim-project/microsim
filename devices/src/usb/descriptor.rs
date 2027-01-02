//! The standard descriptors that a host reads from a device: the device
//! descriptor, a configuration with its interfaces and endpoints, and
//! strings (section 9.6).
//!
//! Each is read from the bytes that GET_DESCRIPTOR returned. Bytes that
//! break section 9.6 are [`Malformed`], which says how, in the words of a
//! finding. A descriptor may be longer than section 9.6 defines, as the
//! endpoint descriptors of the audio class are: the bytes past its end are
//! ignored, and the next descriptor starts where bLength says (section 9.5).

use microsim_proto::usb::Speed;
use microsim_proto::usb::transaction::Endpoint;

#[cfg(test)]
pub(crate) mod tests;

/// The descriptor types (table 9-5).
pub const DEVICE: u8 = 1;
pub const CONFIGURATION: u8 = 2;
pub const STRING: u8 = 3;
pub const INTERFACE: u8 = 4;
pub const ENDPOINT: u8 = 5;
pub const DEVICE_QUALIFIER: u8 = 6;
pub const OTHER_SPEED_CONFIGURATION: u8 = 7;

const RUNS_PAST: &str = "USB, a descriptor whose bLength runs past the end of its configuration";

/// How descriptor bytes break section 9.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Malformed(pub &'static str);

/// A device descriptor (section 9.6.1, table 9-8).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Device {
    /// bcdUSB.
    pub usb: u16,
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    /// bMaxPacketSize0: 8, 16, 32 or 64.
    pub max_packet0: u8,
    pub vendor: u16,
    pub product: u16,
    /// bcdDevice.
    pub release: u16,
    /// The indices of the strings that name the manufacturer, the product
    /// and the serial number, or 0 for none.
    pub manufacturer_string: u8,
    pub product_string: u8,
    pub serial_string: u8,
    pub configurations: u8,
}

impl Device {
    /// The length of a device descriptor.
    pub const LENGTH: u16 = 18;

    pub fn parse(bytes: &[u8]) -> Result<Device, Malformed> {
        if bytes.len() != usize::from(Device::LENGTH) {
            return Err(Malformed("USB, a device descriptor that is not 18 bytes long"));
        }
        if bytes[0] < 18 {
            return Err(Malformed("USB, a device descriptor whose bLength is less than 18"));
        }
        if bytes[1] != DEVICE {
            return Err(Malformed("USB, a device descriptor whose bDescriptorType is not DEVICE"));
        }
        if !matches!(bytes[7], 8 | 16 | 32 | 64) {
            return Err(Malformed("USB, a bMaxPacketSize0 other than 8, 16, 32 or 64"));
        }
        let word = |at: usize| u16::from_le_bytes([bytes[at], bytes[at + 1]]);
        Ok(Device {
            usb: word(2),
            class: bytes[4],
            subclass: bytes[5],
            protocol: bytes[6],
            max_packet0: bytes[7],
            vendor: word(8),
            product: word(10),
            release: word(12),
            manufacturer_string: bytes[14],
            product_string: bytes[15],
            serial_string: bytes[16],
            configurations: bytes[17],
        })
    }
}

/// A device_qualifier descriptor: what a device that is capable of high speed
/// has in its device descriptor at the speed that the bus is not at (section
/// 9.6.2, table 9-9).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Qualifier {
    /// bcdUSB.
    pub usb: u16,
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    /// bMaxPacketSize0.
    pub max_packet0: u8,
    pub configurations: u8,
}

impl Qualifier {
    /// The length of a device_qualifier descriptor.
    pub const LENGTH: u16 = 10;

    pub fn parse(bytes: &[u8]) -> Result<Qualifier, Malformed> {
        if bytes.len() != usize::from(Qualifier::LENGTH) || bytes[0] != 10 {
            return Err(Malformed("USB, a device_qualifier descriptor that is not 10 bytes long"));
        }
        if bytes[1] != DEVICE_QUALIFIER {
            return Err(Malformed(
                "USB, a device_qualifier descriptor whose bDescriptorType is not DEVICE_QUALIFIER",
            ));
        }
        if !matches!(bytes[7], 8 | 16 | 32 | 64) {
            return Err(Malformed("USB, a bMaxPacketSize0 other than 8, 16, 32 or 64"));
        }
        let usb = u16::from_le_bytes([bytes[2], bytes[3]]);
        if usb < 0x0200 {
            return Err(Malformed("USB, a device_qualifier descriptor whose bcdUSB is below 2.0"));
        }
        Ok(Qualifier {
            usb,
            class: bytes[4],
            subclass: bytes[5],
            protocol: bytes[6],
            max_packet0: bytes[7],
            configurations: bytes[8],
        })
    }
}

/// A configuration: its descriptor, and the interface, endpoint and other
/// descriptors that follow it (sections 9.4.3 and 9.6.3, table 9-10).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Configuration {
    /// bConfigurationValue, which SET_CONFIGURATION selects it by.
    pub value: u8,
    pub string: u8,
    pub attributes: u8,
    /// bMaxPower, in units of 2 mA.
    pub max_power: u8,
    /// The interfaces, and each alternate setting of one, in the order
    /// given.
    pub interfaces: Vec<Interface>,
    /// Class- and vendor-specific descriptors between the configuration
    /// descriptor and the first interface, which extend it.
    pub extra: Vec<Vec<u8>>,
}

/// An interface descriptor, or one alternate setting of an interface, with
/// its endpoints (section 9.6.5, table 9-12).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Interface {
    pub number: u8,
    pub alternate: u8,
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    pub string: u8,
    pub endpoints: Vec<EndpointDescriptor>,
    /// Class- and vendor-specific descriptors that follow the interface
    /// descriptor, before its first endpoint, which extend it.
    pub extra: Vec<Vec<u8>>,
}

/// An endpoint descriptor (section 9.6.6, table 9-13).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EndpointDescriptor {
    /// bEndpointAddress: the number in bits 3 to 0, and bit 7 set for IN.
    pub address: u8,
    pub attributes: u8,
    /// Bits 10 to 0 of wMaxPacketSize.
    pub max_packet: u16,
    /// How many transactions it can have in a microframe, from 1 to 3: bits 12
    /// and 11 of wMaxPacketSize and one.
    pub transactions: u8,
    pub interval: u8,
    /// Class- and vendor-specific descriptors that follow it, which extend
    /// it.
    pub extra: Vec<Vec<u8>>,
}

/// The transfer types of an endpoint (table 9-13).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransferType {
    Control,
    Isochronous,
    Bulk,
    Interrupt,
}

impl EndpointDescriptor {
    pub fn number(&self) -> u8 {
        self.address & 0x0f
    }

    /// Whether data goes to the host.
    pub fn is_in(&self) -> bool {
        self.address & 0x80 != 0
    }

    pub fn transfer_type(&self) -> TransferType {
        match self.attributes & 3 {
            0 => TransferType::Control,
            1 => TransferType::Isochronous,
            2 => TransferType::Bulk,
            _ => TransferType::Interrupt,
        }
    }

    /// The endpoint in the device at `address`, as after it was configured.
    pub fn endpoint(&self, address: u8) -> Endpoint {
        Endpoint {
            max_packet: usize::from(self.max_packet),
            transactions: self.transactions,
            is_interrupt: self.transfer_type() == TransferType::Interrupt,
            ..Endpoint::new(address, self.number())
        }
    }

    /// How many frames apart the host polls an interrupt or isochronous
    /// endpoint on a bus at `speed`, or microframes at high speed: bInterval,
    /// or 2 to the power of one less than it (table 9-13).
    ///
    /// # Panics
    ///
    /// If bInterval is 0, or more than 16 where it is an exponent.
    pub fn period(&self, speed: Speed) -> u32 {
        let is_exponent = speed == Speed::High || self.transfer_type() == TransferType::Isochronous;
        if !is_exponent {
            assert!(self.interval > 0, "a bInterval of 0 is no period");
            return u32::from(self.interval);
        }
        assert!(
            (1..=16).contains(&self.interval),
            "a bInterval of {} is no exponent",
            self.interval
        );
        1 << (self.interval - 1)
    }
}

impl Configuration {
    /// The length of a configuration descriptor alone.
    pub const LENGTH: u16 = 9;

    /// wTotalLength from the first bytes of a configuration: how many to
    /// ask for to get all of it.
    pub fn total_length(head: &[u8]) -> Result<u16, Malformed> {
        Configuration::total_length_of(CONFIGURATION, head)
    }

    /// As [`Configuration::total_length`], of descriptors of type `kind`.
    pub(super) fn total_length_of(kind: u8, head: &[u8]) -> Result<u16, Malformed> {
        configuration_header(kind, head)?;
        Ok(u16::from_le_bytes([head[2], head[3]]))
    }

    /// Read a configuration from all of its bytes, as wTotalLength gives
    /// them.
    pub fn parse(bytes: &[u8]) -> Result<Configuration, Malformed> {
        Configuration::parse_of(CONFIGURATION, bytes)
    }

    /// As [`Configuration::parse`], of descriptors of type `kind`.
    pub(super) fn parse_of(kind: u8, bytes: &[u8]) -> Result<Configuration, Malformed> {
        configuration_header(kind, bytes)?;
        if usize::from(u16::from_le_bytes([bytes[2], bytes[3]])) != bytes.len() {
            return Err(Malformed(
                "USB, a configuration whose wTotalLength is not the length of its descriptors",
            ));
        }
        if usize::from(bytes[0]) > bytes.len() {
            return Err(Malformed(RUNS_PAST));
        }
        if bytes[7] & 0x80 == 0 {
            return Err(Malformed("USB, a configuration whose bmAttributes has bit 7 clear"));
        }
        let mut configuration = Configuration {
            value: bytes[5],
            string: bytes[6],
            attributes: bytes[7],
            max_power: bytes[8],
            interfaces: Vec::new(),
            extra: Vec::new(),
        };
        // The bNumEndpoints of each interface.
        let mut declared = Vec::new();
        let mut rest = &bytes[usize::from(bytes[0])..];
        while !rest.is_empty() {
            let length = usize::from(rest[0]);
            if length < 2 {
                return Err(Malformed("USB, a descriptor whose bLength is less than 2"));
            }
            if length > rest.len() {
                return Err(Malformed(RUNS_PAST));
            }
            let (descriptor, after) = rest.split_at(length);
            configuration.add(descriptor, &mut declared)?;
            rest = after;
        }
        let interfaces = configuration.interfaces.iter().zip(declared);
        if interfaces.into_iter().any(|(interface, count)| interface.endpoints.len() != count) {
            return Err(Malformed(
                "USB, an interface whose bNumEndpoints is not the number of its endpoints",
            ));
        }
        let numbers = configuration.interfaces.iter().map(|interface| interface.number);
        let mut numbers: Vec<u8> = numbers.collect();
        numbers.sort_unstable();
        numbers.dedup();
        if numbers.len() != usize::from(bytes[4]) {
            return Err(Malformed(
                "USB, a configuration whose bNumInterfaces is not the number of its interfaces",
            ));
        }
        Ok(configuration)
    }

    /// Add a descriptor that follows the configuration descriptor, and the
    /// bNumEndpoints of an interface to `declared`.
    fn add(&mut self, descriptor: &[u8], declared: &mut Vec<usize>) -> Result<(), Malformed> {
        match descriptor[1] {
            INTERFACE => {
                if descriptor.len() < 9 {
                    return Err(Malformed(
                        "USB, an interface descriptor whose bLength is less than 9",
                    ));
                }
                declared.push(usize::from(descriptor[4]));
                self.interfaces.push(Interface {
                    number: descriptor[2],
                    alternate: descriptor[3],
                    class: descriptor[5],
                    subclass: descriptor[6],
                    protocol: descriptor[7],
                    string: descriptor[8],
                    endpoints: Vec::with_capacity(usize::from(descriptor[4])),
                    extra: Vec::new(),
                });
            }
            ENDPOINT => {
                if descriptor.len() < 7 {
                    return Err(Malformed(
                        "USB, an endpoint descriptor whose bLength is less than 7",
                    ));
                }
                if descriptor[2] & 0x0f == 0 {
                    return Err(Malformed("USB, an endpoint descriptor for endpoint 0"));
                }
                let Some(interface) = self.interfaces.last_mut() else {
                    return Err(Malformed("USB, an endpoint descriptor before any interface"));
                };
                let size = u16::from_le_bytes([descriptor[4], descriptor[5]]);
                let more = (size >> 11 & 3) as u8;
                if size >> 13 != 0 || more == 3 {
                    return Err(Malformed(
                        "USB, an endpoint descriptor whose wMaxPacketSize has reserved bits set",
                    ));
                }
                interface.endpoints.push(EndpointDescriptor {
                    address: descriptor[2],
                    attributes: descriptor[3],
                    max_packet: size & 0x07ff,
                    transactions: 1 + more,
                    interval: descriptor[6],
                    extra: Vec::new(),
                });
            }
            _ => {
                let extra = match self.interfaces.last_mut() {
                    None => &mut self.extra,
                    Some(interface) => match interface.endpoints.last_mut() {
                        None => &mut interface.extra,
                        Some(endpoint) => &mut endpoint.extra,
                    },
                };
                extra.push(descriptor.to_vec());
            }
        }
        Ok(())
    }
}

/// Check the configuration descriptor of type `kind` at the start of `bytes`.
fn configuration_header(kind: u8, bytes: &[u8]) -> Result<(), Malformed> {
    if bytes.len() < usize::from(Configuration::LENGTH) {
        return Err(Malformed("USB, a configuration descriptor shorter than 9 bytes"));
    }
    if bytes[0] < 9 {
        return Err(Malformed("USB, a configuration descriptor whose bLength is less than 9"));
    }
    if bytes[1] != kind {
        return Err(Malformed("USB, a configuration descriptor with another bDescriptorType"));
    }
    Ok(())
}

/// Read a string descriptor: UNICODE, as UTF-16 with the low byte first,
/// without a terminating NUL (section 9.6.7, table 9-16).
pub fn string(bytes: &[u8]) -> Result<String, Malformed> {
    let units = string_units(bytes)?;
    String::from_utf16(&units).map_err(|_| Malformed("USB, a string descriptor that is not UTF-16"))
}

/// Read string descriptor zero: the LANGIDs of the languages that the
/// device's strings are in (section 9.6.7, table 9-15).
pub fn languages(bytes: &[u8]) -> Result<Vec<u16>, Malformed> {
    string_units(bytes)
}

/// The 16-bit units of a string descriptor.
fn string_units(bytes: &[u8]) -> Result<Vec<u16>, Malformed> {
    if bytes.len() < 2 || usize::from(bytes[0]) != bytes.len() {
        return Err(Malformed("USB, a string descriptor whose bLength is not its length"));
    }
    if bytes[1] != STRING {
        return Err(Malformed("USB, a string descriptor whose bDescriptorType is not STRING"));
    }
    if !bytes.len().is_multiple_of(2) {
        return Err(Malformed("USB, a string descriptor of an odd number of bytes"));
    }
    let units = bytes[2..].as_chunks::<2>().0.iter().map(|&unit| u16::from_le_bytes(unit));
    Ok(units.collect())
}
