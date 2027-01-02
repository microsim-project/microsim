//! Enumeration: what a host does to find out what a device on the bus is
//! (section 9.1.2), short of selecting a configuration.

use std::collections::BTreeMap;

use microsim_proto::usb::Speed;
use microsim_proto::usb::transaction::Endpoint;

use super::descriptor::{self, Configuration, Device, Malformed, Qualifier};
use super::{ControlError, Host, RequestError};

#[cfg(test)]
mod tests;

/// The bytes of a device descriptor up to bMaxPacketSize0.
const UP_TO_MAX_PACKET0: usize = 8;

/// The bytes of the device descriptor that the first request asks for:
/// [`MAX_PACKET`](microsim_proto::usb::transaction::MAX_PACKET), one packet of the largest size.
const FIRST_REQUEST: u16 = 64;

/// What enumeration found out about a device.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Enumerated {
    /// Endpoint 0 at the device's new address, with bMaxPacketSize0.
    pub control: Endpoint,
    pub device: Device,
    /// What of it differs at full speed, if the bus is at high speed and the
    /// device says so.
    pub qualifier: Option<Qualifier>,
    /// The configurations, in the order of their indices.
    pub configurations: Vec<Configuration>,
    /// The language that the strings were read in: the first that the
    /// device lists, or none if no descriptor names a string.
    pub language: Option<u16>,
    /// Each string that a descriptor names, by its index.
    pub strings: BTreeMap<u8, String>,
}

impl Host {
    /// Enumerate the device on the bus, and give it `address`. Returns its
    /// descriptors, with endpoint 0 ready for further requests. Selecting
    /// a configuration is left to the caller.
    ///
    /// The host goes about it as hosts commonly do:
    ///
    /// 1. It resets the bus (section 9.1.2).
    /// 2. It asks for 64 bytes of the device descriptor, with endpoint 0's
    ///    maximum packet size taken to be 64, the largest. A device with a
    ///    smaller one ends the data stage with its first packet, which is short
    ///    then (section 8.5.3.2). Only bMaxPacketSize0 is used.
    /// 3. It resets the bus again, and sets the address (section 9.4.6).
    /// 4. It reads the device descriptor, at high speed the device_qualifier
    ///    descriptor, then each configuration, then string descriptor zero and
    ///    each string that a descriptor names, in the first language listed
    ///    (section 9.6.7).
    ///
    /// A first answer too short to hold bMaxPacketSize0, or not a device
    /// descriptor, and a string that a descriptor names but the device
    /// does not return, are findings.
    pub async fn enumerate(&mut self, address: u8) -> Result<Enumerated, RequestError> {
        self.reset().await;
        let mut control = Endpoint::new(0, 0);
        let head =
            self.descriptor_get(&mut control, descriptor::DEVICE, 0, 0, FIRST_REQUEST).await?;
        let max_packet0 = self.checked(max_packet0(&head, self.speed()))?;
        self.reset().await;
        control = Endpoint { max_packet: usize::from(max_packet0), ..Endpoint::new(0, 0) };
        self.address_set(&mut control, address).await?;
        let device = self.device_descriptor(&mut control).await?;
        let qualifier = match self.speed() {
            Speed::High => self.qualifier(&mut control).await?,
            Speed::Low | Speed::Full => None,
        };
        let mut configurations = Vec::with_capacity(usize::from(device.configurations));
        for index in 0..device.configurations {
            configurations.push(self.configuration_descriptor(&mut control, index).await?);
        }
        let (language, strings) = self.strings(&mut control, &device, &configurations).await?;
        Ok(Enumerated { control, device, qualifier, configurations, language, strings })
    }

    /// Read the device_qualifier descriptor, which a device need not have if
    /// nothing in it differs (section 9.6.1).
    async fn qualifier(
        &mut self,
        control: &mut Endpoint,
    ) -> Result<Option<Qualifier>, RequestError> {
        match self.qualifier_descriptor(control).await {
            Ok(qualifier) => Ok(Some(qualifier)),
            Err(RequestError::Control(ControlError::Stall(_))) => Ok(None),
            Err(error) => Err(error),
        }
    }

    /// Read the strings that `device` and `configurations` name, in the
    /// first language that the device lists.
    async fn strings(
        &mut self,
        control: &mut Endpoint,
        device: &Device,
        configurations: &[Configuration],
    ) -> Result<(Option<u16>, BTreeMap<u8, String>), RequestError> {
        let mut indices: Vec<u8> =
            [device.manufacturer_string, device.product_string, device.serial_string]
                .into_iter()
                .chain(configurations.iter().flat_map(|configuration| {
                    let interfaces = configuration.interfaces.iter();
                    [configuration.string].into_iter().chain(interfaces.map(|i| i.string))
                }))
                .filter(|&index| index != 0)
                .collect();
        indices.sort_unstable();
        indices.dedup();
        let mut strings = BTreeMap::new();
        if indices.is_empty() {
            return Ok((None, strings));
        }
        let languages = self.languages(control).await?;
        let Some(&language) = languages.first() else {
            let malformed = Malformed("USB, string descriptor zero that lists no language");
            return self.checked(Err(malformed));
        };
        for index in indices {
            match self.string(control, index, language).await {
                Ok(string) => {
                    strings.insert(index, string);
                }
                Err(RequestError::Control(ControlError::Stall(_))) => {
                    // A device without a string has no index for it either
                    // (section 9.6.7).
                    self.report("USB, a string that a descriptor names but the device lacks");
                }
                Err(error) => return Err(error),
            }
        }
        Ok((Some(language), strings))
    }
}

/// bMaxPacketSize0 from the first bytes of a device descriptor.
fn max_packet0(head: &[u8], speed: Speed) -> Result<u8, Malformed> {
    if head.len() < UP_TO_MAX_PACKET0 {
        return Err(Malformed("USB, a device descriptor of fewer than 8 bytes"));
    }
    if head[1] != descriptor::DEVICE {
        return Err(Malformed("USB, a device descriptor whose bDescriptorType is not DEVICE"));
    }
    match head[7] {
        // Section 5.5.3.
        16 | 32 | 64 if speed == Speed::Low => {
            Err(Malformed("USB, a bMaxPacketSize0 other than 8 at low speed"))
        }
        8 | 16 | 32 if speed == Speed::High => {
            Err(Malformed("USB, a bMaxPacketSize0 other than 64 at high speed"))
        }
        size @ (8 | 16 | 32 | 64) => Ok(size),
        _ => Err(Malformed("USB, a bMaxPacketSize0 other than 8, 16, 32 or 64")),
    }
}
