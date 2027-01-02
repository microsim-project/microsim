//! The standard requests that a host makes of a device on its default
//! control pipe (section 9.4), as control transfers.
//!
//! Descriptors are read as [`descriptor`] says, and an answer that breaks
//! section 9 is a finding.

use microsim_core::sim::Time;
use microsim_proto::usb::packet::DataPid;
use microsim_proto::usb::transaction::{Direction, Endpoint};

use super::descriptor::{self, Configuration, Device, Malformed, Qualifier};
use super::{ControlError, Host};

#[cfg(test)]
pub(crate) mod tests;

/// The standard request codes (table 9-4).
const GET_STATUS: u8 = 0;
const CLEAR_FEATURE: u8 = 1;
const SET_ADDRESS: u8 = 5;
const GET_DESCRIPTOR: u8 = 6;
const GET_CONFIGURATION: u8 = 8;
const SET_CONFIGURATION: u8 = 9;
const SET_INTERFACE: u8 = 11;

/// The feature selector of an endpoint's halt (table 9-6).
const ENDPOINT_HALT: u16 = 0;

/// The time after the status stage of SET_ADDRESS that a device has to
/// take its new address (section 9.2.6.3).
const SET_ADDRESS_RECOVERY: Time = Time::from_ms(2);

/// The most bytes that a string descriptor has: its bLength is one byte.
const STRING_LENGTH: u16 = 255;

/// Why a standard request failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RequestError {
    /// The control transfer failed.
    Control(ControlError),
    /// The answer broke section 9, which is a finding too.
    Malformed(Malformed),
}

impl From<ControlError> for RequestError {
    fn from(error: ControlError) -> RequestError {
        RequestError::Control(error)
    }
}

/// Whom a GET_STATUS is about (table 9-3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recipient {
    Device,
    /// The interface of that number.
    Interface(u8),
    /// The endpoint of that address: the number, and bit 7 set for IN.
    Endpoint(u8),
}

impl Host {
    /// GET_DESCRIPTOR: ask for `length` bytes of the descriptor of type
    /// `kind` and `index`, in `language` if it is a string (section 9.4.3).
    /// Returns the bytes as they came, which may be fewer.
    pub async fn descriptor_get(
        &mut self,
        endpoint: &mut Endpoint,
        kind: u8,
        index: u8,
        language: u16,
        length: u16,
    ) -> Result<Vec<u8>, ControlError> {
        let request =
            request(0x80, GET_DESCRIPTOR, u16::from_be_bytes([kind, index]), language, length);
        self.control_read(endpoint, request).await
    }

    /// Read the device descriptor (section 9.6.1).
    pub async fn device_descriptor(
        &mut self,
        endpoint: &mut Endpoint,
    ) -> Result<Device, RequestError> {
        let bytes = self.descriptor_get(endpoint, descriptor::DEVICE, 0, 0, Device::LENGTH).await?;
        self.checked(Device::parse(&bytes))
    }

    /// Read the device_qualifier descriptor, which a device has that is capable
    /// of high speed (section 9.6.2). Another answers with STALL.
    pub async fn qualifier_descriptor(
        &mut self,
        endpoint: &mut Endpoint,
    ) -> Result<Qualifier, RequestError> {
        let kind = descriptor::DEVICE_QUALIFIER;
        let bytes = self.descriptor_get(endpoint, kind, 0, 0, Qualifier::LENGTH).await?;
        self.checked(Qualifier::parse(&bytes))
    }

    /// Read configuration `index`, with its interfaces and endpoints: its
    /// first 9 bytes for wTotalLength, then all of it (section 9.4.3).
    pub async fn configuration_descriptor(
        &mut self,
        endpoint: &mut Endpoint,
        index: u8,
    ) -> Result<Configuration, RequestError> {
        self.configuration_read(endpoint, descriptor::CONFIGURATION, index).await
    }

    /// Read configuration `index` as it is at the speed that the bus is not at,
    /// from its other_speed_configuration descriptor (section 9.6.4). Otherwise
    /// as [`Host::configuration_descriptor`].
    pub async fn other_speed_configuration_descriptor(
        &mut self,
        endpoint: &mut Endpoint,
        index: u8,
    ) -> Result<Configuration, RequestError> {
        self.configuration_read(endpoint, descriptor::OTHER_SPEED_CONFIGURATION, index).await
    }

    /// Read a configuration from descriptors of type `kind`.
    async fn configuration_read(
        &mut self,
        endpoint: &mut Endpoint,
        kind: u8,
        index: u8,
    ) -> Result<Configuration, RequestError> {
        let head = self.descriptor_get(endpoint, kind, index, 0, Configuration::LENGTH).await?;
        let length = self.checked(Configuration::total_length_of(kind, &head))?;
        let bytes = self.descriptor_get(endpoint, kind, index, 0, length).await?;
        self.checked(Configuration::parse_of(kind, &bytes))
    }

    /// Read string descriptor zero: the LANGIDs of the languages that the
    /// device has strings in (section 9.6.7).
    pub async fn languages(&mut self, endpoint: &mut Endpoint) -> Result<Vec<u16>, RequestError> {
        let bytes = self.descriptor_get(endpoint, descriptor::STRING, 0, 0, STRING_LENGTH).await?;
        self.checked(descriptor::languages(&bytes))
    }

    /// Read string `index` in `language` (section 9.6.7).
    pub async fn string(
        &mut self,
        endpoint: &mut Endpoint,
        index: u8,
        language: u16,
    ) -> Result<String, RequestError> {
        let kind = descriptor::STRING;
        let bytes = self.descriptor_get(endpoint, kind, index, language, STRING_LENGTH).await?;
        self.checked(descriptor::string(&bytes))
    }

    /// SET_ADDRESS: give the device on `endpoint` the address `address`
    /// (section 9.4.6). Returns 2 ms after the status stage, when the
    /// device must answer at its new address (section 9.2.6.3), with
    /// `endpoint` moved to it.
    ///
    /// Panics if `address` is not from 1 to 127, as for others the device's
    /// behaviour is not specified.
    pub async fn address_set(
        &mut self,
        endpoint: &mut Endpoint,
        address: u8,
    ) -> Result<(), ControlError> {
        assert!((1..=127).contains(&address), "a USB address is from 1 to 127");
        let request = request(0x00, SET_ADDRESS, u16::from(address), 0, 0);
        self.control_write(endpoint, request, &[]).await?;
        self.cx.delay(SET_ADDRESS_RECOVERY).await;
        endpoint.address = address;
        Ok(())
    }

    /// SET_CONFIGURATION: select the configuration whose
    /// bConfigurationValue is `value`, or none with 0 (section 9.4.7). The
    /// toggles of the configuration's endpoints start at DATA0 (section
    /// 9.1.1.5), as they do in a new [`Endpoint`].
    pub async fn configuration_set(
        &mut self,
        endpoint: &mut Endpoint,
        value: u8,
    ) -> Result<(), ControlError> {
        let request = request(0x00, SET_CONFIGURATION, u16::from(value), 0, 0);
        self.control_write(endpoint, request, &[]).await
    }

    /// SET_INTERFACE: select the setting of `interface` whose
    /// bAlternateSetting is `alternate` (section 9.4.10). The toggles of its
    /// endpoints start at DATA0 (section 9.1.1.5), as they do in a new
    /// [`Endpoint`].
    ///
    /// An interface for isochronous data has none of it in its setting 0
    /// (section 5.6.3).
    pub async fn interface_set(
        &mut self,
        endpoint: &mut Endpoint,
        interface: u8,
        alternate: u8,
    ) -> Result<(), ControlError> {
        let (value, index) = (u16::from(alternate), u16::from(interface));
        let request = request(0x01, SET_INTERFACE, value, index, 0);
        self.control_write(endpoint, request, &[]).await
    }

    /// CLEAR_FEATURE(ENDPOINT_HALT) on `control`: clear the halt of
    /// `endpoint` in `direction`, as after it STALLed a bulk or interrupt
    /// transfer (sections 5.7.5, 5.8.5 and 9.4.1). Its toggle starts again
    /// at DATA0, on both sides (section 9.4.5).
    pub async fn halt_clear(
        &mut self,
        control: &mut Endpoint,
        endpoint: &mut Endpoint,
        direction: Direction,
    ) -> Result<(), ControlError> {
        let address = match direction {
            Direction::Out => endpoint.number,
            Direction::In => endpoint.number | 0x80,
        };
        let request = request(0x02, CLEAR_FEATURE, ENDPOINT_HALT, u16::from(address), 0);
        self.control_write(control, request, &[]).await?;
        endpoint.toggle = DataPid::Data0;
        endpoint.needs_ping = false;
        Ok(())
    }

    /// GET_CONFIGURATION: the bConfigurationValue of the configuration
    /// selected, or 0 for none (section 9.4.2).
    pub async fn configuration_get(&mut self, endpoint: &mut Endpoint) -> Result<u8, RequestError> {
        let request = request(0x80, GET_CONFIGURATION, 0, 0, 1);
        let bytes = self.control_read(endpoint, request).await?;
        match bytes[..] {
            [value] => Ok(value),
            _ => {
                self.checked(Err(Malformed("USB, a GET_CONFIGURATION answer that is not one byte")))
            }
        }
    }

    /// GET_STATUS: the status of `recipient` (section 9.4.5).
    pub async fn status_get(
        &mut self,
        endpoint: &mut Endpoint,
        recipient: Recipient,
    ) -> Result<u16, RequestError> {
        let (kind, index) = match recipient {
            Recipient::Device => (0x80, 0),
            Recipient::Interface(number) => (0x81, number),
            Recipient::Endpoint(address) => (0x82, address),
        };
        let request = request(kind, GET_STATUS, 0, u16::from(index), 2);
        let bytes = self.control_read(endpoint, request).await?;
        match bytes[..] {
            [low, high] => Ok(u16::from_le_bytes([low, high])),
            _ => self.checked(Err(Malformed("USB, a GET_STATUS answer that is not two bytes"))),
        }
    }

    /// Pass on what was read, or report how it is malformed.
    pub(super) fn checked<T>(&self, read: Result<T, Malformed>) -> Result<T, RequestError> {
        read.map_err(|malformed| {
            self.report(malformed.0);
            RequestError::Malformed(malformed)
        })
    }
}

/// The eight bytes of a request (section 9.3, table 9-2).
pub(super) fn request(kind: u8, code: u8, value: u16, index: u16, length: u16) -> [u8; 8] {
    let [value_low, value_high] = value.to_le_bytes();
    let [index_low, index_high] = index.to_le_bytes();
    let [length_low, length_high] = length.to_le_bytes();
    [kind, code, value_low, value_high, index_low, index_high, length_low, length_high]
}
