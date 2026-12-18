//! Control transfers: a setup stage, a data stage if the request has one,
//! and a status stage (section 8.5.3).
//!
//! A transaction that the function NAKs is retried as soon as there is bus
//! time for it, as a NAK is no error (sections 4.4, 5.3.2 and 5.5.5). One
//! that times out or is corrupted is retried until a packet has had three
//! such errors, and a STALL ends the transfer (sections 5.3.2 and 8.5.3.4).
//!
//! A function must complete a standard or class request in time (sections
//! 9.2.6.4 and 9.2.6.5): one without a data stage within 50 ms, each data
//! packet to the host within 500 ms of the request or the last packet, the
//! status stage within 50 ms of the last data packet to the host, and a
//! request with data to the device within 5 s. A function that is still
//! busy, and NAKs, after that is a finding.

use microsim_core::Finding;
use microsim_core::sim::Time;
use microsim_logic::usb::packet::DataPid;
use microsim_logic::usb::transaction::{Endpoint, Failure};

use super::Host;

#[cfg(test)]
mod tests;

/// The bus errors on one packet after which a transfer fails (section
/// 5.3.2).
const ERRORS: u32 = 3;

/// The longest a function takes for a request without a data stage,
/// from the request to the end of the status stage (section 9.2.6.4).
const NO_DATA: Time = Time::from_ms(50);

/// The longest a function takes to return a data packet, from the request
/// or the last data packet (section 9.2.6.4).
const DATA_IN: Time = Time::from_ms(500);

/// The longest a function takes to complete the status stage after the
/// last data packet to the host (section 9.2.6.4).
const STATUS: Time = Time::from_ms(50);

/// The longest a function takes for a request with data to the device
/// (sections 9.2.6.1 and 9.2.6.4).
const DATA_OUT: Time = Time::from_secs(5);

/// The stages of a control transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    Setup,
    Data,
    Status,
}

/// Why a control transfer failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ControlError {
    /// The function answered STALL: it does not support the request, or
    /// could not complete it (section 8.5.3.4).
    Stall(Stage),
    /// A packet had three bus errors, the last of them this one (section
    /// 5.3.2).
    Errors(Stage, Failure),
}

/// A transaction of a control transfer.
#[derive(Clone, Copy)]
enum Step<'a> {
    Setup([u8; 8]),
    Out(&'a [u8]),
    In,
}

/// When a function must have completed a stage, and the finding if it is
/// still busy after that.
#[derive(Clone, Copy)]
struct Deadline {
    at: Time,
    by: &'static str,
}

impl Host {
    /// Run a control read on `endpoint`: send `request`, whose bit 7 of
    /// bmRequestType says that data goes to the host, and return the data
    /// of the data stage (section 8.5.3).
    ///
    /// The data stage takes packets until it has wLength bytes, or until a
    /// packet is shorter than the endpoint's maximum packet size (section
    /// 8.5.3.2). Without data, as when wLength is 0, the status stage is an
    /// IN, as for a control write (figure 8-37).
    ///
    /// A packet longer than the endpoint's maximum packet size, and more
    /// data than wLength, are findings.
    pub async fn control_read(
        &mut self,
        endpoint: &mut Endpoint,
        request: [u8; 8],
    ) -> Result<Vec<u8>, ControlError> {
        assert!(request[0] & 0x80 != 0, "a control read's request is device-to-host");
        let length = usize::from(u16::from_le_bytes([request[6], request[7]]));
        if length == 0 {
            return self.control_write(endpoint, request, &[]).await.map(|()| Vec::new());
        }
        self.step(endpoint, Stage::Setup, Step::Setup(request), None).await?;
        let mut data = Vec::new();
        loop {
            let deadline = self.deadline(
                request,
                DATA_IN,
                "USB, a data packet of a request later than 500 ms after the request or the last \
                 packet",
            );
            let packet = self.step(endpoint, Stage::Data, Step::In, deadline).await?;
            if packet.len() > endpoint.max_packet {
                self.report("USB, a data packet longer than the endpoint's maximum packet size");
            }
            data.extend_from_slice(&packet);
            if data.len() > length {
                self.report("USB, more data in a control read than its request asked for");
            }
            if data.len() >= length || packet.len() < endpoint.max_packet {
                break;
            }
        }
        endpoint.toggle = DataPid::Data1;
        let deadline = self.deadline(
            request,
            STATUS,
            "USB, a status stage of a request completed later than 50 ms after the last data \
             packet",
        );
        self.step(endpoint, Stage::Status, Step::Out(&[]), deadline).await?;
        Ok(data)
    }

    /// Run a control write on `endpoint`: send `request`, whose bit 7 of
    /// bmRequestType says that data goes to the device, then `data` in
    /// packets of the endpoint's maximum packet size (section 8.5.3).
    ///
    /// A status stage that returns data is a finding, as it is a
    /// zero-length packet (section 8.5.3.1).
    ///
    /// Panics if `data` is not as long as wLength says.
    pub async fn control_write(
        &mut self,
        endpoint: &mut Endpoint,
        request: [u8; 8],
        data: &[u8],
    ) -> Result<(), ControlError> {
        let length = usize::from(u16::from_le_bytes([request[6], request[7]]));
        assert_eq!(data.len(), length, "a control write sends wLength bytes");
        self.step(endpoint, Stage::Setup, Step::Setup(request), None).await?;
        let deadline = if data.is_empty() {
            self.deadline(
                request,
                NO_DATA,
                "USB, a request without a data stage completed later than 50 ms after it",
            )
        } else {
            self.deadline(
                request,
                DATA_OUT,
                "USB, a request with data to the device completed later than 5 s after it",
            )
        };
        for packet in data.chunks(endpoint.max_packet) {
            self.step(endpoint, Stage::Data, Step::Out(packet), deadline).await?;
        }
        endpoint.toggle = DataPid::Data1;
        let status = self.step(endpoint, Stage::Status, Step::In, deadline).await?;
        if !status.is_empty() {
            self.report("USB, a status stage with data");
        }
        Ok(())
    }

    /// Run one transaction of a control transfer until it succeeds, it
    /// stalls or its packet has had three errors. A function still busy
    /// after `deadline` is a finding, once.
    async fn step(
        &mut self,
        endpoint: &mut Endpoint,
        stage: Stage,
        step: Step<'_>,
        mut deadline: Option<Deadline>,
    ) -> Result<Vec<u8>, ControlError> {
        let mut errors = 0;
        loop {
            let result = match step {
                Step::Setup(request) => self.setup(endpoint, request).await.map(|()| Vec::new()),
                Step::Out(data) => self.out(endpoint, data).await.map(|()| Vec::new()),
                Step::In => self.r#in(endpoint).await,
            };
            match result {
                Ok(data) => return Ok(data),
                Err(Failure::Stall) => return Err(ControlError::Stall(stage)),
                Err(Failure::Nak | Failure::Repeated) => {
                    if let Some(Deadline { at, by }) = deadline
                        && self.cx.now() > at
                    {
                        self.report(by);
                        deadline = None;
                    }
                }
                Err(failure) => {
                    errors += 1;
                    if errors == ERRORS {
                        return Err(ControlError::Errors(stage, failure));
                    }
                }
            }
        }
    }

    /// The deadline `span` from now, if `request` is a standard or class
    /// request, which have time limits (sections 9.2.6.4 and 9.2.6.5).
    fn deadline(&self, request: [u8; 8], span: Time, by: &'static str) -> Option<Deadline> {
        let standard_or_class = matches!(request[0] >> 5 & 3, 0 | 1);
        standard_or_class.then(|| Deadline { at: self.cx.now() + span, by })
    }

    pub(super) fn report(&self, by: &'static str) {
        self.cx.report(Finding::protocol(self.pins.dp, self.cx.now(), by));
    }
}
