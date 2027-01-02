//! Bulk and interrupt transfers, and the retrying of transactions that
//! they share with control transfers.
//!
//! A transaction that the function NAKs is no error and is retried: one of
//! a bulk transfer as soon as there is bus time for it, as are those of
//! control transfers (sections 4.4, 5.3.2 and 5.8.4), one of an interrupt
//! transfer in its next period (section 5.7.4). One that times out or is
//! corrupted is retried the same way until a packet has had three such
//! errors, and a STALL ends the transfer (sections 5.3.2, 5.7.5 and 5.8.5).
//!
//! The host polls an interrupt endpoint right after the start-of-frame
//! packet of the frame after the transfer is asked for, and then every
//! `interval` frames: no longer apart than the period that the endpoint
//! asks for, as section 5.7.4 requires. At high speed they are microframes.

use microsim_core::sim::Time;
use microsim_proto::usb::transaction::{Endpoint, Failure};

use super::{Host, TOO_LONG};

#[cfg(test)]
mod tests;

/// The bus errors on one packet after which a transfer fails (section
/// 5.3.2).
const ERRORS: u32 = 3;

/// Why a bulk or interrupt transfer failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TransferError {
    /// The endpoint answered STALL: it is halted (sections 5.7.5 and
    /// 5.8.5).
    Stall,
    /// A packet had three bus errors, the last of them this one (section
    /// 5.3.2).
    Errors(Failure),
    /// A packet brought the data past the length asked for: the data so
    /// far, with that packet.
    Overflow(Vec<u8>),
}

/// A transaction of a transfer.
#[derive(Clone, Copy)]
pub(super) enum Step<'a> {
    Setup([u8; 8]),
    Out(&'a [u8]),
    In,
}

/// When a function must have completed what a transaction is part of, and
/// the finding if it is still busy after that.
#[derive(Clone, Copy)]
pub(super) struct Deadline {
    pub(super) at: Time,
    pub(super) by: &'static str,
}

/// When a transaction is attempted again.
#[derive(Clone, Copy)]
enum Pace {
    /// As soon as there is bus time.
    AtOnce,
    /// In the frame that many frames after the attempt's.
    Every(u64),
}

/// Why the attempts at a transaction stopped without success.
pub(super) enum Retired {
    Stall,
    Errors(Failure),
}

impl From<Retired> for TransferError {
    fn from(retired: Retired) -> TransferError {
        match retired {
            Retired::Stall => TransferError::Stall,
            Retired::Errors(failure) => TransferError::Errors(failure),
        }
    }
}

impl Host {
    /// Run a bulk IN transfer of up to `length` bytes from `endpoint`.
    /// Returns the data once a packet is shorter than the endpoint's
    /// maximum packet size, or once there are `length` bytes (section
    /// 5.3.2).
    ///
    /// A packet longer than the maximum packet size is a finding.
    pub async fn bulk_in(
        &mut self,
        endpoint: &mut Endpoint,
        length: usize,
    ) -> Result<Vec<u8>, TransferError> {
        let mut data = Vec::new();
        loop {
            let packet = self.attempt(endpoint, Step::In, Pace::AtOnce, None).await?;
            let short = packet.len() < endpoint.max_packet;
            self.length_check(endpoint, &packet);
            data.extend_from_slice(&packet);
            if data.len() > length {
                return Err(TransferError::Overflow(data));
            }
            if short || data.len() == length {
                return Ok(data);
            }
        }
    }

    /// Run a bulk OUT transfer of `data` to `endpoint`, in packets of the
    /// endpoint's maximum packet size and one shorter packet for the rest
    /// (sections 5.3.2 and 5.8.3). `data` that is empty goes as one zero-length
    /// packet. A transfer that ends with a packet of the maximum size is
    /// not followed by a zero-length packet: send one with another
    /// transfer of no data if the function needs it.
    pub async fn bulk_out(
        &mut self,
        endpoint: &mut Endpoint,
        data: &[u8],
    ) -> Result<(), TransferError> {
        if data.is_empty() {
            self.attempt(endpoint, Step::Out(&[]), Pace::AtOnce, None).await?;
        }
        for packet in data.chunks(endpoint.max_packet) {
            self.attempt(endpoint, Step::Out(packet), Pace::AtOnce, None).await?;
        }
        Ok(())
    }

    /// Run an interrupt IN transfer of one packet from `endpoint`, which
    /// the host polls every `interval` frames, or at high speed microframes,
    /// until it returns data (section 5.7.4).
    /// [`period`](super::descriptor::EndpointDescriptor::period) reads it from a
    /// descriptor.
    ///
    /// A packet longer than the maximum packet size is a finding.
    ///
    /// Panics if `interval` is 0.
    pub async fn interrupt_in(
        &mut self,
        endpoint: &mut Endpoint,
        interval: u32,
    ) -> Result<Vec<u8>, TransferError> {
        assert!(interval > 0, "an interrupt endpoint is polled at least every frame");
        endpoint.is_interrupt = true;
        self.frame(0).await;
        let pace = Pace::Every(u64::from(interval));
        let packet = self.attempt(endpoint, Step::In, pace, None).await?;
        self.length_check(endpoint, &packet);
        Ok(packet)
    }

    /// Run an interrupt OUT transfer of `data`, one packet, to `endpoint`,
    /// which the host tries every `interval` frames, or at high speed
    /// microframes, until the function takes it (section 5.7.4).
    ///
    /// Panics if `interval` is 0, or if `data` is longer than the
    /// endpoint's maximum packet size.
    pub async fn interrupt_out(
        &mut self,
        endpoint: &mut Endpoint,
        interval: u32,
        data: &[u8],
    ) -> Result<(), TransferError> {
        assert!(interval > 0, "an interrupt endpoint is polled at least every frame");
        assert!(data.len() <= endpoint.max_packet, "an interrupt transfer here is one packet");
        endpoint.is_interrupt = true;
        self.frame(0).await;
        let pace = Pace::Every(u64::from(interval));
        self.attempt(endpoint, Step::Out(data), pace, None).await?;
        Ok(())
    }

    /// Attempt a transaction of a control or bulk transfer until it
    /// succeeds, it stalls or its packet has had three errors. A function
    /// still busy after `deadline` is a finding, once.
    pub(super) async fn transact_retried(
        &mut self,
        endpoint: &mut Endpoint,
        step: Step<'_>,
        deadline: Option<Deadline>,
    ) -> Result<Vec<u8>, Retired> {
        self.attempt(endpoint, step, Pace::AtOnce, deadline).await
    }

    /// Attempt a transaction until it succeeds, it stalls or its packet has
    /// had three errors, at `pace`.
    async fn attempt(
        &mut self,
        endpoint: &mut Endpoint,
        step: Step<'_>,
        pace: Pace,
        mut deadline: Option<Deadline>,
    ) -> Result<Vec<u8>, Retired> {
        let mut errors = 0;
        loop {
            let result = match step {
                Step::Setup(request) => self.setup(endpoint, request).await.map(|()| Vec::new()),
                Step::Out(data) => self.out(endpoint, data).await.map(|()| Vec::new()),
                Step::In => self.r#in(endpoint).await,
            };
            match result {
                Ok(data) => return Ok(data),
                Err(Failure::Stall) => return Err(Retired::Stall),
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
                        return Err(Retired::Errors(failure));
                    }
                }
            }
            if let Pace::Every(frames) = pace {
                self.frame(frames - 1).await;
            }
        }
    }

    /// Report a packet longer than the endpoint's maximum packet size.
    pub(super) fn length_check(&self, endpoint: &Endpoint, packet: &[u8]) {
        if packet.len() > endpoint.max_packet {
            self.report(TOO_LONG);
        }
    }
}
