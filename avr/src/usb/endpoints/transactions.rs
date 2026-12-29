//! What the endpoints answer to the host's transactions, and what those do to
//! them, Atmel-7766J sections 22.11 to 22.16.
//!
//! The controller's side of the bus asks for an answer as it needs one, sends
//! it, and then says that it did: the flags of a transaction are raised at its
//! end, as the figures of sections 22.12 to 22.14 show.

use microsim_proto::usb::packet::DataPid;

use super::{
    Endpoints, PeripheralFault, UECONX_STALLRQ, UEINTX_NAKINI, UEINTX_NAKOUTI, UEINTX_RXSTPI,
    UEINTX_STALLEDI, UEINTX_TXINI, UESTA0X_OVERFI, UESTA0X_UNDERFI, UNSEEN,
};

/// Bit 7 of a request's bmRequestType: its data goes to the host (USB 2.0 table
/// 9-2).
const DEVICE_TO_HOST: u8 = 1 << 7;

/// What an endpoint answers to the data of an OUT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutAnswer {
    /// ACK, and the data is taken.
    Take,
    /// ACK, and the data is dropped: the host sends it again as it did not see
    /// the last ACK (USB 2.0 section 8.6.3).
    Repeated,
    Nak,
    Stall,
}

/// What an endpoint answers to an IN.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum InAnswer {
    Data(DataPid, Vec<u8>),
    Nak,
    Stall,
}

/// The PID of a data packet whose toggle is DATA1 if `toggle`.
fn pid(toggle: bool) -> DataPid {
    if toggle { DataPid::Data1 } else { DataPid::Data0 }
}

impl Endpoints {
    /// Whether endpoint `n` answers the host. Section 22.6: "As long as the
    /// endpoint is not correctly configured (CFGOK cleared), the hardware does
    /// not acknowledge the packets sent by the host."
    pub fn answers(&self, n: usize) -> bool {
        n < self.endpoints.len() && self.active(n)
    }

    pub fn is_control(&self, n: usize) -> bool {
        self.endpoints[n].is_control()
    }

    pub fn is_isochronous(&self, n: usize) -> bool {
        self.endpoints[n].is_isochronous()
    }

    pub fn is_in(&self, n: usize) -> bool {
        self.endpoints[n].is_in()
    }

    /// Control endpoint `n` has received a SETUP with `request` and
    /// acknowledged it.
    ///
    /// Section 22.12: "A SETUP request is always ACK'ed." Section 22.12.2: "any
    /// other flag should be cleared and the fifo reset when a SETUP is
    /// received". Section 22.11.1: "the STALLRQ request and STALLEDI sent flags
    /// are automatically reset". Both toggles are DATA1 then (USB 2.0 section
    /// 8.5.3).
    pub fn setup_take(&mut self, n: usize, request: [u8; 8]) -> Result<(), PeripheralFault> {
        if !self.active(n) {
            return Ok(());
        }
        self.overwrite(n, 0, 0, request.len())?;
        let endpoint = &mut self.endpoints[n];
        endpoint.clear();
        endpoint.uecon &= !UECONX_STALLRQ;
        (endpoint.in_toggle, endpoint.out_toggle) = (true, true);
        endpoint.received_toggles = [false; 2];
        endpoint.to_host = request[0] & DEVICE_TO_HOST != 0;
        endpoint.received.push_back(request.into());
        endpoint.raise(UEINTX_RXSTPI, UNSEEN);
        Ok(())
    }

    /// What endpoint `n` answers to an OUT whose data has the toggle `data`.
    ///
    /// Section 22.11.2: "A STALL handshake is sent if the STALLRQ request bit
    /// is set and if there is no retry required." The exception is the status
    /// stage of a control read. Section 22.11.1 has firmware set STALLRQ once
    /// it has received that, and "All extra status will be automatically
    /// STALL'ed", which looks like a retry.
    ///
    /// Section 22.12.2: "A NAK handshake is always generated at the first
    /// status stage command", and "When the controller detect the status stage,
    /// all the data written by the CPU are erased".
    pub fn answer_out(&mut self, n: usize, data: DataPid) -> OutAnswer {
        let endpoint = &mut self.endpoints[n];
        let repeated = data != pid(endpoint.out_toggle);
        if endpoint.uecon & UECONX_STALLRQ != 0 && (!repeated || endpoint.status) {
            return OutAnswer::Stall;
        }
        if repeated {
            return OutAnswer::Repeated;
        }
        if endpoint.is_control() && endpoint.to_host && !endpoint.status {
            endpoint.status = true;
            endpoint.busy.clear();
            endpoint.sent = false;
            if let Some(bank) = &mut endpoint.filling {
                bank.clear();
            }
            return OutAnswer::Nak;
        }
        if endpoint.received.len() < usize::from(endpoint.banks()) {
            OutAnswer::Take
        } else {
            OutAnswer::Nak
        }
    }

    /// Endpoint `n` has sent `answer` to an OUT with `data`.
    ///
    /// Section 22.16: a packet that is longer than the bank is acknowledged and
    /// raises OVERFI, and "The bank is filled with the first bytes of the
    /// packet." The register's description has OVERFI in isochronous endpoints
    /// only, where that section names all. No hardware test settles which.
    ///
    /// Section 22.13.1: "Each time the current bank is full, the RXOUTI and the
    /// FIFOCON bits are set." A packet in the other bank sets them once the CPU
    /// gets to it. FIFOCON of a control endpoint is "always 0" (section 22.12).
    ///
    /// Section 22.12.2: the status stage of a control read sets TXINI too.
    pub fn answered_out(
        &mut self,
        n: usize,
        answer: OutAnswer,
        mut data: Vec<u8>,
    ) -> Result<(), PeripheralFault> {
        if !self.active(n) {
            return Ok(());
        }
        let endpoint = &self.endpoints[n];
        let size = usize::from(endpoint.size());
        let bank = endpoint.bank_at(endpoint.received.len() as isize);
        if answer == OutAnswer::Take {
            self.overwrite(n, bank, 0, data.len().min(size))?;
        }
        let endpoint = &mut self.endpoints[n];
        match answer {
            OutAnswer::Take => {
                if data.len() > size {
                    endpoint.error(UESTA0X_OVERFI);
                    data.truncate(size);
                }
                endpoint.received_toggles[bank] = endpoint.out_toggle;
                endpoint.out_toggle = !endpoint.out_toggle;
                endpoint.received.push_back(data.into());
                if endpoint.received.len() == 1 {
                    endpoint.present(UNSEEN);
                }
                if endpoint.status {
                    endpoint.filling = Some(Vec::new());
                    endpoint.raise(UEINTX_TXINI, UNSEEN);
                }
            }
            OutAnswer::Repeated => {}
            OutAnswer::Nak => endpoint.raise(UEINTX_NAKOUTI, UNSEEN),
            OutAnswer::Stall => endpoint.raise(UEINTX_STALLEDI, UNSEEN),
        }
        Ok(())
    }

    /// What endpoint `n` answers to an IN. Section 22.11.2: data that the host
    /// has not acknowledged goes before a STALL.
    pub fn answer_in(&mut self, n: usize) -> InAnswer {
        let endpoint = &mut self.endpoints[n];
        if endpoint.uecon & UECONX_STALLRQ != 0 && !endpoint.sent {
            return InAnswer::Stall;
        }
        let Some(data) = endpoint.busy.first() else { return InAnswer::Nak };
        endpoint.sent = true;
        InAnswer::Data(pid(endpoint.in_toggle), data.clone())
    }

    /// Endpoint `n` has sent a NAK to an IN, or a STALL.
    pub fn refused_in(&mut self, n: usize, stall: bool) {
        if self.active(n) {
            let flag = if stall { UEINTX_STALLEDI } else { UEINTX_NAKINI };
            self.endpoints[n].raise(flag, UNSEEN);
        }
    }

    /// The packet that isochronous endpoint `n` sends for an IN, or `None` if
    /// it has none.
    pub fn isochronous_in(&mut self, n: usize) -> Option<Vec<u8>> {
        let endpoint = &mut self.endpoints[n];
        let data = endpoint.busy.first()?;
        endpoint.sent = true;
        Some(data.clone())
    }

    /// The host has read from isochronous endpoint `n`, which had no packet for
    /// it. Section 22.15.1: "An underflow can occur during IN stage if the host
    /// attempts to read a bank which is empty", which sets UNDERFI.
    pub fn underflow(&mut self, n: usize) {
        if self.active(n) {
            self.endpoints[n].error(UESTA0X_UNDERFI);
        }
    }

    /// Isochronous endpoint `n` has received `data` with PID `toggle`, and with
    /// a CRC error if `corrupted`.
    ///
    /// Section 22.15.1: UNDERFI is set too "if the host send a packet while the
    /// banks are already full", and "The packet is lost." Section 22.15.2: with
    /// a CRC error "the STALLEDI interrupt is triggered. This does not prevent
    /// the RXOUTI interrupt from being triggered." The model has the bank hold
    /// the data as it came then. Section 22.16 has OVERFI and what is taken of
    /// a packet that is longer than the bank.
    pub fn isochronous_out(
        &mut self,
        n: usize,
        toggle: DataPid,
        mut data: Vec<u8>,
        corrupted: bool,
    ) -> Result<(), PeripheralFault> {
        if !self.active(n) {
            return Ok(());
        }
        let endpoint = &mut self.endpoints[n];
        if corrupted {
            endpoint.raise(UEINTX_STALLEDI, UNSEEN);
        }
        if endpoint.received.len() == usize::from(endpoint.banks()) {
            endpoint.error(UESTA0X_UNDERFI);
            return Ok(());
        }
        let size = usize::from(endpoint.size());
        let bank = endpoint.bank_at(endpoint.received.len() as isize);
        self.overwrite(n, bank, 0, data.len().min(size))?;
        let endpoint = &mut self.endpoints[n];
        if data.len() > size {
            endpoint.error(UESTA0X_OVERFI);
            data.truncate(size);
        }
        endpoint.received_toggles[bank] = toggle == DataPid::Data1;
        endpoint.received.push_back(data.into());
        if endpoint.received.len() == 1 {
            endpoint.present(UNSEEN);
        }
        Ok(())
    }

    /// The host has acknowledged the data that endpoint `n` sent, which frees
    /// its bank. One that was reset meanwhile has none. An isochronous endpoint
    /// gets no acknowledgement, and always sends DATA0 (USB 2.0 section 8.5.5).
    pub fn acknowledged(&mut self, n: usize) {
        let endpoint = &mut self.endpoints[n];
        if std::mem::take(&mut endpoint.sent) {
            endpoint.busy.remove(0);
            endpoint.in_toggle ^= !endpoint.is_isochronous();
            endpoint.offer(UNSEEN);
        }
    }
}
