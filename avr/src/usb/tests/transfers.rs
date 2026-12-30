//! Transactions of a host with the device's endpoints, on the ATmega32U4 and
//! the ATmega16U2, from Atmel-7766J sections 22.6 to 22.16 and Atmel-7799E
//! sections 21.6 to 21.16, which say the same.

use std::sync::{Arc, Mutex};

use microsim_core::Fault;
use microsim_core::sim::TaskCx;
use microsim_proto::usb::packet::{DataPid, Packet, TokenPid};
use microsim_proto::usb::transaction::{Endpoint, Failure, Host};

use super::host::{KINDS, attached, awake, fault, get, set, to};
use super::*;
use crate::chip::Standalone;
use crate::usb::endpoints::*;

mod control;
mod data_in;
mod data_out;
mod isochronous;

/// A transaction with an endpoint of the device.
#[derive(Clone, Debug)]
enum Step {
    Setup([u8; 8]),
    Out(DataPid, Vec<u8>),
    /// The host takes data with this toggle.
    In(DataPid),
    /// An IN whose data the host does not acknowledge, as if it had not
    /// received it.
    InLost,
    /// Data for an isochronous endpoint, with this PID.
    IsochronousOut(DataPid, Vec<u8>),
    /// As `IsochronousOut` with DATA1, with an error in the CRC.
    Corrupted(Vec<u8>),
    /// The host takes data with DATA0 and does not acknowledge it.
    IsochronousIn,
}

/// What came of a transaction: the data of an IN, or why it did not succeed.
type Outcome = Result<Vec<u8>, Failure>;

/// The time between two transactions, more than the longest takes.
const APART: Time = Time::from_us(100);

/// A device attached to a host that runs transactions, [`APART`] each, from 3
/// ms on, and the outcomes.
struct Bus {
    mcu: Standalone,
    outcomes: Arc<Mutex<Vec<Outcome>>>,
    /// The transactions that were run.
    run: u64,
}

impl Bus {
    /// The device of `kind` and a host that runs `steps`, each with an endpoint
    /// of the device at `address`.
    fn at(kind: Kind, address: u8, steps: Vec<(u8, Step)>) -> Bus {
        let outcomes = Arc::<Mutex<Vec<Outcome>>>::default();
        let log = outcomes.clone();
        let mcu = attached(kind, move |cx: TaskCx, mut host| async move {
            let start = cx.now();
            for (index, (number, step)) in (0..).zip(steps) {
                cx.until(start + APART * index).await;
                let outcome = transact(&mut host, Endpoint::new(address, number), step).await;
                log.lock().unwrap().push(outcome);
            }
        });
        Bus { mcu, outcomes, run: 0 }
    }

    /// The device of `kind` with endpoint 0 a control endpoint of `size` bytes,
    /// and a host that runs `steps` with it.
    fn control(kind: Kind, size: u8, steps: Vec<Step>) -> Bus {
        let mut bus = Bus::at(kind, 0, steps.into_iter().map(|step| (0, step)).collect());
        bus.activate(0, 0, (size / 8).trailing_zeros() as u8, 1);
        bus
    }

    /// Activate endpoint `n` with `uecfg0`, `epsize` as its EPSIZE and `banks`.
    fn activate(&mut self, n: u8, uecfg0: u8, epsize: u8, banks: u8) {
        for (addr, value) in [
            (UENUM, n),
            (UECONX, UECONX_EPEN),
            (UECFG0X, uecfg0),
            (UECFG1X, epsize << 4 | (banks - 1) << 2 | UECFG1X_ALLOC),
        ] {
            self.set(addr, value);
        }
        assert_eq!(self.get(UESTA0X) & UESTA0X_CFGOK, UESTA0X_CFGOK);
    }

    fn set(&mut self, addr: u16, value: u8) {
        set(&mut self.mcu, addr, value);
    }

    fn get(&mut self, addr: u16) -> u8 {
        get(&mut self.mcu, addr)
    }

    /// Run the next transaction to its end.
    fn step(&mut self) -> Outcome {
        self.try_step().unwrap()
    }

    fn try_step(&mut self) -> Result<Outcome, Fault> {
        self.run += 1;
        to(&mut self.mcu, Time::from_ms(3) + APART * self.run - Time::from_us(1))?;
        let outcomes = self.outcomes.lock().unwrap();
        assert_eq!(outcomes.len() as u64, self.run, "one transaction has ended");
        Ok(outcomes.last().unwrap().clone())
    }

    /// Clear `flags` of UEINTX, leaving the others.
    fn clear(&mut self, flags: u8) {
        self.set(UEINTX, !flags);
    }

    /// Read `count` bytes from UEDATX.
    fn read(&mut self, count: usize) -> Vec<u8> {
        (0..count).map(|_| self.get(UEDATX)).collect()
    }

    fn write(&mut self, data: &[u8]) {
        for &byte in data {
            self.set(UEDATX, byte);
        }
    }
}

async fn transact(host: &mut Host, mut endpoint: Endpoint, step: Step) -> Outcome {
    match step {
        Step::Setup(request) => host.setup(&mut endpoint, request).await.map(|()| Vec::new()),
        Step::Out(toggle, data) => {
            endpoint.toggle = toggle;
            host.out(&mut endpoint, &data).await.map(|()| Vec::new())
        }
        Step::In(toggle) => {
            endpoint.toggle = toggle;
            host.r#in(&mut endpoint).await
        }
        Step::IsochronousOut(pid, data) => {
            isochronous_out(host, endpoint, Packet::Data { pid, data }.to_bytes()).await
        }
        Step::Corrupted(data) => {
            let mut bytes = Packet::Data { pid: DataPid::Data1, data }.to_bytes();
            *bytes.last_mut().unwrap() ^= 1;
            isochronous_out(host, endpoint, bytes).await
        }
        Step::IsochronousIn => {
            let (pid, address) = (TokenPid::In, endpoint.address);
            let token = Packet::Token { pid, address, endpoint: endpoint.number };
            host.transceiver().send(&token).await;
            match host.receive().await {
                Some(Ok(Packet::Data { pid: DataPid::Data0, data })) => Ok(data),
                other => panic!("no DATA0 but {other:?}"),
            }
        }
        Step::InLost => {
            let (pid, address) = (TokenPid::In, endpoint.address);
            let token = Packet::Token { pid, address, endpoint: endpoint.number };
            host.transceiver().send(&token).await;
            match host.receive().await {
                Some(Ok(Packet::Data { data, .. })) => Ok(data),
                other => panic!("no data but {other:?}"),
            }
        }
    }
}

/// Send the bytes of a data packet to an isochronous endpoint, which does not
/// answer.
async fn isochronous_out(host: &mut Host, endpoint: Endpoint, data: Vec<u8>) -> Outcome {
    let (pid, address) = (TokenPid::Out, endpoint.address);
    let token = Packet::Token { pid, address, endpoint: endpoint.number };
    host.bytes_send(&token.to_bytes()).await;
    host.bytes_send(&data).await;
    assert_eq!(host.receive().await, None, "there is no handshake");
    Ok(Vec::new())
}
