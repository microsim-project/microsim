//! A serial port over USB, as a test sees it.
//!
//! While the port is open, two tasks keep asking the device for more, as a
//! host's driver does: one its data, whenever there is bus time, and one its
//! notifications, every bInterval frames.

use std::collections::VecDeque;
use std::future::pending;

use microsim_core::ComponentFault;
use microsim_core::sim::{Builder, Signal, State, TaskCx};
use microsim_proto::usb::transaction::{Endpoint, Failure};

use super::{Acm, LineCoding, Malformed, SerialState};
use crate::usb::descriptor::{EndpointDescriptor, TransferType};
use crate::usb::request::request;
use crate::usb::{ControlError, Enumerated, Host, RequestError};

// The class-specific request codes (PSTN table 13).
const SET_LINE_CODING: u8 = 0x20;
const GET_LINE_CODING: u8 = 0x21;
const SET_CONTROL_LINE_STATE: u8 = 0x22;

/// bmRequestType of a class request to an interface, with data to the device
/// or none, and with data to the host (PSTN section 6.3).
const TO_INTERFACE: u8 = 0b0010_0001;
const FROM_INTERFACE: u8 = 0b1010_0001;

/// The length of a line coding structure (PSTN table 17).
const LINE_CODING_LENGTH: u16 = 7;

// Bits of wValue of SET_CONTROL_LINE_STATE (PSTN table 18).
const DTR: u16 = 1 << 0;
const RTS: u16 = 1 << 1;

// Notification codes (PSTN table 30, CDC table 20).
const NETWORK_CONNECTION: u8 = 0x00;
const RESPONSE_AVAILABLE: u8 = 0x01;
const SERIAL_STATE: u8 = 0x20;

/// The length of a notification without its data (CDC section 3.4.1).
const NOTIFICATION_HEADER: usize = 8;

/// The bus errors in a row after which a host gives up on an endpoint (USB 2.0
/// section 5.3.2).
const ERRORS: u32 = 3;

/// Why a request about a port failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PortError {
    /// The device has no CDC-ACM serial port.
    NoPort,
    /// The device does not say that it supports the request (PSTN table 4).
    Unsupported,
    /// The request failed, or the answer or a descriptor was malformed, which
    /// is a finding too.
    Request(RequestError),
}

impl From<RequestError> for PortError {
    fn from(error: RequestError) -> PortError {
        PortError::Request(error)
    }
}

impl From<ControlError> for PortError {
    fn from(error: ControlError) -> PortError {
        PortError::Request(error.into())
    }
}

/// The serial port of a CDC-ACM device. Its methods are for use inside tasks.
///
/// Its bytes go in and out as those of a [`SerialPort`](crate::serial::SerialPort)
/// do: while it is open it takes what the device sends, and keeps it until it
/// is asked for. What it cannot deliver is not lost silently: a device that
/// halts an endpoint of the port, or stops answering, is a fault.
///
/// [`open`](AcmPort::open) it on a device that a [`Host`] has enumerated. An
/// open port uses the bus all the time, so [`close`](AcmPort::close) it before
/// a reset or a suspend.
pub struct AcmPort {
    cx: TaskCx,
    host: Host,
    shared: State<Shared>,
    signals: Signals,
    open: Option<Connection>,
}

/// What the port needs of the device while it is open.
struct Connection {
    control: Endpoint,
    interface: u8,
    line_requests: bool,
    data_out: Endpoint,
}

#[derive(Clone, Copy)]
struct Signals {
    opened: Signal,
    /// A transaction of one of the tasks has ended.
    idle: Signal,
    arrived: Signal,
}

/// What the port and its tasks share.
#[derive(Default)]
struct Shared {
    /// The endpoints to poll, by [`Pipe`], while the port is open.
    endpoints: [Option<Endpoint>; 2],
    /// bInterval of the notifications' endpoint.
    interval: u8,
    /// The maximum packet size of that endpoint.
    max_notification: usize,
    /// The packets so far of a notification that takes several.
    notification: Vec<u8>,
    /// The number of the communications interface.
    interface: u8,
    /// The transactions that the tasks have in progress.
    active: u8,
    received: VecDeque<u8>,
    states: VecDeque<SerialState>,
}

/// The endpoints that the tasks poll.
#[derive(Clone, Copy)]
enum Pipe {
    Data,
    Notifications,
}

impl AcmPort {
    /// A closed port that `host` opens on a device.
    pub fn new(sim: &mut Builder, host: &Host) -> AcmPort {
        let shared = sim.state(Shared::default());
        let signals = Signals { opened: sim.signal(), idle: sim.signal(), arrived: sim.signal() };
        let poller =
            |pipe| Poller { host: host.clone(), shared: shared.clone(), signals, pipe, errors: 0 };
        let (data, notifications) = (poller(Pipe::Data), poller(Pipe::Notifications));
        sim.spawn(|_| receive_data(data));
        sim.spawn(|_| receive_notifications(notifications));
        AcmPort { cx: sim.cx(), host: host.clone(), shared, signals, open: None }
    }

    /// Open the first CDC-ACM port of `device`'s first configuration that has
    /// one: select the configuration, set the line coding to `coding`, and
    /// activate DTR and RTS. A device that does not support the requests about
    /// the line is not sent them.
    ///
    /// An open port is closed first, and one that does not open stays closed.
    pub async fn open(&mut self, device: &Enumerated, coding: LineCoding) -> Result<(), PortError> {
        self.close().await?;
        let mut found = None;
        for configuration in &device.configurations {
            if let Some(acm) = self.host.checked(Acm::find(configuration))? {
                found = Some((configuration.value, acm));
                break;
            }
        }
        let (configuration, acm) = found.ok_or(PortError::NoPort)?;
        if acm.data_in.transfer_type() != TransferType::Bulk {
            return unmodelled(&self.cx, "a CDC-ACM port with isochronous data endpoints").await;
        }
        let notifications = acm.notifications.as_ref();
        if notifications.is_some_and(|endpoint| endpoint.transfer_type() != TransferType::Interrupt)
        {
            let what = "a CDC-ACM port whose notifications have no interrupt endpoint";
            return unmodelled(&self.cx, what).await;
        }
        let mut control = device.control;
        self.host.set_configuration(&mut control, configuration).await?;
        let endpoint = |descriptor: &EndpointDescriptor| Endpoint {
            max_packet: usize::from(descriptor.max_packet),
            ..Endpoint::new(control.address, descriptor.number())
        };
        self.open = Some(Connection {
            control,
            interface: acm.interface,
            line_requests: acm.has_line_requests(),
            data_out: endpoint(&acm.data_out),
        });
        self.shared.with(|shared| {
            shared.endpoints = [Some(endpoint(&acm.data_in)), notifications.map(endpoint)];
            if let Some(endpoint) = notifications {
                shared.interval = endpoint.interval;
                shared.max_notification = usize::from(endpoint.max_packet);
            }
            shared.notification.clear();
            shared.interface = acm.interface;
        });
        self.signals.opened.raise();
        if !acm.has_line_requests() {
            return Ok(());
        }
        let mut result = self.set_line_coding(coding).await;
        if result.is_ok() {
            result = self.set_control_lines(true, true).await;
        }
        if result.is_err() {
            self.stop().await;
        }
        result
    }

    /// Close the port: deactivate DTR and RTS, and leave the bus alone. What
    /// has arrived can still be asked for. Does nothing if it is not open.
    pub async fn close(&mut self) -> Result<(), PortError> {
        let result = match &self.open {
            None => return Ok(()),
            Some(connection) if connection.line_requests => {
                self.set_control_lines(false, false).await
            }
            Some(_) => Ok(()),
        };
        self.stop().await;
        result
    }

    /// Stop polling the device, and wait for the transactions in progress.
    async fn stop(&mut self) {
        self.open = None;
        self.shared.with(|shared| shared.endpoints = [None; 2]);
        while self.shared.get(|shared| shared.active) > 0 {
            self.signals.idle.wait().await;
        }
    }

    /// SET_LINE_CODING (PSTN section 6.3.10).
    ///
    /// Panics if the port is not open, or if `coding` has a number of data bits
    /// other than 5, 6, 7, 8 or 16.
    pub async fn set_line_coding(&mut self, coding: LineCoding) -> Result<(), PortError> {
        let (host, connection) = self.line()?;
        let length = LINE_CODING_LENGTH;
        let request =
            request(TO_INTERFACE, SET_LINE_CODING, 0, connection.interface.into(), length);
        host.control_write(&mut connection.control, request, &coding.to_bytes()).await?;
        Ok(())
    }

    /// GET_LINE_CODING: the line coding that the device has (PSTN section
    /// 6.3.11).
    ///
    /// Panics if the port is not open.
    pub async fn line_coding(&mut self) -> Result<LineCoding, PortError> {
        let (host, connection) = self.line()?;
        let length = LINE_CODING_LENGTH;
        let request =
            request(FROM_INTERFACE, GET_LINE_CODING, 0, connection.interface.into(), length);
        let bytes = host.control_read(&mut connection.control, request).await?;
        Ok(host.checked(LineCoding::parse(&bytes))?)
    }

    /// SET_CONTROL_LINE_STATE: activate or deactivate DTR and RTS (PSTN section
    /// 6.3.12).
    ///
    /// Panics if the port is not open.
    pub async fn set_control_lines(&mut self, dtr: bool, rts: bool) -> Result<(), PortError> {
        let (host, connection) = self.line()?;
        let lines = if dtr { DTR } else { 0 } | if rts { RTS } else { 0 };
        let request =
            request(TO_INTERFACE, SET_CONTROL_LINE_STATE, lines, connection.interface.into(), 0);
        host.control_write(&mut connection.control, request, &[]).await?;
        Ok(())
    }

    /// Send bytes, in packets as large as the device takes. Returns once the
    /// device has taken the last, and waits for as long as it NAKs.
    ///
    /// Panics if the port is not open.
    pub async fn send(&mut self, bytes: &[u8]) {
        if bytes.is_empty() {
            return;
        }
        let connection = self.open.as_mut().expect(CLOSED);
        if self.host.bulk_out(&mut connection.data_out, bytes).await.is_err() {
            let what = "a CDC-ACM device that halts its data endpoint or stops answering";
            unmodelled::<()>(&self.cx, what).await;
        }
    }

    /// The next byte that has arrived or will arrive.
    pub async fn receive(&mut self) -> u8 {
        self.next(|shared| shared.received.pop_front()).await
    }

    /// The next `count` bytes.
    pub async fn receive_bytes(&mut self, count: usize) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(count);
        while bytes.len() < count {
            bytes.push(self.receive().await);
        }
        bytes
    }

    /// The next state of the line that the device has notified or will notify
    /// the host of, in a SERIAL_STATE (PSTN section 6.5.4).
    pub async fn serial_state(&mut self) -> SerialState {
        self.next(|shared| shared.states.pop_front()).await
    }

    async fn next<T>(&mut self, take: impl Fn(&mut Shared) -> Option<T>) -> T {
        loop {
            if let Some(taken) = self.shared.with(&take) {
                return taken;
            }
            self.signals.arrived.wait().await;
        }
    }

    /// The host and the device, for a request about the line.
    fn line(&mut self) -> Result<(&mut Host, &mut Connection), PortError> {
        let connection = self.open.as_mut().expect(CLOSED);
        if connection.line_requests {
            Ok((&mut self.host, connection))
        } else {
            Err(PortError::Unsupported)
        }
    }
}

const CLOSED: &str = "a CDC-ACM port is open while it is used";

/// Stop the run with a fault, as `what` is not modelled.
async fn unmodelled<T>(cx: &TaskCx, what: &'static str) -> T {
    cx.fault(ComponentFault::Unmodelled { what });
    pending().await
}

/// Polls one endpoint of the port while it is open.
struct Poller {
    host: Host,
    shared: State<Shared>,
    signals: Signals,
    pipe: Pipe,
    errors: u32,
}

impl Poller {
    /// Wait until the port is open and has the endpoint.
    async fn opened(&mut self) {
        while self.shared.get(|shared| shared.endpoints[self.pipe as usize].is_none()) {
            self.errors = 0;
            self.signals.opened.wait().await;
        }
    }

    /// Run one IN transaction, if the port is still open. Returns the packet if
    /// the device had one.
    async fn poll(&mut self) -> Option<Vec<u8>> {
        let pipe = self.pipe as usize;
        let mut endpoint = self.shared.with(|shared| {
            let endpoint = shared.endpoints[pipe]?;
            shared.active += 1;
            Some(endpoint)
        })?;
        let result = self.host.r#in(&mut endpoint).await;
        self.shared.with(|shared| {
            shared.active -= 1;
            if let Some(polled) = &mut shared.endpoints[pipe] {
                *polled = endpoint;
            }
        });
        self.signals.idle.raise();
        match result {
            Ok(packet) => {
                self.errors = 0;
                self.host.check_length(&endpoint, &packet);
                Some(packet)
            }
            Err(Failure::Nak | Failure::Repeated) => None,
            Err(Failure::Stall) => {
                unmodelled(&self.host.cx, "a CDC-ACM device that halts an IN endpoint").await
            }
            Err(_) => {
                self.errors += 1;
                if self.errors == ERRORS {
                    return unmodelled(&self.host.cx, "a CDC-ACM device that stops answering")
                        .await;
                }
                None
            }
        }
    }
}

/// Keep the bytes that the device sends.
async fn receive_data(mut poller: Poller) {
    loop {
        poller.opened().await;
        if let Some(packet) = poller.poll().await {
            poller.shared.with(|shared| shared.received.extend(packet));
            poller.signals.arrived.raise();
        }
    }
}

/// Keep the states of the line that the device notifies the host of. A
/// notification can take several packets.
async fn receive_notifications(mut poller: Poller) {
    loop {
        poller.opened().await;
        let interval = poller.shared.get(|shared| shared.interval);
        poller.host.frame(u64::from(interval) - 1).await;
        let Some(packet) = poller.poll().await else { continue };
        let whole = poller.shared.with(|shared| {
            shared.notification.extend_from_slice(&packet);
            let short = packet.len() < shared.max_notification;
            let whole = short || is_complete(&shared.notification);
            whole.then(|| std::mem::take(&mut shared.notification))
        });
        if let Some(notification) = whole {
            take_notification(&mut poller, &notification).await;
        }
    }
}

/// Whether `notification` has all of the data that its wLength says.
fn is_complete(notification: &[u8]) -> bool {
    notification.len() >= NOTIFICATION_HEADER
        && notification.len() >= NOTIFICATION_HEADER + usize::from(word(notification, 6))
}

fn word(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}

/// Take a notification. The ones that an ACM device sends are those of PSTN
/// table 28. An empty one is the end of a transfer whose last packet was not
/// short.
async fn take_notification(poller: &mut Poller, notification: &[u8]) {
    if notification.is_empty() {
        return;
    }
    let what = match notification.get(1) {
        Some(&NETWORK_CONNECTION) => Some("a NETWORK_CONNECTION notification of CDC-ACM"),
        Some(&RESPONSE_AVAILABLE) => Some("a RESPONSE_AVAILABLE notification of CDC-ACM"),
        _ => None,
    };
    if let Some(what) = what {
        return unmodelled(&poller.host.cx, what).await;
    }
    let interface = poller.shared.get(|shared| shared.interface);
    match serial_state(notification, interface) {
        Ok(state) => {
            poller.shared.with(|shared| shared.states.push_back(state));
            poller.signals.arrived.raise();
        }
        Err(malformed) => poller.host.report(malformed.0),
    }
}

/// Read a SERIAL_STATE about `interface` (PSTN section 6.5.4).
fn serial_state(notification: &[u8], interface: u8) -> Result<SerialState, Malformed> {
    if notification.len() < NOTIFICATION_HEADER {
        return Err(Malformed("USB CDC, a notification shorter than 8 bytes"));
    }
    if notification[..2] != [FROM_INTERFACE, SERIAL_STATE] {
        return Err(Malformed("USB CDC, a notification that an ACM device does not send"));
    }
    if word(notification, 2) != 0 || word(notification, 4) != interface.into() {
        return Err(Malformed("USB CDC, a SERIAL_STATE with a wrong wValue or wIndex"));
    }
    if word(notification, 6) != 2 || notification.len() != NOTIFICATION_HEADER + 2 {
        return Err(Malformed("USB CDC, a SERIAL_STATE without exactly two bytes of data"));
    }
    SerialState::parse(word(notification, 8))
}
